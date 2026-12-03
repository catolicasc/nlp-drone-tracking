"""YOLO person detection for Oracle Vision V2."""

from __future__ import annotations

import json
import os
from dataclasses import dataclass
from importlib import metadata
from pathlib import Path
from typing import Any

from sensor_msgs.msg import Image

from .detector_info import (
    IMGSZ_PADRAO, IOU_NMS_PADRAO, TREINO_NAO_INFORMADO, caminho_dos_pesos, modelo_dos_pesos, montar_config_detector,
    validar_treino,
)
from .image_utils import image_msg_to_bgr_numpy
from .tool_defs import ERRO_DETECTOR_INDISPONIVEL, ERRO_IMAGEM_INVALIDA

PERSON_CLASS_IDS = {0}
YOLO_MODELO_PADRAO = "yolov8n.pt"      # pesos padrao (YOLO_MODEL); unica copia da constante (#114)
SUFIXO_TREINO = ".treino.json"         # sidecar `<pesos>.treino.json` com a proveniencia do treino (`config.detector.treino`)


@dataclass
class PersonDetection:
    confidence: float
    bbox_xyxy: list[float]
    class_id: int
    class_name: str

    def to_dict(self) -> dict[str, Any]:
        return {
            "class_id": self.class_id,
            "class_name": self.class_name,
            "confidence": round(self.confidence, 4),
            "bbox_xyxy": [round(v, 1) for v in self.bbox_xyxy],
        }


def device_do_ambiente() -> str | None:
    """YOLO_DEVICE (`cpu`, `0`, ...); vazio = None (o ultralytics escolhe). Uma leitura so, usada pelo detector e pela descricao.
    Com VLM local + Isaac dividindo a GPU, `cpu` evita OOM (yolov8n ~30 ms/frame)."""
    return os.environ.get("YOLO_DEVICE", "").strip() or None


def _raiz_do_projeto() -> Path:
    """Raiz do projeto (`V2_PROJECT_ROOT`, como o gravador) ou o cwd dos scripts; os pesos sao registrados relativos a ela."""
    env = os.environ.get("V2_PROJECT_ROOT")
    return Path(env).resolve() if env else Path.cwd().resolve()


def _versao(pacote: str) -> str | None:
    """Versao instalada do pacote pelos metadados (sem importar torch/ultralytics); None se nao esta instalado."""
    try:
        return metadata.version(pacote)
    except metadata.PackageNotFoundError:
        return None


def treino_dos_pesos(pesos: Path) -> dict[str, Any]:
    """Proveniencia do treino dos pesos: o sidecar `<pesos>.treino.json` (`{dataset, seeds, commit}`) ao lado do arquivo;
    sem sidecar, `TREINO_NAO_INFORMADO`. Sidecar ilegivel ou invalido levanta ValueError (nao registra proveniencia torta)."""
    sidecar = pesos.with_name(pesos.name + SUFIXO_TREINO)
    if not sidecar.is_file():
        return dict(TREINO_NAO_INFORMADO)
    try:
        treino = json.loads(sidecar.read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        raise ValueError(f"sidecar de treino {sidecar.name} ilegivel: {exc}") from exc
    problemas = validar_treino(treino)
    if problemas:
        raise ValueError(f"sidecar de treino {sidecar.name} invalido: " + "; ".join(problemas))
    return {k: treino[k] for k in TREINO_NAO_INFORMADO}


def descricao_detector(
    modelo: str = YOLO_MODELO_PADRAO,
    conf: float = 0.5,
    *,
    imgsz: int = IMGSZ_PADRAO,
    iou_nms: float = IOU_NMS_PADRAO,
    tiling: dict[str, Any] | None = None,
    device: str | None = None,
) -> dict[str, Any]:
    """`config.detector` (#114) do detector com estes parametros: pesos (caminho relativo ao projeto + sha256), limiares,
    dispositivo (`device` ou YOLO_DEVICE), versoes do ultralytics/torch e proveniencia do treino. Fonte unica: agente, baseline
    e no avulso a usam e a montagem fica em `detector_info.montar_config_detector`. `tiling` e sempre None enquanto o detector
    nao recorta (a #113 o implementa e passa aqui)."""
    pesos = caminho_dos_pesos(modelo, _raiz_do_projeto())
    return montar_config_detector(
        modelo_dos_pesos(pesos), modelo, imgsz, conf, iou_nms, tiling, device or device_do_ambiente(),
        _versao("ultralytics"), _versao("torch"), treino_dos_pesos(pesos), raiz=_raiz_do_projeto(),
    )


class DetectorIndisponivel(RuntimeError):
    """Falha NA INICIALIZACAO do detector (dependencia ausente, modelo nao carregado): a inferencia nunca comecou."""


class ImagemInvalida(ValueError):
    """A imagem de ENTRADA nao pode ser convertida: a inferencia nao comecou (o contrato mapeia para `erro_percepcao`)."""


def classificar_falha_detector(exc: Exception) -> dict[str, Any] | None:
    """Mapeia a falha do detector no vocabulario `tool_defs.ERRO_*`; `None` se a excecao nao e do detector.
    Unico lugar dessa traducao: as cascas (`ros_tools`, `yolo_person_node`) so a chamam."""
    if isinstance(exc, ImagemInvalida):
        codigo = ERRO_IMAGEM_INVALIDA
    elif isinstance(exc, DetectorIndisponivel):
        codigo = ERRO_DETECTOR_INDISPONIVEL
    else:
        return None
    return {"ok": False, "error": str(exc), "erro_percepcao": codigo}


class YoloPersonDetector:
    def __init__(self, model_name: str = YOLO_MODELO_PADRAO, *, conf: float = 0.35,
                 imgsz: int = IMGSZ_PADRAO, iou_nms: float = IOU_NMS_PADRAO) -> None:
        try:
            from ultralytics import YOLO
        except Exception as exc:  # noqa: BLE001 - ImportError ou falha DURANTE o import (ex.: RuntimeError de CUDA/torch)
            raise DetectorIndisponivel(
                f"ultralytics indisponivel ({type(exc).__name__}: {exc}). Rode: ./scripts/install_yolo_deps.sh"
            ) from exc
        try:
            self._model = YOLO(model_name)
        except Exception as exc:  # noqa: BLE001
            raise DetectorIndisponivel(f"falha ao carregar o modelo YOLO {model_name!r}: {exc}") from exc
        self._conf = float(conf)
        self._imgsz = int(imgsz)
        self._iou_nms = float(iou_nms)
        self._model_name = model_name
        self._device = device_do_ambiente()

    def descricao(self) -> dict[str, Any]:
        """`config.detector` DESTA instancia (os parametros que o `predict` realmente usa)."""
        return descricao_detector(self._model_name, self._conf, imgsz=self._imgsz, iou_nms=self._iou_nms, device=self._device)

    def detect(self, msg: Image) -> dict[str, Any]:
        """Detecta pessoas. Levanta `ImagemInvalida` se a imagem nao converte (antes da inferencia); erros de
        `predict` propagam como estao (a inferencia ja comecou)."""
        try:
            bgr = image_msg_to_bgr_numpy(msg)
        except Exception as exc:  # noqa: BLE001
            raise ImagemInvalida(f"falha ao converter imagem: {exc}") from exc

        kwargs = {"device": self._device} if self._device else {}
        results = self._model.predict(bgr, conf=self._conf, imgsz=self._imgsz, iou=self._iou_nms, verbose=False, **kwargs)
        detections: list[PersonDetection] = []
        for result in results:
            names = result.names or {}
            if result.boxes is None:
                continue
            for box in result.boxes:
                class_id = int(box.cls.item())
                if class_id not in PERSON_CLASS_IDS:
                    continue
                xyxy = [float(v) for v in box.xyxy[0].tolist()]
                detections.append(
                    PersonDetection(
                        confidence=float(box.conf.item()),
                        bbox_xyxy=xyxy,
                        class_id=class_id,
                        class_name=str(names.get(class_id, "person")),
                    )
                )

        detections.sort(key=lambda item: item.confidence, reverse=True)
        best = detections[0].to_dict() if detections else None
        return {
            "ok": True,
            "found": bool(detections),
            "count": len(detections),
            "best": best,
            "detections": [item.to_dict() for item in detections[:10]],
            "backend": "yolo",
            "model": self._model_name,
        }
