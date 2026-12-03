"""YOLO person detection for Oracle Vision V2."""

from __future__ import annotations

import os
from dataclasses import dataclass
from typing import Any

from sensor_msgs.msg import Image

from .image_utils import image_msg_to_bgr_numpy
from .tool_defs import ERRO_DETECTOR_INDISPONIVEL, ERRO_IMAGEM_INVALIDA

PERSON_CLASS_IDS = {0}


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
    def __init__(self, model_name: str = "yolov8n.pt", *, conf: float = 0.35) -> None:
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
        self._model_name = model_name
        # YOLO_DEVICE: "cpu", "0" (GPU 0) etc. Vazio = automático do ultralytics.
        # Com VLM local + Isaac dividindo a GPU, "cpu" evita OOM (yolov8n ~30 ms/frame).
        self._device = os.environ.get("YOLO_DEVICE", "").strip() or None

    def detect(self, msg: Image) -> dict[str, Any]:
        """Detecta pessoas. Levanta `ImagemInvalida` se a imagem nao converte (antes da inferencia); erros de
        `predict` propagam como estao (a inferencia ja comecou)."""
        try:
            bgr = image_msg_to_bgr_numpy(msg)
        except Exception as exc:  # noqa: BLE001
            raise ImagemInvalida(f"falha ao converter imagem: {exc}") from exc

        kwargs = {"device": self._device} if self._device else {}
        results = self._model.predict(bgr, conf=self._conf, verbose=False, **kwargs)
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
