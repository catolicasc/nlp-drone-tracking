"""Search evidence storage for Oracle Vision V2.

O JSON da evidencia e a ligacao entre a confirmacao e o QUADRO que a produziu (issue #92, c02): alem do que a tool
devolveu, grava `mission_id`, os carimbos do frame (`frame_t_wall`/`frame_t_sim`, ja no metadata), a pose 6-DoF do
frame (`pose_6dof`, quaternion de `/mavros/local_position/pose`) e os intrinsecos EFETIVOS da camera
(`intrinsecos`, de `/drone/camera/camera_info`), para o leitor reprojetar a caixa sem depender do `sim.yaml`.
"""

from __future__ import annotations

import json
import math
import time
from pathlib import Path
from typing import Any

from sensor_msgs.msg import CameraInfo, Image

from .frame_pose import ASSOCIACAO_ORIGEM
from .image_utils import png_bytes_from_image
from .status_events import ASSOCIACAO_QUADRO_CAMPO

POSE_6DOF_CONVENCAO = "ENU local (MAVROS /local_position/pose); quat_xyzw = base_link FLU -> mundo"


QUAT_NORMA_TOL = 1e-3


def intrinsecos_de_camera_info(msg: CameraInfo) -> dict[str, Any]:
    """Intrinsecos efetivos publicados pela camera: pinhole `fx, fy, cx, cy`, matriz `k`, distorcao `d`, o modelo e o
    carimbo de ORIGEM (`header.stamp`, s; None se zerado) da mensagem (a recepcao e acrescentada por quem a guarda)."""
    k = [float(v) for v in msg.k]
    sec, nano = int(msg.header.stamp.sec), int(msg.header.stamp.nanosec)
    return {
        "fonte": "camera_info", "frame_id": str(msg.header.frame_id),
        "width": int(msg.width), "height": int(msg.height),
        "fx": k[0], "fy": k[4], "cx": k[2], "cy": k[5], "k": k,
        "distortion_model": str(msg.distortion_model), "d": [float(v) for v in msg.d],
        "t_origem_s": (sec + nano * 1e-9) if (sec or nano) else None,
    }


def motivo_intrinsecos_invalidos(intr: dict[str, Any] | None, largura: int | None, altura: int | None) -> str:
    """"" se os intrinsecos servem ao frame; senao o motivo. Confere: existencia, dimensoes IGUAIS as da imagem
    congelada, focais e centro finitos com fx, fy > 0, frame_id nao vazio (o nome e gravado para auditoria)."""
    if intr is None:
        return "sem /drone/camera/camera_info recebido"
    if largura is None or altura is None:
        return "dimensoes da imagem do frame desconhecidas"
    if (intr.get("width"), intr.get("height")) != (int(largura), int(altura)):
        return (f"camera_info {intr.get('width')}x{intr.get('height')} difere da imagem do frame "
                f"{int(largura)}x{int(altura)}")
    vals = [intr.get(k) for k in ("fx", "fy", "cx", "cy")]
    if not all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) for v in vals):
        return "camera_info com fx/fy/cx/cy nao finitos"
    if intr["fx"] <= 0 or intr["fy"] <= 0:
        return "camera_info com focal nao positiva"
    if not str(intr.get("frame_id") or "").strip():
        return "camera_info sem frame_id"
    return ""


def pose_6dof_do_frame(pose: dict[str, Any] | None) -> dict[str, Any] | None:
    """Pose 6-DoF da evidencia a partir da pose MEDIDA do frame (`pose` do resultado da tool), ou None se faltar
    posicao finita ou o quaternion (amostra legada, ou sem pose confiavel do frame)."""
    if not isinstance(pose, dict):
        return None
    q = pose.get("quat_xyzw")
    pos = [pose.get(k) for k in ("x", "y", "z")]
    ok_q = isinstance(q, (list, tuple)) and len(q) == 4 and all(isinstance(v, (int, float)) and math.isfinite(v) for v in q)
    ok_q = ok_q and abs(math.sqrt(sum(float(v) ** 2 for v in q)) - 1.0) <= QUAT_NORMA_TOL    # unitario (nao [0,0,0,0])
    ok_p = all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) for v in pos)
    if not (ok_q and ok_p):
        return None
    return {
        "x": float(pos[0]), "y": float(pos[1]), "z": float(pos[2]), "quat_xyzw": [float(v) for v in q],
        "yaw_deg": pose.get("yaw_deg"), "idade_s": pose.get("idade_s"), "convencao": POSE_6DOF_CONVENCAO,
        # como a pose foi casada com o frame e os carimbos de origem/recepcao (para auditar sincronismo e latencia)
        "associacao": pose.get("associacao"), "t_origem_s": pose.get("t_origem_s"),
        "base_origem": pose.get("base_origem"), "t_recepcao_mono_s": pose.get("t_recepcao_mono_s"),
    }


def _motivo_sem_associacao(metadata: dict[str, Any], fonte: str) -> str:
    """"" se `associacao_quadro.<fonte>` (`pose` | `camera_info`, #102) diz `origem`; senao o motivo. Metadados sem o bloco
    (resultado anterior a #102) nao provam associacao ao quadro: contam como nao associados."""
    bloco = metadata.get(ASSOCIACAO_QUADRO_CAMPO)
    info = bloco.get(fonte) if isinstance(bloco, dict) else None
    if not isinstance(info, dict):
        return f"sem associacao da {fonte} ao quadro (resultado sem `{ASSOCIACAO_QUADRO_CAMPO}`)"
    if info.get("associacao") == ASSOCIACAO_ORIGEM:
        return ""
    return str(info.get("motivo") or f"{fonte} nao associada ao quadro")


def montar_metadados_evidencia(
    metadata: dict[str, Any], *, mission_id: str | None, intrinsecos: dict[str, Any] | None,
    image_wh: tuple[int, int] | None = None,
) -> dict[str, Any]:
    """`metadata` da tool + `mission_id`, `pose_6dof` e `intrinsecos` (cada um `None` com `*_motivo` quando faltar).
    So entram se ASSOCIADOS ao quadro (`associacao_quadro`, #102): a pose na mesma base temporal e dentro da tolerancia,
    a CameraInfo com o mesmo `frame_id` e carimbo proximo; os intrinsecos tambem casam com a IMAGEM congelada
    (`image_wh`, #96): dimensoes iguais, focais > 0."""
    out = dict(metadata)
    out["mission_id"] = mission_id
    motivo_pose = _motivo_sem_associacao(metadata, "pose")
    pose6 = None if motivo_pose else pose_6dof_do_frame(metadata.get("pose"))
    out["pose_6dof"] = pose6
    if pose6 is None:
        sem_pose = not isinstance(metadata.get("pose"), dict)    # sem pose medida, o motivo da captura vence o da associacao
        out["pose_6dof_motivo"] = str((metadata.get("pose_motivo") if sem_pose else None) or motivo_pose
                                      or metadata.get("pose_motivo") or "pose do frame sem quaternion")
    largura, altura = image_wh if image_wh is not None else (None, None)
    motivo = _motivo_sem_associacao(metadata, "camera_info") or motivo_intrinsecos_invalidos(intrinsecos, largura, altura)
    out["intrinsecos"] = intrinsecos if not motivo else None
    if motivo:
        out["intrinsecos_motivo"] = motivo
    return out


def save_search_evidence(
    image: Image,
    metadata: dict[str, Any],
    *,
    base_dir: Path,
    label: str = "detection",
    mission_id: str | None = None,
    intrinsecos: dict[str, Any] | None = None,
) -> dict[str, str]:
    stamp = time.strftime("%Y%m%d_%H%M%S")
    run_dir = base_dir / f"search_{stamp}"
    run_dir.mkdir(parents=True, exist_ok=True)
    image_path = run_dir / f"{label}.png"
    meta_path = run_dir / f"{label}.json"
    completo = montar_metadados_evidencia(metadata, mission_id=mission_id, intrinsecos=intrinsecos,
                                          image_wh=(int(image.width), int(image.height)))
    image_path.write_bytes(png_bytes_from_image(image))
    meta_path.write_text(json.dumps(completo, ensure_ascii=False, indent=2), encoding="utf-8")
    return {"run_dir": str(run_dir), "image_path": str(image_path), "meta_path": str(meta_path)}
