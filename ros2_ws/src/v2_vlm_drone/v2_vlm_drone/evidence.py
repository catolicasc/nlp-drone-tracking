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

from .image_utils import png_bytes_from_image

POSE_6DOF_CONVENCAO = "ENU local (MAVROS /local_position/pose); quat_xyzw = base_link FLU -> mundo"


def intrinsecos_de_camera_info(msg: CameraInfo) -> dict[str, Any]:
    """Intrinsecos efetivos publicados pela camera: pinhole `fx, fy, cx, cy`, matriz `k`, distorcao `d` e o modelo."""
    k = [float(v) for v in msg.k]
    return {
        "fonte": "camera_info", "frame_id": str(msg.header.frame_id),
        "width": int(msg.width), "height": int(msg.height),
        "fx": k[0], "fy": k[4], "cx": k[2], "cy": k[5], "k": k,
        "distortion_model": str(msg.distortion_model), "d": [float(v) for v in msg.d],
    }


def pose_6dof_do_frame(pose: dict[str, Any] | None) -> dict[str, Any] | None:
    """Pose 6-DoF da evidencia a partir da pose MEDIDA do frame (`pose` do resultado da tool), ou None se faltar
    posicao finita ou o quaternion (amostra legada, ou sem pose confiavel do frame)."""
    if not isinstance(pose, dict):
        return None
    q = pose.get("quat_xyzw")
    pos = [pose.get(k) for k in ("x", "y", "z")]
    ok_q = isinstance(q, (list, tuple)) and len(q) == 4 and all(isinstance(v, (int, float)) and math.isfinite(v) for v in q)
    ok_p = all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) for v in pos)
    if not (ok_q and ok_p):
        return None
    return {
        "x": float(pos[0]), "y": float(pos[1]), "z": float(pos[2]), "quat_xyzw": [float(v) for v in q],
        "yaw_deg": pose.get("yaw_deg"), "idade_s": pose.get("idade_s"), "convencao": POSE_6DOF_CONVENCAO,
    }


def montar_metadados_evidencia(
    metadata: dict[str, Any], *, mission_id: str | None, intrinsecos: dict[str, Any] | None,
) -> dict[str, Any]:
    """`metadata` da tool + `mission_id`, `pose_6dof` e `intrinsecos` (cada um `None` com `*_motivo` quando faltar)."""
    out = dict(metadata)
    out["mission_id"] = mission_id
    pose6 = pose_6dof_do_frame(metadata.get("pose"))
    out["pose_6dof"] = pose6
    if pose6 is None:
        out["pose_6dof_motivo"] = str(metadata.get("pose_motivo") or "pose do frame sem quaternion")
    out["intrinsecos"] = intrinsecos
    if intrinsecos is None:
        out["intrinsecos_motivo"] = "sem /drone/camera/camera_info recebido"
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
    completo = montar_metadados_evidencia(metadata, mission_id=mission_id, intrinsecos=intrinsecos)
    image_path.write_bytes(png_bytes_from_image(image))
    meta_path.write_text(json.dumps(completo, ensure_ascii=False, indent=2), encoding="utf-8")
    return {"run_dir": str(run_dir), "image_path": str(image_path), "meta_path": str(meta_path)}
