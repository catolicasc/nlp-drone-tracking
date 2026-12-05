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

from .frame_pose import ASSOCIACAO_ORIGEM, motivo_intrinsecos_invalidos   # validade da calibracao: funcao unica (#109)
from .image_utils import png_bytes_from_image
from .status_events import ASSOCIACAO_QUADRO_CAMPO

POSE_6DOF_CONVENCAO = "ENU local (MAVROS /local_position/pose); quat_xyzw = base_link FLU -> mundo"


QUAT_NORMA_TOL = 1e-3


def intrinsecos_de_camera_info(msg: CameraInfo) -> dict[str, Any]:
    """Intrinsecos efetivos publicados pela camera: pinhole `fx, fy, cx, cy`, matriz `k`, distorcao `d`, o modelo e o
    carimbo de ORIGEM (`header.stamp`; `t_origem_ns` inteiro, que e o que se compara, e `t_origem_s` em segundos so para
    leitura; None se zerado) da mensagem (a recepcao e acrescentada por quem a guarda)."""
    k = [float(v) for v in msg.k]
    sec, nano = int(msg.header.stamp.sec), int(msg.header.stamp.nanosec)
    return {
        "fonte": "camera_info", "frame_id": str(msg.header.frame_id),
        "width": int(msg.width), "height": int(msg.height),
        "fx": k[0], "fy": k[4], "cx": k[2], "cy": k[5], "k": k,
        "distortion_model": str(msg.distortion_model), "d": [float(v) for v in msg.d],
        "t_origem_s": (sec + nano * 1e-9) if (sec or nano) else None,
        "t_origem_ns": (sec * 1_000_000_000 + nano) if (sec or nano) else None,
    }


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


def diretorio_novo_da_evidencia(base_dir: Path) -> Path:
    """Cria (atomico) o diretorio de uma evidencia: `search_<AAAAMMDD_HHMMSS>` e, se ele ja existe (duas confirmacoes no MESMO segundo de parede:
    a baseline da Emenda 2 percorre 24 pontos e confirma varias vezes), `search_<...>_<n>`. O nome so tinha resolucao de 1 s e a segunda gravacao
    sobrescrevia PNG e JSON da primeira, perdendo a evidencia de uma confirmacao (rodada 3 da #130). `mkdir(exist_ok=False)` e a escolha: dois
    gravadores simultaneos nunca recebem o mesmo diretorio."""
    stamp = time.strftime("%Y%m%d_%H%M%S")
    base_dir.mkdir(parents=True, exist_ok=True)
    n = 1
    while True:
        run_dir = base_dir / (f"search_{stamp}" if n == 1 else f"search_{stamp}_{n}")
        try:
            run_dir.mkdir()
            return run_dir
        except FileExistsError:
            n += 1


def save_search_evidence(
    image: Image,
    metadata: dict[str, Any],
    *,
    base_dir: Path,
    label: str = "detection",
    mission_id: str | None = None,
    intrinsecos: dict[str, Any] | None = None,
) -> dict[str, str]:
    run_dir = diretorio_novo_da_evidencia(base_dir)
    image_path = run_dir / f"{label}.png"
    meta_path = run_dir / f"{label}.json"
    completo = montar_metadados_evidencia(metadata, mission_id=mission_id, intrinsecos=intrinsecos,
                                          image_wh=(int(image.width), int(image.height)))
    image_path.write_bytes(png_bytes_from_image(image))
    meta_path.write_text(json.dumps(completo, ensure_ascii=False, indent=2), encoding="utf-8")
    return {"run_dir": str(run_dir), "image_path": str(image_path), "meta_path": str(meta_path)}
