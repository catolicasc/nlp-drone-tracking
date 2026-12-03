"""Coletor de postura e roteiros do voo do smoke (issue #105): formato JSONL aceito por `validar_postura --conjunto`
e roteiro dentro do raio de voo variando distancia, altura e orientacao."""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import pytest

pytest.importorskip("rclpy")
pytest.importorskip("mavros_msgs")
RAIZ = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RAIZ / "scripts"))
sys.path.insert(0, str(RAIZ / "scripts" / "lib"))

import coletar_postura as cp  # noqa: E402
import v2_voo_gt as vg  # noqa: E402
import validar_postura as vp  # noqa: E402

INTR = {"width": 960, "height": 540, "fx": 824.7, "fy": 826.2, "cx": 480.0, "cy": 270.0, "k": [0] * 9}
POSE = {"x": 1.0, "y": 2.0, "z": 6.0, "yaw_deg": 90.0, "quat_xyzw": [0.0, 0.0, math.sin(math.pi / 4), math.cos(math.pi / 4)],
        "associacao": "origem"}


def test_linha_de_caixa_e_aceita_por_validar_postura(tmp_path):
    linhas = [cp.linha_de_caixa(run="r", condicao="smoke", fonte="anotador", caixa=(100.0, 120.0, 140.0, 200.5), frame_wh=(960, 540),
                                pose=POSE, intr=INTR, rotulo=rot, dist_m=14.123, vis=0.9, t_sim_s=12.3456)
              for rot in ("vitima", "pedestre")]
    arq = tmp_path / "c.jsonl"
    arq.write_text("\n".join(json.dumps(x) for x in linhas) + "\n", encoding="utf-8")
    amostras = vp.carregar_conjunto(arq)
    assert [a.rotulo for a in amostras] == ["lying", "standing"]
    assert linhas[0]["intrinsecos"].keys() == {"width", "height", "fx", "fy", "cx", "cy"}      # sem a matriz k
    assert linhas[0]["dist_camera_m"] == 14.12 and linhas[0]["t_sim_s"] == 12.346


def test_roteiro_giro_cobre_360_graus_na_altura_pedida():
    r = vg.roteiro_giro(6.0)
    assert len(r) == 8 and {w[2] for w in r} == {6.0} and sorted(w[3] for w in r) == list(range(0, 360, 45))


def test_roteiro_postura_varia_distancia_altura_e_orientacao_dentro_do_raio():
    vit = [(9.3, 25.2, 2.0), (-23.1, -2.9, 0.2), (3.5, -27.3, 0.05), (-1.5, 33.2, 0.8), (-4.9, -33.9, 0.5)]
    r = vg.roteiro_postura(vit)
    assert len(r) == 4 * len(vit)
    assert all(math.hypot(x, y) <= 38.0 + 1e-6 for x, y, *_ in r)
    assert {w[2] for w in r} == {3.0, 6.0, 9.0}
    for i, (vx, vy, _vz) in enumerate(vit):                      # o yaw de cada ponto aponta para a vitima do bloco
        for x, y, _z, yaw, _t in r[4 * i:4 * i + 4]:
            esperado = math.degrees(math.atan2(vy - y, vx - x))
            assert abs((yaw - esperado + 180) % 360 - 180) < 1e-6
    # distancias do drone a vitima (planta) dentro de 6-30 m, com mais de um valor por vitima
    for i, (vx, vy, _vz) in enumerate(vit):
        ds = [math.hypot(vx - x, vy - y) for x, y, *_ in r[4 * i:4 * i + 4]]
        assert all(6.0 <= d <= 30.0 for d in ds) and len({round(d) for d in ds}) >= 3
    assert vg.roteiro_postura([]) == []
