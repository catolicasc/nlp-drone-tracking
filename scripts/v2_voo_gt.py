#!/usr/bin/env python3
"""Voo roteirizado do smoke do GT dinamico (issue #105; WSL, via scripts/v2_voo_gt.sh): decola em OFFBOARD, percorre
waypoints `x,y,z,yaw_deg,espera_s` (mundo = frame local do PX4 com o drone na origem) e pousa em AUTO.LAND.

Servem a duas coisas, SEM agente (determinismo; nao gasta chave de API):
  * `--preset giro`: sobe a `--alt` e gira 360 graus (8 passos de 45) para que vitimas e pedestres passem pelo campo de
    visao (overlay do `v2_gt_dinamico_check.py`);
  * `--preset dataset` (#113): conjuntos de treino/avaliacao do detector. Um giro de 4 passos a 5 m na origem (pedestres da
    clareira) e, por vitima do ground truth, aproximacao a 30/20/12/7 m dela (9/7/5/3 m de altura) mais um ponto lateral a 10 m:
    cobre 6-35 m de distancia e 3-9 m de altura com yaw para a vitima; espera curta (`--espera-s`), `scripts/gravar_dataset_detector.py`
    grava os quadros durante o voo todo;
  * `--preset postura`: para cada vitima do ground truth (`--gt-json`), um ponto a 10/14/20 m dela (a partir da origem)
    em 3/6/9 m de altura, de frente e de lado, com yaw para a vitima: o conjunto de validacao da postura (#111) varia
    distancia (6-30 m), altitude (3-9 m), orientacao e borda do quadro. `scripts/coletar_postura.py` grava os quadros.

Uso: v2_voo_gt.py --preset giro|postura|dataset [--alt 6] [--gt-json J] [--warmup-s 25] [--vel-ms 3.0]
Sai com 0 se armou, percorreu o roteiro e pousou desarmado.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path

import rclpy
from sensor_msgs.msg import Range

sys.path.insert(0, str(Path(__file__).resolve().parent))
from mavros_msgs.srv import SetMode  # noqa: E402
from v2_flight_check import _FlightCheck  # noqa: E402  (mesmo laco OFFBOARD/armar do check de voo)

Waypoint = tuple[float, float, float, float, float]    # x, y, z, yaw_deg, espera_s


def roteiro_giro(alt: float, espera_s: float = 5.0) -> list[Waypoint]:
    return [(0.0, 0.0, alt, float(yaw), espera_s) for yaw in range(0, 360, 45)]


def roteiro_postura(vitimas: list[tuple[float, float, float]], distancias_m=(10.0, 14.0, 20.0),
                    alturas_m=(3.0, 6.0, 9.0), raio_voo_m: float = 38.0) -> list[Waypoint]:
    """Por vitima (ordem do ground truth): 3 pontos na reta origem->vitima a `distancias_m` dela (distancia e altura variam
    juntas: 10 m a 3 m, 14 m a 6 m, 20 m a 9 m) e um ponto lateral (90 graus) a 12 m, 6 m de altura. Yaw para a vitima.
    Os pontos ficam dentro do raio de voo; sem vitimas, roteiro vazio."""
    out: list[Waypoint] = []
    for vx, vy, _vz in vitimas:
        d0 = math.hypot(vx, vy)
        if d0 < 1.0:
            continue
        ux, uy = vx / d0, vy / d0
        pts = [(vx - d * ux, vy - d * uy, z) for d, z in zip(distancias_m, alturas_m)]
        pts.append((vx - 12.0 * -uy, vy - 12.0 * ux, 6.0))          # lateral: a 12 m, perpendicular a reta de aproximacao
        for px, py, pz in pts:
            r = math.hypot(px, py)
            if r > raio_voo_m:
                px, py = px * raio_voo_m / r, py * raio_voo_m / r
            yaw = math.degrees(math.atan2(vy - py, vx - px))
            out.append((px, py, pz, yaw, 6.0))
    return out


FOLGA_TERRENO_M = 3.0          # altura minima do drone sobre o ponto mais alto do terreno ao redor do waypoint (preset dataset)
RAIO_TERRENO_M = 3.0           # vizinhanca em que se procura o ponto mais alto (e buracos do heightmap)
MARGEM_PONTO_M = 0.5


def _altura_segura(terreno, x: float, y: float, z0: float, z_nominal: float) -> float | None:
    """Altura local (z do PX4, 0 = chao da decolagem) do waypoint: o nominal ou `FOLGA_TERRENO_M` sobre o terreno mais alto na
    vizinhanca, o que for maior. `None` se algum ponto da vizinhanca nao tem terreno no heightmap (buraco = interior do bloco
    de encosta, fora da grade): o drone bateu ali na seed 104 (#113); o waypoint e descartado."""
    pico = None
    for dx in (-RAIO_TERRENO_M, 0.0, RAIO_TERRENO_M):
        for dy in (-RAIO_TERRENO_M, 0.0, RAIO_TERRENO_M):
            h = terreno(x + dx, y + dy)
            if h is None:
                return None
            pico = h if pico is None else max(pico, h)
    return max(z_nominal, pico - z0 + FOLGA_TERRENO_M + MARGEM_PONTO_M)


def roteiro_dataset(vitimas: list[tuple[float, float, float]], espera_s: float = 3.0, raio_voo_m: float = 38.0,
                    terreno=None) -> list[Waypoint]:
    """Preset `dataset` (#113): giro de 4 passos a 5 m na origem e, por vitima (ordem do GT), aproximacao de longe para perto
    (30/20/12/7 m dela, a 9/7/5/3 m de altura) e um ponto lateral a 10 m (5 m de altura). Yaw para a vitima; pontos limitados ao
    raio de voo. `terreno(x, y) -> z | None` (heightmap, mundo): sobe o waypoint ate `FOLGA_TERRENO_M` sobre o solo mais alto ao
    redor e DESCARTA o que cai num buraco do mapa. Sem vitimas, so o giro (o chamador recusa roteiro sem vitima)."""
    out: list[Waypoint] = [(0.0, 0.0, 5.0, float(yaw), espera_s) for yaw in range(0, 360, 90)]
    for vx, vy, _vz in vitimas:
        d0 = math.hypot(vx, vy)
        if d0 < 1.0:
            continue
        ux, uy = vx / d0, vy / d0
        pts = [(vx - d * ux, vy - d * uy, z) for d, z in zip((30.0, 20.0, 12.0, 7.0), (9.0, 7.0, 5.0, 3.0))]
        pts.append((vx + 10.0 * uy, vy - 10.0 * ux, 5.0))               # lateral: a 10 m, perpendicular a reta de aproximacao
        for px, py, pz in pts:
            r = math.hypot(px, py)
            if r > raio_voo_m:
                px, py = px * raio_voo_m / r, py * raio_voo_m / r
            if terreno is not None:
                pz = _altura_segura(terreno, px, py, terreno(0.0, 0.0) or 0.0, pz)
                if pz is None:
                    continue
            out.append((px, py, pz, math.degrees(math.atan2(vy - py, vx - px)), espera_s))
    return out


def _terreno_do_sim(raiz: Path):
    """`terreno(x, y)` do heightmap do cenario do sim.yaml, ou None se o cenario nao tem heightmap."""
    sys.path.insert(0, str(raiz / "ros2_ws" / "src" / "v2_vlm_drone"))          # `scenario_people` importa `v2_vlm_drone.ground_truth`
    sys.path.insert(0, str(raiz / "apps" / "isaac_app" / "standalone"))
    import scenario_people as sp  # noqa: PLC0415  (modulo puro do app Isaac)

    hm = sp.load_heightmap(raiz / "apps" / "isaac_app" / "standalone" / "assets" / "terrains" / "cenario_deslizamento" / "heightmap.json")
    return None if hm is None else (lambda x, y: sp.terrain_z(hm, x, y, None))


def _quat_yaw(yaw_deg: float) -> tuple[float, float]:
    return math.sin(math.radians(yaw_deg) / 2.0), math.cos(math.radians(yaw_deg) / 2.0)


def _vitimas(gt_json: Path) -> list[tuple[float, float, float]]:
    j = json.loads(gt_json.read_text(encoding="utf-8"))
    return [(float(v["x"]), float(v["y"]), float(v["z"])) for v in j.get("victims", [])]


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--preset", choices=("giro", "postura", "dataset"), required=True)
    ap.add_argument("--alt", type=float, default=6.0, help="altura do preset giro e da decolagem (m)")
    ap.add_argument("--gt-json", default="", help="ground_truth_*.json (preset postura; padrao: o mais recente de runs/ground_truth)")
    ap.add_argument("--warmup-s", type=float, default=25.0)
    ap.add_argument("--chegada-m", type=float, default=1.5, help="raio para dar o waypoint como atingido (m)")
    ap.add_argument("--tempo-max-s", type=float, default=240.0, help="limite de simulacao por waypoint antes de seguir")
    ap.add_argument("--espera-s", type=float, default=3.0, help="espera por waypoint do preset dataset (s de simulacao)")
    ap.add_argument("--tag", default="")
    a = ap.parse_args()
    if a.preset == "giro":
        rota = roteiro_giro(a.alt)
    else:
        gt = Path(a.gt_json) if a.gt_json else sorted((Path(__file__).resolve().parents[1] / "runs" / "ground_truth").glob(
            "ground_truth_cenario_*.json"), key=lambda p: p.stat().st_mtime)[-1]
        vit = _vitimas(gt)
        rota = roteiro_postura(vit) if a.preset == "postura" else (roteiro_dataset(vit, a.espera_s, terreno=_terreno_do_sim(Path(__file__).resolve().parents[1])) if vit else [])
    if not rota:
        print("FALHA: roteiro vazio (sem vitimas no ground truth)")
        return 1
    rclpy.init()
    ns = argparse.Namespace(alt=rota[0][2], hover_s=0.0, tol=9.9, leg_m=0.0, warmup_s=a.warmup_s, tag=a.tag)
    fc = _FlightCheck(ns)
    # range_down (#43, A6): o sensor deve ler a altura sobre o terreno; acompanha pose e altura para registrar o que atravessou
    rng: list[tuple[float, float, float]] = []     # (t_sim, range_m, z_local_m)
    fc.n.create_subscription(Range, "/drone/range_down", lambda m: rng.append(
        (fc.clk["t"], float(m.range), fc.samples[-1][3] if fc.samples else float("nan"))), 10)
    if not fc.conectar_e_armar():
        return 1
    clk, samples, sp = fc.clk, fc.samples, fc.sp
    t_arm_sim, t_arm_wall = clk["t"], time.time()
    # sobe na vertical ate a altura do 1o waypoint antes de translada-lo (nao varre o chao em rota diagonal)
    sp.pose.position.z = rota[0][2]
    fc.spin(lambda: samples and samples[-1][3] >= 0.9 * rota[0][2], 600.0, True)
    print(f"[voo-gt] decolou ({clk['t'] - t_arm_sim:.1f} s sim); {len(rota)} waypoints", flush=True)
    for k, (x, y, z, yaw, espera) in enumerate(rota):
        sp.pose.position.x, sp.pose.position.y, sp.pose.position.z = x, y, z
        sp.pose.orientation.z, sp.pose.orientation.w = _quat_yaw(yaw)
        t0 = clk["t"]
        chegou = fc.spin(lambda: (math.hypot(samples[-1][1] - x, samples[-1][2] - y) <= a.chegada_m
                                   and abs(samples[-1][3] - z) <= 1.0) or clk["t"] - t0 > a.tempo_max_s, 3600.0, True)
        atingido = math.hypot(samples[-1][1] - x, samples[-1][2] - y) <= a.chegada_m
        t1 = clk["t"]
        fc.spin(lambda: clk["t"] - t1 >= espera, 1800.0, True)
        janela = [r for r in rng if r[0] >= t1]
        if janela:
            rs = sorted(r[1] for r in janela)
            zs = sorted(r[2] for r in janela)
            print(f"[voo-gt]   range_down no wp: {len(janela)} leituras, mediana {rs[len(rs) // 2]:.2f} m "
                  f"(z local mediano {zs[len(zs) // 2]:.2f} m; z - range = {zs[len(zs) // 2] - rs[len(rs) // 2]:+.2f} m)", flush=True)
        print(f"[voo-gt] wp {k + 1}/{len(rota)} ({x:.1f}, {y:.1f}, {z:.1f}) yaw {yaw:.0f}: "
              f"{'chegou' if atingido else 'NAO CHEGOU'} em {t1 - t0:.1f} s sim, espera {espera:g} s; t_sim={clk['t']:.1f}", flush=True)
        if not chegou or (a.preset == "dataset" and not atingido):      # dataset: nao chegou = batida/travado; nao acumula quadros parados
            break
    sp.pose.position.x, sp.pose.position.y, sp.pose.position.z = 0.0, 0.0, max(rota[0][2], 3.0)
    fc.spin(lambda: math.hypot(samples[-1][1], samples[-1][2]) <= 3.0, 600.0, True)
    landed, t_land = fc.pousar()
    t_ld = clk["t"] - t_land
    final = [r for r in rng if r[0] >= t_ld]
    if rng:
        validos = [r[1] for r in rng if math.isfinite(r[1])]
        print(f"[voo-gt] range_down: {len(rng)} leituras no voo, min {min(validos):.2f} m, max {max(validos):.2f} m, "
              f"nao finitas {len(rng) - len(validos)}; nos ultimos {t_land:.0f} s de pouso: "
              f"{('min %.2f m, ultima %.2f m (z local %.2f m)' % (min(r[1] for r in final), final[-1][1], final[-1][2])) if final else 'sem leitura'}")
        if final:     # o fim do pouso, leitura a leitura (1 de cada 8): o sensor atravessa a malha quando o corpo toca o chao?
            print("[voo-gt] range_down no pouso (t desde AUTO.LAND s: range m / z local m): " + " ".join(
                f"{r[0] - t_ld:.1f}: {r[1]:.2f}/{r[2]:.2f}" for r in final[::8][-30:]))
    else:
        print("[voo-gt] range_down: SEM leituras em /drone/range_down")
    wall, sim = time.time() - t_arm_wall, clk["t"] - t_arm_sim
    print(f"[voo-gt] pouso: {'desarmou' if landed else 'NAO DESARMOU'} em {t_land:.1f} s sim; voo {sim:.1f} s sim / {wall:.1f} s parede = {sim / wall:.2f}x")
    fc.n.destroy_node()
    rclpy.shutdown()
    return 0 if landed else 1


if __name__ == "__main__":
    sys.exit(main())
