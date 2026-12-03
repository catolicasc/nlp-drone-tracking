"""Escuta o GT dinamico do Isaac por N segundos (WSL) e confere: scripts/v2_gt_dinamico_check.sh [--segundos 20].

Assina `/drone/camera/image_raw` (so o carimbo), `/drone/camera/instances` e `/people/poses` (issue #93) e imprime:
  * quantas mensagens de cada topico e a taxa em tempo de PAREDE (a de simulacao sai de `[rate]` do Isaac);
  * quantos carimbos de `instances` batem EXATAMENTE (sec, nanosec) com um `image_raw` visto (mesmo quadro) e o
    desvio do mais proximo nos que nao batem (mesmo carimbo = o anotador esta sincronizado com a imagem);
  * deteccoes por classe, prims distintos vistos e uma amostra (id, classe, score, bbox);
  * pedestres em `/people/poses`: amostras, pedestres distintos e o deslocamento maximo de cada um (andam?).
Saida 0 se `--exigir` (padrao: instances,poses) recebeu mensagens; 1 caso contrario. Usa so rclpy/msgs do ROS;
o formato vem de `v2_vlm_drone.cena_dinamica` (o mesmo modulo do Isaac e do recorder).
"""
from __future__ import annotations

import argparse
import sys
import time
from collections import Counter
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String
from vision_msgs.msg import Detection2DArray

RAIZ = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RAIZ / "ros2_ws" / "src" / "v2_vlm_drone"))
from v2_vlm_drone import cena_dinamica as cd  # noqa: E402
from v2_vlm_drone import ground_truth as gt  # noqa: E402


def topico_instancias_efetivo(sobreposto: str = "") -> str:
    """Topico do GT por instancia: `--topico` se dado; senao o do sim.yaml EFETIVO (perfil aplicado), a MESMA regra do
    escritor no Isaac e do gravador (`cena_dinamica.topico_instancias`, #104)."""
    if sobreposto:
        return sobreposto
    import yaml    # PyYAML so existe no ambiente ROS do WSL, onde o script roda; falta = erro claro, nunca topico adivinhado

    cfg = yaml.safe_load((RAIZ / "config" / "sim.yaml").read_text(encoding="utf-8")) or {}
    return cd.topico_instancias(gt.aplicar_perfil(cfg))


def _ns(stamp) -> int:
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


class Escuta(Node):
    def __init__(self, topico_instancias: str = cd.TOPICO_INSTANCIAS) -> None:
        super().__init__("v2_gt_dinamico_check")
        self.topico_instancias = topico_instancias
        self.imagens: list[int] = []
        self.instancias: list[tuple[int, int, str]] = []        # (carimbo, n deteccoes, frame_id)
        self.classes: Counter[str] = Counter()
        self.prims: set[str] = set()
        self.amostra: list[str] = []
        self.poses: list[tuple[float, list[dict]]] = []
        self.erros_poses: list[str] = []
        self.t_pub: dict[str, list[float]] = {"image": [], "instances": [], "poses": []}
        # RELIABLE com fila longa: o best-effort descarta quadros de ~1,5 MB na ponte Windows-WSL e o confronto de
        # carimbos contaria perda de transporte como dessincronia
        self.create_subscription(Image, "/drone/camera/image_raw", self._img,
                                 QoSProfile(depth=400, reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(Detection2DArray, topico_instancias, self._inst, qos_profile_sensor_data)
        self.create_subscription(String, cd.TOPICO_POSES, self._poses, 10)

    def _img(self, m: Image) -> None:
        self.imagens.append(_ns(m.header.stamp))
        self.t_pub["image"].append(time.monotonic())

    def _inst(self, m: Detection2DArray) -> None:
        self.instancias.append((_ns(m.header.stamp), len(m.detections), m.header.frame_id))
        self.t_pub["instances"].append(time.monotonic())
        for d in m.detections:
            cls = d.results[0].hypothesis.class_id if d.results else "?"
            self.classes[cls] += 1
            self.prims.add(d.id)
            if len(self.amostra) < 5:
                c = d.bbox.center.position
                self.amostra.append(f"{d.id} classe={cls} vis={d.results[0].hypothesis.score:.2f} "
                                    f"bbox=({c.x:.0f},{c.y:.0f}) {d.bbox.size_x:.0f}x{d.bbox.size_y:.0f}px")

    def _poses(self, m: String) -> None:
        self.t_pub["poses"].append(time.monotonic())
        try:
            self.poses.append(cd.ler_poses(m.data))
        except cd.FormatoCenaErro as exc:
            self.erros_poses.append(str(exc))


def _taxa(ts: list[float]) -> str:
    return f"{(len(ts) - 1) / (ts[-1] - ts[0]):.2f} Hz de parede" if len(ts) > 1 and ts[-1] > ts[0] else "-"


def _relatorio(n: Escuta, segundos: float) -> None:
    print(f"== janela de {segundos:g} s ==")
    print(f"image_raw: {len(n.imagens)} msgs ({_taxa(n.t_pub['image'])})")
    print(f"{n.topico_instancias}: {len(n.instancias)} msgs ({_taxa(n.t_pub['instances'])}), "
          f"{sum(c for _s, c, _f in n.instancias)} deteccoes em {sum(1 for _s, c, _f in n.instancias if c)} msgs nao vazias")
    if n.instancias:
        vistos = set(n.imagens)
        # so as instancias DENTRO da janela em que ha imagem (a assinatura de image_raw demora mais que a das outras)
        janela = [s for s, _c, _f in n.instancias if n.imagens and min(n.imagens) <= s <= max(n.imagens)]
        bate = sum(1 for s in janela if s in vistos)
        desvios = sorted(min(abs(s - i) for i in n.imagens) for s in janela if s not in vistos)
        print(f"  carimbo identico (ns) ao de um image_raw: {bate}/{len(janela)} na janela das imagens"
              + (f"; os outros {len(desvios)} a {desvios[0]}..{desvios[-1]} ns do mais proximo" if desvios else ""))
        print("  1os carimbos image_raw   (s): " + " ".join(f"{i / 1e9:.3f}" for i in n.imagens[40:52]))
        print("  1os carimbos instances   (s): " + " ".join(f"{s / 1e9:.3f}" for s, _c, _f in n.instancias[40:52]))
        print(f"  frame_id: {sorted({f for _s, _c, f in n.instancias})}  classes: {dict(n.classes)}  prims distintos: {len(n.prims)}")
        for linha in n.amostra:
            print(f"  amostra: {linha}")
    print(f"{cd.TOPICO_POSES}: {len(n.poses)} msgs ({_taxa(n.t_pub['poses'])}), {len(n.erros_poses)} com formato invalido")
    if n.poses:
        por: dict[str, list[tuple[float, float]]] = {}
        for _t, ped in n.poses:
            for p in ped:
                por.setdefault(p["prim"], []).append((p["x"], p["y"]))
        ts = [t for t, _p in n.poses]
        print(f"  t_sim {ts[0]:.2f}..{ts[-1]:.2f} s; passo mediano {sorted(b - a for a, b in zip(ts, ts[1:]))[len(ts) // 2]:.2f} s"
              if len(ts) > 1 else f"  t_sim {ts[0]:.2f} s")
        desloc = {k.rsplit('/', 1)[-1]: max(((x - v[0][0]) ** 2 + (y - v[0][1]) ** 2) ** 0.5 for x, y in v) for k, v in por.items()}
        print(f"  pedestres distintos: {len(por)}; deslocamento maximo (m): " + ", ".join(f"{k}={d:.1f}" for k, d in sorted(desloc.items())))


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--segundos", type=float, default=20.0)
    ap.add_argument("--topico", default="", help="topico das instancias (padrao: o do sim.yaml efetivo, como o Isaac e o gravador)")
    ap.add_argument("--exigir", default="instances,poses", help="topicos que precisam receber mensagens (instances,poses ou vazio)")
    a = ap.parse_args()
    topico = topico_instancias_efetivo(a.topico)    # antes do rclpy.init: perfil invalido aborta sem deixar o ROS aberto
    rclpy.init()
    no = Escuta(topico)
    fim = time.monotonic() + a.segundos
    while time.monotonic() < fim and rclpy.ok():
        rclpy.spin_once(no, timeout_sec=0.2)
    _relatorio(no, a.segundos)
    faltam = [t for t in filter(None, a.exigir.split(",")) if not {"instances": no.instancias, "poses": no.poses}[t]]
    no.destroy_node()
    rclpy.shutdown()
    if faltam:
        print(f"FALHA: sem mensagens em {faltam}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
