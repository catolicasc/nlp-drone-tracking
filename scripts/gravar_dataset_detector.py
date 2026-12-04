#!/usr/bin/env python3
"""Gravador do conjunto de treino/avaliacao do detector (issue #113; WSL, via scripts/gravar_dataset_detector.sh).

Roda JUNTO de um voo (`v2_voo_gt.sh --preset dataset --gt-json <GT da seed>`): pareia cada `/drone/camera/instances`
(anotador, #93) com o `image_raw` de mesmo carimbo e grava, em `--saida` (uma pasta por conjunto),
`images/s<seed>_<carimbo_ns>.png`, `labels/<nome>.txt` (YOLO: 0 = vitima, 1 = pedestre) e `indice.jsonl` (carimbo, pose 6-DoF
da MESMA regra do agente quando associada, instancias com visibilidade, distancia a camera e se contam como rotulo).
Formato e amostragem: `scripts/lib/dataset_detector.py`. Seeds 1-12 sao da c02 e sao RECUSADAS.

Uso: gravar_dataset_detector.py --saida runs/c02_detector/dados/treino --seed 101 --conjunto treino --gt-json GT.json
     [--intervalo-s 0.5] [--intervalo-vazio-s 3.0] [--segundos 0]       (termina com SIGINT/SIGTERM ou --segundos)
"""
from __future__ import annotations

import argparse
import json
import math
import signal
import sys
import time
from collections import Counter, OrderedDict
from pathlib import Path

import cv2
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from vision_msgs.msg import Detection2DArray

RAIZ = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RAIZ / "ros2_ws" / "src" / "v2_vlm_drone"))
sys.path.insert(0, str(RAIZ / "scripts" / "lib"))
import dataset_detector as dd  # noqa: E402
import gt_overlay as go  # noqa: E402
from v2_vlm_drone import cena_dinamica as cd  # noqa: E402
from v2_vlm_drone import frame_pose as fp  # noqa: E402
from v2_vlm_drone.image_utils import image_msg_to_bgr_numpy  # noqa: E402

BUFFER_IMAGENS = 24


def _ns(stamp) -> int:
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


class Gravador(Node):
    def __init__(self, a: argparse.Namespace, vitimas: dict[str, tuple[float, float, float]]) -> None:
        super().__init__("gravar_dataset_detector")
        self.a, self.vitimas = a, vitimas
        self.pasta = Path(a.saida)
        for sub in ("images", "labels"):
            (self.pasta / sub).mkdir(parents=True, exist_ok=True)
        self.indice = open(self.pasta / "indice.jsonl", "a", encoding="utf-8")
        self.buf: OrderedDict[int, Image] = OrderedDict()
        self.pose_buffer = fp.PoseBuffer(maxlen=2048)
        self.poses: dict[str, list[tuple[float, tuple[float, float, float]]]] = {}
        self.ultimo_alvo, self.ultimo_vazio = -1e9, -1e9
        self.n: Counter[str] = Counter()
        self.create_subscription(Image, "/drone/camera/image_raw", self._img, QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(PoseStamped, "/mavros/local_position/pose", self._pose, qos_profile_sensor_data)
        self.create_subscription(String, cd.TOPICO_POSES, self._poses, 10)
        self.create_subscription(Detection2DArray, a.topico, self._inst, qos_profile_sensor_data)

    def _img(self, m: Image) -> None:
        self.buf[_ns(m.header.stamp)] = m
        while len(self.buf) > BUFFER_IMAGENS:
            self.buf.popitem(last=False)

    def _pose(self, m: PoseStamped) -> None:
        p, q = m.pose.position, m.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose_buffer.add(time.monotonic(), p.x, p.y, p.z, yaw, (q.x, q.y, q.z, q.w), t_origem_ns=_ns(m.header.stamp))

    def _poses(self, m: String) -> None:
        try:
            t, ped = cd.ler_poses(m.data)
        except cd.FormatoCenaErro:
            return
        for p in ped:
            self.poses.setdefault(p["prim"], []).append((t, (p["x"], p["y"], p["z"])))

    def _instancias(self, m: Detection2DArray) -> list[dict]:
        out = []
        for d in m.detections:
            if not d.results or d.results[0].hypothesis.class_id not in dd.CLASSES:
                continue
            c = d.bbox.center.position
            out.append({"prim": d.id, "classe": d.results[0].hypothesis.class_id, "visibilidade": float(d.results[0].hypothesis.score),
                        "caixa": [c.x - d.bbox.size_x / 2, c.y - d.bbox.size_y / 2, c.x + d.bbox.size_x / 2, c.y + d.bbox.size_y / 2]})
        return out

    def _pose_do_quadro(self, ns: int) -> dict | None:
        amostra, _assoc = fp.associar_pose_ao_quadro(self.pose_buffer, ns, fp.base_do_carimbo_ns(ns), fp.POSE_DT_MAX_S_PADRAO)
        if amostra is None or amostra.quat is None:
            return None
        return {"x": amostra.x, "y": amostra.y, "z": amostra.z, "yaw_deg": round(math.degrees(amostra.yaw), 1),
                "quat_xyzw": list(amostra.quat), "associacao": fp.ASSOCIACAO_ORIGEM, "t_origem_s": amostra.t_origem,
                "base_origem": amostra.base_origem}

    def _distancia(self, inst: dict, pose: dict | None, t: float) -> float | None:
        if pose is None:
            return None
        alvo = self.vitimas.get(inst["prim"]) if inst["classe"] == "vitima" else go.interpolar(self.poses.get(inst["prim"], []), t)
        return None if alvo is None else math.dist((pose["x"], pose["y"], pose["z"]), alvo)

    def _inst(self, m: Detection2DArray) -> None:
        ns = _ns(m.header.stamp)
        img = next((self.buf[k] for k in cd.chaves_candidatas(ns) if k in self.buf), None)
        if img is None:
            self.n["sem_imagem"] += 1
            return
        t = ns / 1e9
        insts = self._instancias(m)
        tem_alvo = any(dd.instancia_e_rotulo(i) for i in insts)
        if not dd.deve_gravar(t, self.ultimo_alvo, self.ultimo_vazio, tem_alvo, self.a.intervalo_s, self.a.intervalo_vazio_s):
            return
        pose = self._pose_do_quadro(ns)
        for i in insts:
            i["dist_camera_m"] = self._distancia(i, pose, t)
        try:
            bgr = image_msg_to_bgr_numpy(img)
        except Exception as exc:  # noqa: BLE001 - quadro ilegivel nao derruba a gravacao; fica contado
            self.n[f"imagem_invalida:{type(exc).__name__}"] += 1
            return
        nome = dd.nome_do_quadro(self.a.seed, ns)
        wh = (int(img.width), int(img.height))
        if not cv2.imwrite(str(self.pasta / "images" / f"{nome}.png"), bgr, [cv2.IMWRITE_PNG_COMPRESSION, 3]):
            self.n["falha_ao_gravar_png"] += 1
            return
        (self.pasta / "labels" / f"{nome}.txt").write_text("\n".join(dd.linhas_yolo(insts, *wh)) + ("\n" if tem_alvo else ""), encoding="utf-8")
        self.indice.write(json.dumps(dd.linha_indice(arquivo=f"images/{nome}.png", seed=self.a.seed, conjunto=self.a.conjunto, carimbo_ns=ns,
                                                     frame_wh=wh, pose=pose, instancias=insts), ensure_ascii=False) + "\n")
        self.indice.flush()
        if tem_alvo:
            self.ultimo_alvo = t
            self.n["com_alvo"] += 1
            self.n["com_vitima"] += any(i["classe"] == "vitima" and dd.instancia_e_rotulo(i) for i in insts)
        else:
            self.ultimo_vazio = t
            self.n["vazio"] += 1
        self.n["sem_pose"] += pose is None


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--saida", required=True)
    ap.add_argument("--seed", type=int, required=True)
    ap.add_argument("--conjunto", required=True, choices=("treino", "aval"))
    ap.add_argument("--gt-json", required=True, help="ground_truth_*.json DESTA seed (posicao das vitimas)")
    ap.add_argument("--topico", default=cd.TOPICO_INSTANCIAS)
    ap.add_argument("--intervalo-s", type=float, default=0.5, help="s de simulacao entre quadros COM alvo")
    ap.add_argument("--intervalo-vazio-s", type=float, default=3.0, help="s de simulacao entre quadros SEM alvo (0 = nao grava vazio)")
    ap.add_argument("--segundos", type=float, default=0.0, help="0 = ate SIGINT/SIGTERM")
    a = ap.parse_args()
    if not dd.seed_permitida(a.seed):
        print(f"RECUSADO: seed {a.seed} e da c02 (1-12); treino/avaliacao do detector usam outras seeds", file=sys.stderr)
        return 2
    gt = json.loads(Path(a.gt_json).read_text(encoding="utf-8"))
    if int(gt.get("seed", -1)) != a.seed:
        print(f"RECUSADO: o ground truth e da seed {gt.get('seed')!r}, nao da {a.seed}", file=sys.stderr)
        return 2
    vit = {v["prim"]: (float(v["x"]), float(v["y"]), float(v["z"])) for v in gt.get("victims", [])}
    rclpy.init()
    g = Gravador(a, vit)
    parar = {"v": False}
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: parar.update(v=True))
    fim = time.monotonic() + a.segundos if a.segundos > 0 else None
    print(f"[dataset] gravando em {a.saida} (seed {a.seed}, {a.conjunto}, {len(vit)} vitimas no GT {Path(a.gt_json).name})", flush=True)
    while rclpy.ok() and not parar["v"] and (fim is None or time.monotonic() < fim):
        rclpy.spin_once(g, timeout_sec=0.2)
    g.indice.close()
    print(f"[dataset] quadros gravados: {dict(g.n)}", flush=True)
    g.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
