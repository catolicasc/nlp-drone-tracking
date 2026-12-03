#!/usr/bin/env python3
"""Coletor do conjunto de validacao da postura (issue #105 + #111; WSL, via scripts/coletar_postura.sh).

Roda JUNTO de um voo (`v2_voo_gt.sh --preset postura`, ou a missao do agente) e grava, em JSONL, uma linha por caixa do
anotador de instancias (rotulo = classe da INSTANCIA do GT: `vitima` -> lying, `pedestre` -> standing) no formato de
`scripts/validar_postura.py --conjunto`:

    {run, condicao, fonte, caixa [x1, y1, x2, y2], frame_wh [w, h], pose_6dof {x, y, z, quat_xyzw, associacao, ...},
     intrinsecos {width, height, fx, fy, cx, cy}, rotulo, dist_camera_m, visibilidade, t_sim_s}

`pose_6dof` e a pose medida do MAVROS associada ao quadro PELA MESMA REGRA do agente (`frame_pose.associar_pose_ao_quadro`:
mesma base temporal, atraso <= tolerancia): so entra a caixa com `associacao == origem`; as outras sao contadas em
`descartadas` (e o motivo) no resumo final, nunca gravadas com pose que o classificador rejeitaria. Pose no frame LOCAL do
PX4 (z = altura sobre o chao de decolagem), o que o agente usa em voo.

`--yolo`: alem da caixa do anotador (`fonte: anotador`, isola o classificador do detector), roda o YOLO do agente no quadro e
grava a caixa do YOLO com IoU >= 0,5 com uma instancia (`fonte: yolo`, mede detector + classificador).

Espacamento: no maximo uma linha por instancia a cada `--intervalo-s` de simulacao e `--max-por-classe` por classe e fonte.
Uso: coletar_postura.py --saida runs/c02_smoke_gt/postura.jsonl [--yolo] [--intervalo-s 0.7] [--max-por-classe 160]
Termina com SIGINT/SIGTERM ou `--segundos`.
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
import gt_overlay as go  # noqa: E402
from v2_vlm_drone import cena_dinamica as cd  # noqa: E402
from v2_vlm_drone import frame_pose as fp  # noqa: E402
from v2_vlm_drone.evidence import intrinsecos_de_camera_info  # noqa: E402

CLASSES = ("vitima", "pedestre")
VISIBILIDADE_MIN = 0.3
BUFFER_IMAGENS = 24


def _ns(stamp) -> int:
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def linha_de_caixa(*, run: str, condicao: str, fonte: str, caixa, frame_wh, pose: dict, intr: dict, rotulo: str,
                   dist_m: float | None, vis: float, t_sim_s: float) -> dict:
    """Uma linha do `--conjunto` de `validar_postura` (pura: testada em `tests/test_coletar_postura.py`)."""
    return {"run": run, "condicao": condicao, "fonte": fonte, "caixa": [round(float(v), 2) for v in caixa],
            "frame_wh": [int(frame_wh[0]), int(frame_wh[1])], "pose_6dof": pose,
            "intrinsecos": {k: intr[k] for k in ("width", "height", "fx", "fy", "cx", "cy")}, "rotulo": rotulo,
            "dist_camera_m": None if dist_m is None else round(float(dist_m), 2), "visibilidade": round(float(vis), 3),
            "t_sim_s": round(float(t_sim_s), 3)}


class Coletor(Node):
    def __init__(self, a: argparse.Namespace, vitimas: dict[str, tuple[float, float, float]]) -> None:
        super().__init__("coletar_postura")
        self.a = a
        self.vitimas = vitimas
        self.saida = open(a.saida, "w", encoding="utf-8")
        self.buf: OrderedDict[int, Image] = OrderedDict()
        self.pose_buffer = fp.PoseBuffer(maxlen=2048)
        self.intr: dict | None = None
        self.poses: dict[str, list[tuple[float, tuple[float, float, float]]]] = {}
        self.ultimo: dict[tuple[str, str], float] = {}
        self.contagem: Counter[tuple[str, str]] = Counter()
        self.descartadas: Counter[str] = Counter()
        self.bordas = Counter()
        self.yolo = None
        if a.yolo:
            from v2_vlm_drone.yolo_detector import YoloPersonDetector   # noqa: PLC0415  (so com --yolo: ultralytics)

            self.yolo = YoloPersonDetector(str(a.yolo_modelo), conf=a.yolo_conf)
        self.create_subscription(Image, "/drone/camera/image_raw", self._img, QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(CameraInfo, "/drone/camera/camera_info", self._ci, 10)
        self.create_subscription(PoseStamped, "/mavros/local_position/pose", self._pose, qos_profile_sensor_data)
        self.create_subscription(String, cd.TOPICO_POSES, self._poses, 10)
        self.create_subscription(Detection2DArray, a.topico, self._inst, qos_profile_sensor_data)

    def _img(self, m: Image) -> None:
        self.buf[_ns(m.header.stamp)] = m
        while len(self.buf) > BUFFER_IMAGENS:
            self.buf.popitem(last=False)

    def _ci(self, m: CameraInfo) -> None:
        self.intr = intrinsecos_de_camera_info(m)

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

    def _inst(self, m: Detection2DArray) -> None:
        ns = _ns(m.header.stamp)
        img = next((self.buf[k] for k in cd.chaves_candidatas(ns) if k in self.buf), None)
        if img is None or self.intr is None:
            self.descartadas["sem_imagem_ou_camera_info"] += 1
            return
        t = ns / 1e9
        dets = []
        for d in m.detections:
            if not d.results or d.results[0].hypothesis.class_id not in CLASSES:
                continue
            c = d.bbox.center.position
            dets.append({"prim": d.id, "classe": d.results[0].hypothesis.class_id, "vis": float(d.results[0].hypothesis.score),
                         "caixa": [c.x - d.bbox.size_x / 2, c.y - d.bbox.size_y / 2, c.x + d.bbox.size_x / 2, c.y + d.bbox.size_y / 2]})
        dets = [d for d in dets if d["vis"] >= VISIBILIDADE_MIN and (d["caixa"][2] - d["caixa"][0]) >= 3 and (d["caixa"][3] - d["caixa"][1]) >= 3]
        if not dets:
            return
        amostra, assoc = fp.associar_pose_ao_quadro(self.pose_buffer, ns, fp.base_do_carimbo_ns(ns), fp.POSE_DT_MAX_S_PADRAO)
        if amostra is None or amostra.quat is None:
            self.descartadas[f"pose_{assoc.associacao}:{assoc.motivo[:40]}"] += len(dets)
            return
        pose = {"x": amostra.x, "y": amostra.y, "z": amostra.z, "yaw_deg": round(math.degrees(amostra.yaw), 1),
                "quat_xyzw": list(amostra.quat), "associacao": fp.ASSOCIACAO_ORIGEM, "t_origem_s": amostra.t_origem,
                "base_origem": amostra.base_origem}
        wh = (int(img.width), int(img.height))
        yolo_boxes = self._yolo(img) if self.yolo is not None and any(self._precisa("yolo", d, t) for d in dets) else []
        for d in dets:
            cam_xyz = self._centro_mundo(d, t)
            dist = None if cam_xyz is None else math.dist((pose["x"], pose["y"], pose["z"]), cam_xyz)
            if self._precisa("anotador", d, t):
                self._gravar("anotador", d, d["caixa"], pose, wh, dist, t)
            if yolo_boxes and self._precisa("yolo", d, t):
                melhor = max(yolo_boxes, key=lambda b: go.iou_xyxy(b, d["caixa"]))
                if go.iou_xyxy(melhor, d["caixa"]) >= 0.5:
                    self._gravar("yolo", d, melhor, pose, wh, dist, t)

    def _centro_mundo(self, d: dict, t: float):
        """Posicao do alvo no frame local (para `dist_camera_m`): vitima do ground truth; pedestre pela serie de poses."""
        if d["classe"] == "vitima":
            v = self.vitimas.get(d["prim"])
            return None if v is None else v
        return go.interpolar(self.poses.get(d["prim"], []), t)

    def _precisa(self, fonte: str, d: dict, t: float) -> bool:
        if self.contagem[(fonte, d["classe"])] >= self.a.max_por_classe:
            return False
        return t - self.ultimo.get((fonte + d["prim"], d["classe"]), -1e9) >= self.a.intervalo_s

    def _gravar(self, fonte: str, d: dict, caixa, pose, wh, dist, t) -> None:
        self.ultimo[(fonte + d["prim"], d["classe"])] = t
        self.contagem[(fonte, d["classe"])] += 1
        x0, y0, x1, y1 = caixa
        if x0 <= 2 or y0 <= 2 or x1 >= wh[0] - 2 or y1 >= wh[1] - 2:
            self.bordas[(fonte, d["classe"])] += 1
        self.saida.write(json.dumps(linha_de_caixa(run=self.a.run, condicao=self.a.condicao, fonte=fonte, caixa=caixa, frame_wh=wh,
                                                   pose=pose, intr=self.intr, rotulo=d["classe"], dist_m=dist, vis=d["vis"],
                                                   t_sim_s=t), ensure_ascii=False) + "\n")
        self.saida.flush()

    def _yolo(self, img: Image) -> list[list[float]]:
        try:
            r = self.yolo.detect(img)
        except Exception as exc:  # noqa: BLE001 - falha do detector nao derruba a coleta
            self.descartadas[f"yolo_erro:{type(exc).__name__}"] += 1
            return []
        return [list(map(float, d["bbox_xyxy"])) for d in (r.get("detections") or []) if d.get("bbox_xyxy")]


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--saida", required=True)
    ap.add_argument("--run", default="c02_smoke_gt")
    ap.add_argument("--condicao", default="smoke")
    ap.add_argument("--topico", default=cd.TOPICO_INSTANCIAS)
    ap.add_argument("--gt-json", default="", help="ground_truth_*.json (posicao das vitimas; padrao: o mais recente)")
    ap.add_argument("--intervalo-s", type=float, default=0.7)
    ap.add_argument("--max-por-classe", type=int, default=160)
    ap.add_argument("--segundos", type=float, default=0.0, help="0 = ate SIGINT/SIGTERM")
    ap.add_argument("--yolo", action="store_true")
    ap.add_argument("--yolo-modelo", default=str(RAIZ / "yolov8n.pt"))
    ap.add_argument("--yolo-conf", type=float, default=0.25)
    a = ap.parse_args()
    gt = Path(a.gt_json) if a.gt_json else sorted((RAIZ / "runs" / "ground_truth").glob("ground_truth_cenario_*.json"),
                                                  key=lambda p: p.stat().st_mtime)[-1]
    vit = {v["prim"]: (float(v["x"]), float(v["y"]), float(v["z"])) for v in json.loads(gt.read_text(encoding="utf-8")).get("victims", [])}
    Path(a.saida).parent.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    c = Coletor(a, vit)
    parar = {"v": False}
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: parar.update(v=True))
    fim = time.monotonic() + a.segundos if a.segundos > 0 else None
    print(f"[coletar] gravando em {a.saida} (gt {gt.name}, {len(vit)} vitimas, yolo={a.yolo})", flush=True)
    while rclpy.ok() and not parar["v"] and (fim is None or time.monotonic() < fim):
        rclpy.spin_once(c, timeout_sec=0.2)
    c.saida.close()
    print("[coletar] linhas por (fonte, classe): " + json.dumps({f"{f}/{k}": v for (f, k), v in sorted(c.contagem.items())})
          + f"; com caixa na borda: { {f'{f}/{k}': v for (f, k), v in sorted(c.bordas.items())} }; descartadas: {dict(c.descartadas)}", flush=True)
    c.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
