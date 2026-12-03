"""Escuta o GT dinamico do Isaac por N segundos (WSL) e confere: scripts/v2_gt_dinamico_check.sh [--segundos 20].

Assina `/drone/camera/image_raw` (so o carimbo), `/drone/camera/instances` e `/people/poses` (issue #93) e imprime:
  * quantas mensagens de cada topico e a taxa em tempo de PAREDE (a de simulacao sai de `[rate]` do Isaac);
  * quantos carimbos de `instances` batem EXATAMENTE (sec, nanosec) com um `image_raw` visto (mesmo quadro) e o
    desvio do mais proximo nos que nao batem (mesmo carimbo = o anotador esta sincronizado com a imagem);
  * deteccoes por classe, prims distintos vistos e uma amostra (id, classe, score, bbox);
  * pedestres em `/people/poses`: amostras, pedestres distintos e o deslocamento maximo de cada um (andam?).
Saida 0 se `--exigir` (padrao: instances,poses) recebeu mensagens; 1 caso contrario. Usa so rclpy/msgs do ROS;
o formato vem de `v2_vlm_drone.cena_dinamica` (o mesmo modulo do Isaac e do recorder).

Verificacao de GT por quadro (issue #105), todas opcionais:
  * `--overlay-dir D --n-overlay N`: salva N quadros (PNG) do `image_raw` com as caixas publicadas desenhadas e, em cruz, a
    projecao independente dos alvos (pose do pedestre de `/people/poses`, vitima do ground truth) pela pose da camera;
    escolhe quadros espacados no tempo que cobrem as duas classes;
  * `--exigir-classes vitima,pedestre`: sai 1 se alguma classe nunca aparece (em algum quadro); conta quadros com as duas;
  * erro do CENTRO da caixa contra a projecao do alvo (pedestre em movimento: pose interpolada no carimbo do quadro; vitima:
    ground truth), em pixels, com varredura de deslocamento temporal (desvio entre as bases das poses e do quadro);
  * bases de tempo: carimbos de `image_raw` x `/clock` x `/people/poses` x pose do MAVROS (`--pose-fonte`; sem MAVROS a pose e a
    de spawn do ground truth, drone parado) e o desvio por valor (nao por chegada, que inclui a latencia da ponte);
  * `--relatorio R --titulo T`: acrescenta a secao em Markdown; `--json-saida J` grava os numeros.
"""
from __future__ import annotations

import argparse
import json
import math
import statistics
import sys
import time
from collections import Counter, OrderedDict
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image
from std_msgs.msg import String
from vision_msgs.msg import Detection2DArray

RAIZ = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RAIZ / "ros2_ws" / "src" / "v2_vlm_drone"))
sys.path.insert(0, str(RAIZ / "scripts" / "lib"))
import gt_overlay as go  # noqa: E402
from v2_vlm_drone import cena_dinamica as cd  # noqa: E402
from v2_vlm_drone import frame_pose as fp  # noqa: E402
from v2_vlm_drone import ground_truth as gt  # noqa: E402
from v2_vlm_drone import postura_caixa as pc  # noqa: E402
from v2_vlm_drone import projecao_alvo as pa  # noqa: E402

TOPICO_POSE_MAVROS = "/mavros/local_position/pose"
BUFFER_IMAGENS = 40                       # quadros do image_raw retidos para casar com as instancias (~1,5 MB cada)
ESPACAMENTO_CANDIDATOS_S = 1.5            # tempo de simulacao entre quadros candidatos ao overlay
DESLOCAMENTOS_S = tuple(round(-0.6 + 0.1 * k, 1) for k in range(13))   # varredura -0,6..+0,6 s do tempo das poses
TOL_POSE_S = fp.POSE_DT_MAX_S_PADRAO      # mesma tolerancia do agente para associar a pose ao quadro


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
        # --- verificacao de GT por quadro (#105)
        self.dets: list[tuple[int, list[dict]]] = []                # (carimbo ns, [{prim, classe, vis, bbox xyxy}])
        self.buffer_img: OrderedDict[int, Image] = OrderedDict()    # carimbo ns -> mensagem (so os ultimos)
        self.candidatos: list[dict] = []                            # quadros candidatos ao overlay (imagem + deteccoes)
        self.frame_wh: tuple[int, int] | None = None
        self.img_wall: list[tuple[float, float]] = []               # (chegada monotonica, carimbo s) do image_raw
        self.clock: list[tuple[float, float]] = []                  # (chegada monotonica, /clock s)
        self.mavros: list[tuple[float, float, dict]] = []           # (carimbo s, chegada monotonica, pose)
        self.mavros_base: Counter[str] = Counter()
        self.pose_buffer = fp.PoseBuffer(maxlen=8192)     # o MESMO historico/associacao do agente (`frame_pose`)
        self.poses_serie: dict[str, list[tuple[float, tuple[float, float, float]]]] = {}
        self.create_subscription(Clock, "/clock", self._on_clock, 50)
        self.create_subscription(PoseStamped, TOPICO_POSE_MAVROS, self._on_mavros, qos_profile_sensor_data)
        # RELIABLE com fila longa: o best-effort descarta quadros de ~1,5 MB na ponte Windows-WSL e o confronto de
        # carimbos contaria perda de transporte como dessincronia
        self.create_subscription(Image, "/drone/camera/image_raw", self._img,
                                 QoSProfile(depth=400, reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(Detection2DArray, topico_instancias, self._inst, qos_profile_sensor_data)
        self.create_subscription(String, cd.TOPICO_POSES, self._poses, 10)

    def _img(self, m: Image) -> None:
        ns = _ns(m.header.stamp)
        self.imagens.append(ns)
        self.t_pub["image"].append(time.monotonic())
        self.img_wall.append((time.monotonic(), ns / 1e9))
        self.frame_wh = (int(m.width), int(m.height))
        self.buffer_img[ns] = m
        while len(self.buffer_img) > BUFFER_IMAGENS:
            self.buffer_img.popitem(last=False)

    def _on_clock(self, m: Clock) -> None:
        self.clock.append((time.monotonic(), m.clock.sec + m.clock.nanosec * 1e-9))

    def _on_mavros(self, m: PoseStamped) -> None:
        ns = _ns(m.header.stamp)
        self.mavros_base[fp.base_do_carimbo_ns(ns)] += 1
        p, q = m.pose.position, m.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.mavros.append((ns / 1e9, time.monotonic(),
                            {"x": p.x, "y": p.y, "z": p.z, "quat_xyzw": [q.x, q.y, q.z, q.w], "yaw": yaw}))
        self.pose_buffer.add(time.monotonic(), p.x, p.y, p.z, yaw, (q.x, q.y, q.z, q.w), t_origem_ns=ns)

    def _inst(self, m: Detection2DArray) -> None:
        ns = _ns(m.header.stamp)
        self.instancias.append((ns, len(m.detections), m.header.frame_id))
        self.t_pub["instances"].append(time.monotonic())
        dets = []
        for d in m.detections:
            cls = d.results[0].hypothesis.class_id if d.results else "?"
            self.classes[cls] += 1
            self.prims.add(d.id)
            c = d.bbox.center.position
            dets.append({"prim": d.id, "classe": cls, "vis": float(d.results[0].hypothesis.score) if d.results else 0.0,
                         "bbox": [c.x - d.bbox.size_x / 2, c.y - d.bbox.size_y / 2, c.x + d.bbox.size_x / 2, c.y + d.bbox.size_y / 2]})
        self.dets.append((ns, dets))
        self._candidato(ns, dets)
        for d in m.detections:
            if len(self.amostra) < 5 and d.results:
                cls = d.results[0].hypothesis.class_id
                c = d.bbox.center.position
                self.amostra.append(f"{d.id} classe={cls} vis={d.results[0].hypothesis.score:.2f} "
                                    f"bbox=({c.x:.0f},{c.y:.0f}) {d.bbox.size_x:.0f}x{d.bbox.size_y:.0f}px")

    def _poses(self, m: String) -> None:
        self.t_pub["poses"].append(time.monotonic())
        try:
            t, ped = cd.ler_poses(m.data)
        except cd.FormatoCenaErro as exc:
            self.erros_poses.append(str(exc))
            return
        self.poses.append((t, ped))
        for p in ped:
            self.poses_serie.setdefault(p["prim"], []).append((t, (p["x"], p["y"], p["z"])))

    def _candidato(self, ns: int, dets: list[dict]) -> None:
        """Guarda o quadro (imagem do MESMO carimbo, +-2 ns) como candidato ao overlay: so com deteccao, espacados."""
        if not dets:
            return
        t = ns / 1e9
        if self.candidatos and t - self.candidatos[-1]["t"] < ESPACAMENTO_CANDIDATOS_S:
            ultimo = self.candidatos[-1]
            # troca o ultimo se este quadro cobre MAIS classes (o candidato do intervalo e o mais informativo)
            if len({d["classe"] for d in dets}) <= len({d["classe"] for d in ultimo["dets"]}):
                return
            self.candidatos.pop()
        for chave in cd.chaves_candidatas(ns):
            img = self.buffer_img.get(chave)
            if img is not None:
                self.candidatos.append({"t": t, "ns": ns, "dets": dets, "img": img})
                break
        if len(self.candidatos) > 120:      # 120 x 1,5 MB: limite de memoria numa janela longa
            del self.candidatos[1::2]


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


# ============================================================ verificacao de GT por quadro (#105)
def _ultimo_gt_json(diretorio: Path) -> Path | None:
    """O ground truth do cenario MAIS RECENTE de `diretorio` (o que o Isaac acabou de gravar ao montar a cena)."""
    achados = sorted(diretorio.glob("ground_truth_cenario_*.json"), key=lambda q: q.stat().st_mtime)
    return achados[-1] if achados else None


def _ler_gt(caminho: Path | None) -> tuple[tuple[float, float, float], dict[str, tuple[float, float, float]], str]:
    """(spawn do drone, {prim da vitima: (x, y, z)}, nome do arquivo). Sem arquivo: spawn na origem e sem vitimas."""
    if caminho is None or not caminho.exists():
        return (0.0, 0.0, 0.0), {}, "(sem ground truth)"
    j = json.loads(caminho.read_text(encoding="utf-8"))
    sp = j.get("drone_spawn") or [0.0, 0.0, 0.0]
    vit = {v["prim"]: (float(v["x"]), float(v["y"]), float(v["z"])) for v in j.get("victims", [])}
    return (float(sp[0]), float(sp[1]), float(sp[2])), vit, caminho.name


def _por_valor(referencia: list[float], valores: list[float]) -> list[float]:
    """Para cada valor, `mais proximo da referencia - valor` (s): compara carimbos pelo VALOR, sem a latencia de chegada."""
    import bisect

    ref = sorted(referencia)
    out = []
    for v in valores:
        i = bisect.bisect_left(ref, v)
        cand = [ref[j] for j in (i - 1, i) if 0 <= j < len(ref)]
        if cand:
            out.append(min(cand, key=lambda c: abs(c - v)) - v)
    return out


def _bases_de_tempo(n: Escuta) -> dict:
    img = [ns / 1e9 for ns in n.imagens]
    out: dict = {"imagens": len(img), "clock_msgs": len(n.clock), "mavros_msgs": len(n.mavros),
                 "mavros_base": dict(n.mavros_base)}
    if n.clock and img:
        d = _por_valor([c for _w, c in n.clock], img)
        out["clock_menos_imagem_s"] = {**go.resumo([abs(x) for x in d]), "mediana_assinada": statistics.median(d) if d else None,
                                       "identicos_1us": sum(1 for x in d if abs(x) < 1e-6), "n_total": len(d)}
    if n.clock and n.poses:
        d = _por_valor([c for _w, c in n.clock], [t for t, _p in n.poses])
        out["clock_menos_poses_s"] = {**go.resumo([abs(x) for x in d]), "mediana_assinada": statistics.median(d) if d else None}
    if n.mavros and img:
        base_sim = n.mavros_base.get(fp.BASE_SIM, 0) > 0.5 * len(n.mavros)
        out["mavros_base_dominante"] = fp.BASE_SIM if base_sim else (fp.BASE_PAREDE if n.mavros_base.get(fp.BASE_PAREDE) else fp.BASE_DESCONHECIDA)
        if base_sim:
            d = _por_valor([t for t, _w, _p in n.mavros], img)
            out["pose_menos_imagem_s"] = {**go.resumo([abs(x) for x in d]), "mediana_assinada": statistics.median(d) if d else None,
                                          "dentro_da_tolerancia": sum(1 for x in d if abs(x) <= TOL_POSE_S), "n_total": len(d),
                                          "tolerancia_s": TOL_POSE_S}
        # a MESMA regra do agente (`associar_pose_ao_quadro`: ultima pose <= quadro, mesma base, atraso <= tolerancia)
        ass: Counter[str] = Counter()
        motivos: Counter[str] = Counter()
        for ns in n.imagens:
            _a, info = fp.associar_pose_ao_quadro(n.pose_buffer, ns, fp.base_do_carimbo_ns(ns), TOL_POSE_S)
            ass[info.associacao] += 1
            if not info.associada:
                motivos[info.motivo.split(":")[0][:90]] += 1
        out["associacao_agente"] = {"origem": ass.get("origem", 0), "indisponivel": ass.get("indisponivel", 0), "n": len(n.imagens),
                                    "taxa_origem": ass.get("origem", 0) / max(len(n.imagens), 1), "motivos": dict(motivos.most_common(3))}
        t_ult_img = n.img_wall[-1][1] if n.img_wall else None
        t_ult_pose = n.mavros[-1][0]
        if t_ult_img is not None and n.clock:
            out["pose_ultimo_carimbo_menos_clock_s"] = t_ult_pose - n.clock[-1][1] if base_sim else None
        if len(n.mavros) > 1:
            out["mavros_taxa_hz_parede"] = (len(n.mavros) - 1) / max(n.mavros[-1][1] - n.mavros[0][1], 1e-9)
    return out


def _quase_parado(n: Escuta, pose_mavros: dict | None, janela: int = 3, limite_graus: float = 1.0) -> bool:
    """O drone gira menos que `limite_graus` em +-`janela` amostras de pose em torno da usada no quadro: separa o erro de
    GEOMETRIA (pose parada) do erro de TEMPO (pose defasada durante o giro)."""
    if pose_mavros is None:
        return True       # pose estatica (spawn): nunca gira
    idx = next((i for i, (_t, _w, p) in enumerate(n.mavros) if p is pose_mavros), None)
    if idx is None or idx < janela or idx + janela >= len(n.mavros):
        return False
    a, b = n.mavros[idx - janela][2]["yaw"], n.mavros[idx + janela][2]["yaw"]
    return abs(math.degrees((b - a + math.pi) % (2 * math.pi) - math.pi)) <= limite_graus


def _faixa_yaw(pose: dict) -> int:
    """Faixa de 45 graus (0, 45, ..., 315) do yaw da pose: do quaternion ENU (MAVROS) ou, na pose estatica do spawn (sem
    PX4, so `yaw_deg`), do proprio yaw."""
    if "quat_xyzw" in pose:
        x, y, z, w = pose["quat_xyzw"]
        yaw = math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))) % 360.0
    else:
        yaw = float(pose.get("yaw_deg", 0.0)) % 360.0
    return int(((yaw + 22.5) % 360.0) // 45) * 45


def _pose_da_camera(n: Escuta, t_img_s: float, fonte: str, spawn: tuple[float, float, float],
                    chegada: dict[float, float]) -> tuple[dict | None, str, float | None]:
    """(pose no mundo, tipo de associacao, dt s) da camera no quadro de carimbo `t_img_s`. `estatica` = spawn do ground
    truth (drone parado, sem PX4); `mavros` = pose medida mais proxima NO CARIMBO (mesma base) ou, se o MAVROS carimba
    em parede, mais proxima na CHEGADA (`recepcao`, so informativa: a latencia da ponte entra no erro)."""
    if fonte == "estatica":
        return {"x": spawn[0], "y": spawn[1], "z": spawn[2], "yaw_deg": 0.0}, "estatica", 0.0
    if not n.mavros:
        return None, "sem_pose", None
    sim = n.mavros_base.get(fp.BASE_SIM, 0) > 0.5 * len(n.mavros)
    if sim:
        a = go.pose_mais_proxima([(t, p) for t, _w, p in n.mavros], t_img_s, TOL_POSE_S)
        tipo = "origem"
    else:
        w = chegada.get(t_img_s)
        a = go.pose_mais_proxima([(wm, p) for _t, wm, p in n.mavros], w, 0.15) if w is not None else None
        tipo = "recepcao"
    if a is None:
        return None, "sem_pose", None
    p, dt = a
    return {"x": p["x"] + spawn[0], "y": p["y"] + spawn[1], "z": p["z"] + spawn[2], "quat_xyzw": p["quat_xyzw"],
            "_fonte": p}, tipo, dt


def _erros_por_alvo(n: Escuta, fonte: str, spawn, vitimas, montagem, intr, wh) -> dict:
    """Erro do centro da caixa publicada contra a projecao do alvo, por classe, no deslocamento 0 e em toda a varredura."""
    chegada = {t: w for w, t in n.img_wall}
    por_classe: dict[str, list[dict]] = {"pedestre": [], "vitima": []}
    por_yaw: dict[int, list[float]] = {}                                 # du (px) por faixa de 45 graus de yaw da pose
    caixas_ped: list[tuple[list[float], tuple[float, float, float], dict]] = []   # (caixa publicada, pos do alvo, pose) p/ IoU
    parado: dict[str, list[dict]] = {"pedestre": [], "vitima": []}      # so quadros com o drone quase sem girar
    relativo: list[tuple[float, float]] = []      # por quadro com as DUAS classes: (du, dv) do pedestre menos o da vitima
    por_shift: dict[float, list[float]] = {s: [] for s in DESLOCAMENTOS_S}
    assoc: Counter[str] = Counter()
    dts: list[float] = []
    ious: list[float] = []
    for ns, dets in n.dets:
        t = ns / 1e9
        pose, tipo, dt = _pose_da_camera(n, t, fonte, spawn, chegada)
        assoc[tipo] += 1
        if pose is None:
            continue
        if dt is not None:
            dts.append(dt)
        quieto = _quase_parado(n, pose.get("_fonte"))
        quadro: dict[str, list[dict]] = {"pedestre": [], "vitima": []}
        for d in dets:
            if d["classe"] not in por_classe or not go.alvo_pode_ser_medido(d["bbox"], d["vis"], wh):
                continue
            if d["classe"] == "vitima":
                v = vitimas.get(d["prim"])
                if v is None:
                    continue
                e = go.erro_do_centro(d["bbox"], (v[0], v[1], v[2] + go.CENTRO_VITIMA_M), pose, intr, montagem, wh)
                if e:
                    quadro["vitima"].append(e)
                    por_classe["vitima"].append(e)
                    por_yaw.setdefault(_faixa_yaw(pose), []).append(e["du"])
                    if quieto:
                        parado["vitima"].append(e)
                continue
            serie = n.poses_serie.get(d["prim"], [])
            for s in DESLOCAMENTOS_S:
                pos = go.interpolar(serie, t + s)
                if pos is None:
                    continue
                e = go.erro_do_centro(d["bbox"], (pos[0], pos[1], pos[2] + go.ALTURA_PEDESTRE_M / 2), pose, intr, montagem, wh)
                if e:
                    por_shift[s].append(e["dist"])
                    if s == 0.0:
                        quadro["pedestre"].append(e)
                        por_classe["pedestre"].append(e)
                        por_yaw.setdefault(_faixa_yaw(pose), []).append(e["du"])
                        if quieto:
                            parado["pedestre"].append(e)
                        cx = go.caixa_de_pe_em_pe(pos, pose, intr, montagem, wh)
                        if cx:
                            ious.append(go.iou_xyxy(d["bbox"], cx))
                            caixas_ped.append((d["bbox"], cx, pose))
        if quadro["pedestre"] and quadro["vitima"]:       # mesma pose nos dois alvos: o erro de yaw/posicao do PX4 sai da diferenca
            relativo.append((statistics.median(x["du"] for x in quadro["pedestre"]) - statistics.median(x["du"] for x in quadro["vitima"]),
                             statistics.median(x["dv"] for x in quadro["pedestre"]) - statistics.median(x["dv"] for x in quadro["vitima"])))
    saida: dict = {"associacao": dict(assoc), "dt_pose_s": go.resumo([abs(x) for x in dts])}
    for cl, es in por_classe.items():
        saida[cl] = {"dist_px": go.resumo([e["dist"] for e in es]), "rel_altura": go.resumo([e["rel"] for e in es]),
                     "du_mediana": statistics.median([e["du"] for e in es]) if es else None,
                     "dv_mediana": statistics.median([e["dv"] for e in es]) if es else None,
                     "profundidade_m": go.resumo([e["profundidade_m"] for e in es]),
                     "dist_px_drone_parado": go.resumo([e["dist"] for e in parado[cl]]),
                     "du_mediana_parado": statistics.median([e["du"] for e in parado[cl]]) if parado[cl] else None,
                     "dv_mediana_parado": statistics.median([e["dv"] for e in parado[cl]]) if parado[cl] else None}
    saida["pedestre_iou_aprox"] = go.resumo(ious)
    # erro RESIDUAL depois de remover o vies estatico (mediana de du e dv de todos os alvos): separa o erro constante da camera
    # (yaw da pose x yaw real, modelo da camera) do ruido por quadro
    todos = por_classe["pedestre"] + por_classe["vitima"]
    if todos:
        du0, dv0 = statistics.median(x["du"] for x in todos), statistics.median(x["dv"] for x in todos)
        saida["vies_estatico_px"] = {"du": du0, "dv": dv0, "n": len(todos)}
        for cl in ("pedestre", "vitima"):
            saida[cl]["dist_px_residual"] = go.resumo([math.hypot(x["du"] - du0, x["dv"] - dv0) for x in por_classe[cl]])
        ious_corr = [go.iou_xyxy(b, (c[0] + du0, c[1] + dv0, c[2] + du0, c[3] + dv0)) for b, c, _p in caixas_ped]
        saida["pedestre_iou_aprox_sem_vies"] = go.resumo(ious_corr)
    saida["relativo_pedestre_menos_vitima_px"] = {
        "quadros": len(relativo), "du": go.resumo([abs(r[0]) for r in relativo]), "dv": go.resumo([abs(r[1]) for r in relativo]),
        "dist": go.resumo([math.hypot(*r) for r in relativo]),
        "du_mediana_assinada": statistics.median(r[0] for r in relativo) if relativo else None,
        "dv_mediana_assinada": statistics.median(r[1] for r in relativo) if relativo else None}
    saida["du_mediana_por_faixa_de_yaw"] = {str(k): {"n": len(v), "mediana": statistics.median(v)} for k, v in sorted(por_yaw.items())}
    saida["varredura_s"] = {str(s): go.resumo(v) for s, v in por_shift.items()}
    bd = go.melhor_deslocamento(por_shift)
    saida["melhor_deslocamento_s"] = {"deslocamento_s": bd[0], "mediana_px": bd[1]} if bd else None
    return saida


def _rgb(msg: Image):
    import numpy as np

    arr = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(msg.height, msg.step)[:, : msg.width * (4 if msg.encoding.startswith("rgba") or msg.encoding.startswith("bgra") else 3)]
    arr = arr.reshape(msg.height, msg.width, -1)
    if msg.encoding.startswith("bgr"):
        arr = arr[:, :, [2, 1, 0]]
    return arr[:, :, :3]


def _escolher_overlays(candidatos: list[dict], n_quadros: int) -> list[dict]:
    """N quadros espacados no tempo; garante, se existir, um quadro com as duas classes."""
    if n_quadros <= 0 or not candidatos:
        return []
    cands = sorted(candidatos, key=lambda c: c["t"])
    if len(cands) <= n_quadros:
        return cands
    escolha = []
    for k in range(n_quadros):
        bloco = cands[k * len(cands) // n_quadros:(k + 1) * len(cands) // n_quadros]
        escolha.append(max(bloco, key=lambda c: (len({d["classe"] for d in c["dets"]}), len(c["dets"]))))
    if not any({"vitima", "pedestre"} <= {d["classe"] for d in c["dets"]} for c in escolha):
        ambos = [c for c in cands if {"vitima", "pedestre"} <= {d["classe"] for d in c["dets"]}]
        if ambos:
            escolha[len(escolha) // 2] = ambos[len(ambos) // 2]
    return sorted({id(c): c for c in escolha}.values(), key=lambda c: c["t"])


COR_CLASSE = {"vitima": (230, 40, 40), "pedestre": (40, 110, 240), "pessoa_estatica": (150, 150, 150)}


def _salvar_overlays(n: Escuta, destino: Path, n_quadros: int, fonte: str, spawn, vitimas, montagem, intr, wh) -> list[str]:
    from PIL import Image as PImage
    from PIL import ImageDraw

    destino.mkdir(parents=True, exist_ok=True)
    chegada = {t: w for w, t in n.img_wall}
    nomes = []
    for c in _escolher_overlays(n.candidatos, n_quadros):
        im = PImage.fromarray(_rgb(c["img"]).copy())
        dr = ImageDraw.Draw(im)
        for d in c["dets"]:
            x0, y0, x1, y1 = d["bbox"]
            dr.rectangle([x0, y0, x1, y1], outline=COR_CLASSE.get(d["classe"], (255, 255, 0)), width=2)
            dr.text((x0 + 2, max(y0 - 11, 0)), f"{d['classe']} {d['vis']:.2f}", fill=COR_CLASSE.get(d["classe"], (255, 255, 0)))
        pose, tipo, _dt = _pose_da_camera(n, c["t"], fonte, spawn, chegada)
        if pose is not None:
            alvos = [(prim, go.interpolar(serie, c["t"]), go.ALTURA_PEDESTRE_M / 2) for prim, serie in n.poses_serie.items()]
            alvos += [(prim, v, go.CENTRO_VITIMA_M) for prim, v in vitimas.items()]
            for _prim, pos, dz in alvos:
                if pos is None:
                    continue
                pr = go.centro_projetado((pos[0], pos[1], pos[2] + dz), pose, intr, montagem, wh)
                if pr and 0 <= pr[0] < wh[0] and 0 <= pr[1] < wh[1]:
                    dr.line([pr[0] - 6, pr[1], pr[0] + 6, pr[1]], fill=(255, 0, 255), width=1)
                    dr.line([pr[0], pr[1] - 6, pr[0], pr[1] + 6], fill=(255, 0, 255), width=1)
        dr.text((4, 4), f"t_sim={c['t']:.2f}s pose={tipo} caixas: vermelho=vitima azul=pedestre; + = projecao independente",
                fill=(255, 255, 0))
        nome = f"quadro_t{c['t']:09.3f}_ns{c['ns']}.png"
        im.save(destino / nome)
        nomes.append(nome)
    return nomes


def _fmt(r: dict | None, un: str = "px", casas: int = 1) -> str:
    if not r or not r.get("n"):
        return "n=0"
    return (f"n={r['n']}, mediana {r['mediana']:.{casas}f} {un}, p90 {r['p90']:.{casas}f}, max {r['max']:.{casas}f}")


def verificar(n: Escuta, a, segundos: float) -> tuple[dict, bool]:
    """Todas as verificacoes de GT por quadro; devolve (numeros, aprovado) e imprime o resumo."""
    import yaml

    cfg = gt.aplicar_perfil(yaml.safe_load((RAIZ / "config" / "sim.yaml").read_text(encoding="utf-8")) or {})
    cam = pa.camera_de_sim_cfg(cfg["sensors"]["camera"])
    montagem = pc.MontagemCamera(cam.pitch_down_deg, cam.offset_corpo)
    wh = (float(cam.width), float(cam.height))
    intr = {"width": cam.width, "height": cam.height, "fx": cam.fx, "fy": cam.fy, "cx": cam.cx, "cy": cam.cy}
    gt_path = Path(a.gt_json) if a.gt_json else _ultimo_gt_json(Path(a.gt_dir))
    spawn, vitimas, gt_nome = _ler_gt(gt_path)
    fonte = a.pose_fonte if a.pose_fonte != "auto" else ("mavros" if n.mavros else "estatica")
    res: dict = {"janela_s": segundos, "gt": gt_nome, "drone_spawn": spawn, "pose_fonte": fonte,
                 "frame_wh": n.frame_wh, "resolucao_esperada": (cam.width, cam.height)}
    res["bases_de_tempo"] = _bases_de_tempo(n)
    res["classes_vistas"] = dict(n.classes)
    res["quadros_com_duas_classes"] = sum(1 for _ns, ds in n.dets if {"vitima", "pedestre"} <= {d["classe"] for d in ds})
    res["quadros_com_deteccao"] = sum(1 for _ns, ds in n.dets if ds)
    res["quadros_total"] = len(n.dets)
    res["erros"] = _erros_por_alvo(n, fonte, spawn, vitimas, montagem, intr, wh)
    if a.overlay_dir and a.n_overlay > 0:
        res["overlays"] = _salvar_overlays(n, Path(a.overlay_dir), a.n_overlay, fonte, spawn, vitimas, montagem, intr, wh)
    exigidas = [c for c in a.exigir_classes.split(",") if c]
    faltam = [c for c in exigidas if n.classes.get(c, 0) == 0]
    res["classes_exigidas"] = exigidas
    res["classes_faltando"] = faltam
    ok = not faltam
    if n.frame_wh is not None and tuple(n.frame_wh) != (cam.width, cam.height):
        res["alerta_resolucao"] = f"image_raw {n.frame_wh} != sensors.camera {(cam.width, cam.height)}"
        ok = False
    # --- impressao
    print("== verificacao de GT por quadro (#105) ==")
    print(f"ground truth: {gt_nome}; drone_spawn={tuple(round(v, 3) for v in spawn)}; pose da camera: {fonte}; "
          f"image_raw {n.frame_wh}")
    print(f"quadros com instancias: {res['quadros_total']}; com deteccao: {res['quadros_com_deteccao']}; "
          f"com vitima E pedestre juntos: {res['quadros_com_duas_classes']}; classes: {res['classes_vistas']}")
    for k, v in res["bases_de_tempo"].items():
        print(f"  base de tempo {k}: {v}")
    e = res["erros"]
    print(f"associacao da pose por quadro: {e['associacao']}; |dt| pose-quadro: {_fmt(e['dt_pose_s'], 's', 3)}")
    for cl in ("pedestre", "vitima"):
        print(f"  ({cl}) so com o drone quase parado (<= 1 grau de yaw em +-3 amostras): {_fmt(e[cl]['dist_px_drone_parado'])}; "
              f"vies du={e[cl]['du_mediana_parado']} dv={e[cl]['dv_mediana_parado']}")
        print(f"erro do centro da caixa ({cl}): {_fmt(e[cl]['dist_px'])}; relativo a altura da caixa: "
              f"{_fmt(e[cl]['rel_altura'], '', 2)}; vies du={e[cl]['du_mediana']} dv={e[cl]['dv_mediana']}; "
              f"profundidade {_fmt(e[cl]['profundidade_m'], 'm')}")
    print(f"IoU aproximado (caixa justa x prisma ideal 0,5x{go.ALTURA_PEDESTRE_M} m, pedestre): {_fmt(e['pedestre_iou_aprox'], '', 2)}")
    if "vies_estatico_px" in e:
        print(f"vies estatico (mediana de todos os alvos): {e['vies_estatico_px']}; residual: pedestre {_fmt(e['pedestre']['dist_px_residual'])}; "
              f"vitima {_fmt(e['vitima']['dist_px_residual'])}; IoU aprox. sem o vies: {_fmt(e['pedestre_iou_aprox_sem_vies'], '', 2)}")
        print(f"du mediano por faixa de yaw da pose: {e['du_mediana_por_faixa_de_yaw']}")
    r = e["relativo_pedestre_menos_vitima_px"]
    print(f"erro RELATIVO no mesmo quadro (pedestre - vitima, a mesma pose nos dois: o yaw/posicao do PX4 sai da conta): "
          f"{r['quadros']} quadros; |dist| {_fmt(r['dist'])}; |du| {_fmt(r['du'])}; |dv| {_fmt(r['dv'])}; "
          f"mediana assinada du={r['du_mediana_assinada']} dv={r['dv_mediana_assinada']}")
    print("varredura de deslocamento temporal das poses dos pedestres (mediana do erro px por deslocamento):")
    print("  " + "  ".join(f"{s:+.1f}s={(v['mediana'] if v['n'] else float('nan')):.1f}" for s, v in
                           ((float(k), x) for k, x in e["varredura_s"].items())))
    print(f"  melhor deslocamento: {e['melhor_deslocamento_s']}")
    if exigidas:
        print(f"classes exigidas {exigidas}: " + ("OK" if not faltam else f"FALTAM {faltam}"))
    if res.get("overlays"):
        print(f"overlays em {a.overlay_dir}: {res['overlays']}")
    if a.json_saida:
        Path(a.json_saida).parent.mkdir(parents=True, exist_ok=True)
        Path(a.json_saida).write_text(json.dumps(res, indent=2, ensure_ascii=False, default=str), encoding="utf-8")
    if a.relatorio:
        _anexar_relatorio(Path(a.relatorio), a.titulo or "Verificacao de GT por quadro", res, ok)
    return res, ok


def _anexar_relatorio(caminho: Path, titulo: str, res: dict, ok: bool) -> None:
    e, b = res["erros"], res["bases_de_tempo"]
    linhas = [f"\n## {titulo}\n", f"- Resultado: **{'APROVADO' if ok else 'REPROVADO'}**; ground truth `{res['gt']}`; pose da camera: "
              f"`{res['pose_fonte']}`; janela {res['janela_s']:g} s; `image_raw` {res['frame_wh']} (esperado {tuple(res['resolucao_esperada'])}).",
              f"- Quadros com instancias: {res['quadros_total']}; com deteccao: {res['quadros_com_deteccao']}; **com vitima e pedestre no "
              f"mesmo quadro: {res['quadros_com_duas_classes']}**; deteccoes por classe: `{res['classes_vistas']}`.",
              f"- Associacao da pose ao quadro: `{e['associacao']}`; |dt| pose-quadro {_fmt(e['dt_pose_s'], 's', 3)}."]
    for k, v in b.items():
        linhas.append(f"- Base de tempo `{k}`: `{v}`")
    for cl in ("pedestre", "vitima"):
        linhas.append(f"- Erro do centro da caixa ({cl}): {_fmt(e[cl]['dist_px'])}; relativo a altura da caixa {_fmt(e[cl]['rel_altura'], '', 2)}; "
                      f"vies medio du={e[cl]['du_mediana']}, dv={e[cl]['dv_mediana']}; alvos a {_fmt(e[cl]['profundidade_m'], 'm')}.")
        linhas.append(f"  - So com o drone quase parado (<= 1 grau de yaw em +-3 amostras de pose): {_fmt(e[cl]['dist_px_drone_parado'])}; "
                      f"vies du={e[cl]['du_mediana_parado']}, dv={e[cl]['dv_mediana_parado']}.")
    linhas.append(f"- IoU aproximado, pedestre (caixa justa x prisma ideal): {_fmt(e['pedestre_iou_aprox'], '', 2)}.")
    if "vies_estatico_px" in e:
        linhas.append(f"- Vies estatico (mediana de todos os alvos): `{e['vies_estatico_px']}`; erro residual sem ele: pedestre {_fmt(e['pedestre']['dist_px_residual'])}; "
                      f"vitima {_fmt(e['vitima']['dist_px_residual'])}; IoU aproximado do pedestre sem o vies: {_fmt(e['pedestre_iou_aprox_sem_vies'], '', 2)}.")
        linhas.append(f"- du mediano por faixa de yaw da pose (graus): `{e['du_mediana_por_faixa_de_yaw']}`.")
    r = e["relativo_pedestre_menos_vitima_px"]
    linhas.append(f"- **Erro relativo no mesmo quadro** (pedestre menos vitima; a mesma pose nos dois, entao o erro de yaw/posicao do PX4 sai da conta): "
                  f"{r['quadros']} quadros; distancia {_fmt(r['dist'])}; |du| {_fmt(r['du'])}; |dv| {_fmt(r['dv'])}; mediana assinada du={r['du_mediana_assinada']}, dv={r['dv_mediana_assinada']}.")
    linhas.append("- Varredura do deslocamento temporal das poses dos pedestres (mediana px): " + ", ".join(
        f"{float(s):+.1f} s = {v['mediana']:.1f}" for s, v in e["varredura_s"].items() if v["n"]) + f"; melhor = `{e['melhor_deslocamento_s']}`.")
    if res.get("overlays"):
        linhas.append("- Overlays: " + ", ".join(f"`overlay/{x}`" for x in res["overlays"]))
    if res.get("classes_exigidas"):
        linhas.append(f"- Classes exigidas {res['classes_exigidas']}: " + ("todas vistas." if not res["classes_faltando"] else f"FALTAM {res['classes_faltando']}."))
    caminho.parent.mkdir(parents=True, exist_ok=True)
    with caminho.open("a", encoding="utf-8") as f:
        f.write("\n".join(linhas) + "\n")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--segundos", type=float, default=20.0)
    ap.add_argument("--topico", default="", help="topico das instancias (padrao: o do sim.yaml efetivo, como o Isaac e o gravador)")
    ap.add_argument("--exigir", default="instances,poses", help="topicos que precisam receber mensagens (instances,poses ou vazio)")
    ap.add_argument("--exigir-classes", default="", help="classes que precisam aparecer em algum quadro (ex.: vitima,pedestre)")
    ap.add_argument("--overlay-dir", default="", help="salva quadros PNG com as caixas desenhadas nesta pasta")
    ap.add_argument("--n-overlay", type=int, default=0, help="quantos quadros de overlay salvar (0 = nenhum)")
    ap.add_argument("--pose-fonte", choices=("auto", "mavros", "estatica"), default="auto",
                    help="pose da camera: mavros (/mavros/local_position/pose), estatica (spawn do ground truth) ou auto")
    ap.add_argument("--gt-json", default="", help="ground_truth_*.json (padrao: o mais recente de --gt-dir)")
    ap.add_argument("--gt-dir", default=str(RAIZ / "runs" / "ground_truth"))
    ap.add_argument("--relatorio", default="", help="acrescenta a secao em Markdown a este arquivo")
    ap.add_argument("--titulo", default="", help="titulo da secao do relatorio")
    ap.add_argument("--json-saida", default="", help="grava os numeros em JSON")
    a = ap.parse_args()
    topico = topico_instancias_efetivo(a.topico)    # antes do rclpy.init: perfil invalido aborta sem deixar o ROS aberto
    rclpy.init()
    no = Escuta(topico)
    fim = time.monotonic() + a.segundos
    while time.monotonic() < fim and rclpy.ok():
        rclpy.spin_once(no, timeout_sec=0.2)
    _relatorio(no, a.segundos)
    faltam = [t for t in filter(None, a.exigir.split(",")) if not {"instances": no.instancias, "poses": no.poses}[t]]
    ok = True
    if a.exigir_classes or a.overlay_dir or a.relatorio or a.json_saida:
        _res, ok = verificar(no, a, a.segundos)
    no.destroy_node()
    rclpy.shutdown()
    if faltam:
        print(f"FALHA: sem mensagens em {faltam}", file=sys.stderr)
        return 1
    if not ok:
        print("FALHA: verificacao de GT por quadro reprovada (classes ausentes ou resolucao diferente)", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
