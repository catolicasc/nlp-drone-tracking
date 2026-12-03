"""GT dinamico da cena publicado pelo Isaac (issue #93, epico #91) — puro, so stdlib.

Contrato entre o app Isaac (escritor: `anotador_instancias.py`, `pedestres_poses.py`) e o recorder/agregador
(leitores). Dois fluxos, ambos por tempo de SIMULACAO:

  * `/drone/camera/instances` (`vision_msgs/Detection2DArray`): uma deteccao por instancia visivel na imagem.
    `header.stamp`/`frame_id` = os do `image_raw` do MESMO quadro; `id` = caminho do prim; `results[0].hypothesis.
    class_id` = classe (`vitima` | `pedestre` | `pessoa_estatica`); `score` = visibilidade (1 - oclusao);
    `bbox` = centro/tamanho em pixels da imagem. Prim sem classe conhecida e descartado.
  * `/people/poses` (`std_msgs/String`, JSON): posicao no mundo dos pedestres IRA a `POSES_HZ_PADRAO` Hz,
    lida do agente de comportamento (o IRA move os personagens no Fabric, nao no USD).

Este modulo so conhece o FORMATO (classificar prim, converter caixa, montar/ler o JSON das poses, decimar por
tempo de simulacao); nada de rclpy/omni (as cascas ficam em `apps/isaac_app` e `v2_run_recorder`).
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from typing import Any, Iterable, Mapping, Sequence

from .status_events import (
    INSTANCIA_BBOX, INSTANCIA_CLASSE, INSTANCIA_CLASSE_PEDESTRE, INSTANCIA_CLASSE_VITIMA, INSTANCIA_PRIM,
    INSTANCIAS_CLASSES,
)

CAMERA_NAMESPACE_PADRAO = "drone/camera"     # `sensors.camera.namespace`
INSTANCIAS_TOPICO_PADRAO = "instances"       # `sensors.camera.instances.topic`
TOPICO_INSTANCIAS = f"/{CAMERA_NAMESPACE_PADRAO}/{INSTANCIAS_TOPICO_PADRAO}"   # = `topico_instancias({})`
TOPICO_POSES = "/people/poses"
POSES_HZ_PADRAO = 2.0
TOLERANCIA_PERIODO = 0.9      # fracao do periodo 1/hz que ja basta para publicar (jitter de quadros)
INSTANCIAS_HZ_PADRAO = 15.0     # = sensors.camera.frequency; o anotador roda no mesmo quadro da imagem

# Vocabulario do protocolo = o de `status_events` (a unica fonte; o leitor `run_manifest` valida contra ele)
CLASSE_VITIMA = INSTANCIA_CLASSE_VITIMA
CLASSE_PEDESTRE = INSTANCIA_CLASSE_PEDESTRE
CLASSE_PESSOA_ESTATICA = "pessoa_estatica"
CLASSES = (CLASSE_VITIMA, CLASSE_PEDESTRE, CLASSE_PESSOA_ESTATICA)

PREFIXO_VITIMAS = "/World/Victims/"
PREFIXO_PESSOAS_ESTATICAS = "/World/People/"
RAIZ_PEDESTRES_PADRAO = "/World/Characters/"    # `sp.IRA_CHARACTERS_ROOT`

POSES_CHAVES = ("t_sim_s", "pedestres")
POSE_PEDESTRE_CHAVES = ("prim", "x", "y", "z")


class FormatoCenaErro(ValueError):
    """Mensagem de `/people/poses` fora do formato (a mensagem diz qual chave falta)."""


def classificar_prim(prim: str, raiz_pedestres: str = RAIZ_PEDESTRES_PADRAO) -> str | None:
    """Classe de um prim anotado pelo caminho (a taxonomia semantica do IRA e `character` para todos os
    personagens, inclusive as vitimas, entao a classe do protocolo vem do CAMINHO): `/World/Victims/...` =
    `vitima`, raiz dos personagens do IRA = `pedestre`, `/World/People/...` = `pessoa_estatica`; outro = None."""
    p = str(prim)
    if p.startswith(PREFIXO_VITIMAS):
        return CLASSE_VITIMA
    if raiz_pedestres and p.startswith(raiz_pedestres.rstrip("/") + "/"):
        return CLASSE_PEDESTRE
    if p.startswith(PREFIXO_PESSOAS_ESTATICAS):
        return CLASSE_PESSOA_ESTATICA
    return None


@dataclass(frozen=True)
class Instancia:
    """Uma instancia visivel no quadro: caixa justa em pixels (x/y min/max) e visibilidade 0..1."""
    prim: str
    classe: str
    x_min: int
    y_min: int
    x_max: int
    y_max: int
    visibilidade: float

    @property
    def centro_tamanho(self) -> tuple[float, float, float, float]:
        """(cx, cy, largura, altura) em pixels: a forma de `vision_msgs/BoundingBox2D`."""
        return ((self.x_min + self.x_max) / 2.0, (self.y_min + self.y_max) / 2.0,
                float(self.x_max - self.x_min), float(self.y_max - self.y_min))


def prim_da_instancia(prim: str, classe: str, raiz_pedestres: str = RAIZ_PEDESTRES_PADRAO) -> str:
    """Identidade da INSTANCIA: o prim anotado, exceto pedestre IRA, cuja semantica fica no rig
    (`<raiz>/<grupo>/<grupo>_<i>/.../<rig>`, onde o IRA poe `class=character`): o id e a instancia
    `<raiz>/<grupo>/<grupo>_<i>`, a mesma de `/people/poses` e do `pedestrians_spawn` do GT."""
    if classe != CLASSE_PEDESTRE:
        return prim
    raiz = raiz_pedestres.rstrip("/")
    partes = prim[len(raiz) + 1:].split("/")
    return "/".join([raiz, *partes[:2]]) if len(partes) >= 2 else prim


def instancias_do_anotador(data: Any, info: dict[str, Any] | None,
                           raiz_pedestres: str = RAIZ_PEDESTRES_PADRAO) -> list[Instancia]:
    """`get_data()` do annotator `bounding_box_2d_tight` -> instancias com classe do protocolo.

    `data`: array estruturado (`semanticId`, `x_min`, `y_min`, `x_max`, `y_max`, `occlusionRatio`);
    `info["primPaths"]` alinhado linha a linha. Sem `primPaths` nao ha como identificar a instancia:
    levanta FormatoCenaErro (nao inventa identidade). Caixa degenerada (largura/altura <= 0) e descartada;
    caixas de prims da MESMA instancia (`prim_da_instancia`) viram uma so (uniao das caixas, maior visibilidade)."""
    n = 0 if data is None else len(data)
    if n == 0:
        return []
    paths = (info or {}).get("primPaths")
    if paths is None or len(paths) != n:
        raise FormatoCenaErro(f"anotador sem `primPaths` alinhado a {n} caixa(s) (info={sorted((info or {}))})")
    out: dict[str, Instancia] = {}
    for i in range(n):
        classe = classificar_prim(str(paths[i]), raiz_pedestres)
        x0, y0, x1, y1 = (int(data["x_min"][i]), int(data["y_min"][i]), int(data["x_max"][i]), int(data["y_max"][i]))
        if classe is None or x1 <= x0 or y1 <= y0:
            continue
        ocl = float(data["occlusionRatio"][i]) if "occlusionRatio" in data.dtype.names else 0.0
        vis = round(1.0 - min(max(ocl if math.isfinite(ocl) else 0.0, 0.0), 1.0), 4)
        pid = prim_da_instancia(str(paths[i]), classe, raiz_pedestres)
        antes = out.get(pid)
        out[pid] = Instancia(pid, classe, x0, y0, x1, y1, vis) if antes is None else Instancia(
            pid, classe, min(antes.x_min, x0), min(antes.y_min, y0), max(antes.x_max, x1), max(antes.y_max, y1),
            max(antes.visibilidade, vis))
    return list(out.values())


def topico_instancias(config: Mapping[str, Any] | None) -> str:
    """Topico do GT por instancia da configuracao EFETIVA (`sensors.camera.namespace` + `instances.topic` do sim.yaml
    com o perfil aplicado): a UNICA regra, usada pelo escritor (`anotador_instancias.setup_instancias`) e pelos leitores
    (`v2_run_recorder`, `scripts/v2_gt_dinamico_check.py`), para que mudar `instances.topic` nunca deixe o GT publicado
    sem leitor (#104, achado 3 da #93). Sem as chaves = `TOPICO_INSTANCIAS`."""
    cam = ((config or {}).get("sensors") or {}).get("camera") or {}
    ns = str(cam.get("namespace") or CAMERA_NAMESPACE_PADRAO).strip("/")
    nome = str((cam.get("instances") or {}).get("topic") or INSTANCIAS_TOPICO_PADRAO).strip("/")
    return f"/{ns}/{nome}"


def topico_assinado(sobreposto: str | None, do_sim_yaml: str | None) -> str:
    """Topico que o gravador ASSINA de fato: o parametro `-p instances_topic:=` (se nao vazio) vence, depois o do `sim.yaml`
    efetivo (`topico_instancias`), depois `TOPICO_INSTANCIAS`. E este valor, nao o do `sim.yaml`, que o manifest registra
    em `config.topico_instancias` (#107)."""
    return str(sobreposto or "") or str(do_sim_yaml or "") or TOPICO_INSTANCIAS


def instancias_da_mensagem(deteccoes: Iterable[Any]) -> list[dict[str, Any]]:
    """Lado LEITOR do `Detection2DArray` de `/drone/camera/instances`: `msg.detections` (duck-typed: `id`,
    `results[0].hypothesis.class_id`, `bbox.center.position.x/y`, `bbox.size_x/y`) -> lista `instancias` do contrato de
    `status_events` ({prim, classe, bbox}); deteccao sem `results` ou de classe fora do protocolo (`pessoa_estatica`)
    e descartada. Lista vazia = quadro valido sem ninguem visivel. Inverso de `instancias_do_quadro`."""
    out: list[dict[str, Any]] = []
    for d in deteccoes:
        if not d.results:
            continue
        c = d.bbox.center.position
        item = instancia_de_deteccao(d.id, d.results[0].hypothesis.class_id, c.x, c.y, d.bbox.size_x, d.bbox.size_y)
        if item is not None:
            out.append(item)
    return out


def chave_quadro(sec: int, nanosec: int) -> int:
    """Chave de pareamento quadro <-> instancias: o `header.stamp` do `image_raw` em ns (inteiro). O escritor
    (anotador) carimba `/drone/camera/instances` com `carimbo(t_do_quadro)`; o agente (`ros_tools`) publica a chave da
    IMAGEM analisada e o gravador (`pareamento_gt`) casa as instancias por ela, nunca pela "ultima mensagem recebida"."""
    return int(sec) * 1_000_000_000 + int(nanosec)


TOLERANCIA_CHAVE_NS = 2   # o carimbo do anotador pode diferir 1 ns do da imagem (arredondamento do tempo do quadro)


def chaves_candidatas(chave: int) -> tuple[int, ...]:
    """Chaves aceitas no pareamento: a exata primeiro, depois +-1 e +-2 ns. Os quadros distam >= 1 ms, entao a
    tolerancia nunca une dois quadros; ela so absorve o erro de 1 ns de arredondamento medido no Isaac (~4 %)."""
    out = [int(chave)]
    for d in range(1, TOLERANCIA_CHAVE_NS + 1):
        out += [chave - d, chave + d]
    return tuple(out)


def instancia_de_deteccao(prim: str, classe: str, cx: float, cy: float, w: float, h: float) -> dict[str, Any] | None:
    """Uma deteccao do topico (id, classe, centro/tamanho em px) -> item de `instancias` do contrato de
    `status_events` ({prim, classe, bbox [x1, y1, x2, y2]}); None se a classe nao e de PESSOA do protocolo
    (`pessoa_estatica` nao entra: o validador do leitor so aceita vitima/pedestre)."""
    if classe not in INSTANCIAS_CLASSES:
        return None
    return {INSTANCIA_PRIM: prim, INSTANCIA_CLASSE: classe,
            INSTANCIA_BBOX: [cx - w / 2.0, cy - h / 2.0, cx + w / 2.0, cy + h / 2.0]}


def instancias_do_quadro(instancias: Iterable[Instancia]) -> list[dict[str, Any]]:
    """Lado ESCRITOR do contrato `instancias` (status_events): a lista que o leitor classifica por IoU."""
    out = []
    for i in instancias:
        item = instancia_de_deteccao(i.prim, i.classe, *i.centro_tamanho)
        if item is not None:
            out.append(item)
    return out


def deve_publicar(t_sim_s: float, ultimo_s: float | None, hz: float) -> bool:
    """Decimacao por tempo de SIMULACAO: publica se passou ~1/hz desde a ultima (ou se o relogio recuou,
    ex.: stop/play). `hz <= 0` = nunca. Tolerancia de 10 % no intervalo (`TOLERANCIA_PERIODO`): os quadros da
    camera chegam a 64 ms (2 quadros de 32 ms) e um alvo de 15 Hz (66,7 ms) cairia pela metade sem ela."""
    if hz <= 0:
        return False
    if ultimo_s is None or t_sim_s < ultimo_s:
        return True
    return t_sim_s - ultimo_s >= TOLERANCIA_PERIODO / hz - 1e-9


def carimbo(t_sim_s: float) -> tuple[int, int]:
    """Tempo de simulacao (s) -> `(sec, nanosec)` do `builtin_interfaces/Time`, arredondado ao nanossegundo (o
    mesmo valor que o `ROS2CameraHelper` poe no `image_raw` do quadro; a truncagem erra 1 ns em ~1/3 dos quadros)."""
    sec, nano = divmod(round(float(t_sim_s) * 1e9), 1_000_000_000)
    return int(sec), int(nano)


# ------------------------------------------------------------------ render product da camera (#105)
class RenderProductErro(ValueError):
    """O render product do anotador nao e inequivoco ou nao tem a resolucao da camera (a mensagem diz o motivo)."""


def escolher_render_product(candidatos: Iterable[Mapping[str, Any]], camera_prim: str,
                            resolucao_esperada: tuple[int, int], preferido: str | None = None) -> str:
    """Caminho do render product RGB da camera, EXPLICITO (nunca "o primeiro que serve") e na resolucao esperada.

    `candidatos`: um por `UsdRender.Product` do stage, `{"path": str, "cameras": [prim, ...], "resolucao": (w, h) | None}`.
    `preferido`: o caminho que o proprio grafo da camera declara (`<grafo>/RenderProduct.outputs:renderProductPath`);
    com ele, o produto TEM de existir entre os candidatos, apontar para `camera_prim` e ter a resolucao esperada.
    Sem ele, o produto e o UNICO candidato da camera: mais de um e ambiguo (levanta), nenhum tambem. Resolucao
    desconhecida ou diferente de `resolucao_esperada` (`sensors.camera.width/height`) levanta: o anotador publica caixas em
    pixels do quadro, e uma resolucao diferente da do `image_raw` as deixaria em outra escala sem aviso."""
    lista = [dict(c) for c in candidatos]
    da_camera = [c for c in lista if str(camera_prim) in [str(x) for x in (c.get("cameras") or [])]]
    if preferido:
        escolhido = next((c for c in lista if str(c.get("path")) == str(preferido)), None)
        if escolhido is None:
            raise RenderProductErro(f"render product {preferido} declarado pelo grafo da camera nao existe no stage")
        if escolhido not in da_camera:
            raise RenderProductErro(f"render product {preferido} nao aponta para a camera {camera_prim} "
                                    f"(cameras: {escolhido.get('cameras')})")
    else:
        if not da_camera:
            raise RenderProductErro(f"nenhum render product para a camera {camera_prim}")
        if len(da_camera) > 1:
            raise RenderProductErro(f"{len(da_camera)} render products para a camera {camera_prim} "
                                    f"({[c.get('path') for c in da_camera]}): ambiguo, o grafo nao declarou qual")
        escolhido = da_camera[0]
    res = escolhido.get("resolucao")
    esperada = (int(resolucao_esperada[0]), int(resolucao_esperada[1]))
    if res is None or len(res) != 2:
        raise RenderProductErro(f"resolucao do render product {escolhido.get('path')} desconhecida (esperada {esperada})")
    if (int(res[0]), int(res[1])) != esperada:
        raise RenderProductErro(f"render product {escolhido.get('path')} com resolucao {int(res[0])}x{int(res[1])}, "
                                f"esperada {esperada[0]}x{esperada[1]} (sensors.camera)")
    return str(escolhido["path"])


# ------------------------------------------------------------------ /people/poses
def montar_poses(t_sim_s: float, pedestres: Iterable[dict[str, Any]]) -> str:
    """JSON de `/people/poses`: `{"t_sim_s": ..., "pedestres": [{"prim", "x", "y", "z", ["v"]}, ...]}`.
    Coordenadas no frame do mundo do Isaac (= frame local do PX4 com o drone na origem), em metros."""
    lista = []
    for p in pedestres:
        item = {"prim": str(p["prim"]), "x": round(float(p["x"]), 3), "y": round(float(p["y"]), 3),
                "z": round(float(p["z"]), 3)}
        v = p.get("v")
        if v is not None and math.isfinite(float(v)):
            item["v"] = round(float(v), 3)
        lista.append(item)
    return json.dumps({"t_sim_s": round(float(t_sim_s), 3), "pedestres": lista}, ensure_ascii=False,
                      separators=(",", ":"))


def ler_poses(texto: str) -> tuple[float, list[dict[str, Any]]]:
    """Inverso de `montar_poses`: `(t_sim_s, pedestres)`. Chave ausente ou nao numerica = FormatoCenaErro."""
    try:
        obj = json.loads(texto)
    except json.JSONDecodeError as exc:
        raise FormatoCenaErro(f"/people/poses: JSON invalido ({exc})") from exc
    if not isinstance(obj, dict) or any(k not in obj for k in POSES_CHAVES):
        raise FormatoCenaErro(f"/people/poses: faltam chaves {POSES_CHAVES} (veio {sorted(obj) if isinstance(obj, dict) else type(obj).__name__})")
    ped: list[dict[str, Any]] = []
    for i, p in enumerate(obj["pedestres"]):
        faltam = [k for k in POSE_PEDESTRE_CHAVES if not isinstance(p, dict) or k not in p]
        if faltam:
            raise FormatoCenaErro(f"/people/poses: pedestres[{i}] sem {faltam}")
        try:
            ped.append({"prim": str(p["prim"]), "x": float(p["x"]), "y": float(p["y"]), "z": float(p["z"])})
        except (TypeError, ValueError) as exc:
            raise FormatoCenaErro(f"/people/poses: pedestres[{i}] com coordenada nao numerica ({exc})") from exc
    try:
        return float(obj["t_sim_s"]), ped
    except (TypeError, ValueError) as exc:
        raise FormatoCenaErro(f"/people/poses: t_sim_s nao numerico ({obj['t_sim_s']!r})") from exc


def ordenar_por_prim(leituras: Sequence[dict[str, Any]]) -> list[dict[str, Any]]:
    """Ordem estavel (por caminho): o CSV de pedestres sai com a mesma ordem em toda amostra."""
    return sorted(leituras, key=lambda p: str(p["prim"]))
