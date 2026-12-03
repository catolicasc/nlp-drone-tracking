"""Proveniencia do ground truth (pessoas reais) — puro, so stdlib.

Usado pelos DOIS processos: o app Isaac (escritor, `apps/isaac_app/standalone/main.py`,
importa este modulo pelo caminho do repositorio) e o `v2_run_recorder` (leitor, WSL).
Assim ambos resolvem a mesma configuracao: cenario, seed efetiva e diretorio.

Contrato (issue #32, achados C1/C3 do parecer Codex):
  * arquivo `ground_truth_<cenario>_<seed>.json` (cenario = `world.terrain` ou `plano`),
    escrito de forma atomica (tmp + rename);
  * o app grava um marcador `completo=false` no INICIO do boot e o snapshot final no
    fim: um arquivo de boot anterior nunca sobrevive a um boot novo com a mesma
    configuracao, e um boot que falhou no meio fica marcado como incompleto;
  * o snapshot traz `session_id`, `terrain`, `seed` (efetiva) e as posicoes dos
    prims efetivamente criados; `spawn.incompleto` + `spawn.diagnostico` registram
    vitimas/pessoas pedidas e nao criadas;
  * o recorder valida seed/terreno/completude em `started` e recusa o que nao bater;
  * (issue #47, achado 1 do Codex na #41) a SESSAO CORRENTE e publicada em
    `sessao_atual.json` (mesmo diretorio do GT) no primeiro instante do processo do Isaac,
    ANTES do bootstrap do IRA e do `_setup_world`: `completo=false` ate o GT final ser gravado.
    O recorder exige GT completo DESSA sessao; sessao pendente, ausente ou GT de outro boot
    (inclusive a copia da campanha) = GT indisponivel (run invalida);
  * (issue #47, achado 3) IRA indisponivel em cenario que o exige = `spawn.degradado=true`
    (pessoas estaticas substitutas, classe `pedestre_substituto`); no cenario B o GT e recusado;
  * (issue #47, achado 4) o app grava pedestres IRA PEDIDOS e EFETIVOS (compostos no stage);
  * (issue #49, achado 5) o GT grava as seeds EFETIVAS (vitimas, plano de pedestres, IRA, estaticas)
    e um `cena_hash` (sha256 do bloco `people` do sim.yaml + heightmap, em JSON canonico): o
    recorder recalcula o hash e recusa o GT de outra cena mesmo com a mesma seed. `people.seed`
    e obrigatoria no cenario B (sem ela o IRA sorteia pelo relogio: erro de configuracao).
"""

from __future__ import annotations

import hashlib
import json
import logging
import os
import re
import uuid
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Mapping

_LOG = logging.getLogger(__name__)

SCHEMA_GT = 2
SEED_PADRAO_VITIMAS = 7  # o RNG de vitimas usa `victims.seed` com este default (main.py)
SESSAO_ARQUIVO = "sessao_atual.json"
CLASSE_VITIMA = "vitima"
CLASSE_ESTATICA = "pessoa_estatica"
CLASSE_SUBSTITUTO = "pedestre_substituto"


# ----------------------------------------------------------------- configuracao
def cenario_id(terrain: str | None) -> str:
    """`world.terrain` vazio = chao plano (cenario A)."""
    t = (terrain or "").strip()
    return re.sub(r"[^A-Za-z0-9_.-]", "_", t) if t else "plano"


def vitimas_configuradas(people_cfg: dict[str, Any] | None) -> bool:
    """True quando o app tentara gerar vitimas estaticas (mesma regra de `_setup_victims`)."""
    vic = (people_cfg or {}).get("victims") or {}
    try:
        count = int(vic.get("count", 0) or 0)
    except (TypeError, ValueError):
        return False
    zones = [z for z in (vic.get("zones") or []) if isinstance(z, dict) and z.get("x") and z.get("y")]
    return count > 0 and bool(zones)


def seed_vitimas(victims_cfg: dict[str, Any] | None) -> int:
    """UNICA resolucao de `people.victims.seed`: ausente OU nula (`seed: null`) = `SEED_PADRAO_VITIMAS`.
    O planejador de vitimas (`scenario_people.plan_victims`) e o GT usam esta funcao (issue #54, item 5)."""
    v = (victims_cfg or {}).get("seed")
    return SEED_PADRAO_VITIMAS if v is None else int(v)


def seed_pedestres_plano(people_cfg: dict[str, Any] | None) -> int:
    """UNICA resolucao da seed do PLANO de pedestres (`people.seed`; nula = `SEED_PADRAO_VITIMAS`, como o
    planejador `plan_pedestrians`)."""
    v = (people_cfg or {}).get("seed")
    return SEED_PADRAO_VITIMAS if v is None else int(v)


def seed_efetiva(people_cfg: dict[str, Any] | None) -> tuple[int | None, str]:
    """Seed que de fato alimenta o RNG das pessoas reais e a origem dela.

    Com vitimas configuradas vale `people.victims.seed` (default 7, como no RNG de
    `_setup_victims`); senao vale `people.seed` (pessoas estaticas do plano). Sem
    nenhuma, `None`: as posicoes nao sao reproduziveis.
    """
    cfg = people_cfg or {}
    if vitimas_configuradas(cfg):
        vic = cfg.get("victims") or {}
        if vic.get("seed") is None:
            return seed_vitimas(vic), "victims.seed(default)"
        return seed_vitimas(vic), "victims.seed"
    if cfg.get("seed") is not None:
        return int(cfg["seed"]), "people.seed"
    return None, "sem_seed"


def seeds_efetivas(people_cfg: dict[str, Any] | None) -> dict[str, Any]:
    """Todas as seeds que alimentam a cena (issue #49): `vitimas` (victims.seed, default 7), `pedestres_plano`
    (people.seed, default 7 do planejador, so com `animated`), `ira` (a seed entregue ao IRA = people.seed
    mascarada em 32 bits; `None` = o IRA sorteia pelo relogio, irreprodutivel), `estaticas` (people.seed do
    spawn estatico, so sem `animated`) e `people_seed_configurada` (o valor cru do YAML)."""
    cfg = people_cfg or {}
    animated = bool(cfg.get("animated", False))
    raw = cfg.get("seed")
    raw = int(raw) if raw is not None else None
    vic = cfg.get("victims") or {}
    return {
        "vitimas": seed_vitimas(vic) if vitimas_configuradas(cfg) else None,
        "pedestres_plano": seed_pedestres_plano(cfg) if animated else None,
        "ira": (raw & 0xFFFFFFFF) if (animated and raw is not None) else None,
        "estaticas": raw if not animated else None,
        "people_seed_configurada": raw,
    }


def erro_de_configuracao(people_cfg: dict[str, Any] | None, world_cfg: dict[str, Any] | None) -> str:
    """Motivo (nao vazio) pelo qual a configuracao nao serve a uma campanha; "" se serve. No cenario B
    `people.seed` e OBRIGATORIA: sem ela o IRA escolhe a seed pelo relogio e o GT nao identifica a cena."""
    if eh_cenario_b((world_cfg or {}).get("terrain")) and (people_cfg or {}).get("seed") is None:
        return ("people.seed ausente no cenario B (world.terrain configurado): o IRA sortearia a seed pelo relogio "
                "e a cena nao seria reproduzivel; defina people.seed no sim.yaml")
    return ""


def cena_hash(people_cfg: dict[str, Any] | None, heightmap: dict[str, Any] | None,
              perfil: dict[str, Any] | None = None) -> str:
    """sha256 da CENA: bloco `people` do sim.yaml + heightmap, em JSON canonico (chaves ordenadas, sem
    espacos), independente de comentarios/EOL dos arquivos. Escritor (Isaac) e leitor (recorder) calculam
    igual; mesma seed com cena diferente muda o hash e o GT e recusado. `perfil` (issue #93) = `perfil_cena`
    do sim.yaml efetivo (nome do perfil + raio de voo): so entra no corpo quando nao for None, entao o hash do
    perfil padrao `c01` continua IDENTICO ao das runs ja gravadas."""
    corpo_dict: dict[str, Any] = {"people": people_cfg or {}, "heightmap": heightmap}
    if perfil:
        corpo_dict["perfil"] = perfil
    corpo = json.dumps(corpo_dict, sort_keys=True, separators=(",", ":"), ensure_ascii=True, default=str)
    return hashlib.sha256(corpo.encode("utf-8")).hexdigest()


# ------------------------------------------------------------------ perfis do cenario (issue #93)
PERFIL_PADRAO = "c01"
RAIO_VOO_PADRAO_M = 15.0   # = `max_radius_m` padrao do agente (envelope de voo do protocolo c01)


def _mesclar(base: Any, extra: Any) -> Any:
    """Mescla profunda: dict com dict mescla chave a chave; qualquer outro tipo (lista, escalar) SUBSTITUI."""
    if isinstance(base, dict) and isinstance(extra, dict):
        out = dict(base)
        for k, v in extra.items():
            out[k] = _mesclar(base[k], v) if k in base else v
        return out
    return extra


def aplicar_perfil(cfg: Mapping[str, Any] | None) -> dict[str, Any]:
    """sim.yaml EFETIVO: `scenario.profile` (padrao `c01`) escolhe `profiles.<nome>`, mesclado por cima do
    arquivo. Perfil `c01` = o proprio arquivo (sem `profiles`). Perfil desconhecido e erro de configuracao
    (ValueError), nunca queda silenciosa para o `c01`. Escritor (Isaac), leitor (recorder) e scripts
    (`scripts/lib/simcfg.py`) leem a MESMA cena por esta funcao; o resultado leva `scenario.profile`."""
    base = {k: v for k, v in dict(cfg or {}).items() if k != "profiles"}
    perfis = (cfg or {}).get("profiles") or {}
    scen = dict(base.get("scenario") or {})
    nome = str(scen.get("profile") or PERFIL_PADRAO)
    if nome != PERFIL_PADRAO:
        if nome not in perfis:
            raise ValueError(f"scenario.profile={nome!r} sem bloco profiles.{nome} no sim.yaml "
                             f"(perfis: {sorted(perfis) or 'nenhum'})")
        base = _mesclar(base, perfis[nome])
    scen = dict(base.get("scenario") or {})
    scen["profile"] = nome
    base["scenario"] = scen
    return base


def raio_voo_m(cfg: Mapping[str, Any] | None) -> float:
    """Raio de voo (m) do cenario efetivo: `scenario.flight_radius_m` (padrao 15, o `max_radius_m` do agente)."""
    v = ((cfg or {}).get("scenario") or {}).get("flight_radius_m")
    return RAIO_VOO_PADRAO_M if v is None else float(v)


def perfil_cena(cfg: Mapping[str, Any] | None) -> dict[str, Any] | None:
    """Corpo do `perfil` do `cena_hash`: None no `c01` com o raio padrao (hash inalterado); no resto, nome + raio."""
    nome = str(((cfg or {}).get("scenario") or {}).get("profile") or PERFIL_PADRAO)
    raio = raio_voo_m(cfg)
    if nome == PERFIL_PADRAO and raio == RAIO_VOO_PADRAO_M:
        return None
    return {"nome": nome, "raio_voo_m": raio}


def caminho_heightmap(project_root: Path, terrain: str | None) -> Path | None:
    t = (terrain or "").strip()
    if not t:
        return None
    return Path(project_root) / "apps" / "isaac_app" / "standalone" / "assets" / "terrains" / t / "heightmap.json"


def carregar_heightmap(project_root: Path, terrain: str | None) -> dict[str, Any] | None:
    """heightmap.json do terreno como dict (None sem terreno/arquivo/JSON valido)."""
    p = caminho_heightmap(project_root, terrain)
    if p is None or not p.is_file():
        return None
    try:
        hm = json.loads(p.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return None
    return hm if isinstance(hm, dict) else None


def resolver_dir(env_dir: str | None, cfg_dir: str | None, project_root: Path) -> Path:
    """Diretorio do ground truth: env (`ENV_GT_DIR`) > world.ground_truth_dir > runs/ground_truth."""
    root = Path(project_root)
    for valor in (env_dir, cfg_dir):
        v = (valor or "").strip()
        if v:
            p = Path(v)
            return p if p.is_absolute() else root / p
    return root / "runs" / "ground_truth"


def nome_arquivo(terrain: str | None, seed: int | None) -> str:
    return f"ground_truth_{cenario_id(terrain)}_{seed if seed is not None else 'semseed'}.json"


def caminho_gt(env_dir: str | None, cfg_dir: str | None, project_root: Path, terrain: str | None, seed: int | None) -> Path:
    return resolver_dir(env_dir, cfg_dir, project_root) / nome_arquivo(terrain, seed)


def caminho_sessao(env_dir: str | None, cfg_dir: str | None, project_root: Path) -> Path:
    """`sessao_atual.json`: no MESMO diretorio dos snapshots (env > sim.yaml > runs/ground_truth)."""
    return resolver_dir(env_dir, cfg_dir, project_root) / SESSAO_ARQUIVO


# Politica "ativa" do GT: env > sim.yaml > runs/ground_truth, em UM lugar. Escritor (`main.py` do Isaac) e leitor
# (`v2_run_recorder`) chamam estas tres funcoes; ninguem mais le a variavel de ambiente.
ENV_GT_DIR = "V2_GROUND_TRUTH_DIR"


def dir_gt_ativo(cfg_dir: str | None, project_root: Path, *, environ: Mapping[str, str] = os.environ) -> Path:
    """Diretorio do GT da sessao ativa; le `ENV_GT_DIR` de `environ` (injetavel no teste)."""
    return resolver_dir(environ.get(ENV_GT_DIR), cfg_dir, project_root)


def caminho_sessao_ativa(cfg_dir: str | None, project_root: Path, *, environ: Mapping[str, str] = os.environ) -> Path:
    """`sessao_atual.json` CANONICO da sessao ativa (`dir_gt_ativo`).

    Um `ground_truth` explicito so escolhe o snapshot candidato e NUNCA entra aqui, senao um par antigo
    (marcador + snapshot) ao lado dele valeria com o marcador canonico pendente (#54)."""
    return dir_gt_ativo(cfg_dir, project_root, environ=environ) / SESSAO_ARQUIVO


def caminho_gt_ativo(cfg_dir: str | None, project_root: Path, terrain: str | None, seed: int | None, *,
                     environ: Mapping[str, str] = os.environ) -> Path:
    """Snapshot do GT da sessao ativa (`dir_gt_ativo` + nome por cenario e seed)."""
    return dir_gt_ativo(cfg_dir, project_root, environ=environ) / nome_arquivo(terrain, seed)


def eh_cenario_b(terrain: str | None) -> bool:
    """Cenario B = terreno configurado (`world.terrain`); A = chao plano."""
    return cenario_id(terrain) != "plano"


# ----------------------------------------------------------------- sessao corrente
def publicar_sessao(path: Path, session_id: str, *, completo: bool, iniciado_em: float | None = None,
                    pid: int | None = None) -> dict[str, Any]:
    """Grava (atomico) o marcador da sessao ativa do Isaac. `completo=false` ate o GT final existir."""
    agora = datetime.now(timezone.utc)
    payload = {
        "schema": SCHEMA_GT,
        "session_id": str(session_id),
        "completo": bool(completo),
        "pid": int(pid if pid is not None else os.getpid()),
        "iniciado_em_epoch": round(float(iniciado_em if iniciado_em is not None else agora.timestamp()), 3),
        "atualizado_em": agora.astimezone().isoformat(timespec="seconds"),
    }
    escrever_atomico(path, payload)
    return payload


def invalidar_sessao(path: Path) -> bool:
    """Remove o marcador da sessao anterior (falha ao publicar a nova). True se nao ficou nenhum."""
    try:
        Path(path).unlink(missing_ok=True)
    except OSError:
        return not Path(path).exists()
    return True


def publicar_sessao_ou_invalidar(path: Path, session_id: str, *, completo: bool, iniciado_em: float | None = None,
                                 pid: int | None = None) -> tuple[bool, str]:
    """Publica a sessao; se a escrita falhar, remove o marcador do boot anterior para que o recorder
    nao confie nele. Retorna (publicada, aviso); `aviso` fica vazio quando tudo deu certo."""
    try:
        publicar_sessao(path, session_id, completo=completo, iniciado_em=iniciado_em, pid=pid)
        return True, ""
    except Exception as exc:  # noqa: BLE001 - nao derruba o simulador; o recorder passa a recusar
        removido = invalidar_sessao(path)
        resto = "" if removido else " (e o marcador antigo NAO pode ser removido: confira o diretorio do ground truth)"
        return False, f"falha ao publicar {Path(path).name} ({exc!r}); GT indisponivel para o recorder{resto}"


class SessaoGtErro(RuntimeError):
    """O marcador da sessao nao pode ser publicado/invalidado: nao ha GT "antigo aceitavel" (issue #54, item 1)."""


def publicar_sessao_obrigatoria(path: Path, session_id: str, *, completo: bool, iniciado_em: float | None = None,
                                pid: int | None = None) -> None:
    """Como `publicar_sessao_ou_invalidar`, mas a falha e FATAL: levanta `SessaoGtErro` com mensagem clara. O app
    Isaac aborta o boot em vez de seguir com um marcador/GT de boot anterior que o recorder aceitaria."""
    ok, aviso = publicar_sessao_ou_invalidar(path, session_id, completo=completo, iniciado_em=iniciado_em, pid=pid)
    if not ok:
        raise SessaoGtErro(f"{aviso}. O boot do Isaac foi abortado: sem o marcador {SESSAO_ARQUIVO} o recorder nao "
                           f"distingue o GT deste boot do de um boot anterior.")


def ler_sessao(path: Path | None) -> tuple[dict[str, Any] | None, str]:
    """(sessao, problema): `problema` nao vazio quando o marcador nao existe, esta ilegivel ou incompleto."""
    if path is None or not Path(path).is_file():
        return None, f"sessao atual do Isaac nao publicada ({SESSAO_ARQUIVO} ausente em {path})"
    try:
        sessao = json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        return None, f"{SESSAO_ARQUIVO} ilegivel ({exc})"
    if not isinstance(sessao, dict) or not sessao.get("session_id"):
        return None, f"{SESSAO_ARQUIVO} sem session_id"
    if not sessao.get("completo"):
        return sessao, "boot do Isaac em andamento ou interrompido (sessao atual com completo=false)"
    return sessao, ""


# ----------------------------------------------------------------- escritor
def nova_sessao() -> str:
    return uuid.uuid4().hex


def _pessoas(prefixo: str, posicoes: list[Any], classe: str = "") -> list[dict[str, Any]]:
    """Registros do GT. Item = tupla (x, y, z) (numerada por ordem, legado) ou dict `{prim, x, y, z, ...}`
    com o caminho REAL do prim e a posicao no mundo lida do stage (spawn parcial preserva os indices)."""
    out: list[dict[str, Any]] = []
    for i, item in enumerate(posicoes, start=1):
        if isinstance(item, dict):
            rec = {**item, "prim": str(item["prim"])}
            for k in ("x", "y", "z"):
                rec[k] = round(float(item[k]), 6)   # 1 micrometro: o criterio de 15 m nao pode nascer de uma posicao arredondada
            if isinstance(item.get("plano"), (list, tuple)):
                rec["plano"] = [round(float(c), 6) for c in item["plano"]]
            out.append(rec)
        else:
            x, y, z = item
            out.append({"prim": f"{prefixo}{i}", "x": round(x, 6), "y": round(y, 6), "z": round(z, 6)})
    if classe:
        for rec in out:
            rec["classe"] = classe
    return out


def montar_payload(
    *,
    people_cfg: dict[str, Any] | None,
    world_cfg: dict[str, Any] | None,
    drone_spawn: list[float] | None,
    session_id: str,
    vitimas: list[tuple[float, float, float]],
    pessoas_estaticas: list[tuple[float, float, float]],
    vitimas_pedidas: int | None = None,
    pessoas_pedidas: int | None = None,
    ira_carregado: bool = False,
    pedestres_pedidos: int | None = None,
    pedestres_efetivos: int | None = None,
    falhas_spawn: list[str] | None = None,
    drone_configurado: list[float] | None = None,
    cena_hash: str | None = None,
    completo: bool,
    agora: datetime | None = None,
) -> dict[str, Any]:
    """Snapshot do ground truth. `vitimas`/`pessoas_estaticas` = so prims efetivamente criados.

    `vitimas`/`pessoas_estaticas`: tuplas (x, y, z) ou dicts `{prim, x, y, z, ...}` (caminho real e
    posicao no mundo lidos do stage; so as COMPOSTAS, issue #48). `falhas_spawn`: uma linha por prim
    pedido que nao compos geometria (vai para `spawn.diagnostico`). `drone_spawn` = posicao EFETIVA
    aplicada; `drone_configurado` = `drones[0].position` do sim.yaml.
    `pedestres_pedidos`/`pedestres_efetivos`: personagens IRA pedidos e COMPOSTOS no stage (issue
    #47); sem eles (chamadores antigos) vale `people.count` quando o IRA carregou. No fallback o censo medido e
    preservado (issue #54, item 4). Se `people.animated`
    e o IRA nao carregou, as pessoas estaticas sao SUBSTITUTAS (`spawn.degradado=true`, classe
    `pedestre_substituto`) e nao representam a condicao pedida.
    """
    people = people_cfg or {}
    world = world_cfg or {}
    seed, origem = seed_efetiva(people)
    vic = people.get("victims") or {}
    v_pedidas = int(vitimas_pedidas) if vitimas_pedidas is not None else (
        int(vic.get("count", 0) or 0) if vitimas_configuradas(people) else 0
    )
    p_pedidas = int(pessoas_pedidas) if pessoas_pedidas is not None else 0
    ira_esperado = bool(people.get("animated", False))
    degradado = bool(ira_esperado and not ira_carregado)
    motivo_degradado = (
        "people.animated=true mas o IRA nao carregou os pedestres (pessoas estaticas substitutas, "
        "classe pedestre_substituto)" if degradado else ""
    )
    # Censo PRESERVADO tambem no fallback (issue #54, item 4): pedidos e efetivos do IRA aparecem como foram
    # medidos (ex.: 10 pedidos, 0 compostos), `incompleto` fica verdadeiro e o `degradado` segue separado.
    if pedestres_pedidos is not None:
        ped_ped = int(pedestres_pedidos)
        ped_efe = int(pedestres_efetivos) if pedestres_efetivos is not None else (ped_ped if ira_carregado else 0)
    elif ira_carregado:
        ped_ped = int(people.get("count", 0) or 0)
        ped_efe = int(pedestres_efetivos) if pedestres_efetivos is not None else ped_ped
    else:
        ped_ped = ped_efe = 0
    diag: list[str] = []
    if len(vitimas) < v_pedidas:
        diag.append(f"vitimas: {len(vitimas)} criadas de {v_pedidas} pedidas")
    if len(pessoas_estaticas) < p_pedidas:
        diag.append(f"pessoas_estaticas: {len(pessoas_estaticas)} criadas de {p_pedidas} pedidas")
    diag.extend(f"falha de composicao: {linha}" for linha in (falhas_spawn or []))
    if ped_efe < ped_ped:
        diag.append(f"pedestres_ira: {ped_efe} compostos de {ped_ped} pedidos")
    if degradado:
        diag.append(f"degradado: {motivo_degradado}")
    if seed is None:
        diag.append("sem seed (people.seed ausente): posicoes nao reproduziveis")
    erro_cfg = erro_de_configuracao(people, world)
    if erro_cfg:
        diag.append(f"configuracao: {erro_cfg}")
    if not completo:
        diag.append("boot em andamento ou interrompido antes do fim do spawn")
    agora = agora or datetime.now(timezone.utc)
    return {
        "schema": SCHEMA_GT,
        "session_id": session_id,
        "completo": bool(completo),
        "gerado_em": agora.astimezone().isoformat(timespec="seconds"),
        "gerado_em_epoch": round(agora.timestamp(), 3),
        "terrain": str(world.get("terrain", "") or ""),
        "cenario": cenario_id(world.get("terrain")),
        "seed": seed,
        "seed_origem": origem,
        "seeds": seeds_efetivas(people),
        "cena_hash": cena_hash,
        "frame": "mundo do Isaac (= frame local do PX4 com o drone na origem)",
        "victims": _pessoas("/World/Victims/victim_", vitimas, CLASSE_VITIMA),
        "people_static": _pessoas(
            "/World/People/person_", pessoas_estaticas, CLASSE_SUBSTITUTO if degradado else CLASSE_ESTATICA
        ),
        # IRA nao publica posicoes: so a contagem de agentes realmente COMPOSTOS no stage.
        "people_animated_count": ped_efe,
        "spawn": {
            "vitimas_pedidas": v_pedidas,
            "vitimas_criadas": len(vitimas),
            "pessoas_estaticas_pedidas": p_pedidas,
            "pessoas_estaticas_criadas": len(pessoas_estaticas),
            "pedestres_pedidos": ped_ped,
            "pedestres_efetivos": ped_efe,
            "incompleto": bool(len(vitimas) < v_pedidas or len(pessoas_estaticas) < p_pedidas or ped_efe < ped_ped),
            "degradado": degradado,
            "degradado_motivo": motivo_degradado,
            "diagnostico": diag,
        },
        "drone_spawn": list(drone_spawn or [0.0, 0.0, 0.0]),
        "drone_spawn_configurado": list(drone_configurado) if drone_configurado is not None else None,
    }


def escrever_atomico(path: Path, payload: dict[str, Any]) -> Path:
    """Escreve em arquivo temporario do mesmo diretorio e renomeia (leitor nunca ve JSON parcial)."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(f".{path.name}.{os.getpid()}.tmp")
    try:
        tmp.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
        os.replace(tmp, path)
    finally:
        if tmp.exists():
            try:
                tmp.unlink()
            except OSError as exc:  # limpeza best-effort do temporario; o GT ja foi (ou nao) gravado
                _LOG.debug("nao removi o temporario %s: %s", tmp, exc)
    return path


# ----------------------------------------------------------------- leitor
# Todo texto de `problema_de_spawn` comeca por este prefixo; `run_manifest` o usa para reconhecer o motivo como recalculavel.
# Os diagnosticos do spawn se juntam por ", " (nunca "; ", que e o `SEPARADOR_MOTIVOS` do manifest partido pelos leitores).
PREFIXO_PROBLEMA_SPAWN = "spawn "


def problema_de_spawn(gt: Any) -> str:
    """Motivo pelo qual o SPAWN do GT nao serve a pontuacao ("" se serve): incompleto ou degradado em B.

    Usado pelo leitor (`validar`) e pelo `run_manifest` (defesa em profundidade: um GT que passou
    pelo leitor por outro caminho continua sendo recusado na pontuacao).
    """
    if not isinstance(gt, dict):
        return ""
    spawn = gt.get("spawn") or {}
    if spawn.get("incompleto"):
        return f"{PREFIXO_PROBLEMA_SPAWN}incompleto: " + ", ".join(spawn.get("diagnostico") or ["pessoas pedidas nao criadas"])
    if spawn.get("degradado") and eh_cenario_b(gt.get("terrain")):
        return f"{PREFIXO_PROBLEMA_SPAWN}degradado no cenario B: " + str(spawn.get("degradado_motivo") or "IRA indisponivel")
    return ""


def pessoas_alvo(gt: dict[str, Any] | None) -> list[tuple[float, float, float]]:
    """Posicoes (x, y, z) que PONTUAM: no cenario B (terreno configurado) so `victims`; no A (plano)
    `victims` + `people_static`. Pessoas `pedestre_substituto` (fallback do IRA) nunca pontuam em B."""
    if not gt:
        return []
    chaves = ("victims",) if eh_cenario_b(gt.get("terrain")) else ("victims", "people_static")
    out: list[tuple[float, float, float]] = []
    for chave in chaves:
        for p in gt.get(chave) or []:
            try:
                out.append((float(p["x"]), float(p["y"]), float(p.get("z", 0.0))))
            except (KeyError, TypeError, ValueError):
                continue
    return out


def pedestres_spawn(gt: dict[str, Any] | None) -> list[tuple[float, float, float]]:
    """Posicoes (x, y, z) de SPAWN dos pedestres IRA (`pedestrians_spawn`). Pedestres andam: so a posicao
    inicial e gravada, logo e informativa (re-pontuacao por projecao, #84), nunca alvo."""
    out: list[tuple[float, float, float]] = []
    for p in (gt or {}).get("pedestrians_spawn") or []:
        try:
            out.append((float(p["x"]), float(p["y"]), float(p.get("z", 0.0))))
        except (KeyError, TypeError, ValueError):
            continue
    return out


def validar(gt: Any, *, seed: int, terrain: str | None, sessao: dict[str, Any] | None,
            cena_hash: str | None) -> str:
    """Motivo (string nao vazia) pelo qual o ground truth NAO serve a esta execucao; "" se serve.

    `sessao` = marcador `sessao_atual.json` ja lido (obrigatorio): o GT precisa ser da sessao ATIVA e
    completa do Isaac; um snapshot de outro boot (mesma seed/terreno) nunca serve. `cena_hash` = o que o
    recorder calcula do SEU sim.yaml + heightmap (obrigatorio; `None` = cena nao verificavel = recusa): o GT
    precisa ter sido gerado pela mesma cena (issue #49).
    """
    if not isinstance(gt, dict):
        return "ground truth nao e um objeto JSON"
    if not isinstance(sessao, dict) or not sessao.get("session_id"):
        return "sessao atual do Isaac nao publicada (sem sessao_atual.json valido)"
    if not sessao.get("completo"):
        return "boot do Isaac em andamento ou interrompido (sessao atual com completo=false)"
    if int(gt.get("schema", 0) or 0) < SCHEMA_GT or not gt.get("session_id"):
        return "ground truth legado, sem session_id (regrave subindo o Isaac com este commit)"
    if str(gt["session_id"]) != str(sessao["session_id"]):
        return (f"ground truth de outra sessao ({str(gt['session_id'])[:8]}) diferente da sessao ativa "
                f"do Isaac ({str(sessao['session_id'])[:8]}): snapshot de boot anterior")
    if not gt.get("completo"):
        return "ground truth incompleto (boot do Isaac em andamento ou interrompido)"
    if gt.get("seed") is None:
        return "ground truth sem seed (defina people.seed ou people.victims.seed no sim.yaml)"
    if int(gt["seed"]) != int(seed):
        return f"seed do ground truth ({gt['seed']}) difere da execucao ({seed})"
    if cenario_id(gt.get("terrain")) != cenario_id(terrain):
        return f"terreno do ground truth ({gt.get('terrain') or 'plano'}) difere do sim.yaml ({terrain or 'plano'})"
    if cena_hash is None:
        return "cena nao verificavel (sim.yaml/heightmap do recorder ilegiveis para calcular o cena_hash)"
    if not gt.get("cena_hash"):
        return "ground truth sem cena_hash (regrave subindo o Isaac com este commit)"
    if str(gt["cena_hash"]) != str(cena_hash):
        return ("cena do ground truth difere da do recorder (cena_hash: bloco people do sim.yaml ou heightmap "
                "mudou; mesma seed com cena diferente nao serve)")
    if eh_cenario_b(gt.get("terrain")) and (gt.get("seeds") or {}).get("people_seed_configurada") is None:
        return "ground truth do cenario B sem people.seed (o IRA sorteou a seed pelo relogio)"
    return problema_de_spawn(gt)


def carregar(
    candidatos: list[Path], *, seed: int, terrain: str | None, sessao_path: Path | None,
    cena_hash: str | None,
) -> tuple[dict[str, Any] | None, Path | None, str]:
    """Primeiro candidato LEGIVEL e VALIDO da sessao ATIVA. Retorna (gt, caminho, problema).

    `sessao_path` = `sessao_atual.json` (publicado pelo Isaac no inicio do processo). Sessao ausente,
    ilegivel ou pendente (`completo=false`) = GT indisponivel, sem olhar os candidatos. Em falha,
    `problema` junta o motivo de cada candidato; nunca cai em arquivo de outra seed/terreno/sessao.
    """
    sessao, prob_sessao = ler_sessao(sessao_path)
    if prob_sessao:
        return None, None, prob_sessao
    motivos: list[str] = []
    for p in candidatos:
        p = Path(p)
        if not p.is_file():
            continue
        try:
            gt = json.loads(p.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError) as exc:
            motivos.append(f"{p.name}: ilegivel ({exc})")
            continue
        motivo = validar(gt, seed=seed, terrain=terrain, sessao=sessao, cena_hash=cena_hash)
        if not motivo:
            return gt, p, ""
        motivos.append(f"{p.name}: {motivo}")
    if not motivos:
        alvo = ", ".join(str(p) for p in candidatos) or "(sem caminhos)"
        return None, None, f"ground truth nao encontrado em {alvo}"
    return None, None, " | ".join(motivos)


def proveniencia(gt: dict[str, Any] | None, path: Path | None) -> dict[str, Any]:
    """Resumo do ground truth para o manifest (`config.ground_truth`)."""
    if not gt:
        return {"arquivo": str(path) if path else "", "session_id": "", "seed": None, "terrain": "", "gerado_em": ""}
    return {
        "arquivo": str(path) if path else "",
        "session_id": str(gt.get("session_id", "")),
        "seed": gt.get("seed"),
        "seed_origem": gt.get("seed_origem", ""),
        "seeds": gt.get("seeds"),
        "cena_hash": gt.get("cena_hash", ""),
        "terrain": str(gt.get("terrain", "")),
        "gerado_em": str(gt.get("gerado_em", "")),
    }
