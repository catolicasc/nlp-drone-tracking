"""Guard determinístico de arquitetura do tracking (issue #57 do repo pai).

Verifica por AST, sem importar os módulos (não precisa de ROS, Isaac ou YOLO),
as regras de `.zcode/skills/_shared/regras-arquitetura.md`:

  R1  núcleo puro de `v2_vlm_drone` não importa rclpy/ROS msgs/omni/pxr/isaacsim/cv2/ultralytics
      no nível do módulo (pode importar dentro de função, com motivo em comentário);
  R2  `apps/isaac_app` não importa `v2_vlm_drone`; `v2_vlm_drone` não importa `apps` nem `scripts`;
  R3  módulos puros do app Isaac (plano/config/tempo) não importam omni/pxr/isaacsim/carb no nível do módulo;
  R4  nós ROS 2 e tools não usam `print` (logger do nó); `print` só em scripts/apps/CLI;
  R5  funções ≤ MAX_LINHAS_FUNCAO linhas e módulos ≤ MAX_LINHAS_MODULO linhas (coesão);
  R6  sem `except:` nu e sem `except Exception: pass` (falha silenciosa é vetada na V2);
  R7  todo módulo do núcleo puro tem teste que o nomeia em tests/;
  R8  isolamento do GT (#101): em `v2_vlm_agent_node.py`, todo `messages.append(...)` (e `json_messages`) cujo conteúdo
      use `result` (o resultado de tool COMPLETO, com `status_events.CAMPOS_SO_GRAVADOR`) só o pode usar como argumento de
      `self._para_o_modelo(...)`; o helper precisa existir e chamar o filtro de `status_events`. Verificação por AST: nenhum
      `Name` cujo identificador comece por `result` fica fora de uma chamada a `_para_o_modelo` dentro do `append`.

Violação conhecida entra em ALLOWLIST com a issue que a resolve; a lista deve
encolher, nunca crescer sem issue. Saída: uma linha por violação, `arquivo:linha regra — detalhe`.
"""
from __future__ import annotations

import ast
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PKG = ROOT / "ros2_ws" / "src" / "v2_vlm_drone" / "v2_vlm_drone"
APP = ROOT / "apps" / "isaac_app" / "standalone"
SCRIPTS = ROOT / "scripts"
TESTS = ROOT / "tests"

MAX_LINHAS_FUNCAO = 120
MAX_LINHAS_MODULO = 1800

# R1 — núcleo puro: lógica testável sem ROS, Isaac ou detector.
NUCLEO_PURO = {
    "baseline.py", "frame_pose.py", "ground_truth.py", "run_manifest.py", "run_recorder_core.py",
    "memory.py", "waits.py", "tool_defs.py", "vlm_client.py", "status_events.py",
    "relogio_missao.py", "projecao_alvo.py", "confirmacao_instancia.py", "anotacao_caixas.py",
    "pareamento_evidencias.py", "cena_dinamica.py", "pareamento_gt.py",
}
# Adaptadores de mensagens ROS (tipos de msg permitidos; rclpy/Isaac/detector não).
ADAPTADOR_MSGS = {"image_utils.py", "evidence.py"}
PROIBIDOS_NO_ADAPTADOR = ("rclpy", "omni", "pxr", "isaacsim", "carb", "cv2", "ultralytics")
PROIBIDOS_NO_NUCLEO = ("rclpy", "std_msgs", "sensor_msgs", "geometry_msgs", "mavros_msgs", "rosgraph_msgs",
                       "omni", "pxr", "isaacsim", "carb", "cv2", "ultralytics")
# R2 — contratos que o app Isaac PODE importar do pacote ROS (fonte única de seeds/sessão do GT; issues #32/#54).
CONTRATOS_COMPARTILHADOS = {"v2_vlm_drone.ground_truth", "v2_vlm_drone.cena_dinamica"}
# R3 — app Isaac: módulos de plano/config/tempo são puros (testados sem Isaac).
APP_PURO = {"scenario_people.py", "config_loader.py", "sim_timing.py", "clock.py", "boot_markers.py"}
PROIBIDOS_NO_APP_PURO = ("omni", "pxr", "isaacsim", "carb")
# R4 — cascas ROS: sem print.
CASCA_ROS = {"v2_vlm_agent_node.py", "v2_run_recorder.py", "v2_experiment_recorder.py", "yolo_person_node.py", "ros_tools.py"}

# Violações conhecidas: "arquivo regra" -> issue que resolve. Encolher, nunca crescer sem issue.
ALLOWLIST: dict[str, str] = {
}


def _py(dir_: Path, recursive: bool = False) -> list[Path]:
    it = dir_.rglob("*.py") if recursive else dir_.glob("*.py")
    return sorted(p for p in it if "__pycache__" not in p.parts and p.name != "__init__.py")


def _tree(p: Path) -> ast.Module:
    return ast.parse(p.read_text(encoding="utf-8", errors="replace"), filename=str(p))


def _imports_nivel_modulo(tree: ast.Module):
    """(nome_raiz, linha) dos imports no nível do módulo (fora de função/classe/try-opcional)."""
    for node in tree.body:
        stmts = [node]
        if isinstance(node, (ast.If, ast.Try)):
            stmts = list(ast.walk(node))
        for s in stmts:
            if isinstance(s, ast.Import):
                for a in s.names:
                    yield a.name.split(".")[0], s.lineno
            elif isinstance(s, ast.ImportFrom) and s.module and s.level == 0:
                yield s.module.split(".")[0], s.lineno


def _todos_imports(tree: ast.Module):
    for s in ast.walk(tree):
        if isinstance(s, ast.Import):
            for a in s.names:
                yield a.name, s.lineno
        elif isinstance(s, ast.ImportFrom) and s.module:
            for a in s.names:
                yield f"{s.module}.{a.name}", s.lineno


def _rel(p: Path) -> str:
    return p.relative_to(ROOT).as_posix()


def _violacao(acc: list[str], p: Path, linha: int, regra: str, detalhe: str) -> None:
    chave = f"{_rel(p)} {regra}"
    if chave in ALLOWLIST:
        return
    acc.append(f"{_rel(p)}:{linha} {regra} — {detalhe}")


def _checar() -> list[str]:
    v: list[str] = []
    # R1 / R2 / R4 / R5 / R6 / R7 no pacote
    for p in _py(PKG):
        t = _tree(p)
        if p.name in NUCLEO_PURO:
            for nome, ln in _imports_nivel_modulo(t):
                if nome in PROIBIDOS_NO_NUCLEO:
                    _violacao(v, p, ln, "R1", f"núcleo puro importa `{nome}` no nível do módulo")
        if p.name in ADAPTADOR_MSGS:
            for nome, ln in _imports_nivel_modulo(t):
                if nome in PROIBIDOS_NO_ADAPTADOR:
                    _violacao(v, p, ln, "R1", f"adaptador de msgs importa `{nome}` no nível do módulo")
        for nome, ln in _todos_imports(t):
            if nome.split(".")[0] in ("apps", "scripts"):
                _violacao(v, p, ln, "R2", f"pacote ROS importa `{nome}`")
        if p.name in CASCA_ROS:
            for n in ast.walk(t):
                if isinstance(n, ast.Call) and isinstance(n.func, ast.Name) and n.func.id == "print":
                    _violacao(v, p, n.lineno, "R4", "print em casca ROS; use get_logger()")
        _tamanho_e_excecoes(v, p, t)
    # R2 / R3 / R5 / R6 no app Isaac
    for p in _py(APP, recursive=True):
        t = _tree(p)
        for nome, ln in _todos_imports(t):
            if nome.split(".")[0] == "v2_vlm_drone" and nome not in CONTRATOS_COMPARTILHADOS:
                _violacao(v, p, ln, "R2", f"app Isaac importa `{nome}` (só contratos: {sorted(CONTRATOS_COMPARTILHADOS)})")
        if p.name in APP_PURO:
            for nome, ln in _imports_nivel_modulo(t):
                if nome in PROIBIDOS_NO_APP_PURO:
                    _violacao(v, p, ln, "R3", f"módulo puro do app importa `{nome}` no nível do módulo")
        _tamanho_e_excecoes(v, p, t)
    # R5 / R6 nos scripts Python de operação
    for p in _py(SCRIPTS) + _py(SCRIPTS / "lib"):
        _tamanho_e_excecoes(v, p, _tree(p))
    # R7 — núcleo puro nomeado em algum teste
    corpo_testes = "\n".join(q.read_text(encoding="utf-8", errors="replace") for q in TESTS.glob("test_*.py"))
    for nome in sorted(NUCLEO_PURO | ADAPTADOR_MSGS):
        mod = nome[:-3]
        if not re.search(rf"\b{re.escape(mod)}\b", corpo_testes):
            _violacao(v, PKG / nome, 1, "R7", "módulo do núcleo puro sem teste que o nomeie em tests/")
    _r8_resultado_de_tool_filtrado(v)
    return v


# R8 — o resultado de tool só chega ao histórico do VLM pelo filtro de campos só-gravador (#101).
AGENTE = PKG / "v2_vlm_agent_node.py"
HELPER_FILTRO = "_para_o_modelo"
FILTRO_PURO = "json_sem_campos_so_gravador"


def _r8_resultado_de_tool_filtrado(v: list[str]) -> None:
    t = _tree(AGENTE)
    helpers = [n for n in ast.walk(t) if isinstance(n, ast.FunctionDef) and n.name == HELPER_FILTRO]
    if not helpers:
        _violacao(v, AGENTE, 1, "R8", f"helper `{HELPER_FILTRO}` ausente: o resultado de tool iria sem filtro ao VLM")
    elif not any(isinstance(c, ast.Call) and getattr(c.func, "id", "") == FILTRO_PURO for c in ast.walk(helpers[0])):
        _violacao(v, helpers[0], helpers[0].lineno, "R8", f"`{HELPER_FILTRO}` não chama `{FILTRO_PURO}` (status_events)")
    pai = {id(f): p for p in ast.walk(t) for f in ast.iter_child_nodes(p)}
    for n in ast.walk(t):
        if not (isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute) and n.func.attr == "append"
                and getattr(n.func.value, "id", "") in ("messages", "json_messages")):
            continue
        for nome in (x for a in n.args for x in ast.walk(a) if isinstance(x, ast.Name) and x.id.startswith("result")):
            anc, filtrado = pai.get(id(nome)), False
            while anc is not None and anc is not n:
                filtrado = filtrado or (isinstance(anc, ast.Call) and getattr(anc.func, "attr", "") == HELPER_FILTRO)
                anc = pai.get(id(anc))
            if not filtrado:
                _violacao(v, AGENTE, nome.lineno, "R8",
                          f"`{nome.id}` anexado ao histórico do VLM sem `self.{HELPER_FILTRO}(...)` (GT só-gravador vazaria)")


def _tamanho_e_excecoes(v: list[str], p: Path, t: ast.Module) -> None:
    n_linhas = len(p.read_text(encoding="utf-8", errors="replace").splitlines())
    if n_linhas > MAX_LINHAS_MODULO:
        _violacao(v, p, 1, "R5", f"módulo com {n_linhas} linhas (> {MAX_LINHAS_MODULO}); divida por responsabilidade")
    for n in ast.walk(t):
        if isinstance(n, (ast.FunctionDef, ast.AsyncFunctionDef)):
            tam = (n.end_lineno or n.lineno) - n.lineno + 1
            if tam > MAX_LINHAS_FUNCAO:
                _violacao(v, p, n.lineno, "R5", f"função `{n.name}` com {tam} linhas (> {MAX_LINHAS_FUNCAO})")
        if isinstance(n, ast.ExceptHandler):
            if n.type is None:
                _violacao(v, p, n.lineno, "R6", "`except:` nu")
            elif all(isinstance(b, ast.Pass) for b in n.body):
                _violacao(v, p, n.lineno, "R6", "`except ...: pass` (falha silenciosa); registre ou propague")


def test_arquitetura_sem_violacoes_fora_da_allowlist():
    violacoes = _checar()
    assert not violacoes, "violações de arquitetura (regras em .zcode/skills/_shared/regras-arquitetura.md):\n  " + "\n  ".join(violacoes)


def test_allowlist_so_com_issue():
    for chave, issue in ALLOWLIST.items():
        assert re.fullmatch(r"#\d+", issue), f"ALLOWLIST[{chave!r}] precisa apontar uma issue (#N), veio {issue!r}"


if __name__ == "__main__":  # uso manual: python tests/test_arquitetura.py
    for linha in _checar():
        print(linha)
