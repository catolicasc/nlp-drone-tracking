"""`config.detector` (#114): descricao do detector na run, do detector real ao agregador.

Cobre o nucleo puro (`detector_info`), a montagem pelo detector (`yolo_detector.descricao_detector`, precisa de rclpy),
as tools (`V2RosTools.descricao_detector`), o manifest (`build_manifest` com e sem o campo, reconstrucao) e o espelho do
agregador (repositorio pai): campos, validacao, rotulo e homogeneidade da campanha.
"""

from __future__ import annotations

import hashlib
import json
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / "v2_vlm_drone"))
sys.path.insert(0, str(ROOT / "tests"))

from test_run_manifest import _agregador, _build, eventos_sucesso  # noqa: E402
from v2_vlm_drone import detector_info as di  # noqa: E402

SHA_OUTRO = "0123456789abcdef" * 4


def _pesos(tmp_path: Path, conteudo: bytes = b"pesos-falsos", nome: str = "yolov8n.pt") -> Path:
    p = tmp_path / nome
    p.write_bytes(conteudo)
    return p


def _montar(tmp_path: Path, **kw) -> dict:
    args = dict(modelo="yolov8n", pesos_path="yolov8n.pt", imgsz=640, conf=0.5, iou_nms=0.7, tiling=None, device="cpu",
                ultralytics_version="8.4.224", torch_version="2.15.0", treino=None, raiz=tmp_path)
    args.update(kw)
    return di.montar_config_detector(**args)


def _cru(sha: str | None = SHA_OUTRO, **extra) -> dict:
    """`config.detector` com os campos de `extra` trocados, SEM conferir (os testes de invalidos partem dele)."""
    d = {"modelo": "yolov8n", "pesos": "yolov8n.pt", "sha256": sha, "imgsz": 640, "conf": 0.5, "iou_nms": 0.7, "tiling": None,
         "device": "cpu", "ultralytics_version": "8.4.224", "torch_version": "2.15.0",
         "treino": {"dataset": "COCO 2017", "seeds": None, "commit": None}}
    d.update(extra)
    return d


def detector_exemplo(sha: str | None = SHA_OUTRO, **extra) -> dict:
    """`config.detector` valido sem arquivo de pesos (para os testes de `started`, manifest e agregador)."""
    d = _cru(sha, **extra)
    assert di.validar_config_detector(d) == []
    return d


# ---------------------------------------------------------------- nucleo puro
def test_montar_calcula_sha256_e_caminho_relativo_dos_pesos(tmp_path):
    pesos = _pesos(tmp_path)
    d = _montar(tmp_path)
    assert set(d) == set(di.DETECTOR_CAMPOS)
    assert d["sha256"] == hashlib.sha256(pesos.read_bytes()).hexdigest()
    assert d["pesos"] == "yolov8n.pt" and d["modelo"] == "yolov8n"
    assert (d["imgsz"], d["conf"], d["iou_nms"], d["tiling"], d["device"]) == (640, 0.5, 0.7, None, "cpu")
    assert d["treino"] == di.TREINO_NAO_INFORMADO and d["treino"] is not di.TREINO_NAO_INFORMADO
    assert di.validar_config_detector(d) == []


def test_pesos_em_subpasta_e_absolutos_saem_relativos_nunca_absolutos(tmp_path):
    sub = tmp_path / "models"
    sub.mkdir()
    pesos = _pesos(sub, nome="yolov8s_ft.pt")
    assert _montar(tmp_path, pesos_path="models/yolov8s_ft.pt")["pesos"] == "models/yolov8s_ft.pt"
    assert _montar(tmp_path, pesos_path=pesos)["pesos"] == "models/yolov8s_ft.pt"      # absoluto vira relativo a raiz
    fora = tmp_path / "raiz"
    fora.mkdir()
    d = _montar(fora, pesos_path=pesos)                                                 # pesos FORA da raiz: `..`, sem usuario
    assert d["pesos"] == "../models/yolov8s_ft.pt" and not Path(d["pesos"]).is_absolute()
    assert d["sha256"] == hashlib.sha256(pesos.read_bytes()).hexdigest()


def test_pesos_ausentes_ficam_sem_sha256_e_sem_erro(tmp_path):
    d = _montar(tmp_path, pesos_path="nao_existe.pt")
    assert d["sha256"] is None and d["pesos"] == "nao_existe.pt"


def test_sha256_e_calculado_uma_vez_por_arquivo_e_recalculado_se_o_arquivo_muda(tmp_path):
    pesos = _pesos(tmp_path)
    di._sha256_cacheado.cache_clear()
    a = _montar(tmp_path)["sha256"]
    for _ in range(3):
        assert _montar(tmp_path)["sha256"] == a
    info = di._sha256_cacheado.cache_info()
    assert (info.misses, info.hits) == (1, 3)                       # lido do disco UMA vez
    pesos.write_bytes(b"outros pesos, maiores")
    assert _montar(tmp_path)["sha256"] == hashlib.sha256(b"outros pesos, maiores").hexdigest() != a


def test_device_vazio_vira_auto_e_tiling_ativo_e_copiado(tmp_path):
    for vazio in (None, "", "  "):
        assert _montar(tmp_path, device=vazio)["device"] == di.DEVICE_AUTO
    tiling = {"linhas": 2, "colunas": 2, "sobreposicao": 0.2}
    d = _montar(tmp_path, tiling=tiling)
    assert d["tiling"] == tiling and d["tiling"] is not tiling


@pytest.mark.parametrize("campo,valor", [
    ("imgsz", 0), ("imgsz", "640"), ("imgsz", True), ("conf", 1.5), ("conf", float("nan")), ("iou_nms", -0.1),
    ("tiling", {"linhas": 2}), ("tiling", {"linhas": 0, "colunas": 2, "sobreposicao": 0.2}),
    ("tiling", {"linhas": 2, "colunas": 2, "sobreposicao": 1.0}), ("ultralytics_version", 8),
    ("treino", {"dataset": None, "seeds": ["a"], "commit": None}), ("treino", {"dataset": "x"}), ("modelo", ""),
])
def test_montar_recusa_campo_invalido_com_falha_explicita(tmp_path, campo, valor):
    with pytest.raises(ValueError, match="config.detector invalido"):
        _montar(tmp_path, **{campo: valor})


def test_rotulo_do_detector():
    assert di.rotulo_detector(detector_exemplo(SHA_OUTRO)) == "yolov8n@01234567"
    assert di.rotulo_detector(detector_exemplo(None)) == "yolov8n@sem_sha"
    assert di.rotulo_detector(None) == "" and di.rotulo_detector({}) == ""


# ---------------------------------------------------------------- manifest
def test_manifest_sem_detector_tem_config_detector_null():
    assert _build(eventos_sucesso())["config"]["detector"] is None      # run anterior a #114


def test_manifest_leva_o_detector_do_started_para_config(tmp_path):
    det = _montar(tmp_path, pesos_path="x.pt")
    m = _build(eventos_sucesso(detector=det))
    assert m["config"]["detector"] == det


def test_manifest_vlm_only_ou_started_torto_tem_detector_null():
    assert _build(eventos_sucesso("vlm_only", detector=None))["config"]["detector"] is None
    assert _build(eventos_sucesso(detector="yolov8n"))["config"]["detector"] is None     # nao e objeto: nao vira campo


def test_reconstrucao_preserva_o_detector_do_manifest_anterior_e_o_started_vence():
    anterior = detector_exemplo(SHA_OUTRO)
    ev = eventos_sucesso()                                                       # started sem detector (ex.: log truncado)
    m = _build_com_config(ev, {"detector": anterior})
    assert m["config"]["detector"] == anterior
    novo = detector_exemplo("f" * 64)
    assert _build_com_config(eventos_sucesso(detector=novo), {"detector": anterior})["config"]["detector"] == novo


def test_started_com_detector_null_explicito_nao_herda_o_detector_do_manifest_anterior():
    """#117 (achado 7 do Codex): so a chave AUSENTE de `started` cai no manifest anterior; `null` explicito prevalece como `null`."""
    anterior = detector_exemplo(SHA_OUTRO)
    assert _build_com_config(eventos_sucesso("vlm_only", detector=None), {"detector": anterior})["config"]["detector"] is None
    assert _build_com_config(eventos_sucesso(), {"detector": anterior})["config"]["detector"] == anterior     # ausente: herda
    assert _build_com_config(eventos_sucesso(detector="yolov8n"), {"detector": anterior})["config"]["detector"] is None   # presente e torto


def _build_com_config(eventos, config: dict) -> dict:
    from v2_vlm_drone import run_manifest as rm
    from test_run_manifest import CLOCK_SIM_OK, GT, POSES, RANGES, T0

    return rm.build_manifest(
        campanha="c00_piloto", run="run_001_7", seed=7, condicao="hibrido", eventos=eventos, pose_rows=POSES, range_rows=RANGES,
        ground_truth=GT, config={"terrain": "cenario_deslizamento", **config}, commit_tracking="abc1234", t0_wall=T0,
        t1_wall=T0 + 53, t0_sim=0.0, t1_sim=53.0, clock=CLOCK_SIM_OK,
    )


# ---------------------------------------------------------------- espelho do agregador (repositorio pai)
def test_agregador_espelha_campos_rotulo_e_validacao_do_detector(tmp_path):
    ar = _agregador()
    assert ar.DETECTOR_CAMPOS == di.DETECTOR_CAMPOS
    assert ar.DETECTOR_TILING_CAMPOS == di.TILING_CAMPOS and ar.DETECTOR_TREINO_CAMPOS == di.TREINO_CAMPOS
    assert ar.DETECTOR_SHA256_HEX == di.SHA256_HEX
    validos = [detector_exemplo(), detector_exemplo(None), detector_exemplo(device="auto"),
               detector_exemplo(tiling={"linhas": 2, "colunas": 3, "sobreposicao": 0.0}),
               detector_exemplo(treino={"dataset": "SARD", "seeds": [101, 102], "commit": "abc123"}),
               _montar(tmp_path, pesos_path="nao_existe.pt")]
    torto = {k: v for k, v in detector_exemplo().items() if k != "treino"}
    invalidos = [None, "yolo", torto, _cru(imgsz="640"), _cru(conf=2), _cru(sha256="abc"),
                 _cru(sha256="A" * 64), _cru(iou_nms=float("nan")), _cru(device=""),
                 _cru(tiling={"linhas": 2}), _cru(torch_version=2),
                 _cru(treino={"dataset": None, "seeds": [1.5], "commit": None})]
    for d in validos:
        assert di.validar_config_detector(d) == [] and ar._validar_detector(d) == [], d
        assert ar.rotulo_detector(d) == di.rotulo_detector(d)
    for d in invalidos[1:]:
        assert di.validar_config_detector(d) and ar._validar_detector(d), d
    assert ar.rotulo_detector(None) == di.rotulo_detector(None) == ""


def test_agregador_valida_o_manifest_gerado_com_e_sem_detector(tmp_path):
    ar = _agregador()
    com = _build(eventos_sucesso(detector=_montar(tmp_path, pesos_path="x.pt")))
    assert ar.validar_aditivos(json.loads(json.dumps(com)))[0] == []
    assert ar.validar_aditivos(json.loads(json.dumps(_build(eventos_sucesso()))))[0] == []      # c01: detector null = aceito


def test_campanha_com_dois_hashes_de_detector_da_aviso_forte_no_agregador(tmp_path):
    """Duas runs validas com `config.detector.sha256` diferentes (manifests reais do builder) -> aviso forte; hash igual -> nada."""
    ar = _agregador()

    def run(nome, sha):
        m = json.loads(json.dumps(_build(eventos_sucesso(detector=detector_exemplo(sha)))))
        return {**m, "_dir": nome}

    assert ar.homogeneidade_detector([run("run_001_1", SHA_OUTRO), run("run_002_1", SHA_OUTRO)]) == []
    avisos = ar.homogeneidade_detector([run("run_001_1", SHA_OUTRO), run("run_002_1", "f" * 64)])
    assert len(avisos) == 1 and "AVISO FORTE" in avisos[0] and "HETEROGENEO" in avisos[0]


# ---------------------------------------------------------------- detector real (camada ultralytics; precisa de rclpy)
def _yd():
    pytest.importorskip("rclpy")
    from v2_vlm_drone import yolo_detector

    return yolo_detector


def test_descricao_detector_le_pesos_sidecar_de_treino_e_ambiente(tmp_path, monkeypatch):
    yd = _yd()
    pesos = _pesos(tmp_path, b"abc", "models_ft.pt")
    (tmp_path / ("models_ft.pt" + yd.SUFIXO_TREINO)).write_text(
        json.dumps({"dataset": "SARD v1 (CC BY 4.0)", "seeds": [101, 102], "commit": "abc1234"}), encoding="utf-8")
    monkeypatch.setenv("V2_PROJECT_ROOT", str(tmp_path))
    monkeypatch.setenv("YOLO_DEVICE", "cpu")
    d = yd.descricao_detector("models_ft.pt", 0.25, imgsz=1280)
    assert d["modelo"] == "models_ft" and d["pesos"] == "models_ft.pt"
    assert d["sha256"] == hashlib.sha256(pesos.read_bytes()).hexdigest()
    assert (d["imgsz"], d["conf"], d["iou_nms"], d["device"], d["tiling"]) == (1280, 0.25, di.IOU_NMS_PADRAO, "cpu", None)
    assert d["treino"] == {"dataset": "SARD v1 (CC BY 4.0)", "seeds": [101, 102], "commit": "abc1234"}
    assert di.validar_config_detector(d) == []
    monkeypatch.delenv("YOLO_DEVICE")
    assert yd.descricao_detector("models_ft.pt", 0.25)["device"] == "auto"


def test_sem_sidecar_o_treino_nao_e_informado_e_sidecar_torto_levanta(tmp_path, monkeypatch):
    yd = _yd()
    _pesos(tmp_path)
    monkeypatch.setenv("V2_PROJECT_ROOT", str(tmp_path))
    assert yd.descricao_detector("yolov8n.pt", 0.5)["treino"] == di.TREINO_NAO_INFORMADO
    (tmp_path / ("yolov8n.pt" + yd.SUFIXO_TREINO)).write_text('{"dataset": "x"}', encoding="utf-8")
    with pytest.raises(ValueError, match="sidecar de treino"):
        yd.descricao_detector("yolov8n.pt", 0.5)
    (tmp_path / ("yolov8n.pt" + yd.SUFIXO_TREINO)).write_text("{nao e json", encoding="utf-8")
    with pytest.raises(ValueError, match="ilegivel"):
        yd.descricao_detector("yolov8n.pt", 0.5)


def test_pesos_do_repositorio_tem_sidecar_coco_e_descricao_valida(monkeypatch):
    """Os pesos versionados (`yolov8n.pt`, o detector da c01) declaram a proveniencia COCO e a descricao e a do protocolo."""
    yd = _yd()
    monkeypatch.setenv("V2_PROJECT_ROOT", str(ROOT))
    monkeypatch.setenv("YOLO_DEVICE", "cpu")
    d = yd.descricao_detector()
    assert d["modelo"] == "yolov8n" and d["pesos"] == "yolov8n.pt" and d["sha256"] == hashlib.sha256((ROOT / "yolov8n.pt").read_bytes()).hexdigest()
    assert (d["imgsz"], d["iou_nms"], d["tiling"], d["device"]) == (di.IMGSZ_PADRAO, di.IOU_NMS_PADRAO, None, "cpu")
    assert d["treino"]["dataset"].startswith("COCO") and d["treino"]["seeds"] is None and d["treino"]["commit"] is None


def test_predict_recebe_imgsz_e_iou_que_a_descricao_registra(monkeypatch):
    """A descricao nao pode mentir: o `predict` recebe EXATAMENTE o `imgsz` e o `iou` da instancia."""
    yd = _yd()
    chamadas: list[dict] = []

    class _Resultado:
        names, boxes = {0: "person"}, None

    class _Modelo:
        def predict(self, bgr, **kw):
            chamadas.append(kw)
            return [_Resultado()]

    monkeypatch.setattr(yd, "image_msg_to_bgr_numpy", lambda _m: object())
    det = yd.YoloPersonDetector.__new__(yd.YoloPersonDetector)
    det._model, det._conf, det._imgsz, det._iou_nms, det._device, det._model_name = _Modelo(), 0.4, 1280, 0.6, None, "yolov8n.pt"
    det._pesos = ROOT / "yolov8n.pt"
    det._tiling = None
    det.detect(object())
    assert chamadas == [{"conf": 0.4, "imgsz": 1280, "iou": 0.6, "verbose": False}]
    d = det.descricao()
    assert (d["imgsz"], d["iou_nms"], d["conf"]) == (1280, 0.6, 0.4)


def test_hash_e_carga_dos_pesos_usam_o_mesmo_arquivo_com_cwd_diferente_da_raiz(tmp_path, monkeypatch):
    """#117 (achado 2 do Codex): dois `models/yolov8n.pt` homonimos, um na raiz do projeto e outro no cwd. O `YOLO(...)` recebe o
    caminho RESOLVIDO contra `V2_PROJECT_ROOT` e o `sha256` de `config.detector` e o desse mesmo arquivo; `pesos` segue relativo."""
    import types

    yd = _yd()
    raiz, cwd = tmp_path / "raiz", tmp_path / "cwd"
    for pasta, conteudo in ((raiz, b"pesos-da-raiz"), (cwd, b"pesos-do-cwd")):
        (pasta / "models").mkdir(parents=True)
        (pasta / "models" / "yolov8n.pt").write_bytes(conteudo)
    monkeypatch.chdir(cwd)
    monkeypatch.setenv("V2_PROJECT_ROOT", str(raiz))
    monkeypatch.setenv("YOLO_DEVICE", "cpu")
    abertos: list[str] = []

    class _Yolo:
        def __init__(self, caminho):
            abertos.append(hashlib.sha256(Path(caminho).read_bytes()).hexdigest())     # o double abre o argumento recebido

    modulo = types.ModuleType("ultralytics")
    modulo.YOLO = _Yolo
    monkeypatch.setitem(sys.modules, "ultralytics", modulo)
    det = yd.YoloPersonDetector("models/yolov8n.pt", conf=0.5)
    d = det.descricao()
    da_raiz = hashlib.sha256(b"pesos-da-raiz").hexdigest()
    assert abertos == [da_raiz] and d["sha256"] == da_raiz != hashlib.sha256(b"pesos-do-cwd").hexdigest()
    assert d["pesos"] == "models/yolov8n.pt" and di.validar_config_detector(d) == []


# ---------------------------------------------------------------- tools (agente e baseline publicam o mesmo dict)
def _tools(modo: str):
    pytest.importorskip("rclpy")
    pytest.importorskip("mavros_msgs")
    from v2_vlm_drone.ros_tools import V2RosTools

    t = V2RosTools.__new__(V2RosTools)
    t._perception_mode = V2RosTools.normalize_perception_mode(modo)
    t._yolo_confirm_vlm = True
    t._yolo_model, t._yolo_conf = "yolov8n.pt", 0.5
    return t


def test_tools_descrevem_o_detector_uma_vez_e_vlm_only_nao_tem_detector(monkeypatch):
    from v2_vlm_drone import ros_tools

    n = []
    monkeypatch.setattr(ros_tools, "descricao_detector", lambda modelo, conf, **kw: n.append((modelo, conf)) or detector_exemplo())
    for modo in ("hybrid", "yolo_only"):
        t = _tools(modo)
        d = t.descricao_detector()
        assert d == detector_exemplo() and t.descricao_detector() is d       # cache: o mesmo objeto, sem remontar
    assert n == [("yolov8n.pt", 0.5)] * 2
    assert _tools("vlm_only").descricao_detector() is None and len(n) == 2   # vlm_only: nenhum detector roda


def test_tools_descrevem_o_imgsz_e_o_tiling_que_o_detector_recebe(monkeypatch):
    """#113: `V2RosTools` descreve (e constroi o detector com) o MESMO `imgsz`/`tiling` de YOLO_IMGSZ/YOLO_TILING."""
    from v2_vlm_drone import ros_tools

    visto = []
    monkeypatch.setattr(ros_tools, "descricao_detector", lambda modelo, conf, **kw: visto.append((modelo, conf, kw)) or detector_exemplo())
    t = _tools("hybrid")
    assert (t._yolo_imgsz, t._yolo_tiling) == (di.IMGSZ_PADRAO, None)              # padroes da classe = c01
    t._yolo_imgsz, t._yolo_tiling = 1280, {"linhas": 2, "colunas": 2, "sobreposicao": 0.2}
    t.descricao_detector()
    assert visto == [("yolov8n.pt", 0.5, {"imgsz": 1280, "tiling": {"linhas": 2, "colunas": 2, "sobreposicao": 0.2}})]
    construido = []

    class _Detector:
        def __init__(self, modelo, **kw):
            construido.append((modelo, kw))

    monkeypatch.setattr(ros_tools, "YoloPersonDetector", _Detector)
    t._yolo = None
    t._get_yolo()
    assert construido == [("yolov8n.pt", {"conf": 0.5, "imgsz": 1280, "tiling": {"linhas": 2, "colunas": 2, "sobreposicao": 0.2}})]


# ---------------------------------------------------------------- redator de segredos (#68/#78)
def test_redator_de_segredos_preserva_o_sha256_e_a_proveniencia_do_detector():
    """O redator troca por `[chave]` toda sequencia de >= 32 caracteres sem separador: sem preserva-los, o `sha256` (64 hex) e o `commit`
    do treino sairiam como `[chave]` em `/v2/status` e o manifest perderia a identidade do detector (achado desta issue)."""
    from v2_vlm_drone.status_events import CAMINHOS_DETECTOR_LOCAL, CAMPOS_VOCABULARIO_LOCAL
    from v2_vlm_drone.vlm_client import VlmClient, redigir_segredos

    class _Redator:
        redigir = staticmethod(redigir_segredos)

        def redigir_valores(self, valor, preservar=frozenset(), caminhos_preservados=frozenset(), caminhos_digest=frozenset()):
            return VlmClient.redigir_valores(self, valor, preservar, caminhos_preservados, caminhos_digest)

    longo = "yolov8s_sar_heridal_ft_seed101_v2_final"
    det = detector_exemplo("a" * 64, modelo=longo, pesos=f"models/{longo}.pt",
                           treino={"dataset": "SARD_HERIDAL_v1_CC_BY_4_0_mais_quadros_do_anotador", "seeds": [101],
                                   "commit": "0123456789abcdef0123456789abcdef01234567"})
    assert VlmClient.redigir_valores(_Redator(), {"detector": det}, CAMPOS_VOCABULARIO_LOCAL, CAMINHOS_DETECTOR_LOCAL) == {"detector": det}
    suspeito = {"detector": {**det, "device": "k" * 40}}      # texto fora do vocabulario local segue redigido
    assert VlmClient.redigir_valores(_Redator(), suspeito, CAMPOS_VOCABULARIO_LOCAL, CAMINHOS_DETECTOR_LOCAL)["detector"]["device"] == "[chave]"
    # sem os caminhos (qualquer outro evento/campo) o mesmo bloco e redigido: a excecao nao e por nome de chave (#117)
    assert VlmClient.redigir_valores(_Redator(), {"detector": det}, CAMPOS_VOCABULARIO_LOCAL)["detector"]["sha256"] == "[chave]"


def test_pesos_do_fine_tune_c02_tem_sidecar_valido_e_sha_que_confere(monkeypatch):
    """#113: `models/c02_yolov8s_person.pt` (opcao 3) declara a proveniencia no sidecar, sem seeds da c02 (1-12) nem de avaliacao
    (111-112), e o `sha256` do sidecar e o dos pesos que `config.detector` registra."""
    pesos = ROOT / "models" / "c02_yolov8s_person.pt"
    if not pesos.is_file():
        pytest.skip("pesos do fine-tune da #113 ausentes")
    yd = _yd()
    monkeypatch.setenv("V2_PROJECT_ROOT", str(ROOT))
    monkeypatch.setenv("YOLO_DEVICE", "cpu")
    d = yd.descricao_detector("models/c02_yolov8s_person.pt", 0.5, imgsz=960)
    assert di.validar_config_detector(d) == [] and d["modelo"] == "c02_yolov8s_person" and d["imgsz"] == 960 and d["tiling"] is None
    side = json.loads((ROOT / "models" / "c02_yolov8s_person.pt.treino.json").read_text(encoding="utf-8"))
    assert side["sha256"] == d["sha256"] == hashlib.sha256(pesos.read_bytes()).hexdigest()
    assert d["treino"]["seeds"] == side["seeds"] == list(range(101, 111)) and d["treino"]["commit"] and d["treino"]["dataset"]
    assert not set(d["treino"]["seeds"]) & (set(range(1, 13)) | {111, 112})
