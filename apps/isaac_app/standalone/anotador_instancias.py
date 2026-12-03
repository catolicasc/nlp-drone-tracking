"""Anotador de instancias da camera do drone (issue #93, epico #91): GT por instancia para o protocolo c02.

`bounding_box_2d_tight` do Replicator anexado ao render product que JA existe para o `image_raw` (o que o grafo
`/Graph/ROS_Camera` declara em `RenderProduct.outputs:renderProductPath`, validado contra o stage: aponta para a camera
e tem a resolucao de `sensors.camera.width/height`; nenhum 2o render da cena, #105), com semantica `class` por prim (vitima / pedestre / pessoa estatica),
publicado em `/drone/camera/instances` como `vision_msgs/Detection2DArray`:

    header.stamp, header.frame_id  = os do image_raw do mesmo quadro (tempo de SIMULACAO, frame da camera)
    detections[i].id               = caminho do prim anotado (instancia)
    detections[i].results[0].hypothesis.class_id/score = classe (`cena_dinamica.CLASSES`) / visibilidade (1 - oclusao)
    detections[i].bbox             = centro/tamanho em pixels (caixa JUSTA: so pixels visiveis; instancia totalmente
                                     oclusa nao aparece)

Por que `Detection2DArray` e nao JSON em `std_msgs/String`: o carimbo vai no `header` tipado (o String nao tem
header, o carimbo teria de ir dentro do texto e cada leitor reimplementar o parse), `ros2 topic echo` e rosbag
enxergam o tipo, e o formato e o padrao do ecossistema. Por que nao o `ROS2CameraHelper` nativo
(`type: bbox_2d_tight`): ele publica so o id semantico numerico (o prim nao vai na mensagem; exigiria um 2o topico
`semantic_labels` para casar) e nao deixa filtrar por classe. Por que so bbox (e nao `instance_segmentation`): o
protocolo c02 mede deteccao/confirmacao por instancia; a mascara por pixel custaria um AOV a mais por quadro sem
entrar em nenhuma metrica (se for preciso, e outro anotador no mesmo render product).

Sem assinante no topico o anotador continua a rodar (o AOV e do quadro); o impacto na taxa sim/parede esta medido em
`docs/gravacao_runs.md` ("GT por instancia"). A parte pura (classe, caixa, decimacao) e `v2_vlm_drone.cena_dinamica`.
"""
from __future__ import annotations

from typing import Any

from v2_vlm_drone import cena_dinamica as cd  # contrato compartilhado (so formato; sem ROS/Isaac)


def rotular_cena(prims_por_classe: dict[str, list[str]]) -> dict[str, int]:
    """Aplica a semantica `class` = <classe> a cada prim e devolve quantos foram rotulados por classe.

    Roda DEPOIS do spawn (vitimas, estaticas, IRA). A taxonomia do IRA ja marca os personagens como `character`; o
    rotulo da classe do protocolo e adicional (`add_labels` acrescenta). Prim inexistente e erro (nao e rotulado em
    silencio): vai para a contagem negativa em `-<classe>`."""
    import omni.usd
    from isaacsim.core.experimental.utils import semantics

    stage = omni.usd.get_context().get_stage()
    contagem: dict[str, int] = {}
    for classe, prims in prims_por_classe.items():
        for prim in prims:
            if not stage.GetPrimAtPath(prim).IsValid():
                contagem[f"-{classe}"] = contagem.get(f"-{classe}", 0) + 1
                continue
            semantics.add_labels(prim, labels=classe, taxonomy="class")
            contagem[classe] = contagem.get(classe, 0) + 1
    return contagem


def _candidatos_render_product() -> list[dict[str, Any]]:
    """Todos os `UsdRender.Product` do stage: `{path, cameras, resolucao}` (a decisao e `cd.escolher_render_product`)."""
    import omni.usd
    from pxr import UsdRender

    out = []
    for prim in omni.usd.get_context().get_stage().Traverse():
        if prim.GetTypeName() != "RenderProduct":
            continue
        produto = UsdRender.Product(prim)
        res = produto.GetResolutionAttr().Get()
        out.append({"path": str(prim.GetPath()), "cameras": [str(a) for a in produto.GetCameraRel().GetTargets()],
                    "resolucao": (int(res[0]), int(res[1])) if res is not None else None})
    return out


def _render_product_declarado(graph_path: str) -> str | None:
    """Caminho que o proprio grafo da camera declara (`<grafo>/RenderProduct.outputs:renderProductPath`, o produto que
    alimenta o `ROS2CameraHelper` do `image_raw`); None enquanto o grafo nao avaliou (o produto nasce no 1o tick)."""
    import omni.graph.core as og

    try:
        valor = og.Controller.attribute(f"{graph_path}/RenderProduct.outputs:renderProductPath").get()
    except Exception:  # noqa: BLE001 - grafo/atributo ainda inexistente
        return None
    return str(valor) if valor else None


def _render_product_da_camera(camera_prim: str, graph_path: str, resolucao: tuple[int, int]) -> str | None:
    """Render product RGB EXPLICITO da camera (#105): o declarado pelo grafo ROS da camera, validado contra o stage
    (aponta para `camera_prim` e tem a resolucao do `image_raw`). None = ainda nao existe (tenta no proximo quadro);
    `cd.RenderProductErro` = existe mas e ambiguo ou tem outra resolucao (o anotador se desliga com o motivo)."""
    declarado = _render_product_declarado(graph_path)
    if declarado is None:
        return None
    return cd.escolher_render_product(_candidatos_render_product(), camera_prim, resolucao, preferido=declarado)


class AnotadorInstancias:
    """Cria o annotator na 1a oportunidade e publica a cada `hz` (tempo de simulacao) no callback de render."""

    def __init__(self, camera_prim: str, *, frame_id: str, topic: str, hz: float,
                 raiz_pedestres: str = cd.RAIZ_PEDESTRES_PADRAO, graph_path: str = "/Graph/ROS_Camera",
                 resolucao: tuple[int, int] = (960, 540)) -> None:
        self._camera = camera_prim
        self._graph_path = graph_path
        self._resolucao = (int(resolucao[0]), int(resolucao[1]))
        self._frame_id = frame_id
        self._topic = topic
        self._hz = float(hz)
        self._raiz_pedestres = raiz_pedestres
        self._annotator: Any = None
        self._tempo: Any = None
        self._pub: Any = None
        self._msgs: Any = None
        self._node: Any = None
        self._ultimo_s: float | None = None
        self._ultimo_quadro_s: float | None = None
        self._desligado = False
        self.publicadas = 0
        self.com_deteccao = 0
        self._tentativas = 0

    # --------------------------------------------------------------- criacao preguicosa
    def _garantir(self) -> bool:
        if self._annotator is not None:
            return True
        self._tentativas += 1
        try:
            rp = _render_product_da_camera(self._camera, self._graph_path, self._resolucao)
        except cd.RenderProductErro as exc:
            print(f"[instancias] ERRO: {exc}; {self._topic} NAO sera publicado", flush=True)
            self._desligado = True
            return False
        if rp is None:
            if self._tentativas in (300, 3000):   # ~10 s / ~100 s de quadros sem o grafo da camera
                print(f"[instancias] AVISO: render product da camera {self._camera} ainda nao existe "
                      f"({self._tentativas} quadros)", flush=True)
            return False
        try:
            import omni.replicator.core as rep
            import rclpy
            from rclpy.node import Node
            from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

            if not rclpy.ok():  # contexto global ja iniciado por outro componente do app = reutilizar
                rclpy.init(args=None)
            self._node = Node("isaac_instances")
            self._pub = self._node.create_publisher(Detection2DArray, self._topic, 10)
            self._msgs = (Detection2DArray, Detection2D, ObjectHypothesisWithPose)
            ann = rep.AnnotatorRegistry.get_annotator("bounding_box_2d_tight", init_params={"semanticTypes": ["class"]})
            ann.attach([rp])
            # tempo de simulacao do QUADRO do render product: a mesma fonte (`IsaacReadSimulationTime`, fabricFrameTime)
            # que o `ROS2CameraHelper` usa no carimbo do image_raw; o timeline NAO serve (o quadro da imagem e
            # anterior ao tempo atual e a camera renderiza a cada 2 quadros de simulacao)
            tempo = rep.AnnotatorRegistry.get_annotator("IsaacReadSimulationTime")
            tempo.attach([rp])
            self._tempo = tempo
            self._annotator = ann
        except Exception as exc:  # noqa: BLE001 - sem o anotador a camera segue; o GT por instancia fica indisponivel
            print(f"[instancias] ERRO: anotador indisponivel ({exc!r}); {self._topic} NAO sera publicado", flush=True)
            self._desligado = True
            return False
        print(f"[instancias] bounding_box_2d_tight anexado a {rp} -> {self._topic} "
              f"(vision_msgs/Detection2DArray, {self._hz:g} Hz de simulacao, frame {self._frame_id})", flush=True)
        return True

    # ------------------------------------------------------------------- por quadro
    def tick(self) -> None:
        """Chamado a cada NEW_FRAME: le o annotator do quadro que acabou de renderizar e publica."""
        if self._desligado:
            return
        if not self._garantir():
            return
        quadro = self._tempo.get_data()
        t = float(quadro["simulationTime"])
        if not quadro.get("execOut") or t == self._ultimo_quadro_s:
            return   # o render product da camera nao renderizou um quadro novo desde a ultima leitura
        self._ultimo_quadro_s = t
        if self._hz > 0 and not cd.deve_publicar(t, self._ultimo_s, self._hz):   # hz <= 0 = todo quadro da camera
            return
        self._ultimo_s = t
        dados = self._annotator.get_data()
        try:
            inst = cd.instancias_do_anotador(dados.get("data"), dados.get("info"), self._raiz_pedestres)
        except cd.FormatoCenaErro as exc:
            print(f"[instancias] ERRO: {exc}; desligando o anotador", flush=True)
            self._desligado = True
            return
        self._publicar(t, inst)

    def _publicar(self, t_sim_s: float, instancias: list[cd.Instancia]) -> None:
        array_t, det_t, hyp_t = self._msgs
        msg = array_t()
        msg.header.stamp.sec, msg.header.stamp.nanosec = cd.carimbo(t_sim_s)
        msg.header.frame_id = self._frame_id
        for i in instancias:
            det = det_t()
            det.header = msg.header
            det.id = i.prim
            h = hyp_t()
            h.hypothesis.class_id = i.classe
            h.hypothesis.score = float(i.visibilidade)
            det.results.append(h)
            cx, cy, w, hgt = i.centro_tamanho
            det.bbox.center.position.x, det.bbox.center.position.y = cx, cy
            det.bbox.size_x, det.bbox.size_y = w, hgt
            msg.detections.append(det)
        self._pub.publish(msg)
        self.publicadas += 1
        self.com_deteccao += 1 if instancias else 0
        if self.publicadas in (1, 15, 150) or (instancias and self.com_deteccao == 1):
            print(f"[instancias] #{self.publicadas} t_sim={t_sim_s:.3f} s: {len(instancias)} instancia(s) "
                  + ", ".join(f"{i.classe}:{i.prim.rsplit('/', 1)[-1]}" for i in instancias[:6]), flush=True)


def setup_instancias(config: dict, camera_prim: str, *,
                     raiz_pedestres: str = cd.RAIZ_PEDESTRES_PADRAO) -> AnotadorInstancias | None:
    """`sensors.camera.instances.enabled`: cria o anotador (ainda sem anexar; o render product nasce no 1o tick)."""
    cam = ((config or {}).get("sensors") or {}).get("camera") or {}
    cfg = cam.get("instances") or {}
    if not bool(cam.get("enabled", False)) or not bool(cfg.get("enabled", False)):
        return None
    topic = cd.topico_instancias(config)    # a MESMA regra que o gravador e o verificador usam para assinar (#104)
    return AnotadorInstancias(camera_prim, frame_id=str(cam.get("frame_id", "drone_camera")), topic=topic,
                              hz=float(cfg.get("hz", cd.INSTANCIAS_HZ_PADRAO)), raiz_pedestres=raiz_pedestres,
                              graph_path=str(cam.get("graph_path", "/Graph/ROS_Camera")),
                              resolucao=(int(cam.get("width", 1280)), int(cam.get("height", 720))))
