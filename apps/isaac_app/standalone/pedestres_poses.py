"""Trajetoria dos pedestres IRA em `/people/poses` (issue #93, epico #91): GT dinamico dos pedestres.

O runtime `omni.anim.behavior.core` move os personagens no Fabric, nao no USD (ler o xform USD devolve sempre a
pose de spawn: falso "parado", ver `_diag_people_motion` em `main.py`). A posicao vem do agente de comportamento
(`get_agent(rig).get_world_translation()`), a mesma fonte do diagnostico, a cada `hz` (padrao 2 Hz) de tempo de
SIMULACAO. Mensagem: `std_msgs/String` com o JSON de `cena_dinamica.montar_poses` (tempo de simulacao + lista
{prim, x, y, z, v}); o `v2_run_recorder` grava `pedestres.csv`.

Por que String/JSON e nao `geometry_msgs/PoseArray`: o PoseArray nao carrega identidade por pedestre (so a ordem do
array) nem velocidade, e a identidade (`pedestrians_<i>`) e o que casa a trajetoria com o `pedestrians_spawn` do GT.
Pedestre sem agente de comportamento NAO tem pose inventada (a do USD seria a de spawn): fica fora da mensagem e o
app avisa uma vez.
"""
from __future__ import annotations

from typing import Any, Sequence

from v2_vlm_drone import cena_dinamica as cd  # contrato compartilhado (so formato; sem ROS/Isaac)


class PublicadorPoses:
    """Le as poses dos rigs do censo e publica a cada `hz` de tempo de simulacao (chamado no callback de render)."""

    def __init__(self, rigs: Sequence[tuple[str, str]], *, topic: str, hz: float, timeline: Any) -> None:
        self._rigs = [(str(inst), str(rig)) for inst, rig in rigs]   # (prim da instancia, rig que o Fabric move)
        self._topic = topic
        self._hz = float(hz)
        self._timeline = timeline
        self._bh: Any = None
        self._pub: Any = None
        self._String: Any = None
        self._ultimo_s: float | None = None
        self._sem_agente: set[str] = set()
        self._desligado = False
        self.publicadas = 0

    def _garantir(self) -> bool:
        if self._pub is not None:
            return True
        try:
            import omni.anim.behavior.core as behavior
            import rclpy
            from rclpy.node import Node
            from std_msgs.msg import String

            self._bh = behavior.acquire_interface()
            if not rclpy.ok():  # contexto global ja iniciado por outro componente do app = reutilizar
                rclpy.init(args=None)
            self._pub = Node("isaac_people_poses").create_publisher(String, self._topic, 10)
            self._String = String
        except Exception as exc:  # noqa: BLE001 - sem o runtime de comportamento nao ha trajetoria a publicar
            print(f"[poses] ERRO: publicador de poses indisponivel ({exc!r}); {self._topic} NAO sera publicado", flush=True)
            self._desligado = True
            return False
        print(f"[poses] {len(self._rigs)} pedestre(s) -> {self._topic} (std_msgs/String JSON, {self._hz:g} Hz de simulacao)",
              flush=True)
        return True

    def _ler(self) -> list[dict[str, Any]]:
        leituras = []
        for inst, rig in self._rigs:
            agent = self._bh.get_agent(rig)
            if not agent:
                if rig not in self._sem_agente:
                    self._sem_agente.add(rig)
                    print(f"[poses] AVISO: {rig} sem agente de comportamento; fora de {self._topic}", flush=True)
                continue
            x, y, z = agent.get_world_translation()
            leituras.append({"prim": inst, "x": x, "y": y, "z": z, "v": agent.get_speed()})
        return cd.ordenar_por_prim(leituras)

    def tick(self) -> None:
        """Chamado a cada NEW_FRAME; publica se passou 1/hz de simulacao desde a ultima amostra."""
        if self._desligado:
            return
        t = float(self._timeline.get_current_time())
        if not cd.deve_publicar(t, self._ultimo_s, self._hz) or not self._garantir():
            return
        self._ultimo_s = t
        leituras = self._ler()
        if not leituras:
            return
        msg = self._String()
        msg.data = cd.montar_poses(t, leituras)
        self._pub.publish(msg)
        self.publicadas += 1
        if self.publicadas in (1, 20):
            print(f"[poses] #{self.publicadas} t_sim={t:.2f} s: {len(leituras)} pedestre(s), 1o={leituras[0]['prim']} "
                  f"({leituras[0]['x']:.1f}, {leituras[0]['y']:.1f})", flush=True)


def setup_poses(config: dict, rigs: Sequence[tuple[str, str]], timeline: Any) -> PublicadorPoses | None:
    """`ros2.people_poses.enabled` com pedestres IRA no censo; sem pedestres ou desligado = None."""
    cfg = ((config or {}).get("ros2") or {}).get("people_poses") or {}
    if not bool((config or {}).get("ros2", {}).get("enabled", True)) or not bool(cfg.get("enabled", False)) or not rigs:
        return None
    return PublicadorPoses(rigs, topic=cd.TOPICO_POSES, hz=float(cfg.get("hz", cd.POSES_HZ_PADRAO)), timeline=timeline)
