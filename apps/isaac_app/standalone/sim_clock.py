"""Publica o tempo de SIMULACAO (fisica) em /clock (rosgraph_msgs/Clock), um por quadro renderizado.

O projeto roda todos os nos ROS com use_sim_time:=false (carimbos em tempo de parede); a simulacao anda a
0,3-0,8x do tempo real, entao converter parede -> simulacao exige o relogio da simulacao. Com o /clock, qualquer
no mede a taxa sim/parede (scripts/v2_flight_check.py, v2_run_recorder) sem depender do log do Isaac.
"""
from __future__ import annotations


class SimClockPublisher:
    def __init__(self, topic: str = "/clock"):
        self._topic = topic
        self._node = None
        self._pub = None
        self._Clock = None
        self._warned = False

    def _ensure(self) -> bool:
        if self._pub is not None:
            return True
        try:
            import rclpy
            from rclpy.node import Node
            from rosgraph_msgs.msg import Clock

            try:
                rclpy.init(args=None)
            except Exception:
                pass
            self._node = Node("isaac_sim_clock")
            self._pub = self._node.create_publisher(Clock, self._topic, 10)
            self._Clock = Clock
            return True
        except Exception as e:  # noqa: BLE001
            if not self._warned:
                print(f"[clock] publisher indisponivel ({e})")
                self._warned = True
            return False

    def tick(self, sim_time_s: float) -> None:
        if not self._ensure():
            return
        try:
            msg = self._Clock()
            sec = int(sim_time_s)
            msg.clock.sec = sec
            msg.clock.nanosec = int((sim_time_s - sec) * 1e9)
            self._pub.publish(msg)
        except Exception as e:  # noqa: BLE001
            if not self._warned:
                print(f"[clock] falha ao publicar ({e})")
                self._warned = True
