#!/usr/bin/env python3
"""Qualidade de voo em malha fechada (rodar no WSL/Linux com ROS 2, via scripts/v2_flight_check.sh).

Decola em OFFBOARD ate --alt, pende (hover) por --hover-s segundos de SIMULACAO, pousa em AUTO.LAND e
resume, em tempo de simulacao (/clock): tempo de subida, overshoot, erro e desvio da altitude no hover,
deriva horizontal, inclinacao maxima e a taxa sim/parede. Serve para conferir que uma mudanca de fisica ou
de taxa (physics_hz, sensores, colisao do drone; issue #44) nao degradou o voo do PX4.

Uso: v2_flight_check.py [--alt 3] [--hover-s 40] [--warmup-s 25] [--tag nome]
Sai com 0 se decolou, pairou dentro de --tol (m) e pousou desarmado.
"""
from __future__ import annotations

import argparse
import math
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, SetMode
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock


def _parse_args() -> argparse.Namespace:
    ap = argparse.ArgumentParser()
    ap.add_argument("--alt", type=float, default=3.0)
    ap.add_argument("--hover-s", type=float, default=40.0, help="tempo de hover em segundos de simulacao")
    ap.add_argument("--tol", type=float, default=0.3, help="erro medio de altitude aceito no hover (m)")
    ap.add_argument("--leg-m", type=float, default=0.0, help="se > 0, depois do hover voa uma perna de N m em +x e segura 10 s")
    ap.add_argument("--warmup-s", type=float, default=25.0, help="espera (s de simulacao) antes de armar, para o EKF convergir")
    ap.add_argument("--tag", default="")
    return ap.parse_args()


class _FlightCheck:
    """Nó de verificação: assinaturas (estado, /clock, pose), setpoint e as etapas do voo."""

    def __init__(self, args: argparse.Namespace) -> None:
        self.args = args
        self.n = Node("v2_flight_check")
        self.st: dict = {}
        self.clk = {"t": 0.0}
        # (t_sim, x, y, z, roll, pitch)
        self.samples: list[tuple[float, float, float, float, float, float]] = []

        qos_state = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.n.create_subscription(State, "/mavros/state", lambda m: self.st.update(connected=m.connected, armed=m.armed, mode=m.mode), qos_state)
        self.n.create_subscription(Clock, "/clock", lambda m: self.clk.update(t=m.clock.sec + m.clock.nanosec * 1e-9), 10)
        self.n.create_subscription(PoseStamped, "/mavros/local_position/pose", self._on_pose, qos_profile_sensor_data)

        self.pub = self.n.create_publisher(PoseStamped, "/mavros/setpoint_position/local", 10)
        self.mode = self.n.create_client(SetMode, "/mavros/set_mode")
        self.arm = self.n.create_client(CommandBool, "/mavros/cmd/arming")
        self.sp = PoseStamped()
        self.sp.header.frame_id = "map"
        self.sp.pose.position.z = float(args.alt)
        self.sp.pose.orientation.w = 1.0

    def _on_pose(self, m: PoseStamped) -> None:
        q = m.pose.orientation
        roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
        pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
        p = m.pose.position
        self.samples.append((self.clk["t"], p.x, p.y, p.z, roll, pitch))

    def publish(self) -> None:
        self.sp.header.stamp = self.n.get_clock().now().to_msg()
        self.pub.publish(self.sp)

    def spin(self, cond, timeout_wall: float, publish: bool = False) -> bool:
        """Gira o nó até `cond()` (ou o timeout de parede); `publish` repete o setpoint a cada volta."""
        t0 = time.time()
        while time.time() - t0 < timeout_wall:
            if publish:
                self.publish()
            rclpy.spin_once(self.n, timeout_sec=0.02)
            if cond():
                return True
        return False

    def conectar_e_armar(self) -> bool:
        """Espera MAVROS/clock/pose, aquece o EKF, entra em OFFBOARD e arma; False (com mensagem) se falhar."""
        st, clk, samples = self.st, self.clk, self.samples
        if not self.spin(lambda: st.get("connected") and clk["t"] > 0 and samples, 90.0):
            print("FALHA: sem MAVROS conectado/clock/pose")
            return False
        self.spin(lambda: clk["t"] >= self.args.warmup_s, 900.0, True)
        self.mode.wait_for_service(5.0)
        self.arm.wait_for_service(5.0)
        for _ in range(10):
            self.mode.call_async(SetMode.Request(base_mode=0, custom_mode="OFFBOARD"))
            self.spin(lambda: st.get("mode") == "OFFBOARD", 1.0, True)
            if st.get("mode") == "OFFBOARD":
                break
        for _ in range(40):
            self.arm.call_async(CommandBool.Request(value=True))
            self.spin(lambda: st.get("armed"), 2.0, True)
            if st.get("armed"):
                break
        if not st.get("armed"):
            print(f"FALHA: nao armou (mode={st.get('mode')})")
            return False
        return True

    def voar_perna(self) -> dict:
        """Perna em +x: tempo ate chegar a 0,5 m do alvo, overshoot e inclinacao/velocidade maximas."""
        args, clk, samples, sp = self.args, self.clk, self.samples, self.sp
        x0 = samples[-1][1]
        sp.pose.position.x = x0 + args.leg_m
        t_leg0 = clk["t"]
        reached_leg = {"t": None}

        def got_leg() -> bool:
            if reached_leg["t"] is None and abs(samples[-1][1] - (x0 + args.leg_m)) < 0.5:
                reached_leg["t"] = clk["t"]
            return reached_leg["t"] is not None and clk["t"] - reached_leg["t"] >= 10.0

        self.spin(got_leg, 1800.0, True)
        seg = np.array([r for r in samples if r[0] >= t_leg0])
        dec = seg[np.concatenate(([True], np.diff(np.floor(seg[:, 0] / 0.2)) > 0))]   # 1 amostra por 0,2 s de simulacao
        vx = np.diff(dec[:, 1]) / np.maximum(np.diff(dec[:, 0]), 1e-3)
        leg = {
            "t": (reached_leg["t"] - t_leg0) if reached_leg["t"] else None,
            "overshoot": float(seg[:, 1].max() - (x0 + args.leg_m)),
            "tilt": float(np.degrees(np.abs(seg[:, 4:6]).max())),
            "vmax": float(np.abs(vx).max()) if len(vx) else float("nan"),
            "zdev": float(np.abs(seg[:, 3] - args.alt).max()),
        }
        sp.pose.position.x = x0
        self.spin(lambda: abs(samples[-1][1] - x0) < 0.5, 1800.0, True)
        return leg

    def decolar_e_pairar(self) -> dict:
        """Sobe ate --alt, pende --hover-s s de simulacao (e a perna, se pedida); devolve os marcos de tempo."""
        args, clk, samples = self.args, self.clk, self.samples
        t_arm_sim, t_arm_wall = clk["t"], time.time()
        z0 = samples[-1][3]
        reached = {"t": None}

        def got_alt() -> bool:
            if reached["t"] is None and samples and samples[-1][3] >= z0 + 0.9 * (args.alt - z0):
                reached["t"] = clk["t"]
            return reached["t"] is not None

        self.spin(got_alt, 600.0, True)
        t_hover0 = clk["t"]
        self.spin(lambda: clk["t"] - t_hover0 >= args.hover_s, 1800.0, True)
        t_hover1 = clk["t"]
        leg = self.voar_perna() if args.leg_m > 0 else None
        return {
            "t_arm_sim": t_arm_sim, "reached": reached["t"], "t_hover0": t_hover0, "t_hover1": t_hover1, "leg": leg,
            "wall_flight": time.time() - t_arm_wall, "sim_flight": clk["t"] - t_arm_sim,
        }

    def pousar(self) -> tuple[bool, float]:
        """AUTO.LAND ate desarmar; devolve (pousou, duracao em s de simulacao)."""
        self.mode.call_async(SetMode.Request(base_mode=0, custom_mode="AUTO.LAND"))
        t_land0 = self.clk["t"]
        landed = self.spin(lambda: not self.st.get("armed"), 600.0)
        return landed, self.clk["t"] - t_land0

    def relatorio(self, voo: dict, landed: bool, t_land: float) -> bool:
        """Imprime o resumo do voo e devolve True se pairou dentro de --tol e pousou desarmado."""
        args = self.args
        arr = np.array(self.samples)
        t_arm_sim, t_hover0, t_hover1, leg = voo["t_arm_sim"], voo["t_hover0"], voo["t_hover1"], voo["leg"]
        hov = arr[(arr[:, 0] >= t_hover0 + 5) & (arr[:, 0] <= t_hover1)]
        climb = arr[(arr[:, 0] >= t_arm_sim) & (arr[:, 0] <= t_hover0)]
        over = float(climb[:, 3].max() - args.alt) if len(climb) else float("nan")
        ok = bool(landed and len(hov) > 5 and abs(hov[:, 3].mean() - args.alt) <= args.tol)
        print(f"[flight-check{(' ' + args.tag) if args.tag else ''}] alt={args.alt:.1f} m")
        print(f"  subida a 90%: {('%.1f s' % (voo['reached'] - t_arm_sim)) if voo['reached'] else 'NAO ATINGIU'} (sim)  overshoot={over:+.2f} m")
        if len(hov):
            print(f"  hover ({len(hov)} amostras): z medio={hov[:, 3].mean():.3f} m (erro {hov[:, 3].mean() - args.alt:+.3f}) "
                  f"desvio z={hov[:, 3].std():.3f} m  deriva xy: desvio={np.hypot(hov[:, 1].std(), hov[:, 2].std()):.3f} m "
                  f"max|roll|,|pitch|={np.degrees(np.abs(hov[:, 4:6]).max()):.1f} graus")
        if leg:
            print(f"  perna +{args.leg_m:.0f} m: chegou a 0,5 m em {('%.1f s' % leg['t']) if leg['t'] else 'NAO CHEGOU'} (sim), "
                  f"overshoot={leg['overshoot']:+.2f} m, vmax={leg['vmax']:.2f} m/s, max inclinacao={leg['tilt']:.1f} graus, "
                  f"max|erro z|={leg['zdev']:.2f} m")
        print(f"  pouso: {'desarmou' if landed else 'NAO DESARMOU'} em {t_land:.1f} s (sim)")
        print(f"  taxa no voo: {voo['sim_flight']:.1f} s sim / {voo['wall_flight']:.1f} s parede = {voo['sim_flight'] / voo['wall_flight']:.2f}x")
        print("RESULTADO:", "OK" if ok else "FALHA")
        return ok


def main() -> int:
    args = _parse_args()
    rclpy.init()
    fc = _FlightCheck(args)
    if not fc.conectar_e_armar():
        return 1
    voo = fc.decolar_e_pairar()
    landed, t_land = fc.pousar()
    ok = fc.relatorio(voo, landed, t_land)
    fc.n.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
