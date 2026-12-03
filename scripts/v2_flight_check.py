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


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--alt", type=float, default=3.0)
    ap.add_argument("--hover-s", type=float, default=40.0, help="tempo de hover em segundos de simulacao")
    ap.add_argument("--tol", type=float, default=0.3, help="erro medio de altitude aceito no hover (m)")
    ap.add_argument("--leg-m", type=float, default=0.0, help="se > 0, depois do hover voa uma perna de N m em +x e segura 10 s")
    ap.add_argument("--warmup-s", type=float, default=25.0, help="espera (s de simulacao) antes de armar, para o EKF convergir")
    ap.add_argument("--tag", default="")
    args = ap.parse_args()

    rclpy.init()
    n = Node("v2_flight_check")
    st: dict = {}
    clk = {"t": 0.0}
    samples: list[tuple[float, float, float, float, float, float]] = []  # (t_sim, x, y, z, roll, pitch)

    def on_pose(m: PoseStamped) -> None:
        q = m.pose.orientation
        roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
        pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
        p = m.pose.position
        samples.append((clk["t"], p.x, p.y, p.z, roll, pitch))

    qos_state = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    n.create_subscription(State, "/mavros/state", lambda m: st.update(connected=m.connected, armed=m.armed, mode=m.mode), qos_state)
    n.create_subscription(Clock, "/clock", lambda m: clk.update(t=m.clock.sec + m.clock.nanosec * 1e-9), 10)
    n.create_subscription(PoseStamped, "/mavros/local_position/pose", on_pose, qos_profile_sensor_data)

    def spin(cond, timeout_wall: float, publish=None) -> bool:
        t0 = time.time()
        while time.time() - t0 < timeout_wall:
            if publish:
                publish()
            rclpy.spin_once(n, timeout_sec=0.02)
            if cond():
                return True
        return False

    pub = n.create_publisher(PoseStamped, "/mavros/setpoint_position/local", 10)
    mode = n.create_client(SetMode, "/mavros/set_mode")
    arm = n.create_client(CommandBool, "/mavros/cmd/arming")
    sp = PoseStamped()
    sp.header.frame_id = "map"
    sp.pose.position.z = float(args.alt)
    sp.pose.orientation.w = 1.0

    def publish() -> None:
        sp.header.stamp = n.get_clock().now().to_msg()
        pub.publish(sp)

    if not spin(lambda: st.get("connected") and clk["t"] > 0 and samples, 90.0):
        print("FALHA: sem MAVROS conectado/clock/pose")
        return 1
    spin(lambda: clk["t"] >= args.warmup_s, 900.0, publish)
    mode.wait_for_service(5.0)
    arm.wait_for_service(5.0)
    for _ in range(10):
        mode.call_async(SetMode.Request(base_mode=0, custom_mode="OFFBOARD"))
        spin(lambda: st.get("mode") == "OFFBOARD", 1.0, publish)
        if st.get("mode") == "OFFBOARD":
            break
    for _ in range(40):
        arm.call_async(CommandBool.Request(value=True))
        spin(lambda: st.get("armed"), 2.0, publish)
        if st.get("armed"):
            break
    if not st.get("armed"):
        print(f"FALHA: nao armou (mode={st.get('mode')})")
        return 1

    t_arm_sim, t_arm_wall = clk["t"], time.time()
    z0 = samples[-1][3]
    reached = {"t": None}

    def got_alt() -> bool:
        if reached["t"] is None and samples and samples[-1][3] >= z0 + 0.9 * (args.alt - z0):
            reached["t"] = clk["t"]
        return reached["t"] is not None

    spin(got_alt, 600.0, publish)
    t_hover0 = clk["t"]
    spin(lambda: clk["t"] - t_hover0 >= args.hover_s, 1800.0, publish)
    t_hover1 = clk["t"]
    leg = None
    if args.leg_m > 0:
        # perna em +x: tempo ate chegar a 0,5 m do alvo, overshoot e inclinacao/velocidade maximas
        x0 = samples[-1][1]
        sp.pose.position.x = x0 + args.leg_m
        t_leg0 = clk["t"]
        reached_leg = {"t": None}

        def got_leg() -> bool:
            if reached_leg["t"] is None and abs(samples[-1][1] - (x0 + args.leg_m)) < 0.5:
                reached_leg["t"] = clk["t"]
            return reached_leg["t"] is not None and clk["t"] - reached_leg["t"] >= 10.0

        spin(got_leg, 1800.0, publish)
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
        spin(lambda: abs(samples[-1][1] - x0) < 0.5, 1800.0, publish)
    wall_flight = time.time() - t_arm_wall
    sim_flight = clk["t"] - t_arm_sim

    mode.call_async(SetMode.Request(base_mode=0, custom_mode="AUTO.LAND"))
    t_land0 = clk["t"]
    landed = spin(lambda: not st.get("armed"), 600.0)
    t_land1 = clk["t"]

    arr = np.array(samples)
    hov = arr[(arr[:, 0] >= t_hover0 + 5) & (arr[:, 0] <= t_hover1)]
    climb = arr[(arr[:, 0] >= t_arm_sim) & (arr[:, 0] <= t_hover0)]
    over = float(climb[:, 3].max() - args.alt) if len(climb) else float("nan")
    ok = bool(landed and len(hov) > 5 and abs(hov[:, 3].mean() - args.alt) <= args.tol)
    print(f"[flight-check{(' ' + args.tag) if args.tag else ''}] alt={args.alt:.1f} m")
    print(f"  subida a 90%: {('%.1f s' % (reached['t'] - t_arm_sim)) if reached['t'] else 'NAO ATINGIU'} (sim)  overshoot={over:+.2f} m")
    if len(hov):
        print(f"  hover ({len(hov)} amostras): z medio={hov[:, 3].mean():.3f} m (erro {hov[:, 3].mean() - args.alt:+.3f}) "
              f"desvio z={hov[:, 3].std():.3f} m  deriva xy: desvio={np.hypot(hov[:, 1].std(), hov[:, 2].std()):.3f} m "
              f"max|roll|,|pitch|={np.degrees(np.abs(hov[:, 4:6]).max()):.1f} graus")
    if leg:
        print(f"  perna +{args.leg_m:.0f} m: chegou a 0,5 m em {('%.1f s' % leg['t']) if leg['t'] else 'NAO CHEGOU'} (sim), "
              f"overshoot={leg['overshoot']:+.2f} m, vmax={leg['vmax']:.2f} m/s, max inclinacao={leg['tilt']:.1f} graus, "
              f"max|erro z|={leg['zdev']:.2f} m")
    print(f"  pouso: {'desarmou' if landed else 'NAO DESARMOU'} em {t_land1 - t_land0:.1f} s (sim)")
    print(f"  taxa no voo: {sim_flight:.1f} s sim / {wall_flight:.1f} s parede = {sim_flight / wall_flight:.2f}x")
    print("RESULTADO:", "OK" if ok else "FALHA")
    n.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
