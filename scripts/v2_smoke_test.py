#!/usr/bin/env python3
"""Smoke test da pilha V2 (rodar no WSL/Linux com ROS 2, via scripts/v2_smoke_test.sh).

Verifica, nesta ordem:
  1. câmera do Isaac chegando por ROS 2 (/drone/camera/image_raw) — taxa e tamanho;
  2. MAVROS conectado ao PX4 (/mavros/state) e pose local;
  3. (--fly) OFFBOARD + arm + decolagem até --alt metros + AUTO.LAND.

Uso: v2_smoke_test.py [--fly] [--alt 2.0] [--seconds 15]
Sai com código 0 se tudo que foi pedido passou.
"""
from __future__ import annotations

import argparse
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, SetMode
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--fly", action="store_true", help="decola em OFFBOARD e pousa")
    ap.add_argument("--alt", type=float, default=2.0)
    ap.add_argument("--seconds", type=float, default=15.0, help="tempo em voo antes de pousar")
    ap.add_argument("--cam-seconds", type=float, default=10.0)
    args = ap.parse_args()

    rclpy.init()
    n = Node("v2_smoke_test")
    ok = True

    cam = {"n": 0, "shape": None}
    st: dict = {}
    pose: dict = {}

    def on_img(m: Image) -> None:
        cam["n"] += 1
        cam["shape"] = (m.width, m.height, m.encoding, len(m.data))

    n.create_subscription(Image, "/drone/camera/image_raw", on_img, 10)
    # /mavros/state e RELIABLE + TRANSIENT_LOCAL e, com use_sim_time e o
    # relogio do lockstep lento, pode so chegar como amostra retida: casar a
    # durabilidade para receber o ultimo estado.
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

    qos_state = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    n.create_subscription(State, "/mavros/state", lambda m: st.update(connected=m.connected, armed=m.armed, mode=m.mode), qos_state)
    n.create_subscription(
        PoseStamped, "/mavros/local_position/pose", lambda m: pose.update(z=m.pose.position.z), qos_profile_sensor_data
    )

    def spin(sec: float, publish=None) -> None:
        t0 = time.time()
        while time.time() - t0 < sec:
            if publish:
                publish()
            rclpy.spin_once(n, timeout_sec=0.05)

    # 1. câmera
    spin(args.cam_seconds)
    hz = cam["n"] / args.cam_seconds
    print(f"[1/3] câmera: {cam['n']} frames em {args.cam_seconds:.0f}s = {hz:.1f} Hz, img={cam['shape']}")
    if cam["n"] == 0:
        ok = False
        print("      FALHA: nenhum frame. Isaac em PLAY? PX4 conectado (lockstep)? peers DDS corretos?")

    # 2. MAVROS
    print(f"[2/3] mavros: {st or 'sem /mavros/state'} pose={pose or 'sem pose'}")
    if not st.get("connected"):
        ok = False
        print("      FALHA: MAVROS não conectado ao PX4 (./scripts/v2_start_px4.sh e ./scripts/v2_start_mavros.sh).")

    # 3. voo
    if args.fly and ok:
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

        spin(2.0, publish)
        mode.wait_for_service(5.0)
        arm.wait_for_service(5.0)
        for _ in range(10):
            mode.call_async(SetMode.Request(base_mode=0, custom_mode="OFFBOARD"))
            spin(0.5, publish)
            if st.get("mode") == "OFFBOARD":
                break
        for _ in range(10):
            arm.call_async(CommandBool.Request(value=True))
            spin(0.7, publish)
            if st.get("armed"):
                break
        print(f"      mode={st.get('mode')} armed={st.get('armed')}")
        spin(args.seconds, publish)
        z = pose.get("z", float("nan"))
        print(f"[3/3] voo: após {args.seconds:.0f}s z={z:.2f} m (alvo {args.alt:.1f})")
        if not (st.get("armed") and z > 0.5 * args.alt):
            ok = False
            print("      FALHA: drone não subiu.")
        mode.call_async(SetMode.Request(base_mode=0, custom_mode="AUTO.LAND"))
        t0 = time.time()
        while time.time() - t0 < 40 and st.get("armed"):
            rclpy.spin_once(n, timeout_sec=0.1)
        print(f"      pouso: z={pose.get('z', float('nan')):.2f} armed={st.get('armed')}")
    elif args.fly:
        print("[3/3] voo: pulado (pré-requisitos falharam)")

    n.destroy_node()
    rclpy.shutdown()
    print("RESULTADO:", "OK" if ok else "FALHA")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
