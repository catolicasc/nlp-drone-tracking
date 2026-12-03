"""Sensores para desvio de obstaculos: LiDAR 3D RTX e range finder para baixo.

Configurados em sensors.lidar e sensors.range_down do sim.yaml; montados no
corpo do drone (mesmo prim da camera) e publicados em ROS 2 pelo bridge do
Isaac (LiDAR) ou por rclpy dentro do app (Range).
"""
from __future__ import annotations

import time

import omni.usd


def _stage():
    return omni.usd.get_context().get_stage()


def _is_prim_path_valid(prim_path: str) -> bool:
    prim = _stage().GetPrimAtPath(prim_path)
    return prim is not None and prim.IsValid()


def _mount_parent(drone_prim_path: str) -> str:
    for p in (f"{drone_prim_path}/body", f"{drone_prim_path}/base_link", drone_prim_path):
        if _is_prim_path_valid(p):
            return p
    return drone_prim_path


def setup_lidar(config: dict, drone_prim_path: str = "/World/quadrotor") -> str | None:
    """LiDAR 3D RTX (OmniLidar) no corpo do drone, publicado em ROS 2.

    sensors.lidar: config/variant (SUPPORTED_LIDAR_CONFIGS do
    isaacsim.sensors.experimental.rtx, ex. OS1 / OS1_REV6_32ch10hz512res),
    position (m, frame do corpo), namespace, topic (PointCloud2) e scan_topic
    (LaserScan, opcional). Retorna o caminho do prim ou None.
    """
    cfg = ((config or {}).get("sensors", {}) or {}).get("lidar", {}) or {}
    if not bool(cfg.get("enabled", False)):
        return None
    try:
        from isaacsim.sensors.experimental.rtx import Lidar
        import omni.graph.core as og
        from omni.usd import get_stage_next_free_path
    except Exception as e:  # noqa: BLE001
        print(f"[lidar] extensao RTX/ROS2 indisponivel ({e}); LiDAR desativado")
        return None

    parent = _mount_parent(drone_prim_path)
    prim_path = f"{parent}/{cfg.get('name', 'lidar')}"
    pos = cfg.get("position", [0.0, 0.0, 0.08])
    try:
        lidar = Lidar.create(
            path=prim_path,
            config=str(cfg.get("config", "OS1")),
            variant=cfg.get("variant") or None,
            translations=[[float(pos[0]), float(pos[1]), float(pos[2])]],
            orientations=[[1.0, 0.0, 0.0, 0.0]],
            tick_rate=float(cfg["tick_rate_hz"]) if "tick_rate_hz" in cfg else None,
        )
        # render product dedicado ao sensor RTX (resolucao e ignorada pelo lidar)
        import omni.replicator.core as rep

        rp = rep.create.render_product(camera=lidar.paths[0], resolution=(1, 1), name="rtx_lidar_drone")
        rp_path = str(getattr(rp, "path", rp))
    except Exception as e:  # noqa: BLE001
        print(f"[lidar] falha ao criar OmniLidar ({e}); LiDAR desativado")
        return None

    ns = str(cfg.get("namespace", "drone/lidar"))
    frame_id = str(cfg.get("frame_id", "drone_lidar"))
    graph_path = get_stage_next_free_path(_stage(), cfg.get("graph_path", "/Graph/ROS_Lidar"), "")
    keys = og.Controller.Keys
    nodes = [
        ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
        ("Context", "isaacsim.ros2.bridge.ROS2Context"),
        ("Points", "isaacsim.ros2.bridge.ROS2RtxLidarHelper"),
    ]
    values = [
        ("Points.inputs:renderProductPath", rp_path),
        ("Points.inputs:type", "point_cloud"),
        ("Points.inputs:topicName", str(cfg.get("topic", "points"))),
        ("Points.inputs:nodeNamespace", ns),
        ("Points.inputs:frameId", frame_id),
        ("Points.inputs:resetSimulationTimeOnStop", True),
    ]
    connect = [
        ("OnPlaybackTick.outputs:tick", "Points.inputs:execIn"),
        ("Context.outputs:context", "Points.inputs:context"),
    ]
    scan_topic = str(cfg.get("scan_topic", "") or "")
    if scan_topic:
        nodes.append(("Scan", "isaacsim.ros2.bridge.ROS2RtxLidarHelper"))
        values += [
            ("Scan.inputs:renderProductPath", rp_path),
            ("Scan.inputs:type", "laser_scan"),
            ("Scan.inputs:topicName", scan_topic),
            ("Scan.inputs:nodeNamespace", ns),
            ("Scan.inputs:frameId", frame_id),
            ("Scan.inputs:resetSimulationTimeOnStop", True),
        ]
        connect += [
            ("OnPlaybackTick.outputs:tick", "Scan.inputs:execIn"),
            ("Context.outputs:context", "Scan.inputs:context"),
        ]
    og.Controller.edit(
        {"graph_path": graph_path, "evaluator_name": "execution"},
        {keys.CREATE_NODES: nodes, keys.SET_VALUES: values, keys.CONNECT: connect},
    )
    visual = str(cfg.get("visual_usd", "") or "").strip()
    if visual:
        try:
            from spawn.visuals import attach_visual

            off = cfg.get("visual_offset", [0.0, 0.0, 0.0])
            attach_visual(
                parent,
                visual,
                name=f"{cfg.get('name', 'lidar')}_visual",
                prim_in_usd=cfg.get("visual_prim") or None,
                translation=[float(pos[i]) + float(off[i]) for i in range(3)],
                rotate_xyz_deg=cfg.get("visual_rotate_xyz_deg"),
                project_root=str((config or {}).get("_project_root", "") or ""),
            )
        except Exception as e:  # noqa: BLE001
            print(f"[lidar] visual falhou ({e})")
    extra = f" e /{ns}/{scan_topic}" if scan_topic else ""
    print(f"[lidar] {cfg.get('config', 'OS1')}/{cfg.get('variant', '')} em {prim_path} -> /{ns}/{cfg.get('topic', 'points')}{extra}")
    return prim_path


class RangeDownPublisher:
    """Range finder para baixo (IsaacRaycastSensor) publicado como sensor_msgs/Range.

    Mede a altura real acima do solo (AGL): o PX4 so conhece a altitude em
    relacao a origem, e no relevo a diferenca chega a 20 m. `tick()` deve ser
    chamado a cada frame renderizado (publica no maximo a `rate_hz`).
    """

    def __init__(self, prim_path: str, topic: str, frame_id: str, min_range: float, max_range: float, rate_hz: float):
        self._prim_path = prim_path
        self._topic = topic
        self._frame_id = frame_id
        self._min, self._max = float(min_range), float(max_range)
        self._period = 1.0 / max(1.0, float(rate_hz))
        self._last = 0.0
        self._sensor = None
        self._node = None
        self._pub = None
        self._Range = None
        self._warned = False

    def _ensure(self) -> bool:
        if self._pub is not None:
            return True
        try:
            import rclpy
            from rclpy.node import Node
            from sensor_msgs.msg import Range
            from isaacsim.sensors.experimental.physics import RaycastSensor

            if not rclpy.ok():  # contexto global ja iniciado por outro componente do app = reutilizar
                rclpy.init(args=None)
            self._node = Node("isaac_range_down")
            self._pub = self._node.create_publisher(Range, self._topic, 10)
            self._sensor = RaycastSensor(self._prim_path)
            self._Range = Range
            return True
        except Exception as e:  # noqa: BLE001
            if not self._warned:
                print(f"[range_down] publisher indisponivel ({e})")
                self._warned = True
            return False

    def tick(self) -> None:
        now = time.monotonic()
        if now - self._last < self._period or not self._ensure():
            return
        self._last = now
        try:
            data = self._sensor.get_data()
            depths = data.get("depths")
            if depths is None or len(depths) == 0:
                return
            d = float(depths[0])
            msg = self._Range()
            msg.header.stamp = self._node.get_clock().now().to_msg()
            msg.header.frame_id = self._frame_id
            msg.radiation_type = self._Range.INFRARED
            msg.field_of_view = 0.03
            msg.min_range, msg.max_range = self._min, self._max
            # sem acerto o sensor devolve 0/inf: publica +inf (REP 117)
            msg.range = d if (d > 0.0 and d <= self._max) else float("inf")
            self._pub.publish(msg)
        except Exception as e:  # noqa: BLE001
            if not self._warned:
                print(f"[range_down] falha ao publicar ({e})")
                self._warned = True


def setup_range_down(config: dict, drone_prim_path: str = "/World/quadrotor") -> RangeDownPublisher | None:
    """Raio unico para baixo (sensors.range_down): altura acima do solo."""
    cfg = ((config or {}).get("sensors", {}) or {}).get("range_down", {}) or {}
    if not bool(cfg.get("enabled", False)):
        return None
    try:
        from isaacsim.sensors.experimental.physics import Raycast
    except Exception as e:  # noqa: BLE001
        print(f"[range_down] isaacsim.sensors.experimental.physics indisponivel ({e})")
        return None
    parent = _mount_parent(drone_prim_path)
    prim_path = f"{parent}/{cfg.get('name', 'range_down')}"
    pos = cfg.get("position", [0.0, 0.0, -0.05])
    min_r, max_r = float(cfg.get("min_range_m", 0.1)), float(cfg.get("max_range_m", 40.0))
    try:
        Raycast(
            prim_path,
            translations=[[float(pos[0]), float(pos[1]), float(pos[2])]],
            min_range=min_r,
            max_range=max_r,
            ray_origins=[[0.0, 0.0, 0.0]],
            ray_directions=[[0.0, 0.0, -1.0]],
            output_frame="SENSOR",
        )
    except Exception as e:  # noqa: BLE001
        print(f"[range_down] falha ao criar IsaacRaycastSensor ({e})")
        return None
    topic = str(cfg.get("topic", "/drone/range_down"))
    print(f"[range_down] raio -Z em {prim_path} -> {topic} (max {max_r:g} m)")
    return RangeDownPublisher(
        prim_path, topic, str(cfg.get("frame_id", "drone_range_down")), min_r, max_r, float(cfg.get("rate_hz", 20.0))
    )
