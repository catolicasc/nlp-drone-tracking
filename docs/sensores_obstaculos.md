# Sensores para desvio de obstáculos (2026-12-02)

Três sensores montados no corpo do Iris (`/World/quadrotor/body`), todos
configurados em `sensors:` no `config/sim.yaml` e publicados em ROS 2 (chegam
ao WSL pela ponte Fast DDS como a câmera). Código: `apps/isaac_app/standalone/sensors_obstacle.py`
(LiDAR e range) e `sensors.py` (profundidade).

| Sensor | Isaac Sim 6.2 | Tópico | Msg | Taxa medida |
|---|---|---|---|---|
| Profundidade alinhada ao RGB | `ROS2CameraHelper type=depth` no mesmo render product da câmera | `/drone/camera/depth` | `sensor_msgs/Image` 32FC1 960×540 (metros) | ~10 Hz |
| LiDAR 3D | `isaacsim.sensors.experimental.rtx.Lidar` (OmniLidar), perfil Ouster **OS1 32 ch, 10 Hz, 512 pts/volta**, ±22,5° vertical, 120 m | `/drone/lidar/points` e `/drone/lidar/scan` | `PointCloud2` (xyz, ~11 k pts/volta) e `LaserScan` (512 feixes, plano horizontal) | 1,6 Hz com GUI (o sim roda abaixo do tempo real; 10 Hz em tempo de simulação) |
| Range finder para baixo | `isaacsim.sensors.experimental.physics.Raycast` (1 raio −Z, PhysX) publicado por rclpy dentro do app | `/drone/range_down` | `sensor_msgs/Range` (0,1–40 m, +inf sem acerto) | 20 Hz |

Perfis de LiDAR disponíveis no Isaac (`SUPPORTED_LIDAR_CONFIGS`): Ouster OS0/OS1/OS2
(32 ou 128 canais, 10/20 Hz, 512/1024/2048), Hesai XT32, SICK, Slamtec RPLIDAR S2E,
Velodyne VLS128, ZVISION. Trocar em `sensors.lidar.config/variant`.

Por que estes três:
- o LiDAR dá obstáculos em 360° independentemente de para onde a câmera olha
  (encosta, árvores, casa), base do mapa local do nó de desvio;
- a profundidade dá distância densa no que o VLM está vendo (frear antes de
  bater de frente; distância até a pessoa detectada);
- o range para baixo dá altura real sobre o solo: o PX4 só conhece a altitude
  relativa à origem, e no `cenario_deslizamento` o terreno sobe 20 m.

Frames: `drone_lidar`, `drone_camera`, `drone_range_down` (sem TF publicado
ainda; os offsets estão no `sim.yaml`: LiDAR +8 cm, range −5 cm, câmera no nariz).

Armadilhas encontradas:
- `Lidar.create` só autora o prim; o render product para o `ROS2RtxLidarHelper`
  é criado à parte com `omni.replicator.core.create.render_product(camera=<prim>)`.
- O `IsaacRaycastSensor` não tem nó ROS: o app publica `Range` com rclpy no
  callback de render (`RangeDownPublisher.tick`).
- Sem `rclpy.init` duplicado: o listener de `/person_found` já inicializa.

Próximo passo: nó `v2_obstacle_guard` (ROS 2, WSL) que consome estes tópicos,
mantém altura mínima sobre o solo e filtra/contorna setpoints antes do MAVROS.

## Modelos 3D (visual) dos sensores e do drone

Os sensores do Isaac são prims invisíveis; para a cena ficar coerente, o app
referencia um modelo 3D "só aparência" ao lado de cada um (`spawn/visuals.py`,
`attach_visual`). O `visual_usd` aceita arquivo local, URL ou um caminho do
catálogo do Isaac Sim (`/Isaac/...`, resolvido com `get_assets_root_path`).

| Sensor | Modelo (padrão) | Config |
|---|---|---|
| Câmera RGB-D | **Intel RealSense D455** do catálogo (`/Isaac/Sensors/RealSense/D455/rsd455.usd`, sub-prim `/Root/RSD455/Visual`, 124×26×29 mm, 77 k faces, materiais MDL) | `sensors.camera.visual_usd/visual_prim/visual_rotate_xyz_deg/visual_offset` |
| LiDAR | **Ouster OS1** do catálogo (`/Isaac/Sensors/Ouster/meshes/os1_mesh.usd`, puck 87 × 73,5 mm, base 3 cm abaixo do centro óptico) | `sensors.lidar.visual_usd/visual_offset` |
| Alternativa da câmera | gimbal gerado no Meshy (`assets/drones/gimbal_cam/gimbal_cam.usd`, 8,5 cm, já no frame da câmera USD) | comentado no `sim.yaml` |
| Drone | Iris do Pegasus (padrão); `assets/drones/sar_quad/sar_quad.usd` (Meshy) disponível em `drones[0].visual_usd` | `scripts/blender/prep_drone_assets.py` |

Outras câmeras reais no catálogo do Isaac 6.2 (`/Isaac/Sensors/...`): RealSense
D457 e D555, Stereolabs ZED X, Leopard Imaging Hawk/Owl, Luxonis OAK-D (Pro,
ToF, OAK4-D), Orbbec Gemini 2/335/335L/FemtoMega, Sensing SG2/SG3/SG5/SG8.
Todas trazem prims `Camera` com intrínsecos reais (a D455: focal 1,93 mm,
abertura 3,896 mm ≈ 90° HFOV) que podem substituir os da nossa câmera se
quisermos reproduzir um sensor específico.

Armadilhas:
- Frames: a D455 é autorada no frame do robô (+X lente, +Z cima) e o pai
  `RSD455` tem 180° em Z que **não** entra quando se referencia só o `Visual`
  (lá a lente aponta para −X). Daí `visual_rotate_xyz_deg: [0, -90, -90]`
  para o frame da câmera USD (−Z lente, +Y cima); conferido no render
  `docs/img/drone_iris_d455_{34,front,back}.jpg` (USB-C e rosca atrás).
- A referência fica num prim filho (`<camera>/visual/asset`): o `Visual` da
  D455 tem `rotateXYZ (90, 0, −90)` próprio e um `ClearXformOpOrder` no prim
  da referência o apagaria.
- Referenciar o asset inteiro traria as `Camera`, o `IsaacImuSensor` e, no
  OS1, um `OmniLidar` extra; por isso `visual_prim` / a malha avulsa.
