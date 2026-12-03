# Setup Windows 11 + WSL2 — Isaac Sim no Windows, PX4/ROS 2 no WSL

Topologia adotada em 2026-11-27 (desktop RTX 5090, Windows 11, WSL2 Ubuntu
24.04). Substitui o fluxo "tudo em Ubuntu" do `docs/setup-maquina-nova.md`,
que continua válido para Linux nativo.

```
 Windows 11                                  WSL2 (Ubuntu-24.04)
 ┌─────────────────────────────┐             ┌──────────────────────────────┐
 │ Isaac Sim 6.2 (C:\projs\isaac)│  MAVLink   │ PX4 SITL v1.14.4             │
 │  + Pegasus (PR #144)         │◄─TCP 4560──│   scripts/v2_start_px4.sh    │
 │  apps/isaac_app/standalone   │            │        │ UDP 14580/14540 (lo) │
 │  câmera → ROS 2 bridge       │  Fast DDS  │ MAVROS (ros2 launch mavros)  │
 │  (rclpy interno, Jazzy)      │─UDP 7400+─►│ agente v2_vlm_drone + YOLO   │
 └─────────────────────────────┘  peers      │ GUI PySide6                  │
   scripts/win/v2_start_sim.ps1   estáticos  └──────────────────────────────┘
```

- O **repo fica no Windows** (`C:\projs\msc\npl-drone-mestrado\npl-drone-tracking`) e o WSL o
  acessa em `/mnt/c/projs/msc/npl-drone-mestrado/npl-drone-tracking`. Um único checkout, um único
  `.env`.
- Artefatos que não podem ficar em NTFS (build do colcon, venv do YOLO) vão
  para `~/.local/share/nlp-drone-tracking/` dentro do WSL — automático nos
  scripts (`scripts/lib/env.sh`).
- `config/sim.yaml` → `px4.autolaunch: false` e `connection_ip: 0.0.0.0`: o
  Pegasus só *escuta* na 4560; quem conecta é o PX4 do WSL.

## 0. O que já existe nesta máquina

| Componente | Onde | Observação |
|---|---|---|
| Isaac Sim 6.2.0 | `C:\projs\isaac` | `python.bat` na raiz; pymavlink instalado |
| Pegasus (PR #144, `isaac6`) | `C:\projs\PegasusSimulator` | `pip install -e` no Python do Isaac |
| PX4 v1.14.4 (build SITL) | WSL `~/PX4-Autopilot` | compilado com gcc-12 |
| ROS 2 Jazzy + MAVROS | WSL `/opt/ros/jazzy` | `ros-jazzy-mavros*`, `cv-bridge`, geoid egm96-5 |
| Micro-XRCE-DDS Agent | WSL `~/Micro-XRCE-DDS-Agent` | opcional (px4_msgs); o projeto usa MAVROS |
| Firewall | regras "PX4 MAVLink sim" (TCP 4560) e "ROS2 DDS from WSL" (UDP 7400-7500, 8888) | já criadas |

## 1. Pré-requisitos no Windows

- Git com fim de linha controlado pelo repo: o `.gitattributes` força LF em
  `.sh/.py/.yaml`. Se um script falhar com `$'\r': command not found`, rode
  `git -c core.protectNTFS=false checkout -f HEAD -- .` dentro do repo.
- O repo tem uma venv antiga versionada em `ros2_ws/...` (nome inválido no
  Windows). O checkout usa sparse-checkout para ignorá-la:
  ```bash
  git sparse-checkout init --no-cone
  printf '/*\n!/ros2_ws/...\n!/ros2_ws/.../**\n' > .git/info/sparse-checkout
  git -c core.protectNTFS=false checkout -f main
  ```

## 2. `.env` (raiz do repo, não versionado)

Um único arquivo para as duas pontas. Caminhos Windows com `/` (bash-safe):

```bash
# Windows (scripts/win/v2_start_sim.ps1)
ISAAC_SIM_PATH=C:/projs/isaac
PEGASUS_PATH=C:/projs/PegasusSimulator
WSL_DISTRO=Ubuntu-24.04
# WSL (scripts/*.sh)
PX4_PATH=/home/luiz/PX4-Autopilot
ROS_DOMAIN_ID=0
RMW_IMPLEMENTATION=rmw_fastrtps_cpp
# VLM local (docs/vlm-local.md) — ou OpenAI: https://api.openai.com/v1 + gpt-4o-mini + sk-...
LVLM_API_BASE=http://127.0.0.1:8000/v1
LVLM_MODEL=thinkingmachines/Inkling-2-Mini
LVLM_API_KEY=local
YOLO_DEVICE=cpu
```

## 3. Build único (WSL)

```bash
cd /mnt/c/projs/msc/npl-drone-mestrado/npl-drone-tracking
./scripts/build_ros.sh          # colcon → ~/.local/share/nlp-drone-tracking/ros2_ws
./scripts/install_yolo_deps.sh  # venv → ~/.local/share/nlp-drone-tracking/.python_deps/yolo-venv (~2 GB)
```

> Limpe do `~/.bashrc` o `source ~/npl-drone-mestrado/.../ros2_ws/install/setup.bash`
> antigo (clone de agosto no WSL): ele aponta para um build desatualizado.
> Os scripts `v2_*.sh` fazem o source correto sozinhos.

## 4. Fluxo de uso (4 terminais)

| # | Onde | Comando | Esperar |
|---|---|---|---|
| 1 | WSL | `./scripts/v2_start_sim.sh` | abre o Isaac no Windows (via `powershell.exe`); `Cena pronta.` e `Simulação em PLAY.` |
| 2 | WSL | `./scripts/v2_start_px4.sh` | `Simulator connected on TCP port 4560` → `Ready for takeoff!` |
| 3 | WSL | `./scripts/v2_start_mavros.sh` | `./scripts/v2_status.sh state` → `connected: true` |
| 0 | WSL | `./scripts/v2_start_vlm.sh` | VLM local (Inkling-2-Mini); `curl :8000/v1/models`. Ver `docs/vlm-local.md` |
| 4 | WSL | `./scripts/v2_agent.sh` | depois `./scripts/v2_send_task.sh "decole 1 metro e pouse"` |

- O passo 1 também pode ser disparado no Windows: duplo clique em
  `scripts\win\v2_start_sim.bat` (ou `--headless --timeout 300` para teste).
- `./scripts/v2_status.sh doctor` mostra peers DDS, MAVROS, câmera e taxa (Hz).
- `./scripts/v2_smoke_test.sh [--fly]` valida câmera (Hz), MAVROS conectado e,
  com `--fly`, OFFBOARD + arm + decolagem a 2 m + pouso. Validado em
  2026-11-27: câmera 15,1 Hz (960×540 rgb8) no WSL; takeoff/landing detectados
  pelo PX4.
- GUI: `./gui/v2_gui.sh` (os botões seguem a ordem Sim → PX4 SITL → MAVROS → Agente).
- Terrenos com relevo (Blender → USD): `world.terrain` no `sim.yaml`; ver
  `docs/terrenos.md`.

## 5. Como a ponte ROS 2 Windows↔WSL funciona

- O Isaac Sim 6.x usa **Zenoh** por padrão; o WSL usa Fast DDS. O launcher
  força `RMW_IMPLEMENTATION=rmw_fastrtps_cpp` e `ROS_STATIC_PEERS=<IP do WSL>`
  no Windows; `scripts/lib/env.sh` faz o simétrico no WSL
  (`ROS_STATIC_PEERS=<IP do host>` = gateway default). Multicast não cruza a NAT
  do WSL2, por isso os peers estáticos.
- **Não defina `ROS_DISTRO` no Windows**: o `setup_ros_env.bat` do Isaac só
  carrega as libs ROS 2 embutidas (jazzy + rclpy) quando a variável não existe.
- Os IPs mudam a cada boot do WSL; os scripts descobrem em tempo de execução.
- Mesmo `ROS_DOMAIN_ID` nos dois lados (default 0).

## 6. Diferenças em relação ao fluxo Linux

| Linux nativo | Windows + WSL |
|---|---|
| `main.py` lança o PX4 (`px4.autolaunch: true`, `PX4_PATH`) | PX4 externo: `v2_start_px4.sh` no WSL; `autolaunch: false` |
| `connection_ip: localhost` | `connection_ip: 0.0.0.0` |
| `ros2_ws/install` dentro do repo | `~/.local/share/nlp-drone-tracking/ros2_ws/install` |
| `.python_deps/yolo-venv` no repo | `~/.local/share/nlp-drone-tracking/.python_deps/yolo-venv` |
| `run_isaac.sh` → `python.sh` | `scripts/win/v2_start_sim.ps1` → `python.bat` |

Para voltar ao Linux nativo basta trocar `px4.autolaunch`/`connection_ip` no
`sim.yaml` e os caminhos do `.env`; nenhum script muda.

## 7b. GUI de controle (WSLg)

A GUI (`gui/`, PySide6 + rclpy) roda **dentro do WSL** e aparece como janela
no Windows pelo WSLg (Windows 11; `DISPLAY=:0` já definido no terminal do
WSL). Pré-requisitos, uma vez:

```bash
sudo apt install -y libxcb-cursor0 libxkbcommon-x11-0
python3 -m pip install --user --break-system-packages -r gui/requirements.txt
```

Uso: `./gui/v2_gui.sh`. O painel "Pipeline" sobe, na ordem, PX4 → MAVROS →
Sim (Isaac, delegado ao Windows via `scripts/win/v2_start_sim.ps1`) → VLM
local → Agente; "Parar" no passo Sim encerra o `kit.exe` no Windows. Lembre do
lockstep: parou o Isaac, pare e suba PX4 e MAVROS de novo.

Testes da lógica da GUI (sem janela): `python3 -m pytest gui/tests -q`.

## 7. Problemas conhecidos

- **Ordem de (re)início importa**: Isaac → PX4 → MAVROS. Se o Isaac for fechado
  ou reiniciado, o PX4 fica congelado (lockstep) e o MAVROS entra num estado em
  que recebe serviços mas não publica tópicos ("Time jump detected"). Mate e
  reinicie PX4 e MAVROS (`pkill -9 -x px4; pkill -9 -f mavros_node`).
- **`Address already in use` na 4560** entre dois runs: o processo do Isaac
  sobreviveu. No Windows: `taskkill /F /IM kit.exe` (o Isaac 6.2 roda como
  `kit.exe`); no WSL: `pkill -9 px4`.
- **PX4 não conecta**: confira que a regra de firewall "PX4 MAVLink sim" está
  ativa e que `PX4_SIM_HOSTNAME` (impresso pelo script) é o IP do host visto
  do WSL (`ip route | awk '/default/ {print $3}'`).
- **Câmera não aparece no WSL** (`/drone/camera/image_raw` ausente em
  `ros2 topic list`): peers errados. Compare o `peer WSL=` impresso pelo
  launcher com `hostname -I` no WSL, e `ROS_STATIC_PEERS` no WSL com o
  gateway. Reinicie o Isaac se o WSL foi reiniciado (IP novo).
- **Câmera aparece no `topic list` mas 0 Hz**: dois culpados possíveis.
  (a) Fragmentação IP: frames 960×540 RGB (~1,5 MB) saem em datagramas de 64 KB
  que a vNIC do WSL2 fragmenta e perde. Os launchers exportam
  `FASTRTPS_DEFAULT_PROFILES_FILE=config/fastdds_wsl_bridge.xml` nos dois lados
  (datagrama ≤ 1400 B, publicação assíncrona, buffers de 16 MB) — confira na
  saída do launcher e do `doctor`. (b) Lockstep: com `px4.lockstep: true` o
  Pegasus trava a física enquanto o PX4 não está conectado; sem PX4 não há
  frames. Suba o PX4 (`v2_start_px4.sh`) e aguarde "Ready for takeoff!".
- **MAVROS `connected: false`**: o MAVROS usa o link *onboard* do SITL
  (`udp://:14540@127.0.0.1:14580`), não o link GCS 18570 — este fica reservado
  ao QGroundControl, e no PX4 1.14 o link GCS em broadcast responde só ao
  primeiro cliente. Sobrescreva com `MAVROS_FCU_URL` no `.env` se precisar.
- **QGroundControl no Windows**: o PX4 faz broadcast UDP na 14550 da sub-rede do
  WSL; se o QGC não conectar sozinho, adicione um link UDP para
  `<IP do WSL>:18570`.
- **1ª execução do Isaac 6.2** compila shaders (minutos). Logs do Kit em
  `%USERPROFILE%\.nvidia-omniverse\logs\Kit\Isaac-Sim Full\6.2\`.

## Operação sem terminal (orquestração automática)

- Processos do WSL lançados por `wsl -d Ubuntu-24.04 -e bash -lc "... &"` morrem
  quando a sessão fecha. Lançar com `nohup setsid <cmd> > /tmp/x.log 2>&1 < /dev/null & disown`.
- `pkill -f v2_run_recorder` mata o próprio shell que contém a string; usar
  `pkill -f "v2_run_recorde[r]"` (idem `v2_vlm_agen[t]`, `px[4]`, `mavro[s]`).
- Entre missões, esperar `/mavros/state` com `armed: false` antes de enviar a
  tarefa seguinte (o pouso leva ~15 s de parede com a simulação a ~0,65×).
- Isaac headless pelo Git Bash: `powershell -NoProfile -ExecutionPolicy Bypass -File scripts/win/v2_start_sim.ps1 --headless --timeout N > log 2>&1`
  (o `2>&1` dentro do PowerShell 5.1 derruba o script com NativeCommandError).
  Env úteis: `RATE_LOG_S` (taxa sim/parede), `PEOPLE_DIAG_S` (pedestres), `PROFILE_S` (cProfile do loop).
  Veja "Taxa simulação/parede" abaixo para ler o `[rate]` e medir voo (`v2_flight_check.sh`).
- Se o PX4 cair com o Isaac em PLAY, o Isaac fica bloqueado no lockstep: reiniciar Isaac → PX4 → MAVROS.
- Exemplo completo (piloto c00): `runs/c00_deslizamento/diario.md`.

## Taxa simulação/parede (issue #44)

Medida no app completo (terreno `cenario_deslizamento` + 10 pedestres IRA animados + câmera 960×540 +
range + PX4 em lockstep, RTX 5090, headless): **0,21× → 0,63–0,65×** (voo, 250 Hz de física; 0,93–0,96× com
125 Hz). Tabela por mudança no comentário final da issue #44 (repositório pai).

**Onde o tempo ia** (nesta ordem; achados medidos, não suposições):

1. **O quadro, não o passo de física.** `simulation_app.update()` custa ~20 ms de parede (RTX, pedestres,
   ponte ROS) e o padrão do Isaac avança só 1/60 s de simulação por quadro; o passo de física custa ~2,5 ms.
   Com `world.render_hz: 30` o app roda 8 passos de 250 Hz por quadro (1/31,25 s) e a taxa dobra. Detalhes e
   limites (o PhysX executa no máximo ~1/30 s de física por quadro; `RenderingManager.set_dt` deixa a timeline
   parada em 0 se o intervalo não for restaurado) em `apps/isaac_app/standalone/sim_timing.py` e
   `_apply_timesteps`.
2. **Drone acordado e articulação.** O solver de articulação do Iris vem com 32 iterações de posição (padrão
   do schema) e colisão `convexDecomposition` de 39 mil faces; no chão, contra a malha do terreno, custava
   metade do tempo. `drones[0].physics` no `sim.yaml` (`collision: simple`, `solver_position_iterations: 16`,
   `self_collisions: false`) corta isso sem mudar o voo (hover igual ao original). 8 iterações ganham mais
   (+8 %) mas já deixam o hover mais ruidoso (desvio xy 4 cm, inclinação 0,9°); 4 iterações: 10 cm / 1,5°.
3. **Python do Pegasus por passo** (~4,6 ms/passo a 250 Hz, `PROFILE_S=15`): 6 chamadas
   `apply_forces_and_torques_at_pos`, `get_world_poses`/`get_velocities` via `RigidPrim`, USD
   (`get_world_transform_xform`) e ~13 `scipy Rotation` por passo. Patch `scripts/patches/pegasus-fast-step.patch`
   (README na mesma pasta): um wrench único no `/body`, tensores diretos com buffers pré-alocados, numpy puro.

**Armadilhas de medição**

- `[rate] razao_fis` (tempo de física do `SimulationManager` / parede) é a taxa que vale; `razao` usa o tempo
  da timeline, que anda à frente se `rendering_dt` passar de 1/30 s. `quadros`/`passos` dão ms por quadro.
- Um drone **parado e sem forças dorme** (articulação em sleep): a taxa parece 0,8×. Qualquer chamada da API de
  tensores o acorda. Meça sempre com o drone ativo (PX4 conectado) e, de preferência, em voo.
- Medir em **intervalos** (a taxa acumulada inclui a carga inicial de ~20 s e esconde a taxa estacionária).
- O cProfile do loop só vê ~20 % do tempo de parede (o resto é C++ do Kit): não conclua só dele.

**Medir voo em malha fechada** (tempo de subida, overshoot, erro/desvio da altitude no hover, deriva xy,
inclinação máxima, pouso, taxa sim/parede) com PX4+MAVROS de pé e o Isaac em PLAY:
`./scripts/v2_flight_check.sh --alt 3 --hover-s 40` (usa `/clock`: `ros2.publish_clock: true` ou `PUBLISH_CLOCK=1`).

**Frequência da física.** `world.physics_hz` (padrão 250, o do PX4 SITL/Pegasus). Com **125 Hz** (4 passos por
quadro; o `rendering_dt` e o IMU seguem sozinhos; `px4.update_rate` acompanha) o PX4 em lockstep voa igual:
hover de 3 m com desvio de z 9 mm / xy 17 mm e inclinação máx. 0,4° (250 Hz: 7 mm / 15 mm / 0,4°) e perna de
8 m em +x com 2,6 s, overshoot 0,45 m e 48° de inclinação (250 Hz: 2,5 s, 0,47 m, 46°); taxa **0,93×** contra
0,65×. Não foi exercitado com missão completa (VLM, guinadas, pouso longo): valide uma missão do c01 antes de
adotar na campanha. O Pegasus mantém 250 Hz por padrão em todo o resto.

**Câmera.** Publica a cada quadro renderizado (a chave `sensors.camera.frequency` não decima): com `render_hz: 30`
são 31,25 Hz de simulação (~20 Hz de parede a 0,65×); antes eram 60 Hz de simulação (~15 Hz de parede a 0,25×).

**`/clock` e `sim_rate`.** `ros2.publish_clock: true` (ou `PUBLISH_CLOCK=1`) publica o tempo de física em `/clock`.
Sem ele os nós seguem em tempo de parede e o manifest do c01 grava `sim_rate: null`; com ele o recorder, o agente
e o baseline passam à base `simulacao(/clock)` (duração, TTD e orçamento em segundos de simulação, `sim_rate`
no manifest) — é a base do protocolo c01 ("600 s de simulação"), por isso o flag não vem ligado: ligue-o
deliberadamente ao iniciar a campanha.
