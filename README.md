# Projeto Final — Robótica Móvel (Robô Coletor Autônomo)

Sistema completo no **ROS 2 Humble** e **Gazebo Classic 11** para um **robô móvel diferencial autônomo** equipado com **atuador frontal de sucção** (sem braço robótico), câmera RGB inclinada para o solo, LiDAR 2D 360° e IMU. O robô explora continuamente a casa simulada (`collector_house`), detecta visualmente peças coloridas no piso, realiza aproximação fina desacoplada em malha fechada $(x, y, \theta)$, acopla cada peça por vácuo e a transporta até a zona de armazenamento (`storage_zone`).

> **Documentação Técnica Unificada (nós, configs e simulação):** [docs/DOCUMENTACAO_TECNICA.md](docs/DOCUMENTACAO_TECNICA.md)  
> **Especificação do projeto:** [docs/Especificacao_projeto_robo_coletor-1.pdf](docs/Especificacao_projeto_robo_coletor-1.pdf) · **Proposta:** [docs/Proposta de Robô Diferencial no Gazebo 11-1.pdf](docs/Proposta%20de%20Rob%C3%B4%20Diferencial%20no%20Gazebo%2011-1.pdf)

---

## 1. Arquitetura Modular (6 Pacotes em `ros2_ws/src/`)

O workspace ROS 2 fica em [`ros2_ws/`](ros2_ws) (seguindo o padrão `ros2_ws/src/`) e é organizado em seis pacotes com separação estrita entre simulação, utilitários comuns, percepção visual, controle fino, navegação global e orquestração da missão:

| Pacote | Tipo | Nó(s) / Papel Principal | Documentação |
| :--- | :--- | :--- | :--- |
| **`collector_robot_common`** | `ament_python` | Utilitários puros compartilhados de geometria/tempo (`geometry.py`) e sanitização de ambiente Snap para launch/RViz2 (`launch_utils.py`). | [ros2_ws/src/collector_robot_common/package.xml](ros2_ws/src/collector_robot_common/package.xml) |
| **`collector_robot_sim`** | `ament_cmake` | Modelo URDF/Xacro do robô diferencial, plugins Gazebo (`diff_drive`, LiDAR, IMU, câmera, vácuo), mundo `collector_house.world`, baia e peças. | [ros2_ws/src/collector_robot_sim/README.md](ros2_ws/src/collector_robot_sim/README.md) |
| **`collector_robot_vision`** | `ament_python` | `/vision_node`: segmentação HSV (OpenCV), projeção 2D → 3D em $Z = 0{,}025\text{ m}$, fusão anti-falso-positivo com `/scan` e publicação de `part_frame` (TF2). | [ros2_ws/src/collector_robot_vision/README.md](ros2_ws/src/collector_robot_vision/README.md) |
| **`collector_robot_control`** | `ament_python` | `/approach_controller`: controle fino desacoplado $(x, y, \theta)$, trava odométrica anti-oclusão, escudo de colisão via `/scan` e acionamento do vácuo. | [ros2_ws/src/collector_robot_control/README.md](ros2_ws/src/collector_robot_control/README.md) |
| **`collector_robot_navigation`** | `ament_cmake` | Mapeamento 2D (`slam_toolbox`), mapa salvo (`299x210`), AMCL, Nav2 (`RegulatedPurePursuitController`) e `KeepoutFilter` para bases de mesas. | [ros2_ws/src/collector_robot_navigation/README.md](ros2_ws/src/collector_robot_navigation/README.md) |
| **`collector_robot_mission`** | `ament_python` | `/mission_controller`: FSM global de 5 estados, exploração autônoma por cobertura visual NBV sobre `/map`, gestão de slots e bringup completo. | [ros2_ws/src/collector_robot_mission/README.md](ros2_ws/src/collector_robot_mission/README.md) |

```text
projeto_final/
├── README.md
├── docs/                          # Documentação técnica unificada e especificação
├── evidencias/                    # Logs, mapa/keepout PNG, rosgraph e árvores TF2
├── overleaf/                      # Artigo em formato IEEE (src.tex + figuras)
├── scripts/                       # Scripts de preparo, execução e coleta (configurar_ambiente.sh, executar_missao.sh, coletar_evidencias.sh)
└── ros2_ws/
    └── src/
        ├── collector_robot_common/      # geometry.py, launch_utils.py, test_common.py
        ├── collector_robot_sim/         # urdf/, worlds/, models/, launch/, rviz/
        ├── collector_robot_vision/      # part_detector.py, geometry_projection.py, rate_limiter.py, vision_node.py
        ├── collector_robot_control/     # kinematics.py, approach_state_machine.py, approach_controller_node.py
        ├── collector_robot_navigation/  # config/, maps/ (house + keepout), launch/, scripts/, rviz/
        └── collector_robot_mission/     # exploration_planner.py, mission_state_machine.py, mission_controller_node.py, rviz/mission.rviz
```

---

## 2. Robô, Árvore TF2 e Ambiente (`collector_robot_sim`)

### Árvore TF2 e Geometria Física

```text
map                                 (publicado por amcl / slam_toolbox)
 └── odom                           (publicado por collector_diff_drive)
      └── base_footprint            (z = 0.000 m, centro do eixo das rodas)
           ├── part_frame           (publicado por /vision_node quando há peça fresca)
           └── base_link            (z = 0.015 m)
                ├── wheel_left_link / wheel_right_link  (sep. 0.286 m, r = 0.035 m)
                ├── caster_back_left_link / caster_back_right_link  (r = 0.012 m)
                ├── imu_link        (100 Hz)
                ├── base_scan       (LiDAR 2D 360° em z_world = 0.155 m, x = -0.045 m)
                ├── camera_link     (pitch = +0.50 rad para o solo em z_world = 0.135 m, x = +0.065 m)
                │    └── camera_optical_frame (REP-103)
                └── suction_mount_link (face da ventosa em x_base_link = +0.142 m)
                     └── vacuum_gripper_link (x = +0.165 m, z_world = 0.032 m)
```

- **Dimensões e massa:** largura total de `0.308 m` (compatível com portas internas de `0.90 m`), chassi principal `0.270 x 0.240 x 0.075 m` (`2.0 kg`).
- **Câmera RGB (`libgazebo_ros_camera.so`):** `640 x 480 px`, `FOV = 1.047 rad`, `30 Hz`, alcance `0.05–3.0 m`, inclinada `+0.50 rad` para o solo.
- **LiDAR 2D (`libgazebo_ros_ray_sensor.so`):** `360` amostras (`0` a `2π`), alcance `0.12–8.0 m`, `10 Hz`. Por estar a `z_world = 0.155 m`, passa acima das peças coletáveis (`h = 0.05 m`) e enxerga paredes, móveis e a baia (`h = 0.22 m`).
- **IMU (`libgazebo_ros_imu_sensor.so`):** `100 Hz` em `/imu`.
- **Sucção (`libgazebo_ros_vacuum_gripper.so`):** em `vacuum_gripper_link` (`max_distance = 0.10 m`), com `ground_plane`, `collector_house` e `storage_zone` listados como `<fixed>`.

### Cenário `collector_house.world`

- **Spawn padrão do robô:** `(-2.0, 0.8, 0.01)` com `yaw = 0.0` (voltado para `part_red_1`).
- **Zona de armazenamento (`storage_zone`):** `(-4.35, 0.65, 0.0)` no canto sudoeste da sala central, abertura em `+X` e vão interno `1.20 x 1.20 m`.

| Entidade | Modelo | Pose `(x, y, z)` | Localização |
| :--- | :--- | :--- | :--- |
| `storage_zone` | `storage_zone` | `(-4.35, 0.65, 0.000)` | Canto sudoeste da sala central |
| `part_red_1` | `collectible_cube_red` | `(-1.10, 0.80, 0.025)` | Sala central (à frente do spawn) |
| `part_blue_1` | `collectible_cube_blue` | `(-1.20, 3.80, 0.025)` | Sala central norte |
| `part_green_1` | `collectible_cylinder_green` | `(-6.30, 3.20, 0.025)` | Sala noroeste |
| `part_red_2` | `collectible_cube_red` | `(-6.50, -1.80, 0.025)` | Sala sudoeste |
| `part_blue_2` | `collectible_cube_blue` | `(3.60, 1.20, 0.025)` | Sala nordeste |
| `part_green_2` | `collectible_cylinder_green` | `(1.10, 3.20, 0.025)` | Sala norte-central |
| `part_red_3` | `collectible_cube_red` | `(6.20, -4.30, 0.025)` | Sala sudeste |

---

## 3. Pipeline Autônomo e Contratos ROS 2

### Percepção Visual (`collector_robot_vision` — `/vision_node`)
- Subscreve `/camera/image_raw` e `/camera/camera_info` com QoS `RELIABLE` (`KEEP_LAST(1)`), `/scan` (`BEST_EFFORT`) e `/vacuum_gripper/grasping`. Processamento decimado para `process_rate_hz = 15.0 Hz`, imagens de debug/máscara limitadas a `debug_publish_rate_hz = 5.0 Hz` (`RELIABLE`, `depth = 1`) e watchdog em relógio monotônico (`frame_watchdog_timeout_sec = 3.0 s`).
- Faixas HSV recalibradas contra textura `Gazebo/Bricks` e lixeiras `first_2015_trash_can` (`red`: `[0..4]` e `[176..179]`, `S >= 208, V >= 80`; `green`: `[50..74]`, `S >= 190, V >= 75`; `blue`: `[110..126]`, `S >= 190, V >= 75`) e filtro de tamanho físico máximo `max_physical_size_m = 0.110 m`.
- Projeção pinhole no plano horizontal `Z = 0.025 m` via TF2 (`base_footprint <- camera_optical_frame`).
- **Fusão Câmera + LiDAR (`/scan` via TF2):** rejeita candidatos projetados sobre ou atrás de paredes/obstáculos (`r_cand >= r_lidar - 0.06 m`), com fallback puramente visual caso `/scan` não esteja disponível.
- Filtro EMA leve em `base_footprint` (`ema_alpha = 0.85`), confirmação em `3` frames, supressão quando `grasping = true` e não republicação de pose/TF congelada durante `HOLDING`.

### Controle Fino e Sucção (`collector_robot_control` — `/approach_controller`)
- Malha fechada em Python puro (`25 Hz`) atuando apenas quando habilitado por `/approach_controller/set_enabled`: `IDLE -> WAITING_TARGET -> ALIGN <-> APPROACH -> FINAL_LOCKED_APPROACH -> SETTLE -> CATCH -> SUCCEEDED` (com `BACKOFF` e `FAILED`).
- **Standoff físico sem empurrar a peça:** alvo em `x_target = 0.183 m` (`gripper_offset_x = 0.165 m + suction_standoff_x = 0.018 m`), mantendo folga da face física da ventosa (`x = +0.142 m`) e tolerâncias `x_tolerance = 0.006 m`, `y_tolerance = 0.010 m`, `yaw_tolerance = 0.08 rad` (erro 3D final `<= 3 cm` dentro do alcance `0.10 m` do vácuo).
- **Trava odométrica anti-oclusão:** filtra a pose da peça no frame fixo `odom` (`ema_alpha = 0.35`) e trava em `lock_distance_x = 0.260 m` antes da oclusão visual pela ventosa.
- **Escudo reativo de colisão via `/scan` (TF2):** monitora corredor `|y_bf| <= 0.175 m` e impede avanço contra obstáculos à frente (`front_obstacle_stop_x_bf = 0.25 m`) ou recuo bloqueado atrás (`rear_obstacle_stop_dist_bf = 0.24 m`), recuando para fora da célula letal do `local_costmap` antes de encerrar em `FAILED`.

### Mapeamento e Navegação (`collector_robot_navigation`)
- **`slam_toolbox` (`online_async`):** `resolution: 0.05 m`, `0.12–8.0 m`, *loop closing* ativo; mapa salvo em [`collector_house_map.yaml`](ros2_ws/src/collector_robot_navigation/maps/collector_house_map.yaml) + [`.pgm`](ros2_ws/src/collector_robot_navigation/maps/collector_house_map.pgm) (`299 x 210` px).
- **AMCL + Nav2 (`RegulatedPurePursuitController`):** localização inicial em `(-2.0, 0.8, 0.0)`, seguimento RPP (`desired_linear_vel: 0.22 m/s`, `lookahead_dist: 0.42 m`, `min/max_lookahead_dist: 0.28 / 0.55 m`, `rotate_to_heading_min_angle: 1.30 rad`), `velocity_smoother` suave (`velocity_timeout: 0.25 s`) e footprint hexagonal assimétrico (`inscribed_radius = 0.163 m`, `circumscribed_radius = 0.248 m`) com inflação enxuta (`0.30 m` local / `0.35 m` global) para atravessar portas de `0.90 m` e o gargalo da `storage_zone` (`~0.78–0.81 m`).
- **`KeepoutFilter` (`keepout_mask.{yaml,pgm}` em `mode: scale`):** bloqueia nos dois *costmaps* as bases baixas (`z <= 0.04 m`, `0.56 x 0.56 m`) invisíveis ao LiDAR das mesas `cafe_table` e `cafe_table_0` na sala sudeste (núcleo letal `x ∈ [6.00, 6.70]`, `y ∈ [-3.51, -1.91]` com halo pré-inflado), preservando o mapa SLAM do AMCL intacto e o corredor oeste (`1.06 m`) livre.

### Orquestração e Exploração Autônoma (`collector_robot_mission` — `/mission_controller`)
- **FSM global de 5 estados** em [`mission_state_machine.py`](ros2_ws/src/collector_robot_mission/collector_robot_mission/mission_state_machine.py): `PATRULHA -> APROXIMACAO_OBJETO -> CATCH -> TRANSPORTE -> ARMAZENAMENTO`, garantindo propriedade exclusiva de `/cmd_vel` e zero disputa entre Nav2 e `/approach_controller`.
- **Exploração autônoma por cobertura visual (`nbv_coverage`):** `VisualCoverageExplorer` lê `/map` e `/keepout_filter_mask`, gera estações livres automaticamente (`min_station_clearance_m = 0.36 m`, `min_station_spacing_m = 1.10 m`), registra continuamente o cone visual da câmera com oclusão por paredes (`0.18–0.92 m`, `±0.44 rad`), seleciona o próximo alvo *Next-Best-View* (NBV) por distância geodésica e realiza varredura ativa (`PATROL_SCANNING`) com saída antecipada. Ao atingir `coverage_reset_threshold = 0.92`, reinicia a cobertura (`round` incremental) continuamente. Mantém fallback automático para `waypoints` se `/map` não estiver presente.
- **Transporte e depósito ordenado:** navega até `storage_pre_entry` (`(-3.15, 0.65, π)`), escolhe slots sequenciais de trás para frente (`9` slots + fallback), monitora queda durante o trajeto (`drop_confirm_sec = 0.40 s`), libera o vácuo, recua com guarda traseira no `/scan`, protege a baia contra recoleta (`[-5.20, -3.50] x [-0.20, +1.50]`) e aplica blacklist temporária (`45 s`) em falhas de aproximação.
- **Visualização leve no RViz2:** publica marcadores NBV (`exploration_coverage`, `exploration_stations`, `exploration_target`), baia, slots, blacklist e texto de estado a `1 Hz` somente com assinantes ativos.

### Principais Tópicos, Serviços e Actions

| Interface | Nome | Tipo / Frames | Produtor → Consumidor |
| :--- | :--- | :--- | :--- |
| Tópico | `/camera/image_raw`, `/camera/camera_info` | `Image`, `CameraInfo` | Gazebo → `/vision_node` |
| Tópico | `/scan`, `/odom`, `/imu` | `LaserScan`, `Odometry`, `Imu` | Gazebo → Nav2, `/vision_node`, `/approach_controller`, `/mission_controller` |
| TF2 | `map -> odom -> base_footprint -> ...` | `TFMessage` | `amcl` + Gazebo + `robot_state_publisher` |
| TF2 | `base_footprint -> part_frame` | `TransformStamped` | `/vision_node` → `/approach_controller`, `/mission_controller` |
| Tópico | `/vision/part_detected`, `/detected_part/pose`, `/vision/part_color` | `Bool`, `PoseStamped`, `String` | `/vision_node` → `/approach_controller`, `/mission_controller` |
| Tópico | `/vision/debug_image`, `/vision/mask`, `/vision/part_marker` | `Image`, `Marker` | `/vision_node` → RViz2 |
| Tópico | `/approach_controller/state`, `~/debug_error`, `~/debug_markers` | `String`, `Vector3Stamped`, `MarkerArray` | `/approach_controller` → `/mission_controller`, RViz2 |
| Tópico | `/mission/state`, `/mission/status`, `/mission/collected_count` | `String`, `String`, `Int32` | `/mission_controller` → Monitoramento |
| Tópico | `/mission/debug_markers` | `MarkerArray` | `/mission_controller` → RViz2 |
| Tópico | `/cmd_vel`, `/vacuum_gripper/grasping` | `Twist`, `Bool` | Nav2 / Controle / Missão → Gazebo |
| Serviço | `/vacuum_gripper/switch` | `std_srvs/srv/SetBool` | `/approach_controller` / `/mission_controller` → Gazebo |
| Serviço | `/approach_controller/set_enabled`, `/approach_controller/release` | `SetBool`, `Trigger` | `/mission_controller` → `/approach_controller` |
| Serviço | `/mission_controller/set_enabled` | `std_srvs/srv/SetBool` | Usuário → `/mission_controller` |
| Action | `/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | `/mission_controller` → Nav2 (`bt_navigator`) |

---

## 4. Pré-requisitos de Ambiente (ROS 2 Humble / DDS / `tf2`)

1. **`tf2` / Nav2 atualizados (`tf2 >= 0.25.24`):**
   - A versão `ros-humble-tf2* 0.25.23` possui regressão conhecida de *ABBA deadlock* (`ros2/geometry2#995`) que congela `amcl` / `local_costmap` com `Transform data too old`. Mantenha os pacotes atualizados:
     ```bash
     sudo apt update
     sudo apt install --only-upgrade $(dpkg-query -W -f='${Package} ' 'ros-humble-tf2*' 'ros-humble-nav2*')
     ```
2. **CycloneDDS (`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`) com `ROS_LOCALHOST_ONLY=1` (obrigatório após cada reinicialização do sistema, salvo configuração persistente abaixo):**
   - Os ajustes abaixo **não persistem entre reinicializações do Linux** (`lo` volta sem a flag `MULTICAST` e `net.core.rmem_max`/`rmem_default` retornam ao padrão de `212992` bytes / `~208 KB`).
   - **Por que o padrão falha:** sem `MULTICAST` em `lo`, o CycloneDDS em modo *localhost* cai no limite padrão de **~10 participantes DDS** (`MaxAutoParticipantIndex`). Ao executar `full_mission.launch.py use_composition:=False` (que sobe ~20 nós separados), `map_server` e nós subsequentes (`behavior_server`, `bt_navigator`, `filter_mask_server`, `rviz2`, `mission_controller`) encerram imediatamente na inicialização, deixando o `lifecycle_manager_localization` preso indefinidamente em `Waiting for service map_server/get_state...` (exigindo até `SIGKILL` ao pressionar `Ctrl+C`). Além disso, buffers UDP de `208 KB` causam descarte de frames RGB (`~921 KB` por imagem), e combinar `use_composition:=True` com CycloneDDS + `ROS_LOCALHOST_ONLY=1` sem *multicast* provocou perdas intermitentes de `/scan` (`BestEffort`) dentro do `nav2_container` (com o RMW padrão do Humble, `rmw_fastrtps_cpp`, `use_composition:=True` funciona nativamente, ainda se beneficiando de `rmem_max` ampliado para a câmera).
   - **Aplicar temporariamente na sessão atual** (e reiniciar o daemon para não reter slots residuais):
     ```bash
     sudo ip link set lo multicast on
     sudo sysctl -w net.core.rmem_max=26214400 net.core.rmem_default=8388608
     ros2 daemon stop
     ```
   - **Verificar se os ajustes estão ativos:**
     ```bash
     ip link show lo | grep MULTICAST
     sysctl net.core.rmem_max net.core.rmem_default
     ```
     *(Esperado: flag `MULTICAST` presente em `lo`, `net.core.rmem_max = 26214400` e `net.core.rmem_default = 8388608`. O script [`scripts/coletar_evidencias.sh`](scripts/coletar_evidencias.sh) verifica e aplica esses comandos automaticamente no modo `--run`.)*
   - **Opcional — deixar pré-setado (persistente entre reinicializações no Ubuntu):**
     *(Ou execute diretamente `./scripts/configurar_ambiente.sh --persist` a partir da raiz do projeto; use `--check` apenas para validar o estado atual.)*
     ```bash
     # 1) Buffers UDP persistentes via sysctl.d
     sudo tee /etc/sysctl.d/99-ros2-cyclonedds.conf <<'EOF'
     net.core.rmem_max=26214400
     net.core.rmem_default=8388608
     EOF
     sudo sysctl --system

     # 2) Multicast na interface lo no boot via systemd
     sudo tee /etc/systemd/system/lo-multicast.service <<'EOF'
     [Unit]
     Description=Enable multicast on loopback for ROS 2 CycloneDDS
     After=network-pre.target

     [Service]
     Type=oneshot
     ExecStart=/usr/sbin/ip link set lo multicast on
     RemainAfterExit=yes

     [Install]
     WantedBy=multi-user.target
     EOF
     sudo systemctl enable --now lo-multicast.service
     ```
   - **Alternativas sem `sudo` (quando não houver permissão de administrador na máquina):**
     - *FastDDS (`rmw_fastrtps_cpp`, padrão do Humble) com composição:* evita o teto de ~10 participantes do CycloneDDS na `lo` e funciona com `nav2_container`:
       ```bash
       RMW_IMPLEMENTATION=rmw_fastrtps_cpp ros2 launch collector_robot_mission full_mission.launch.py use_composition:=True
       ```
     - *CycloneDDS via `CYCLONEDDS_URI` (aumentando `MaxAutoParticipantIndex`):* evita o encerramento de `map_server` e nós subsequentes mesmo com `lo` sem `MULTICAST`:
       ```bash
       export CYCLONEDDS_URI='<CycloneDDS><Domain><Discovery><MaxAutoParticipantIndex>64</MaxAutoParticipantIndex></Discovery></Domain></CycloneDDS>'
       ros2 launch collector_robot_mission full_mission.launch.py use_composition:=False
       ```
     - *Limitação das alternativas sem `sudo`:* nenhuma delas altera `net.core.rmem_max` no kernel Linux (logo, com o buffer padrão de `208 KB` ainda pode haver descarte ocasional de frames RGB de `~921 KB`, e no CycloneDDS em *unicast* o tráfego de descoberta e perdas em `/scan` são maiores do que com `lo multicast on`).
3. **Conflito de pacotes Python em `~/.local` (`PYTHONNOUSERSITE=1`):**
   - O `/vision_node` em [`vision.launch.py`](ros2_ws/src/collector_robot_vision/launch/vision.launch.py) já executa com `PYTHONNOUSERSITE=1`. Para rodar o `rqt_graph` sem conflitos com `pydot`/`pyparsing`/`numpy>=2` locais, utilize:
     ```bash
     PYTHONNOUSERSITE=1 rqt_graph
     ```
4. **Limpeza de processos residuais, ambiente Snap e caminhos com espaço:**
   - Se uma execução anterior foi interrompida abruptamente, encerre processos zumbis de Gazebo/Nav2 antes de relançar (evita conflitos de porta no `gzserver` e retenção de participantes DDS):
     ```bash
     pkill -9 -f "gzserver|gzclient|component_container|nav2|amcl|controller_server|planner_server|bt_navigator|behavior_server|velocity_smoother|map_server|filter_mask_server|costmap_filter_info_server|rviz2|vision_node|approach_controller|mission_controller|robot_state_publisher" || true
     ros2 daemon stop || true
     ```
   - Os arquivos de launch já sanitizam variáveis `/snap/*` herdadas de editores Snap (`clean_snap_env()` em [`launch_utils.py`](ros2_ws/src/collector_robot_common/collector_robot_common/launch_utils.py)) para não quebrar o RViz2 e expandem o Xacro via API Python para suportar diretórios com espaço no caminho.

---

## 5. Build, Testes Automatizados (`76` testes) e Execução

Todos os comandos abaixo assumem que o terminal está no diretório `ros2_ws/` do projeto (`cd projeto_final/ros2_ws`).

### Compilação (`colcon`)
```bash
source /opt/ros/humble/setup.bash
cd ros2_ws
colcon build --symlink-install
source install/setup.bash
```

### Suíte Completa de Testes Unitários (`pytest`)
Sem necessidade de abrir o Gazebo (`76` testes distribuídos em `5` common + `13` vision + `32` control/integration + `6` navigation + `20` mission), a partir de `ros2_ws/`:
```bash
PYTHONNOUSERSITE=1 \
PYTHONPATH="src/collector_robot_common:src/collector_robot_vision:src/collector_robot_control:src/collector_robot_mission" \
  python3 -m pytest \
    src/collector_robot_common/test \
    src/collector_robot_vision/test \
    src/collector_robot_control/test \
    src/collector_robot_navigation/test \
    src/collector_robot_mission/test -v
```

### Execução Completa da Missão Autônoma (`executar_missao.sh` / `full_mission.launch.py`)

**Forma recomendada (a partir da raiz do projeto — automatiza build se ausente, preparo de `lo`/UDP, limpeza de processos residuais e encerramento limpo no `Ctrl+C`):**
```bash
# Modo padrão (CycloneDDS + preparo automático de lo multicast e buffers UDP)
./scripts/executar_missao.sh

# Executar gravando logs e gerando resumo_metricas.txt ao encerrar (padrão: ./evidencias)
./scripts/executar_missao.sh --metricas
./scripts/executar_missao.sh --metricas --out ./evidencias_teste

# Alternativas sem sudo (FastDDS com composição ou CycloneDDS com MaxAutoParticipantIndex=64)
./scripts/executar_missao.sh --fastdds
./scripts/executar_missao.sh --no-sudo

# Recompilar antes e repassar argumentos extras ao full_mission.launch.py
./scripts/executar_missao.sh --build -- gui:=true rviz:=true
```
*(Para o fluxo completo de evidências — incluindo `pytest`, conversão `.pgm -> .png`, captura automática da árvore TF2, `--auto-stop`, `--timeout` e `--rqt-graph` — utilize `./scripts/coletar_evidencias.sh`, que também aceita `--build`, `--fastdds`, `--no-sudo` e argumentos extras após `--`; veja [`evidencias/GUIA_COLETA_EVIDENCIAS.md`](evidencias/GUIA_COLETA_EVIDENCIAS.md).)*

**Execução manual (a partir de `ros2_ws/` com o ambiente da Seção 4 já preparado):**
```bash
ros2 launch collector_robot_mission full_mission.launch.py use_composition:=False
```

Argumentos úteis de [`full_mission.launch.py`](ros2_ws/src/collector_robot_mission/launch/full_mission.launch.py):
- `use_composition`: `'True'` (padrão herdado do Nav2; agrupa os servidores do Nav2 no único contêiner `nav2_container`, reduzindo participantes DDS caso `lo` esteja sem *multicast*, embora os buffers UDP da Seção 4 continuem recomendados para a câmera RGB) ou `'False'` (executa cada servidor Nav2 em processo separado; **requer `lo` com `MULTICAST` ativo conforme a Seção 4**).
- `gui:=true|false`, `rviz:=true|false`, `rviz_start_delay:=6.0`, `auto_start:=true|false`.
- `x_pose:=-2.0`, `y_pose:=0.8`, `z_pose:=0.01`, `yaw:=0.0`.

**Comandos de monitoramento e inspeção (em outro terminal dentro de `ros2_ws/` com `source install/setup.bash`):**
```bash
# Acompanhar FSM global, cobertura NBV, rodada e peças coletadas
ros2 topic echo /mission/status

# Monitorar erro posicional (e_x, e_y, alpha) durante aproximação fina
ros2 topic echo /approach_controller/debug_error

# Pausar ou retomar a missão global manualmente
ros2 service call /mission_controller/set_enabled std_srvs/srv/SetBool "{data: false}"

# Inspecionar grafo de nós/tópicos e desacoplamento
PYTHONNOUSERSITE=1 rqt_graph
```

### Execução Modular Isolada (Desenvolvimento e Depuração)
- **Inspeção estática URDF/TF no RViz2 (sem Gazebo):**
  ```bash
  ros2 launch collector_robot_sim display.launch.py
  ```
- **Apenas simulação no Gazebo Classic 11:**
  ```bash
  ros2 launch collector_robot_sim simulation.launch.py
  ```
- **Apenas visão computacional (`/vision_node`):**
  ```bash
  ros2 launch collector_robot_vision vision.launch.py rviz:=true
  ```
- **Visão + controle fino integrados (sem Nav2/missão):**
  ```bash
  ros2 launch collector_robot_control vision_approach.launch.py rviz:=true
  ```
- **Mapeamento SLAM (`slam_toolbox`) + salvamento de mapa:**
  ```bash
  ros2 launch collector_robot_navigation slam.launch.py use_sim_time:=true rviz:=true
  # Opcional (exploração automática):
  ros2 run collector_robot_navigation auto_explore_map.py --ros-args -p use_sim_time:=true
  # Salvar mapa gerado:
  ./src/collector_robot_navigation/scripts/save_map.sh
  ```
- **Navegação autônoma isolada (Nav2 + AMCL + KeepoutFilter):**
  ```bash
  ros2 launch collector_robot_navigation navigation.launch.py use_sim_time:=true rviz:=true
  ```
- **Apenas orquestrador (`/mission_controller`):**
  ```bash
  ros2 launch collector_robot_mission mission.launch.py rviz:=true
  ```
- **Teleoperação e acionamento manual do vácuo:**
  ```bash
  ros2 run teleop_twist_keyboard teleop_twist_keyboard
  ros2 service call /vacuum_gripper/switch std_srvs/srv/SetBool "{data: true}"
  ros2 topic echo /vacuum_gripper/grasping
  ros2 service call /vacuum_gripper/switch std_srvs/srv/SetBool "{data: false}"
  ```

---

## 6. Critérios de Avaliação (Seção 2.2 da Especificação)

Relação entre os critérios definidos em [docs/Especificacao_projeto_robo_coletor-1.pdf](docs/Especificacao_projeto_robo_coletor-1.pdf) e os pontos de verificação disponíveis no sistema:

| Critério de Avaliação | Indicador / Métrica de Sucesso | Onde Verificar no Projeto |
| :--- | :--- | :--- |
| **1. Execução Completa do Fluxo da Missão (FSM)** | Transição sem travamentos por `PATRULHA`, `APROXIMACAO_OBJETO`, `CATCH`, `TRANSPORTE` e `ARMAZENAMENTO` ao longo dos ciclos. | Logs `[mission_controller]` no terminal de lançamento e monitoramento contínuo em `/mission/status` e `/mission/state`. |
| **2. Mapeamento, Navegação Global e Segurança** | Mapa 2D consistente via SLAM e navegação entre cômodos e `storage_zone` com zero colisões. | Mapa [`collector_house_map.pgm`](ros2_ws/src/collector_robot_navigation/maps/collector_house_map.pgm), máscara [`keepout_mask.pgm`](ros2_ws/src/collector_robot_navigation/maps/keepout_mask.pgm), exibição de `Map`/`LocalCostmap`/`GlobalCostmap`/`TF` no RViz2 ([`mission.rviz`](ros2_ws/src/collector_robot_mission/rviz/mission.rviz)) e janela do Gazebo 11. |
| **3. Percepção Visual e Precisão do Controle** | Identificação estável do centróide sem falsos positivos e alinhamento final em $(x, y, \theta)$ dentro do raio do vácuo (`<= 3 cm`, `x_target = 0.183 m`) sem arremessar a peça. | Displays `VisionDebugImage`, `VisionMask` (habilitável no painel do RViz2), `TF` (`part_frame` e `vacuum_gripper_link`) + tópico `/approach_controller/debug_error` (`e_x, e_y, alpha`). |
| **4. Eficácia de Acoplamento e Transporte** | Fixação firme por vácuo durante curvas/acelerações, liberação integral dentro dos limites da `storage_zone` e desacoplamento arquitetural entre módulos. | Inspeção visual das peças nos slots da `storage_zone` no Gazebo 11, `/mission/collected_count` + `drops=0` em `/mission/status` e grafo via `PYTHONNOUSERSITE=1 rqt_graph`. |
