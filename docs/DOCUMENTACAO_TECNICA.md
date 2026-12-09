# Documentação Técnica Unificada — Robô Coletor Autônomo (ROS 2 Humble + Gazebo Classic 11)

Este documento consolida em um único lugar:
1. **Todos os nós relevantes do sistema** (nós próprios, simulação/Gazebo, SLAM, Nav2/AMCL e filtros).
2. **As escolhas de configuração e calibração** nos 5 arquivos YAML e como os parâmetros se acoplam entre módulos.
3. **As decisões de simulação física** (modelo URDF/Xacro, sensores, atuador a vácuo, física ODE, cenário `collector_house`, baia `storage_zone`, peças e mapas 2D).

Para comandos de build/execução passo a passo, consulte o [README principal](../README.md) e os READMEs individuais de cada pacote linkados na Seção 7.

---

## 1. Arquitetura Geral e Princípios de Projeto

O workspace é dividido em **6 pacotes** com separação estrita entre simulação, utilitários comuns, percepção visual, controle fino, navegação global e orquestração da missão:

| Pacote | Tipo | Papel Principal | Documentação Dedicada |
| :--- | :---: | :--- | :--- |
| **`collector_robot_common`** | `ament_python` | Álgebra 3D/quatérnios pura (`geometry.py`) e sanitização de variáveis Snap para RViz2 (`launch_utils.py`). | `ros2_ws/src/collector_robot_common/` |
| **`collector_robot_sim`** | `ament_cmake` | Modelo URDF/Xacro, plugins Gazebo, física ODE, `collector_house.world`, `storage_zone` e 7 peças. | [README do sim](../ros2_ws/src/collector_robot_sim/README.md) |
| **`collector_robot_vision`** | `ament_python` | Nó `/vision_node`: segmentação HSV, projeção em `Z = 0.025 m`, fusão com `/scan` e publicação de `part_frame`. | [README da visão](../ros2_ws/src/collector_robot_vision/README.md) |
| **`collector_robot_control`** | `ament_python` | Nó `/approach_controller`: controle fino `(x, y, θ)` com *standoff*, trava em `odom`, escudo `/scan` e vácuo. | [README do controle](../ros2_ws/src/collector_robot_control/README.md) |
| **`collector_robot_navigation`** | `ament_cmake` | `slam_toolbox`, mapa estático `299×210`, máscara `KeepoutFilter`, AMCL e Nav2 (RPP). | [README da navegação](../ros2_ws/src/collector_robot_navigation/README.md) |
| **`collector_robot_mission`** | `ament_python` | Nó `/mission_controller`: FSM global de 5 estados, exploração visual NBV, 9 slots e bringup completo. | [README da missão](../ros2_ws/src/collector_robot_mission/README.md) |

### Pilares Arquiteturais
1. **Propriedade exclusiva de `/cmd_vel`:** nunca há disputa simultânea entre Nav2 e controle fino. Em `PATRULHA` e `TRANSPORTE`, apenas o Nav2 (`velocity_smoother`) publica em `/cmd_vel`; ao avistar uma peça, `/mission_controller` cancela a meta do Nav2, aguarda a parada na odometria (`stop_settle_sec = 0.25 s`) e só então habilita `/approach_controller` via `/approach_controller/set_enabled(true)`.
2. **Desacoplamento algoritmo vs. ROS (`rclpy`):** a lógica crítica (`PartDetector`, `geometry_projection`, `kinematics`, `ApproachStateMachine`, `VisualCoverageExplorer`, `MissionStateMachine`) vive em módulos Python puros, viabilizando a suíte determinística de **76 testes `pytest`** sem precisar abrir o Gazebo.
3. **Desacoplamento vertical de sensores e atuador:** o LiDAR (`z = 0.155 m`) passa acima das peças (`h = 0.05 m`) e enxerga paredes/móveis/baia (`h >= 0.22 m`), resolvendo simultaneamente mapeamento limpo, rejeição de falsos positivos visuais e escudo de colisão no controle fino.

### Árvore TF2 Completa
```text
map                                 (amcl em navegação | slam_toolbox em mapeamento)
 └── odom                           (plugin collector_diff_drive)
      └── base_footprint            (z = 0.000 m, centro do eixo das rodas)
           ├── part_frame           (/vision_node — apenas quando há detecção fresca)
           └── base_link            (z = 0.015 m, via robot_state_publisher)
                ├── wheel_left_link / wheel_right_link (sep. 0.286 m, r = 0.035 m)
                ├── caster_back_left_link / caster_back_right_link (r = 0.012 m)
                ├── imu_link        (x = -0.045 m, z_world = 0.065 m)
                ├── base_scan       (x = -0.045 m, z_world = 0.155 m)
                ├── camera_link     (x = +0.065 m, z_world = 0.135 m, pitch = +0.50 rad)
                │    └── camera_optical_frame (REP-103)
                └── suction_mount_link (face da ventosa em x = +0.142 m, z_world = 0.032 m)
                     └── vacuum_gripper_link (ponto de vácuo em x = +0.165 m, z_world = 0.032 m)
```

---

## 2. Inventário Completo dos Nós Relevantes do Sistema

### 2.1. Nós Próprios do Projeto (Autonomia)

| Nó | Pacote | Taxa | Papel Principal | Principais Interfaces |
| :--- | :--- | :---: | :--- | :--- |
| **`/vision_node`** | `collector_robot_vision` | `15 Hz` (debug `5 Hz`) | Segmentação HSV (vermelho/verde/azul), projeção pinhole em `Z = 0.025 m`, filtro de tamanho físico e fusão anti-falso-positivo com `/scan`. | Sub: `/camera/image_raw`, `/camera/camera_info`, `/scan`, `/vacuum_gripper/grasping` · Pub: `/vision/part_detected`, `/detected_part/pose`, `/vision/part_color`, `/vision/debug_image`, `/vision/mask`, `/vision/part_marker`, TF `part_frame` |
| **`/approach_controller`** | `collector_robot_control` | `25 Hz` | Controle fino em malha fechada `(x, y, θ)` até o *standoff* `x = 0.183 m`, trava odométrica anti-oclusão (`0.260 m`), escudo LiDAR e acionamento/confirmação do vácuo. | Sub: `/detected_part/pose` (ou TF `part_frame`), `/odom`, `/scan`, `/vacuum_gripper/grasping` · Pub: `/cmd_vel`, `/approach_controller/state`, `~/debug_error`, `~/debug_markers` · Srv: `~/set_enabled`, `~/release` · Cli: `/vacuum_gripper/switch` |
| **`/mission_controller`** | `collector_robot_mission` | `10 Hz` | FSM global (`PATRULHA`, `APROXIMACAO_OBJETO`, `CATCH`, `TRANSPORTE`, `ARMAZENAMENTO`), exploração visual NBV sobre `/map`, gestão dos 9 slots, blacklist e recuo com guarda traseira. | Sub: `/map`, `/keepout_filter_mask`, `/vision/*`, `/approach_controller/state`, `/odom`, `/scan`, `/vacuum_gripper/grasping` · Pub: `/cmd_vel` (só parada/recuo), `/mission/state`, `/mission/status`, `/mission/collected_count`, `/mission/debug_markers` · Action Cli: `/navigate_to_pose` · Srv Cli: `/approach_controller/{set_enabled,release}`, `/vacuum_gripper/switch` · Srv: `/mission_controller/set_enabled` |

### 2.2. Nós de Simulação e Estado do Robô (`collector_robot_sim`)

| Nó / Processo | Origem | Papel Principal | Interfaces |
| :--- | :--- | :--- | :--- |
| **`gzserver`** (+ plugins ROS) | `gazebo_ros` | Executa física ODE (`1000 Hz`) e os 6 plugins embutidos no URDF (`diff_drive`, `joint_state`, `ray_sensor`, `imu`, `camera`, `vacuum_gripper`). | Pub: `/clock`, `/odom`, `/joint_states`, `/scan`, `/imu`, `/camera/*`, `/vacuum_gripper/grasping`, TF `odom -> base_footprint` · Sub: `/cmd_vel` · Srv: `/vacuum_gripper/switch` |
| **`gzclient`** | `gazebo_ros` | Interface gráfica 3D do Gazebo Classic 11 (opcional com `gui:=false`). | Conecta ao `gzserver` |
| **`/robot_state_publisher`** | `robot_state_publisher` | Publica a árvore TF estática e dinâmica das juntas do robô a partir do URDF expandido e `/joint_states`. | Sub: `/joint_states` · Pub: `/robot_description`, `/tf`, `/tf_static` |
| **`/spawn_collector_robot`** | `gazebo_ros` (`spawn_entity.py`) | Nó transitório que instancia o modelo do robô na pose inicial `(-2.0, 0.8, 0.01, yaw=0.0)` no Gazebo e encerra. | Sub: `/robot_description` |

### 2.3. Nós da Pilha de Navegação e Mapeamento (`collector_robot_navigation`)

| Nó | Pacote ROS 2 | Modo | Papel Principal |
| :--- | :--- | :---: | :--- |
| **`/slam_toolbox`** | `slam_toolbox` (`online_async`) | Apenas no SLAM (`slam.launch.py`) | Constrói `/map` 2D e publica `map -> odom` com *loop closing* via CeresSolver. |
| **`/map_server`** | `nav2_map_server` | Navegação | Carrega `collector_house_map.{yaml,pgm}` e publica `/map` (fiel ao LiDAR, sem alterações artificiais). |
| **`/amcl`** | `nav2_amcl` | Navegação | Localização probabilística Monte Carlo sobre `/map` + `/scan` + `/odom`, publicando TF `map -> odom`. |
| **`/filter_mask_server`** | `nav2_map_server` | Navegação | Publica `/keepout_filter_mask` (`keepout_mask.{yaml,pgm}`) com as zonas de exclusão das mesas baixas. |
| **`/costmap_filter_info_server`** | `nav2_map_server` | Navegação | Publica `/costmap_filter_info` (`type: 0` = KeepoutFilter) associando a máscara aos costmaps. |
| **`/planner_server`** | `nav2_planner` | Navegação | Planejamento global A* (`NavfnPlanner`) sobre o `global_costmap` (`StaticLayer` + `ObstacleLayer` + `InflationLayer` + `KeepoutFilter`). |
| **`/smoother_server`** | `nav2_smoother` | Navegação | Suaviza o caminho global (`SimpleSmoother`) antes do seguimento local. |
| **`/controller_server`** | `nav2_controller` | Navegação | Seguimento local via `RegulatedPurePursuitController` (`20 Hz`) sobre o `local_costmap` (`3×3 m`). |
| **`/velocity_smoother`** | `nav2_velocity_smoother` | Navegação | Aplica limites suaves de velocidade/aceleração antes de publicar no `/cmd_vel` real (protege o vácuo). |
| **`/behavior_server`** | `nav2_behaviors` | Navegação | Executa recuperações (`spin`, `backup`, `drive_on_heading`, `wait`) com rotação suave (`<= 0.60 rad/s`). |
| **`/bt_navigator`** | `nav2_bt_navigator` | Navegação | Orquestra Behavior Trees do Nav2 e expõe a action `/navigate_to_pose` ao `/mission_controller`. |
| **`/waypoint_follower`** | `nav2_waypoint_follower` | Navegação | Servidor padrão da stack Nav2 para listas de waypoints (não é o motor principal; a patrulha é gerida pelo `/mission_controller`). |
| **`/lifecycle_manager_*`** | `nav2_lifecycle_manager` | Navegação | Gerenciam transição `configure -> activate` de localização, navegação e `costmap_filters`. |
| **`/rviz2_mission`** | `rviz2` | Opcional | Visualização unificada (`mission.rviz`): mapa, costmaps, TF, câmera/máscara, marcadores de aproximação e cobertura NBV. |

> **Nota sobre composição (`use_composition`):** quando `use_composition:=True`, os nós do Nav2 rodam dentro do contêiner `nav2_container` (`component_container_isolated`); com `use_composition:=False`, cada servidor sobe como processo independente (recomendado com CycloneDDS + `lo` multicast ativo).

---

## 3. Simulação Física, Modelo do Robô e Ambiente (`collector_robot_sim`)

### 3.1. Robô Diferencial e Decisões Geométricas
- **Chassi e dimensões:** `0.270 × 0.240 × 0.075 m` (`2.0 kg`, `x ∈ [-0.180, +0.090] m`), largura total entre bordas das rodas de **`0.308 m`** (cruza portas de `0.90 m` com ampla margem).
- **Acionamento diferencial (`libgazebo_ros_diff_drive.so`, `30 Hz`):** separação entre rodas `L = 0.286 m`, raio `r = 0.035 m`, torque máx. `20 N·m`, aceleração máx. de roda `1.0 rad/s²`. Rodas motrizes com alto atrito (`mu1 = mu2 = 1.5`) e dois rodízios traseiros esféricos (`r = 0.012 m`) de baixíssimo atrito (`mu1 = mu2 = 0.01`) para permitir giros no eixo sem arrasto.
- **Sensores simulados:**
  - **LiDAR 2D 360° (`base_scan`, `x = -0.045 m`, `z_world = 0.155 m`):** `360` feixes, `0.12–8.0 m`, `10 Hz`, ruído `σ = 0.01 m`. Fica acima das peças (`0.05 m`) e dentro das paredes/baia (`>= 0.22 m`).
  - **Câmera RGB (`camera_link`, `x = +0.065 m`, `z_world = 0.135 m`, `pitch = +0.50 rad`):** `640 × 480 px`, `HFOV = 1.047 rad` (`60°`), `30 Hz`, clip `0.05–3.0 m`, com `camera_optical_frame` no padrão REP-103.
  - **IMU (`imu_link`, `100 Hz`):** publica em `/imu` com ruído gaussiano realista.
- **Atuador frontal a vácuo (`vacuum_gripper.xacro`):**
  - Substitui garras paralelas rígidas, eliminando bugs de atrito/escorregamento no solver ODE para peças de `0.05 kg`.
  - Face física de colisão (`suction_mount_link`) termina em **`x = +0.142 m`**; o ponto efetivo sem colisão (`vacuum_gripper_link`) fica em **`x = +0.165 m, z_world = 0.032 m`**, com raio de sucção `max_distance = 0.10 m`.
  - **`preserveFixedJoint` + `disableFixedJointLumping`:** obrigatórios nas juntas fixas do suporte/ventosa para impedir o parser URDF→SDF do Gazebo de fundir `vacuum_gripper_link` em `base_link`.
  - **Corpos `<fixed>` no plugin:** `ground_plane`, `collector_house` e `storage_zone`, evitando que o vácuo prenda o piso ou estruturas estáticas.

### 3.2. Física ODE, Casa, Baia e Peças (`collector_house.world`)
- **Solver ODE:** `quick`, `150` iterações, `sor = 1.4`, passo fixo `max_step_size = 0.001 s` (`1000 Hz`), `cfm = 1e-5`, `erp = 0.2` e `<shadows>false</shadows>` (estabilidade de contato de peças leves + iluminação homogênea para segmentação HSV + menor uso de CPU/GPU).
- **Arena `collector_house`:** `14.95 × 10.50 m`, 6 cômodos e portas de `0.90 m`. Contém paredes texturizadas `Gazebo/Bricks`, duas lixeiras `first_2015_trash_can` e duas mesas `cafe_table` na sala sudeste com bases baixas (`z <= 0.04 m`) invisíveis ao LiDAR.
- **Baia `storage_zone`:** posicionada em `(-4.35, 0.65, 0.0)`, abertura em `+X`, vão interno `1.20 × 1.20 m`, piso cinza-claro **sem colisão** (zero degrau físico e zero falso positivo HSV) e paredes de `0.22 m` visíveis ao LiDAR.
- **7 peças coletáveis dinâmicas:** `m = 0.05 kg`, altura `0.05 m` (centro em `z = 0.025 m`), `mu = 0.8`, `restitution_coefficient = 0.0` (sem quique) e contato amortecido (`kp = 1e5`, `kd = 10.0`).
  - Cubos (`5×5×5 cm`, `I = 2.0833e-5 kg·m²`): `part_red_1 (-1.10, 0.80)`, `part_blue_1 (-1.20, 3.80)`, `part_red_2 (-6.50, -1.80)`, `part_blue_2 (3.60, 1.20)`, `part_red_3 (6.20, -4.30)`.
  - Cilindros (`r = 2.5 cm, h = 5 cm`, `Ixx = Iyy = 1.8229e-5`, `Izz = 1.5625e-5 kg·m²`): `part_green_1 (-6.30, 3.20)`, `part_green_2 (1.10, 3.20)`.
- **Spawn padrão do robô:** `(-2.0, 0.8, 0.01)` com `yaw = 0.0` (alinhado com `part_red_1` e coincidindo com `amcl.initial_pose`).

---

## 4. Mapeamento 2D, Mapa Estático e Máscara `KeepoutFilter`

1. **Mapa SLAM (`collector_house_map.{yaml,pgm}`):**
   - Gerado via `slam_toolbox` (`online_async`, `CeresSolver` + Levenberg-Marquardt, *loop closing* em raio `3.5 m`, `minimum_travel_distance/heading = 0.20`).
   - Grade de **`299 × 210` pixels**, resolução **`0.05 m/px`** (`14.95 × 10.50 m`, origem `[-7.5, -5.26]`, `mode: trinary`), representando portas de `0.90 m` com 18 células livres e **completamente livre de artefatos das peças** graças ao LiDAR em `z = 0.155 m`.
2. **Máscara `KeepoutFilter` (`keepout_mask.{yaml,pgm}`):**
   - **Problema:** as bases baixas (`z <= 0.04 m`, `0.56 × 0.56 m`) das mesas `cafe_table` e `cafe_table_0` na sala sudeste são invisíveis ao LiDAR (`z = 0.155 m`). Desenhar essas bases diretamente em `collector_house_map.pgm` degradaria o *scan matching* do AMCL (que esperaria laser onde não existe).
   - **Solução:** manter `collector_house_map.pgm` intacto para o AMCL e aplicar `KeepoutFilter` nos dois costmaps (`mode: scale`, `occupied_thresh: 0.995`, `free_thresh: 0.005`), bloqueando `x ∈ [6.00, 6.70], y ∈ [-3.51, -1.91]` (incluindo o vão de `0.35 m` entre as mesas) com **halo pré-inflado** (`inscribed = 0.163 m`, `inflation = 0.35 m`, fator `4.2`) — compensando o fato de o `KeepoutFilter` rodar após a `InflationLayer` no Nav2. O corredor oeste (`1.06 m`) permanece livre para alcançar `part_red_3`.

---

## 5. Escolhas de Configuração Consolidadas e Acoplamentos Críticos

### 5.1. Acoplamentos Numéricos Entre Pacotes (Tabela-Chave)

Muitos parâmetros de um YAML foram escolhidos em função direta da geometria ou de um parâmetro de outro pacote:

| Decisão / Restrição Física | Parâmetros Acoplados | Relação Exata |
| :--- | :--- | :--- |
| **Altura das peças vs. LiDAR** | URDF `base_scan z=0.155 m` · Peças `h=0.05 m` · `vision_params.yaml` (`target_plane_z=0.025`, `enable_lidar_obstacle_filter=true`) · `approach_controller.yaml` (`enable_scan_safety=true`) | LiDAR ignora peças e enxerga paredes → SLAM limpo, filtro Câmera+LiDAR sem falso negativo e escudo anticolisão no controle fino. |
| **Sem empurrar a peça no acoplamento** | URDF `suction_mount_link x=0.142 m` + peça `r=0.025 m` → choque em `0.167 m` · `approach_controller.yaml` (`gripper_offset_x=0.165`, `suction_standoff_x=0.018` → `x_target=0.183 m`) | Garante `1,6 cm` de folga mecânica, distância 3D nominal de `1,9 cm` (`<= 3 cm` da especificação) e bem dentro dos `10 cm` do vácuo. |
| **Auto-oclusão da ventosa na câmera** | `vision_params.yaml` (`ema_alpha=0.85`, sem pose congelada em `HOLDING`) · `approach_controller.yaml` (`lock_distance_x=0.260 m`, `ema_alpha=0.35` em `odom`) | A ventosa oclui a peça em `~0.245–0.255 m` (cubo a `45°`). A visão entrega baixa latência em `base_footprint`; o controle filtra e trava em `odom` a `0.260 m` para os últimos `7,7 cm`. |
| **Transferência limpa de `/cmd_vel`** | `nav2_params.yaml` (`velocity_smoother.velocity_timeout=0.25 s`) · `mission_params.yaml` (`stop_settle_sec=0.25 s`) · `approach_controller.yaml` (`auto_start=false`) | Ao cancelar o Nav2, o suavizador solta `/cmd_vel` no mesmo tempo da janela de acomodação da missão, evitando disputa ou hesitação. |
| **Passagem em portas (`0.90 m`) e gargalo da baia (`~0.78–0.81 m`)** | `nav2_params.yaml` (hexágono assimétrico `inscribed=0.163 m`, `circumscribed=0.248 m`, inflação `0.30/0.35 m`) · `mission_params.yaml` (`min_station_clearance_m=0.36 m`) | Respeita `r_circ (0.248) < r_infl_local (0.30) < r_infl_global (0.35) < clearance_NBV (0.36)`, mantendo portas, 9 slots e todas as 31 estações NBV navegáveis. |
| **Retenção da peça no vácuo durante curvas** | `nav2_params.yaml` (`desired_linear_vel=0.22`, `max_accel=[0.45, 0, 0.90]`, `max_velocity[2]=0.70`, `behavior_server.max_rotational_vel=0.60`) | Limites unificados entre RPP, `velocity_smoother` e `behavior_server` impedem cisalhamento capaz de soltar peças de `0.05 kg`. |

### 5.2. Resumo das Principais Escolhas por Arquivo YAML

1. **[`vision_params.yaml`](../ros2_ws/src/collector_robot_vision/config/vision_params.yaml)** (`/vision_node`):
   - **QoS & Taxas:** `RELIABLE` + `KEEP_LAST(1)` (evita descarte de frames `~921 KB` por fragmentação UDP sem acumular fila), `process_rate_hz: 15.0`, `debug_publish_rate_hz: 5.0`, `frame_watchdog_timeout_sec: 3.0`.
   - **HSV recalibrado:** `red` (`H: [0..4] ∪ [176..179]`, `S >= 208`, `V >= 80`), `green` (`H: [50..74]`, `S >= 190`, `V >= 75`), `blue` (`H: [110..126]`, `S >= 190`, `V >= 75`) — derrubou ativação em `Gazebo/Bricks` de `23,55%` para `0,14%` (`0` falsos positivos) e eliminou as lixeiras verde-escuras (`V ≈ 23–49`).
   - **Geometria e LiDAR:** `target_plane_z: 0.025 m` (elimina viés analítico de `+22,7%` da projeção no solo `Z = 0`), `max_physical_size_m: 0.110 m`, ROI inteira (`0.0..1.0`, pois `part_red_1` no spawn projeta em `v ≈ 25 px`), filtro LiDAR (`margin: 0.06 m`, janela `±0.06 rad`) e supressão com `ignore_when_grasping: true`.
2. **[`approach_controller.yaml`](../ros2_ws/src/collector_robot_control/config/approach_controller.yaml)** (`/approach_controller`):
   - **Standoff e tolerâncias:** `x_target = 0.183 m`, `|e_x| <= 6 mm`, `|e_y| <= 10 mm`, `|α| <= 0.08 rad`.
   - **Lei de controle:** `kp_linear = 0.55`, `kp_angular = 1.60`, velocidade escalonada `0.14 -> 0.05 -> 0.04 m/s`, limite de frenagem `sqrt(2 a_max e_x)`, histerese angular `0.14 / 0.05 rad` e rampa `0.25 m/s²` / `1.20 rad/s²`.
   - **Segurança e robustez:** trava em `odom` a `0.260 m` (mín. 3 amostras limpas, filtro de saltos `0.15 m`), `BACKOFF` de `0.14 m` em desalinhamento próximo (`x < 0.24 m`, `|y| > 0.030 m`) ou falha de sucção, e escudo LiDAR (`±0.175 m`, parada frontal `0.25 m`, traseira `0.24 m`).
3. **[`mapper_params_online_async.yaml`](../ros2_ws/src/collector_robot_navigation/config/mapper_params_online_async.yaml)** (`slam_toolbox`):
   - `CeresSolver` (`SPARSE_NORMAL_CHOLESKY`, `LEVENBERG_MARQUARDT`), `resolution: 0.05`, faixa `0.12–8.0 m`, atualização densa (`0.20 m` / `0.20 rad`, `1.5 s`) e *loop closing* em `3.5 m`.
4. **[`nav2_params.yaml`](../ros2_ws/src/collector_robot_navigation/config/nav2_params.yaml)** (`amcl` + Nav2):
   - **AMCL:** `DifferentialMotionModel`, `likelihood_field`, `500–2000` partículas, `90` feixes, pose inicial automática `(-2.0, 0.8, 0.0)`.
   - **Planejamento e Controle:** `NavfnPlanner` (`use_astar: true`) + `SimpleSmoother` + **`RegulatedPurePursuitController` (RPP)** no lugar do DWB (`desired_linear_vel: 0.22 m/s`, `lookahead: 0.42 m` escalado em `0.28–0.55 m`, `rotate_to_heading_min_angle: 1.30 rad`, `allow_reversing: false`, desaceleração por curvatura `min_radius: 0.45 m` e por custo inflado).
   - **Costmaps:** footprint hexagonal assimétrico `[[0.215, 0.055], [0.095, 0.158], [-0.184, 0.158], [-0.184, -0.158], [0.095, -0.158], [0.215, -0.055]]` (`padding: 0.005 m`), `ObstacleLayer` 2D com `inf_is_valid: true` (raytrace clearing em corredores `> 8 m`), inflação `0.30 m` (local `3×3 m`) / `0.35 m` (global) e `KeepoutFilter`.
5. **[`mission_params.yaml`](../ros2_ws/src/collector_robot_mission/config/mission_params.yaml)** (`/mission_controller`):
   - **NBV (`nbv_coverage`):** gera 31 estações automaticamente (`clearance >= 0.36 m`, `spacing >= 1.10 m`), pontua por ganho visual / distância geodésica (`b = 1.0`, `γ = 1.5`), rastreia o cone da câmera (`0.18–0.92 m`, `±0.44 rad`), faz varredura local com saída antecipada (`0.55 rad/s`), quarentena estações bloqueadas (`60 s`), reinicia rodadas em `92%` e mantém fallback de 7 waypoints se `/map` ausente após `3 s`.
   - **Proteções e depósito:** zona de exclusão da baia com margem `0.25 m` (`[-5.20, -3.50] × [-0.20, +1.50]`), blacklist (`45 s`, raio `0.45 m`), pré-entrada `(-3.15, 0.65, π)` + 9 slots ordenados de trás para frente + fallback `(-4.05, 0.65)`, detecção de queda (`0.40 s`) e recuo reto (`0.55–1.15 m` a `0.12 m/s`) com guarda traseira LiDAR (`0.28 m`, cone `±30°`).

---

## 6. Startup Orquestrado e Requisitos de Infraestrutura (ROS 2 Humble / DDS)

### 6.1. Sequência de Inicialização (`full_mission.launch.py`)
| Instante | Subsistemas Iniciados | Motivo do Escalonamento |
| :---: | :--- | :--- |
| **`t = 0 s`** | `collector_robot_sim`, `collector_robot_vision`, `collector_robot_control` (`auto_start:=false`) | Sobe `/clock`, URDF, sensores e espera passiva de visão/controle sem comandos em `/cmd_vel`. |
| **`t = 4 s`** | `collector_robot_navigation` (AMCL + Nav2 + `KeepoutFilter`) | Garante `/scan`, `/odom` e TF `odom -> base_footprint` já publicados antes de ativar costmaps e AMCL. |
| **`t = 6 s`** | `rviz2_mission` (`mission.rviz`, ambiente `clean_snap_env()`) | Evita pico de CPU/GPU junto com a subida do Gazebo e evita conflitos de bibliotecas GTK/Snap do Ubuntu. |
| **`t = 8 s`** | `/mission_controller` | Inicia a FSM global quando `/map`, `/keepout_filter_mask` e `/navigate_to_pose` já estão prontos. |

### 6.2. Requisitos Críticos de Sistema
1. **`tf2 >= 0.25.24`:** corrige regressão de *ABBA deadlock* (`ros2/geometry2#995`) presente na `0.25.23` que congela `amcl` e `local_costmap` com `Transform data too old`.
2. **CycloneDDS + `ROS_LOCALHOST_ONLY=1`:** habilitar *multicast* em `lo` (`sudo ip link set lo multicast on`) e ampliar buffers UDP (`net.core.rmem_max=26214400`, `net.core.rmem_default=8388608`) após cada reboot (ou de forma persistente via `/etc/sysctl.d/` + `systemd`, conforme Seção 4 do [README principal](../README.md#4-pré-requisitos-de-ambiente-ros-2-humble--dds--tf2)). Sem `MULTICAST` em `lo`, o CycloneDDS cai no teto de ~10 participantes (`MaxAutoParticipantIndex`), derrubando `map_server` e travando `lifecycle_manager_localization` em `Waiting for service map_server/get_state...`, enquanto `use_composition:=True` em CycloneDDS sem *multicast* apresentou perdas de `/scan` (`BestEffort`) no `nav2_container`. Sem `sudo`, as alternativas são rodar com `RMW_IMPLEMENTATION=rmw_fastrtps_cpp` + `use_composition:=True` ou ampliar `MaxAutoParticipantIndex` via `CYCLONEDDS_URI` (com a limitação de não alterar `net.core.rmem_max` no kernel).
3. **`PYTHONNOUSERSITE=1`:** já embutido em `vision.launch.py` e recomendado ao rodar `rqt_graph` ou `pytest` para isolar `cv_bridge`/OpenCV de pacotes `numpy>=2` ou `pydot` instalados em `~/.local`.
4. **Limpeza de processos, ambiente Snap e caminhos com espaço:** encerrar processos residuais (`gzserver`/Nav2 + `ros2 daemon stop`) após interrupções abruptas; `clean_snap_env()` sanitiza variáveis `/snap/*` para o RViz2 e `simulation.launch.py` expande o Xacro via API Python (`xacro.process_file`) para funcionar em caminhos com espaços.

---

## 7. Índice de Referência Rápida

- **Visão geral e comandos de execução:** [README.md](../README.md)
- **Simulação, URDF, plugins e mundo:** [ros2_ws/src/collector_robot_sim/README.md](../ros2_ws/src/collector_robot_sim/README.md)
- **Percepção visual (`/vision_node`):** [ros2_ws/src/collector_robot_vision/README.md](../ros2_ws/src/collector_robot_vision/README.md) · [vision_params.yaml](../ros2_ws/src/collector_robot_vision/config/vision_params.yaml)
- **Controle fino (`/approach_controller`):** [ros2_ws/src/collector_robot_control/README.md](../ros2_ws/src/collector_robot_control/README.md) · [approach_controller.yaml](../ros2_ws/src/collector_robot_control/config/approach_controller.yaml)
- **SLAM, AMCL e Nav2:** [ros2_ws/src/collector_robot_navigation/README.md](../ros2_ws/src/collector_robot_navigation/README.md) · [nav2_params.yaml](../ros2_ws/src/collector_robot_navigation/config/nav2_params.yaml) · [mapper_params_online_async.yaml](../ros2_ws/src/collector_robot_navigation/config/mapper_params_online_async.yaml)
- **FSM global e exploração NBV (`/mission_controller`):** [ros2_ws/src/collector_robot_mission/README.md](../ros2_ws/src/collector_robot_mission/README.md) · [mission_params.yaml](../ros2_ws/src/collector_robot_mission/config/mission_params.yaml)
- **Artigo técnico formal (equações e resultados quantitativos):** [overleaf/src.tex](../overleaf/src.tex)
- **Evidências coletadas, roteiro e automação:** [evidencias/GUIA_COLETA_EVIDENCIAS.md](../evidencias/GUIA_COLETA_EVIDENCIAS.md) · [scripts/coletar_evidencias.sh](../scripts/coletar_evidencias.sh) · [evidencias/resumo_metricas.txt](../evidencias/resumo_metricas.txt)
