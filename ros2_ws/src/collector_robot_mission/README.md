# `collector_robot_mission` — Máquina de Estados Global (`/mission_controller`) e Bringup Completo

Pacote ROS 2 Humble (`ament_python`) responsável pela **orquestração global da missão** (`/mission_controller`) e pelo **bringup unificado** (`launch/full_mission.launch.py`) do robô diferencial coletor.

---

## 1. Estados Globais da Especificação (`/mission/state`)

Implementados em Python puro em `mission_state_machine.py` com sub-fases internas para garantir *hand-off* determinístico e propriedade exclusiva de `/cmd_vel`, integrados ao explorador `exploration_planner.py`:

1. **`PATRULHA`**: por padrão (`exploration_mode: "nbv_coverage"`), usa `VisualCoverageExplorer` sobre `/map` + `/keepout_filter_mask` para gerar estações livres, rastrear continuamente o cone visual da câmera (`mark_camera_fov`), escolher a próxima estação por ganho visual / distância geodésica real (*Next-Best-View*) e executar varredura local com saída antecipada (`PATROL_SCANNING`). Mantém *fallback* automático para os 7 *waypoints* clássicos (`exploration_mode: "waypoints"` ou ausência de `/map`), monitorando `/vision/part_detected` + `/detected_part/pose` (ou TF `part_frame`).
2. **`APROXIMACAO_OBJETO`**: cancela o Nav2, confirma parada pela odometria, transfere `/cmd_vel` ao `/approach_controller` via `/approach_controller/set_enabled(true)` e aguarda a captura ignorando estados terminais obsoletos.
3. **`CATCH`**: supervisiona a ativação/confirmação do vácuo (`/vacuum_gripper/grasping`); permite *retry* automático (`BACKOFF`) se o controle fino recuar, e inicia o transporte após confirmação da sucção.
4. **`TRANSPORTE`**: desabilita o `approach_controller` (mantendo o vácuo ligado), navega até a pré-entrada em `+X` (`(-3.15, 0.65, π)`) e depois até o próximo *slot* livre dentro da `storage_zone` (ordenados de trás para frente, com *fallback* central). Se `/vacuum_gripper/grasping` cair por mais de `0.40 s`, executa recuperação automática.
5. **`ARMAZENAMENTO`**: zera velocidades, solicita `/approach_controller/release` (com *fallback* `/vacuum_gripper/switch(false)`), confirma liberação, contabiliza a coleta, recua em ré com guarda traseira do `/scan` até sair da baia e retoma `PATRULHA`.

---

## 2. Proteções de Integração

- **Zona de exclusão da `storage_zone`**: centrada em `(-4.35, 0.65)`, vão `1.20 x 1.20 m` com margem adicional de `0.25 m` (`[-5.20, -3.50] x [-0.20, +1.50]`), impedindo recoleta de peças já depositadas mesmo sob erro de AMCL/TF.
- **Blacklist temporária**: após qualquer `FAILED` ou *timeout* no controle fino, a região da peça é adicionada a uma blacklist com TTL configurável (`45.0 s`, raio `0.45 m`) para evitar *loops* infinitos.

---

## 3. Contratos ROS 2 do `/mission_controller`

| Interface | Nome | Tipo | Papel |
| :--- | :--- | :--- | :--- |
| Pub | `/mission/state` | `std_msgs/msg/String` | Estado global (`PATRULHA`, `APROXIMACAO_OBJETO`, `CATCH`, `TRANSPORTE`, `ARMAZENAMENTO`) |
| Pub | `/mission/status` | `std_msgs/msg/String` | Resumo com sub-fase, cobertura/rodada (ou waypoint), coletas e motivo |
| Pub | `/mission/collected_count` | `std_msgs/msg/Int32` | Contador de peças entregues na `storage_zone` |
| Pub | `/mission/debug_markers` | `visualization_msgs/msg/MarkerArray` | Cobertura visual, estações/alvo NBV, baia, exclusão, slots e blacklist |
| Sub | `/map`, `/keepout_filter_mask` | `nav_msgs/msg/OccupancyGrid` | Grade de ocupação e máscara `KeepoutFilter` para exploração NBV |
| Pub | `/cmd_vel` | `geometry_msgs/msg/Twist` | Usado apenas na parada pré-aproximação e no recuo da saída |
| Action | `/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | Patrulha e transporte até `storage_zone` |
| Srv Client | `/approach_controller/set_enabled` | `std_srvs/srv/SetBool` | Ativa/pausa controle fino sem desligar vácuo |
| Srv Client | `/approach_controller/release` | `std_srvs/srv/Trigger` | Libera vácuo no descarte (*fallback* `/vacuum_gripper/switch`) |
| Srv Server | `/mission_controller/set_enabled` | `std_srvs/srv/SetBool` | Pausa ou retoma a missão global |

---

## 4. Configurações e Escolhas Técnicas (`config/mission_params.yaml` e `full_mission.launch.py`)

### 4.1. Parâmetros do `/mission_controller` (`config/mission_params.yaml`)

| Grupo / Parâmetro | Valor | Motivo da Escolha |
| :--- | :--- | :--- |
| `control_rate_hz` / `auto_start` | `10.0 Hz` / `true` | Taxa adequada para orquestração de alto nível (FSM global e monitoramento de actions/serviços) sem competir por CPU com visão (`15 Hz`) e controle fino (`25 Hz`). |
| `exploration_mode` / `map_wait_timeout_sec` | `"nbv_coverage"` / `3.0 s` | Gera estações automaticamente sobre `/map` + `/keepout_filter_mask` sem depender de coordenadas fixas de peças; se `/map` não chegar em `3 s`, faz fallback automático para os 7 *waypoints* pré-calibrados. |
| `min_station_clearance_m` / `min_station_spacing_m` | `0.36 m` / `1.10 m` | Garante estações NBV sempre alcançáveis pelo Nav2 (acima do raio circunscrito `0.248 m` e da inflação local `0.30 m`) e distribuídas sem redundância (resultando em 31 estações na casa). |
| `camera_min_range_m`, `camera_max_range_m`, `camera_half_fov_rad` | `0.18 m`, `0.92 m`, `0.44 rad` | Modelo conservador do cone útil da câmera inclinada (`HFOV/2 = 0.52 rad` com margem) usado para marcar o piso realmente inspecionado com oclusão por paredes. |
| `min_station_gain_cells`, `scan_min_local_unseen_cells`, `coverage_reset_threshold` | `120`, `45`, `0.92` | Evita viagens para estações de ganho marginal, só gira localmente (`PATROL_SCANNING`, `0.55 rad/s`, `scan_min_wall_clearance_m: 0.24 m`) quando há área relevante não vista e reinicia continuamente (`sweep_round`) ao atingir `92%`. |
| `unreachable_station_ttl_sec` | `60.0 s` | Quarentena temporária para estações momentaneamente bloqueadas, evitando loops de falha no Nav2. |
| `detection_confirm_sec`, `max_trigger_distance_m`, `min_trigger_x_bf_m` | `0.15 s`, `1.80 m`, `0.08 m` | Exige confirmação breve antes de interromper o Nav2 e só aciona `APROXIMACAO_OBJETO` para peças à frente dentro de faixa onde a projeção monocular é precisa. |
| `blacklist_ttl_sec` / `blacklist_radius_m` | `45.0 s` / `0.45 m` | Impede que uma peça inacessível ou falha pontual do `approach_controller` prenda o robô em tentativas infinitas. |
| `nav_cancel_timeout_sec`, `stop_settle_sec`, `stop_v_thresh`, `stop_w_thresh` | `2.5 s`, `0.25 s`, `0.02 m/s`, `0.05 rad/s` | Hand-off determinístico de `/cmd_vel`: `stop_settle_sec = 0.25 s` casa exatamente com `velocity_smoother.velocity_timeout = 0.25 s`, garantindo zero disputa entre Nav2 e controle fino. |
| `approach_timeout_sec`, `catch_timeout_sec`, `patrol/transport_goal_timeout_sec` | `45.0 s`, `10.0 s`, `90.0 s` | Timeouts de supervisão de cada etapa para recuperação determinística em caso de anomalia. |
| `storage_center_*`, `storage_size_*`, `storage_exclusion_margin_m` | `(-4.35, 0.65)`, `1.20 × 1.20 m`, `0.25 m` | Bloqueia gatilhos visuais em `[-5.20, -3.50] × [-0.20, +1.50]`, impedindo recoleta de peças já depositadas mesmo sob desvios residuais de AMCL. |
| `storage_pre_entry`, `storage_slots_flat` (9 slots), `storage_fallback_slot`, `pre_entry_skip_radius_m` | `(-3.15, 0.65, π)`, 3×3 de trás p/ frente (`x ∈ {-4.38, -4.16, -3.94}`), `(-4.05, 0.65)`, `0.55 m` | Depósito em 2 estágios (alinhamento externo → entrada reta) e preenchimento de trás para frente para nunca passar por cima de peças já entregues. |
| `drop_confirm_sec` / `drop_recovery_settle_sec` | `0.40 s` / `0.40 s` | Filtra ruído transitório no tópico `/vacuum_gripper/grasping` antes de declarar queda durante o transporte e estabiliza antes de retomar a busca. |
| `retreat_speed_mps`, `retreat_min/max_distance_m`, `retreat_rear_stop_dist_m`, `retreat_rear_cone_half_angle_rad` | `0.12 m/s`, `0.55..1.15 m`, `0.28 m`, `0.52 rad` | Retira o robô em linha reta para fora da baia após soltar a peça (sem girar dentro da `storage_zone` sobre itens depositados), parando imediatamente se o `/scan` detectar obstáculo atrás (`±30°`). |

### 4.2. Escalonamento de Startup (`launch/full_mission.launch.py`)

O bringup completo inicia os subsistemas de forma escalonada para evitar sobrecarga de CPU/DDS e erros de TF durante a subida do Gazebo:
1. **`t = 0 s`**: `collector_robot_sim` (`simulation.launch.py`), `collector_robot_vision` (`vision.launch.py`) e `collector_robot_control` (`approach_control.launch.py` com `auto_start:=false`).
2. **`t = 4.0 s` (`nav_start_delay`)**: `collector_robot_navigation` (`navigation.launch.py`, sem RViz próprio).
3. **`t = 6.0 s` (`rviz_start_delay`)**: `rviz2_mission` com `rviz/mission.rviz` e ambiente sanitizado por `clean_snap_env()` (`collector_robot_common`).
4. **`t = 8.0 s` (`mission_start_delay`)**: `/mission_controller` (quando `/clock`, TF2 e servidores Nav2 já estão ativos).

---

## 5. Testes, Build e Execução

### Testes unitários (`pytest`, sem ROS/Gazebo)
```bash
PYTHONPATH="src/collector_robot_mission" python3 -m pytest src/collector_robot_mission/test -v
```

### Build ROS 2 Humble
```bash
source /opt/ros/humble/setup.bash
cd ros2_ws   # a partir da raiz do projeto
colcon build --symlink-install --packages-select collector_robot_mission
source install/setup.bash
```

### Execução
- completo (Gazebo + Nav2 + Visão + Controle + `/mission_controller` + RViz2):
  ```bash
  # Com CycloneDDS + ROS_LOCALHOST_ONLY=1 (requer lo com MULTICAST e buffers UDP — veja Seção 4 do README raiz):
  ros2 launch collector_robot_mission full_mission.launch.py use_composition:=False

  # Alternativa sem sudo usando FastDDS (RMW padrão do Humble) com composição:
  RMW_IMPLEMENTATION=rmw_fastrtps_cpp ros2 launch collector_robot_mission full_mission.launch.py use_composition:=True
  ```
  > Consulte a Seção 4 do [README principal](../../../README.md#4-pré-requisitos-de-ambiente-ros-2-humble--dds--tf2) para os comandos de preparo de rede (temporários ou persistentes), alternativa via `CYCLONEDDS_URI` e limpeza de processos residuais.
- Apenas o nó `/mission_controller` (quando os demais módulos já estiverem rodando):
  ```bash
  ros2 launch collector_robot_mission mission.launch.py rviz:=true
  ```
