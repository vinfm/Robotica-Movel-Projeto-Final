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

## 4. Testes, Build e Execução

### Testes unitários (`pytest`, sem ROS/Gazebo)
```bash
PYTHONPATH="src/collector_robot_mission" python3 -m pytest src/collector_robot_mission/test -v
```

### Build ROS 2 Humble
```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select collector_robot_mission
source install/setup.bash
```

### Execução
- Bringup completo (Gazebo + Nav2 + Visão + Controle Fino + `/mission_controller` + RViz2):
  ```bash
  ros2 launch collector_robot_mission full_mission.launch.py
  ```
- Apenas o nó `/mission_controller` (quando os demais módulos já estiverem rodando):
  ```bash
  ros2 launch collector_robot_mission mission.launch.py rviz:=true
  ```
