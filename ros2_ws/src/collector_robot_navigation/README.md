# `collector_robot_navigation` — Mapeamento 2D (SLAM) e Navegação Autônoma (Nav2 + AMCL)

Pacote ROS 2 Humble (`ament_cmake`) responsável pelo **mapeamento 2D da arena `collector_house`** via `slam_toolbox` e pela **localização probabilística (`nav2_amcl`) + planejamento global/local com desvio de obstáculos (`Nav2`)** para o robô diferencial coletor.

---

## 1. Contrato de Integração com `collector_robot_sim` e Missão

- **Árvore TF2**: `map -> odom -> base_footprint -> base_link -> base_scan`
- **Tópicos utilizados**:
  - Subscrição: `/scan` (`sensor_msgs/msg/LaserScan`, `360` amostras, `0.12–8.0 m`, `10 Hz`, em `base_scan` com `z_world = 0.155 m`) e `/odom` (`nav_msgs/msg/Odometry`)
  - Publicação: `/cmd_vel` (`geometry_msgs/msg/Twist`, via `velocity_smoother`)
- **Pose inicial padrão (spawn no Gazebo)**: `(-2.0, 0.8, yaw = 0.0)`, configurada automaticamente no AMCL (`set_initial_pose: true`).
- **Arquivos e Launch Files**:
  - `maps/collector_house_map.yaml` e `maps/collector_house_map.pgm` (mapa SLAM estático fiel ao LiDAR, usado pelo AMCL)
  - `maps/keepout_mask.yaml` e `maps/keepout_mask.pgm` (máscara do `KeepoutFilter` para bases baixas das mesas `cafe_table` / `cafe_table_0` na sala sudeste)
  - `config/mapper_params_online_async.yaml`
  - `config/nav2_params.yaml`
  - `launch/slam.launch.py` e `launch/navigation.launch.py` (argumentos `use_sim_time`, `map`, `params_file`, `rviz`, além de `use_composition`, `keepout_mask` e `use_keepout_filter`)
  - `rviz/slam.rviz` e `rviz/navigation.rviz`

---

## 2. Motivos das Decisões Técnicas e Calibração

### 2.1. Mapeamento com `slam_toolbox` (`online_async`)
- **Sensor LiDAR acima das peças**: `base_scan` está em `z_world = 0.155 m`, acima das peças coletáveis (`h = 0.05 m`) e dentro das paredes da casa e da `storage_zone` (`h = 0.22 m`). Assim, o mapa estático registra exatamente as paredes, móveis fixos e a baia `storage_zone` **sem sujar o mapa com as peças**.
- **Alcance e resolução**: `min_laser_range: 0.12`, `max_laser_range: 8.0` e `resolution: 0.05` (casando exatamente com o `libgazebo_ros_ray_sensor.so` e permitindo representar vãos de porta de `0.90 m` com `18` células livres).
- **Atualização densa para interiores**: `minimum_travel_distance: 0.20`, `minimum_travel_heading: 0.20`, `map_update_interval: 1.5` e `do_loop_closing: true` (`CeresSolver`) evitam distorções ao cruzar portas estreitas de `0.90 m`.

### 2.2. Footprint Assimétrico e Costmaps
A partir do URDF em `collector_robot_sim`:
- Chassi: `x ∈ [-0.180, +0.090] m`, `y ∈ [-0.120, +0.120] m`
- Rodas: `x ∈ [-0.035, +0.035] m`, `y ∈ [-0.154, +0.154] m` (largura total `0.308 m`)
- Face da ventosa (`suction_mount_link`): `x = +0.142 m`
- Centro do vácuo (`vacuum_gripper_link`): `x = +0.165 m`
- Peça acoplada (`5×5 cm`, centro nominal `x ≈ +0.183 m`, borda frontal `≈ +0.208 m`)

Polígono configurado nos dois costmaps (com `footprint_padding: 0.005 m`):
```yaml
footprint: "[[0.215, 0.055], [0.095, 0.158], [-0.184, 0.158], [-0.184, -0.158], [0.095, -0.158], [0.215, -0.055]]"
```
- **Por que hexágono enxuto afilado à frente em vez de `robot_radius` circular?**
  - Um círculo cobrindo `+0.215 m` teria raio circunscrito excessivo para vãos estreitos de `0.78–0.90 m`.
  - O polígono enxugado acompanha exatamente a envoltória física real do chassi (`0.24 m`), das rodas (`0.308 m` → `±0.158 m` + `0.005 m` padding), da ventosa (`+0.142 m`) e da peça acoplada (`+0.210 m`), reduzindo **`inscribed_radius` de `0.180 m` para `0.163 m`** e **`circumscribed_radius` de `0.269 m` para `0.248 m`**.
  - Com **`inflation_radius = 0.30 m` (`cost_scaling_factor: 5.5`) no `local_costmap`** e **`0.35 m` (`cost_scaling_factor: 4.2`) no `global_costmap`**, respeita-se `circumscribed_radius < inflation_radius`, evita-se a fusão dos halos de inflação no gargalo entre a perna da mesa e a parede norte da `storage_zone` (`~0.78–0.81 m`) e nas 4 portas de `0.90 m`, e preservam-se todos os 9 slots da baia (incluindo `slot_*_right` em `y = 0.45`).
- **`ObstacleLayer` 2D + `inf_is_valid: true`**: substitui `VoxelLayer` (desnecessário para LiDAR planar 2D) e garante limpeza (*raytracing clearing*) mesmo quando raios atingem `inf` em corredores longos `> 8.0 m`.
- **`KeepoutFilter` (`maps/keepout_mask.{yaml,pgm}` em `mode: scale` nos dois costmaps)**: bloqueia apenas na camada de navegação as bases baixas (`z ∈ [0.00, 0.04 m]`, `0.56 × 0.56 m`) das duas mesas `cafe_table` / `cafe_table_0` e o vão de `0.35 m` entre elas na sala sudeste (núcleo letal `x ∈ [6.00, 6.70]`, `y ∈ [-3.51, -1.91]`, com margem simétrica em todas as faces) e aplica **halo pré-inflado** (`inscribed_radius = 0.163 m`, `inflation_radius = 0.35 m`, `cost_scaling_factor = 4.2`), compensando o fato de o `KeepoutFilter` executar após a `InflationLayer` no Nav2. Assim, o `NavfnPlanner` centraliza a rota no corredor oeste livre (`x ≈ 5.50`) sem raspar a borda letal e sem disparar `RegulatedPurePursuitController detected collision ahead!`, preservando `collector_house_map.pgm` intacto para o AMCL.
- **Controlador local `RegulatedPurePursuitController` (RPP) em `3 m × 3 m`**: substitui o DWB por seguimento contínuo com *lookahead* escalado pela velocidade (`lookahead_dist: 0.42 m`, faixa `0.28–0.55 m`, `lookahead_time: 1.5 s`), giro no eixo antes de avançar quando desalinhado (`use_rotate_to_heading: true`, `rotate_to_heading_min_angle: 1.30 rad`, `allow_reversing: false`, `rotate_to_heading_angular_vel: 0.65 rad/s`), desaceleração automática proporcional à curvatura (`regulated_linear_scaling_min_radius: 0.45 m`, `min_speed: 0.10 m/s`) e ao custo inflado (`use_cost_regulated_linear_velocity_scaling: true`, `cost_scaling_dist: 0.30 m`, `inflation_cost_scaling_factor: 5.5`) e verificação de colisão à frente (`use_collision_detection: true`, `max_allowed_time_to_collision_up_to_carrot: 1.0 s`), eliminando travamentos `(0, 0)` em passagens estreitas.

### 2.3. Velocidades/Acelerações Suaves, Recovery e Hand-off para o `approach_controller`
- Como as peças têm `0.05 kg` presas via `libgazebo_ros_vacuum_gripper.so` (`max_distance = 0.10 m`), acelerações bruscas no ODE podem gerar desacoplamento em curvas.
- Limites unificados entre `controller_server` (RPP), `velocity_smoother` e `behavior_server`:
  - `desired_linear_vel = 0.22 m/s` (`max_velocity[0] = 0.22 m/s`, `min_velocity[0] = -0.10 m/s` para *recovery* `BackUp`), `acc_lim_x = 0.45 m/s²`, `decel_lim_x = -0.55 m/s²`
  - `rotate_to_heading_angular_vel = 0.65 rad/s` (`max_velocity[2] = 0.70 rad/s`), `max_angular_accel = 0.90 rad/s²`, `max_decel[2] = -1.10 rad/s²`
- **`progress_checker` (`required_movement_radius: 0.25 m`, `movement_time_allowance: 8.0 s`)**: evita falsos disparos em giros completos de `180°` e mantém resposta rápida de *recovery* se necessário.
- **`velocity_timeout: 0.25 s`**: ao cancelar a meta do Nav2 no hand-off de `PATRULHA -> APROXIMACAO_OBJETO`, casa com `stop_settle_sec: 0.25` do `/mission_controller` e libera `/cmd_vel` rapidamente para o `approach_controller`.

### 2.4. Resumo de Nós e Configurações (`nav2_params.yaml`, `mapper_params_online_async.yaml` e `maps/`)

| Nó / Servidor | Config / Arquivo | Parâmetros Principais e Motivo |
| :--- | :--- | :--- |
| **`slam_toolbox`** | `mapper_params_online_async.yaml` | `CeresSolver` (`SPARSE_NORMAL_CHOLESKY`, `LEVENBERG_MARQUARDT`), `resolution: 0.05 m`, `0.12–8.0 m`, `minimum_travel_distance/heading: 0.20`, `do_loop_closing: true` (`3.5 m`). Gera o mapa `299 × 210` px (`14.95 × 10.50 m`, origem `[-7.5, -5.26]`, `mode: trinary`). |
| **`amcl`** | `nav2_params.yaml` | `DifferentialMotionModel`, `likelihood_field`, `500–2000` partículas, `max_beams: 90`, `update_min_d/a: 0.10`, `transform_tolerance: 1.0 s`, `set_initial_pose: true` em `(-2.0, 0.8, 0.0)`. |
| **`map_server`** | `collector_house_map.yaml` | Publica `/map` estático fiel ao LiDAR (`occupied_thresh: 0.65`, `free_thresh: 0.25`) para AMCL, `global_costmap` e explorador NBV. |
| **`filter_mask_server` + `costmap_filter_info_server`** | `keepout_mask.yaml` (`type: 0`, `mode: scale`) | Publicam `/keepout_filter_mask` e `/costmap_filter_info` (gerenciados por `lifecycle_manager_costmap_filters`) para bloquear as bases baixas das `cafe_table` sem adulterar o mapa do AMCL. |
| **`planner_server`** | `NavfnPlanner` (`10 Hz`) | `use_astar: true`, `tolerance: 0.25 m`, `allow_unknown: true` — rotas globais mais rápidas e diretas que Dijkstra puro nos corredores da casa. |
| **`smoother_server`** | `SimpleSmoother` | `max_its: 1000`, `do_refinement: true` — suaviza quinas da grade de `5 cm` antes do seguimento pelo RPP. |
| **`controller_server`** | `RegulatedPurePursuitController` (`20 Hz`) | `xy_goal_tolerance: 0.15 m`, `yaw_goal_tolerance: 0.20 rad`, `desired_linear_vel: 0.22 m/s`, `lookahead: 0.28–0.55 m` — tolerância folgada para navegação global (precisão milimétrica fica no `/approach_controller`). |
| **`local_costmap` / `global_costmap`** | `ObstacleLayer` + `InflationLayer` + `KeepoutFilter` | Local: janela móvel `3 × 3 m` em `odom` (`5 Hz`, inflação `0.30 m`, fator `5.5`). Global: `map` (`1 Hz`, `StaticLayer`, inflação `0.35 m`, fator `4.2`). Ambos com `raytrace_max_range: 6.5 m`, `obstacle_max_range: 5.5 m`, `inf_is_valid: true`. |
| **`velocity_smoother`** | `nav2_params.yaml` (`20 Hz`) | `OPEN_LOOP`, `scale_velocities: true`, `max_velocity: [0.22, 0.0, 0.70]`, `max_accel: [0.45, 0.0, 0.90]`, `velocity_timeout: 0.25 s` — protege o vácuo contra solavancos e garante hand-off limpo. |
| **`behavior_server`** | `nav2_params.yaml` (`10 Hz`) | Plugins `spin`, `backup`, `drive_on_heading`, `assisted_teleop`, `wait` com `max_rotational_vel: 0.60 rad/s` e `rotational_acc_lim: 0.80 rad/s²` (recuperação suave sem soltar a peça). |
| **`bt_navigator`** | `nav2_params.yaml` | Expõe a action `/navigate_to_pose` consumida pelo `/mission_controller` (`bt_loop_duration: 10 ms`, `default_server_timeout: 20 s`). |

---

## 3. Build e Uso

### 3.1. Compilação
```bash
source /opt/ros/humble/setup.bash
cd ros2_ws   # a partir da raiz do projeto
colcon build --symlink-install --packages-select collector_robot_navigation
source install/setup.bash
```

> **Recomendação de DDS e Composição (`use_composition:=True`)**: o `navigation.launch.py` utiliza `use_composition:=True` por padrão (igual ao `bringup_launch.py` oficial do Nav2), executando os nós da stack em um único `component_container_isolated` (`nav2_container`), o que funciona de forma confiável com o RMW padrão do ROS 2 Humble (`rmw_fastrtps_cpp`). Evite combinar `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` com `ROS_LOCALHOST_ONLY=1` na interface `lo` (sem multicast), pois foram observadas perdas intermitentes de mensagens `BestEffort` em `/scan` recebidas por `amcl` e `local_costmap` dentro do `nav2_container`.

### 3.2. Gerar e Salvar o Mapa com `slam_toolbox` + `map_saver_cli`
Terminal 1 (Simulação):
```bash
ros2 launch collector_robot_sim simulation.launch.py
```
Terminal 2 (SLAM + RViz2):
```bash
ros2 launch collector_robot_navigation slam.launch.py use_sim_time:=true rviz:=true
```
Terminal 3 — opção A (teleoperação manual):
```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```
Terminal 3 — opção B (exploração automática pelos 6 cômodos):
```bash
ros2 run collector_robot_navigation auto_explore_map.py --ros-args -p use_sim_time:=true
```
Terminal 4 (salvar o mapa em `src/collector_robot_navigation/maps/collector_house_map.{yaml,pgm}`):
```bash
./src/collector_robot_navigation/scripts/save_map.sh
# ou diretamente via map_saver_cli dentro da pasta maps/:
# ros2 run nav2_map_server map_saver_cli -f collector_house_map --ros-args -p save_map_timeout:=10.0 -p use_sim_time:=true
```
Se um novo arquivo `.yaml`/`.pgm` foi criado após o build, rode `colcon build --symlink-install --packages-select collector_robot_navigation` para instalá-lo no `share/`.

### 3.3. Navegação Autônoma com Nav2 + AMCL
Terminal 1 (Simulação):
```bash
ros2 launch collector_robot_sim simulation.launch.py
```
Terminal 2 (Nav2 + AMCL + RViz2):
```bash
ros2 launch collector_robot_navigation navigation.launch.py use_sim_time:=true rviz:=true
```
Argumentos suportados em `slam.launch.py` e `navigation.launch.py`: `use_sim_time`, `map`, `params_file`, `rviz` (e, em `navigation.launch.py`, também `use_composition`, `keepout_mask` e `use_keepout_filter`).

### 3.4. Testes Automatizados de Validação
```bash
pytest src/collector_robot_navigation/test/test_navigation_config.py -v
```
