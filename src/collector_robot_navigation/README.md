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
  - `maps/collector_house_map.yaml` e `maps/collector_house_map.pgm`
  - `config/mapper_params_online_async.yaml`
  - `config/nav2_params.yaml`
  - `launch/slam.launch.py` e `launch/navigation.launch.py` (argumentos `use_sim_time`, `map`, `params_file`, `rviz`)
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

Polígono configurado nos dois costmaps (com `footprint_padding: 0.01 m`):
```yaml
footprint: "[[0.220, 0.075], [0.105, 0.170], [-0.195, 0.170], [-0.195, -0.170], [0.105, -0.170], [0.220, -0.075]]"
```
- **Por que hexágono afilado à frente em vez de `robot_radius` circular?**
  - Um círculo cobrindo `+0.22 m` teria diâmetro mínimo de `0.44 m + padding` e desperdiçaria espaço lateral nas portas de `0.90 m`, além de penalizar manobras próximas à entrada.
  - O polígono mantém largura de `0.34 m` (`0.36 m` com padding) no corpo e reduz para `0.15 m` (`0.17 m` com padding) na ponta do efetuador/peça (`x = +0.220 m`), garantindo `inscribed_radius = 0.180 m` e `circumscribed_radius = 0.269 m`.
  - Com `inflation_radius = 0.40 m` (local) / `0.44 m` (global) e `cost_scaling_factor = 3.0 / 2.8`, o planejador global abre as curvas longe das quinas (como `Wall_99`), mantém um vale central navegável nas portas de `0.90 m` e preserva todos os 9 slots da `storage_zone` (`1.20 m` em `(-4.35, 0.65)`, incluindo `slot_*_right` em `y = 0.45`).
- **`ObstacleLayer` 2D + `inf_is_valid: true`**: substitui `VoxelLayer` (desnecessário para LiDAR planar 2D) e garante limpeza (*raytracing clearing*) mesmo quando raios atingem `inf` em corredores longos `> 8.0 m`.
- **Crítico `ObstacleFootprint` (`scale: 0.12`) + `PathAlign/GoalAlign` (`forward_point_distance: 0.30 m`, `GoalAlign.scale: 8.0`, `GoalDist.scale: 24.0`) + `PreferForward` (`scale: 4.0`) + `Oscillation` (`oscillation_reset_time: 1.5 s`) no DWB (`sim_time: 2.8 s`, `angular_granularity: 0.05 rad`)**: avalia o polígono assimétrico rotacionado com repulsão real nas quinas (após multiplicação pela resolução `0.05 m`), permite que o *rollout* angular a `0.70 rad/s` atinja `~112° > 90°` para vencer a barreira L1 (Manhattan) de `PathAlign/GoalAlign` em giros de `180°` sem quantização em células idênticas, evita que `GoalAlign` puxe contra paredes em baias em U (`storage_zone`) mantendo penetração até o fundo da baia, permite ré suave (`min_vel_x = -0.06 m/s`) apenas perto de obstáculos (penalizada em campo aberto pelo `PreferForward` com `theta_scale = 0.0`) e desarma eventual travamento de oscilação em `1.5 s`.
- **Janela rolante `local_costmap` `3 m × 3 m` (`dist_threshold = 1.50 m`) + `shorten_transformed_plan: True` (`forward_prune_distance: 0.90 m`, `prune_distance: 1.0 m`)**: limita o horizonte do plano local acima do *rollout* linear máximo (`max_vel_x · sim_time ≈ 0.62 m`), mantendo `GoalDist` e `GoalAlign` apontando exatamente para a abertura `+X` na saída da `storage_zone` sem *wrap-around* atrás da parede de fundo rumo à sala noroeste nem atalhos sobre a quina `Wall_99` e portas de `0.90 m`.

### 2.3. Velocidades/Acelerações Suaves, Recovery e Hand-off para o `approach_controller`
- Como as peças têm `0.05 kg` presas via `libgazebo_ros_vacuum_gripper.so` (`max_distance = 0.10 m`), acelerações bruscas no ODE podem gerar desacoplamento em curvas.
- Limites unificados em `controller_server` (DWB), `velocity_smoother` e `behavior_server`:
  - `max_vel_x = 0.22 m/s`, `min_vel_x = -0.06 m/s` (`-0.10 m/s` no smoother), `acc_lim_x = 0.45 m/s²`, `decel_lim_x = -0.55 m/s²`
  - `max_vel_theta = 0.70 rad/s`, `acc_lim_theta = 0.90 rad/s²`, `decel_lim_theta = -1.10 rad/s²`
- **`progress_checker` (`required_movement_radius: 0.25 m`, `movement_time_allowance: 8.0 s`)**: evita falsos disparos em giros completos de `180°` (~`6.6 s` no pior caso) e reduz o tempo de espera antes do *recovery* `BackUp`.
- **`velocity_timeout: 0.25 s`**: ao cancelar a meta do Nav2 no hand-off de `PATRULHA -> APROXIMACAO_OBJETO`, casa com `stop_settle_sec: 0.25` do `/mission_controller` e libera `/cmd_vel` rapidamente para o `approach_controller`.

---

## 3. Build e Uso

### 3.1. Compilação
```bash
source /opt/ros/humble/setup.bash
cd "/home/vinicius/Documents/utfpr/Disciplinas/Periodo_8/Robotica Movel/projeto_final"
colcon build --symlink-install --packages-select collector_robot_navigation
source "install/setup.bash"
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
Argumentos suportados em `slam.launch.py` e `navigation.launch.py`: `use_sim_time`, `map`, `params_file`, `rviz`.

### 3.4. Testes Automatizados de Validação
```bash
pytest src/collector_robot_navigation/test/test_navigation_config.py -v
```
