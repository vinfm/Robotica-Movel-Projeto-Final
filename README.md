# Projeto Final — Robótica Móvel (Simulação e Percepção Visual do Robô Coletor)

Pacotes ROS 2 Humble / Gazebo Classic 11 contendo:
- `collector_robot_sim`: modelagem física e visual do **robô móvel diferencial equipado com atuador frontal de sucção** (sem braço robótico) e do **ambiente residencial delimitado com zona de armazenamento e peças coletáveis**.
- `collector_robot_vision`: módulo de **visão computacional (`/vision_node`)** com segmentação HSV (OpenCV), conversão via `cv_bridge`, projeção geométrica 2D → 3D no plano da peça e publicação da pose relativa na árvore TF2 (`part_frame`).

> **Escopo atual**: simulação no Gazebo Classic 11 (`collector_robot_sim`) e módulo de percepção visual (`collector_robot_vision`). Os módulos de SLAM, Nav2 e máquina de estados (`/mission_controller`) serão integrados nas próximas etapas.

---

## 1. Estrutura do Pacote `collector_robot_sim`

```text
src/collector_robot_sim/
├── CMakeLists.txt
├── package.xml
├── launch/
│   ├── display.launch.py          # Inspeção estática URDF/TF no RViz2 (sem Gazebo)
│   └── simulation.launch.py       # Simulação completa no Gazebo Classic 11
├── models/
│   ├── collector_house/           # Casa delimitada baseada no turtlebot3_house
│   ├── storage_zone/              # Baia de armazenamento (1.30 x 1.30 m, vão 1.20 x 1.20 m)
│   ├── collectible_cube_red/      # Cubo vermelho 5x5x5 cm (0.05 kg)
│   ├── collectible_cube_blue/     # Cubo azul 5x5x5 cm (0.05 kg)
│   └── collectible_cylinder_green/# Cilindro verde r=2.5 cm, h=5 cm (0.05 kg)
├── rviz/
│   └── model_inspection.rviz      # Configuração de inspeção do robô, TF, LiDAR e câmera
├── urdf/
│   ├── collector_robot.urdf.xacro # Descrição principal do robô diferencial
│   ├── gazebo_plugins.xacro       # Plugins Gazebo (diff_drive, sensores e vácuo)
│   ├── inertial_macros.xacro      # Macros analíticas de inércia
│   ├── materials.xacro            # Materiais visuais URDF
│   └── vacuum_gripper.xacro       # Suporte frontal e link do atuador de sucção
└── worlds/
    └── collector_house.world      # Mundo Gazebo reunindo casa, baia e 7 peças
```

---

## 2. Arquitetura do Robô e Árvore TF

```text
odom
 └── base_footprint (z = 0.000 m)
      └── base_link (z = 0.015 m)
           ├── wheel_left_link / wheel_right_link (sep. 0.286 m, raio 0.035 m)
           ├── caster_back_left_link / caster_back_right_link (r = 0.012 m)
           ├── imu_link
           ├── base_scan (LiDAR 2D 360° em z_world = 0.155 m)
           ├── camera_link (inclinação +0.50 rad para o solo em z_world = 0.135 m)
           │    └── camera_optical_frame (REP-103)
           └── suction_mount_link (face da ventosa em x_base_link = +0.142 m)
                └── vacuum_gripper_link (x_base_link = +0.165 m, z_world = 0.032 m)
```

- **Dimensões gerais**: largura total `0.308 m` (compatível com todas as portas internas de `0.90 m`), chassi principal `0.270 x 0.240 x 0.075 m` (`2.0 kg`).
- **Câmera RGB (`libgazebo_ros_camera.so`)**: `640 x 480 px`, `FOV = 1.047 rad`, `30 Hz`, alcance `0.05` a `3.0 m`, inclinada `0.50 rad` para o solo.
- **LiDAR 2D (`libgazebo_ros_ray_sensor.so`)**: `360` amostras (`0` a `2π`), alcance `0.12` a `8.0 m`, `10 Hz`, posicionado acima da câmera para leitura 360° desobstruída.
- **Atuador de sucção (`libgazebo_ros_vacuum_gripper.so`)**: associado a `vacuum_gripper_link` (`max_distance = 0.10 m`), com `ground_plane`, `collector_house` e `storage_zone` configurados como `<fixed>`.

---

## 3. Tópicos e Serviços Expostos

| Tipo | Nome | Descrição |
| :--- | :--- | :--- |
| Tópico (Sub) | `/cmd_vel` (`geometry_msgs/msg/Twist`) | Comandos de velocidade linear/angular para o acionamento diferencial |
| Tópico (Pub) | `/odom` (`nav_msgs/msg/Odometry`) | Odometria do robô (também publica TF `odom -> base_footprint`) |
| Tópico (Pub) | `/scan` (`sensor_msgs/msg/LaserScan`) | Leituras 2D do sensor LiDAR |
| Tópico (Pub) | `/imu` (`sensor_msgs/msg/Imu`) | Leituras inerciais da IMU |
| Tópico (Pub) | `/joint_states` (`sensor_msgs/msg/JointState`) | Estados das juntas das rodas |
| Tópico (Pub) | `/camera/image_raw` (`sensor_msgs/msg/Image`) | Fluxo de imagens RGB inclinadas para o solo |
| Tópico (Pub) | `/camera/camera_info` (`sensor_msgs/msg/CameraInfo`) | Parâmetros intrínsecos da câmera |
| Tópico (Pub) | `/vacuum_gripper/grasping` (`std_msgs/msg/Bool`) | Estado atual de acoplamento da sucção |
| Serviço | `/vacuum_gripper/switch` (`std_srvs/srv/SetBool`) | Liga (`true`) ou desliga (`false`) o vácuo |

---

## 4. Mapa do Ambiente, Zona de Armazenamento e Peças

- **Casa (`collector_house`)**: baseada no `turtlebot3_house`, com a abertura externa de `Wall_108` fechada e o modelo externo `Mailbox` removido para manter a arena 100% delimitada; todos os móveis estão configurados com `<static>1</static>`.
- **Zona de Armazenamento (`storage_zone`)**: posicionada em `(-4.35, 0.65, 0.0)` no canto sudoeste da sala central, com entrada voltada para `+X` (`1.20 m` de vão livre interno, paredes de `0.22 m` visíveis ao LiDAR e piso visual neutro sem colisão para não gerar falsos positivos HSV).
- **Spawn padrão do robô**: `(-2.0, 0.8, 0.01)` com `yaw = 0.0` (voltado diretamente para `part_red_1`).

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

## 5. Pacote de Visão Computacional (`collector_robot_vision`)

```text
src/collector_robot_vision/
├── collector_robot_vision/
│   ├── geometry_projection.py  # Raio óptico (K) e interseção com plano Z = 0.025 m
│   ├── part_detector.py        # Segmentação HSV, morfologia, filtros físicos e EMA
│   └── vision_node.py          # Nó ROS 2 /vision_node (cv_bridge + TF2 + debug)
├── config/vision_params.yaml   # Parâmetros HSV, geométricos e de rastreamento
├── launch/vision.launch.py     # Launch do /vision_node (com opção rviz:=true)
├── rviz/vision_inspection.rviz # RViz2 com máscara HSV, debug image e marcador 3D
└── test/test_vision_pipeline.py
```

Principais saídas publicadas por `/vision_node`:
- TF2: `base_footprint -> part_frame` (configurável em `vision_params.yaml`)
- Tópicos: `/vision/part_detected`, `/detected_part/pose` (configurável via `part_pose_topic`), `/vision/part_color`, `/vision/part_marker`, `/vision/debug_image` e `/vision/mask`

---

## 6. Build e Execução

### Compilação
```bash
source /opt/ros/humble/setup.bash
cd "/home/vinicius/Documents/utfpr/Disciplinas/Periodo_8/Robotica Movel/projeto_final"
colcon build --symlink-install
source "install/setup.bash"
```

### Testes unitários da visão computacional
```bash
pytest src/collector_robot_vision/test/test_vision_pipeline.py -v
```

### Inspeção do URDF no RViz2 (sem Gazebo)
```bash
ros2 launch collector_robot_sim display.launch.py
```

### Simulação completa no Gazebo Classic 11 + Visão Computacional
Terminal 1 (simulador):
```bash
ros2 launch collector_robot_sim simulation.launch.py
```
Argumentos opcionais: `gui:=false`, `rviz:=true`, `x_pose:=-2.0`, `y_pose:=0.8`, `yaw:=0.0`.

Terminal 2 (visão computacional e inspeção no RViz2):
```bash
ros2 launch collector_robot_vision vision.launch.py rviz:=true
```

### Teste manual de teleoperação e sucção
1. Em um terminal com o ambiente carregado, movimente o robô até uma peça:
   ```bash
   ros2 run teleop_twist_keyboard teleop_twist_keyboard
   ```
2. Ative a sucção e acompanhe o status:
   ```bash
   ros2 service call /vacuum_gripper/switch std_srvs/srv/SetBool "{data: true}"
   ros2 topic echo /vacuum_gripper/grasping
   ```
3. Para soltar a peça na zona de armazenamento:
   ```bash
   ros2 service call /vacuum_gripper/switch std_srvs/srv/SetBool "{data: false}"
   ```
