# `collector_robot_sim` — Simulação Física, Robô Diferencial e Cenário (Gazebo Classic 11)

Pacote ROS 2 Humble (`ament_cmake`) responsável pelo **modelo URDF/Xacro do robô móvel diferencial com atuador frontal de sucção**, pelos **plugins Gazebo de sensores e atuadores** e pelo **ambiente simulado `collector_house.world`** com a baia de armazenamento (`storage_zone`) e as 7 peças coletáveis.

---

## 1. Estrutura do Pacote

```text
collector_robot_sim/
├── urdf/
│   ├── collector_robot.urdf.xacro   # Estrutura mecânica, juntas, rodas, sensores e frames
│   ├── vacuum_gripper.xacro         # Suporte físico da ventosa e link efetivo de vácuo
│   ├── gazebo_plugins.xacro         # Atritos/contatos e plugins Gazebo (diff_drive, sensores, vácuo)
│   ├── inertial_macros.xacro        # Macros analíticas de inércia (caixa, cilindro, esfera)
│   └── materials.xacro              # Paleta visual RViz2/URDF
├── worlds/
│   └── collector_house.world        # Mundo Gazebo (física ODE, casa, baia e 7 peças)
├── models/
│   ├── collector_house/             # Casa residencial 14,95 x 10,50 m (6 cômodos, portas 0,90 m)
│   ├── storage_zone/                # Baia de depósito (vão 1,20 x 1,20 m, abertura em +X)
│   ├── collectible_cube_red/        # Cubo vermelho (5 x 5 x 5 cm, 0,05 kg)
│   ├── collectible_cube_blue/       # Cubo azul (5 x 5 x 5 cm, 0,05 kg)
│   └── collectible_cylinder_green/  # Cilindro verde (r = 2,5 cm, h = 5 cm, 0,05 kg)
├── launch/
│   ├── simulation.launch.py         # Gazebo + robot_state_publisher + spawn + RViz2 opcional
│   └── display.launch.py            # Inspeção estática do URDF/TF no RViz2 (sem Gazebo)
└── rviz/
    └── model_inspection.rviz        # Configuração do RViz2 para validação visual do modelo
```

---

## 2. Modelagem do Robô Diferencial (`urdf/`)

### 2.1. Geometria, Massas e Árvore TF2

O referencial `base_footprint` situa-se no plano do solo (`z = 0.000 m`), no ponto médio do eixo das rodas motrizes (`x = 0.000 m`). A largura total entre bordas externas das rodas é **`0.308 m`**, garantindo folga segura para cruzar portas internas de `0.90 m` e o vão interno de `1.20 m` da `storage_zone`.

```text
odom (publicado por collector_diff_drive)
 └── base_footprint (z = 0.000 m)
      └── base_link (z = 0.015 m)
           ├── wheel_left_link / wheel_right_link (y = ±0.143 m, r = 0.035 m)
           ├── caster_back_left_link / caster_back_right_link (x = -0.155 m, y = ±0.075 m, r = 0.012 m)
           ├── imu_link (x = -0.045 m, z_world = 0.065 m)
           ├── base_scan (x = -0.045 m, z_world = 0.155 m)
           ├── camera_link (x = +0.065 m, z_world = 0.135 m, pitch = +0.50 rad)
           │    └── camera_optical_frame (rotação REP-103: +Z frente, +X direita, +Y baixo)
           └── suction_mount_link (face da ventosa em x_base_link = +0.142 m, z_world = 0.032 m)
                └── vacuum_gripper_link (x_base_link = +0.165 m, z_world = 0.032 m)
```

| Componente | Dimensões / Geometria | Massa | Posição em `base_footprint` | Parâmetros de Contato (ODE) |
| :--- | :--- | :---: | :--- | :--- |
| **`base_link`** (chassi) | Caixa `0.270 × 0.240 × 0.075 m` (colisão `z = 0.087 m`, `x ∈ [-0.180, +0.090]`) | `2.00 kg` | `(-0.045, 0.000, 0.0525)` | Material `Gazebo/DarkGrey` |
| **Rodas motrizes** (×2) | Cilindro `r = 0.035 m`, `L = 0.022 m` (separação `0.286 m`) | `0.05 kg` cada | `(0.000, ±0.143, 0.035)` | `mu1 = mu2 = 1.5`, `kp = 1e5`, `kd = 1.0`, `minDepth = 0.001`, `maxVel = 0.1` |
| **Rodízios traseiros** (×2) | Esfera `r = 0.012 m` (junta fixa) | `0.02 kg` cada | `(-0.155, ±0.075, 0.012)` | `mu1 = mu2 = 0.01` (deslizamento sem arrasto em giros no eixo) |
| **`imu_link`** | Caixa `0.02 × 0.02 × 0.01 m` | `0.01 kg` | `(-0.045, 0.000, 0.065)` | Interno ao chassi |
| **`base_scan`** (LiDAR) | Cilindro `r = 0.042 m`, `h = 0.034 m` sobre pedestal | `0.12 kg` | `(-0.045, 0.000, 0.155)` | Sem obstrução estrutural em `360°` |
| **`camera_link`** (RGB) | Caixa `0.024 × 0.040 × 0.024 m`, `pitch = +0.50 rad` | `0.035 kg` | `(+0.065, 0.000, 0.135)` | Inclinada para o solo à frente |
| **`suction_mount_link`** | Flange + tubo + ventosa (`x_base_link ∈ [+0.090, +0.142]`) | `0.05 kg` | `(+0.090..+0.142, 0.000, 0.032)` | Colisão restrita a `x <= +0.142 m` |
| **`vacuum_gripper_link`** | Disco visual ciano `r = 0.014 m`, `L = 0.004 m` (sem colisão) | `0.01 kg` | `(+0.165, 0.000, 0.032)` | Sem `<collision>` (ponto efetivo de sucção) |

### 2.2. Decisões Críticas de Projeto no URDF/Xacro

1. **Desacoplamento vertical entre LiDAR, peças e paredes:**
   - O LiDAR (`base_scan`) está a **`z_world = 0.155 m`**, bem acima das peças coletáveis (`h = 0.05 m`) e abaixo do topo das paredes da `storage_zone` (`h = 0.22 m`) e das paredes da casa (`h = 2.50 m`).
   - **Consequência direta:** as peças no piso **não poluem o mapa SLAM**, não viram obstáculos no Nav2 e não disparam falsamente o escudo de colisão do `/approach_controller`, além de viabilizar o filtro geométrico Câmera + LiDAR no `/vision_node` (qualquer projeção visual em paredes/móveis cai atrás ou sobre o raio do `/scan`).
2. **Câmera inclinada `+0.50 rad` com frame óptico REP-103:**
   - Permite enxergar peças no piso desde a região próxima à ventosa até `~2.5 m` à frente, com a convenção `camera_optical_frame` (`+Z` para frente, `+X` direita, `+Y` baixo) necessária para projeção pinhole direta via `camera_info`.
3. **Atuador de sucção a vácuo sem braço robótico (`vacuum_gripper.xacro`):**
   - **Por que vácuo em vez de garra paralela?** No solver ODE do Gazebo Classic 11, garras rígidas sobre objetos leves (`0.05 kg`) sofrem com instabilidade numérica de contato, escorregamento e arremesso da peça. O plugin `libgazebo_ros_vacuum_gripper.so` cria acoplamento estável dentro do raio `max_distance = 0.10 m`.
   - **Separação entre colisão e ponto de sucção:** a colisão física termina em `x = +0.142 m` (`suction_mount_link`), enquanto `vacuum_gripper_link` fica `2.3 cm` à frente (`x = +0.165 m`) sem `<collision>`, permitindo que o controlador fino pare no *standoff* `x_target = 0.183 m` sem jamais colidir com a peça (`x <= 0.167 m`).
   - **`preserveFixedJoint` e `disableFixedJointLumping`:** habilitados em `suction_mount_joint` e `vacuum_gripper_joint`. Sem essas duas tags, o parser URDF→SDF do Gazebo funde elos ligados por juntas fixas em `base_link`, fazendo o plugin de vácuo falhar ao procurar o link `vacuum_gripper_link` na simulação.
4. **Rodízios traseiros de baixo atrito (`mu = 0.01`) vs rodas de alta aderência (`mu = 1.5`):**
   - Reduz escorregamento nas rodas motrizes durante acelerações e permite rotações no próprio eixo (`ALIGN` e `rotate_to_heading`) sem resistência lateral dos apoios traseiros.

---

## 3. Plugins Gazebo (`urdf/gazebo_plugins.xacro`)

| Plugin Gazebo | Biblioteca | Taxa | Interfaces ROS 2 | Parâmetros Principais |
| :--- | :--- | :---: | :--- | :--- |
| **`collector_diff_drive`** | `libgazebo_ros_diff_drive.so` | `30 Hz` | Sub `/cmd_vel` · Pub `/odom` · TF `odom -> base_footprint` | `wheel_separation = 0.286`, `wheel_diameter = 0.070`, `max_wheel_torque = 20`, `max_wheel_acceleration = 1.0`, `publish_wheel_tf = false` |
| **`collector_joint_state`** | `libgazebo_ros_joint_state_publisher.so` | `30 Hz` | Pub `/joint_states` | Juntas `wheel_left_joint` e `wheel_right_joint` (alimenta o `robot_state_publisher`) |
| **`collector_laserscan`** | `libgazebo_ros_ray_sensor.so` | `10 Hz` | Pub `/scan` (`base_scan`) | `360` amostras (`0..2π`), alcance `0.12–8.0 m`, res. `0.015 m`, ruído gaussiano `σ = 0.01 m` |
| **`collector_imu_plugin`** | `libgazebo_ros_imu_sensor.so` | `100 Hz` | Pub `/imu` (`imu_link`) | Ruído gaussiano `2e-4` (vel. angular) e `1.7e-2` (acel. linear) |
| **`camera_driver`** | `libgazebo_ros_camera.so` | `30 Hz` | Pub `/camera/image_raw`, `/camera/camera_info` (`camera_optical_frame`) | `640 × 480 px`, `R8G8B8`, `HFOV = 1.047 rad` (`60°`), clip `0.05–3.0 m` |
| **`vacuum_gripper`** | `libgazebo_ros_vacuum_gripper.so` | passo ODE | Srv `/vacuum_gripper/switch` · Pub `/vacuum_gripper/grasping` | `link_name = vacuum_gripper_link`, `max_distance = 0.10 m`, `<fixed>`: `ground_plane`, `collector_house`, `storage_zone` |

> **Por que `<fixed>` inclui `ground_plane`, `collector_house` e `storage_zone`?** Impede que o plugin de vácuo tente acoplar o piso, paredes ou a própria baia caso o serviço seja acionado próximo a estruturas estáticas.

---

## 4. Mundo Simulado, Física ODE e Modelos (`worlds/` e `models/`)

### 4.1. Configuração Física (`collector_house.world`)

- **Motor ODE:** `max_step_size = 0.001 s` (`1000 Hz`), `real_time_factor = 1`, solver `quick` com `150` iterações, `sor = 1.4`, `use_dynamic_moi_rescaling = 1`, `cfm = 1e-5`, `erp = 0.2`, `contact_surface_layer = 0.01 m`.
  - *Motivo:* passo de `1 ms` e `150` iterações estabilizam o contato das peças leves (`0.05 kg`) com o piso e evitam vibrações/explosões de junta durante o acoplamento a vácuo.
- **Cena sem sombras (`<shadows>false</shadows>`):** reduz o custo de renderização da câmera (`30 Hz`) no `gzserver` e evita variações extremas de brilho (`V` no HSV) projetadas por paredes sobre as peças no piso.

### 4.2. Arena `collector_house` e Particularidades do Cenário

- Planta residencial delimitada de **`14.95 × 10.50 m`** (baseada em `turtlebot3_house`), dividida em **6 cômodos** conectados por portas internas de **`0.90 m`**.
- **Desafios propositais / naturais do modelo que influenciaram os demais pacotes:**
  - **Paredes `Gazebo/Bricks`:** textura avermelhada que motivou a recalibração HSV e a fusão Câmera + LiDAR em `collector_robot_vision`.
  - **Lixeiras `first_2015_trash_can`:** coloração verde-escura (`V ≈ 23–49`) que motivou o piso de valor `V >= 75` na classe `green`.
  - **Mesas `cafe_table` e `cafe_table_0` (sala sudeste):** possuem bases quadradas baixas (`z <= 0.04 m`, `0.56 × 0.56 m`) invisíveis ao plano do LiDAR (`z = 0.155 m`), o que motivou a máscara `KeepoutFilter` em `collector_robot_navigation`.

### 4.3. Zona de Armazenamento (`storage_zone`)

- Posicionada em **`(-4.35, 0.65, 0.000)`** no canto sudoeste da sala central, com **abertura voltada para `+X`** e **vão interno livre de `1.20 × 1.20 m`**.
- **Piso visual neutro sem `<collision>`:** cor cinza-claro (`RGB 0.85, 0.85, 0.88`) com bordas escuras e cruz central discreta; sem colisão para não gerar degrau nas rodas nem interferir na física das peças depositadas, e neutro para nunca ativar a segmentação HSV.
- **Paredes perimetrais de `0.22 m` de altura** (`back_wall`, `left_wall`, `right_wall`, espessura `0.05 m`) + **postes frontais de `0.50 m`**: suficientemente altas para serem mapeadas fielmente pelo LiDAR (`z = 0.155 m`) tanto no SLAM quanto no `local_costmap`.

### 4.4. Peças Coletáveis (`collectible_*`)

Todas as peças são corpos dinâmicos (`<static>0</static>`) de massa **`m = 0.05 kg`**, altura **`h = 0.05 m`** (centro em `z = 0.025 m`), atrito **`mu = mu2 = 0.8`**, **restituição nula** (`restitution_coefficient = 0.0`, `threshold = 1e6`) e contato amortecido (`kp = 1e5`, `kd = 10.0`, `max_vel = 0.01`, `min_depth = 0.001`) para não quicarem ao contato ou à soltura na baia:

| Modelo SDF | Geometria | Inércia (`kg·m²`) | Cor RGB (SDF) |
| :--- | :--- | :--- | :--- |
| `collectible_cube_red` | Cubo `0.05 × 0.05 × 0.05 m` | `Ixx = Iyy = Izz = 2.0833e-5` | `(0.95, 0.05, 0.05)` |
| `collectible_cube_blue` | Cubo `0.05 × 0.05 × 0.05 m` | `Ixx = Iyy = Izz = 2.0833e-5` | `(0.05, 0.15, 0.95)` |
| `collectible_cylinder_green` | Cilindro `r = 0.025 m`, `h = 0.05 m` | `Ixx = Iyy = 1.8229e-5`, `Izz = 1.5625e-5` | `(0.05, 0.85, 0.12)` |

**Posições iniciais no `collector_house.world`** (spawn padrão do robô em `(-2.0, 0.8, 0.01)`, `yaw = 0.0` olhando para `part_red_1`):

| Entidade | Modelo | Pose `(x, y, z)` | Cômodo |
| :--- | :--- | :--- | :--- |
| `part_red_1` | `collectible_cube_red` | `(-1.10, 0.80, 0.025)` | Sala central (à frente do spawn) |
| `part_blue_1` | `collectible_cube_blue` | `(-1.20, 3.80, 0.025)` | Sala central norte |
| `part_green_1` | `collectible_cylinder_green` | `(-6.30, 3.20, 0.025)` | Sala noroeste |
| `part_red_2` | `collectible_cube_red` | `(-6.50, -1.80, 0.025)` | Sala sudoeste |
| `part_blue_2` | `collectible_cube_blue` | `(3.60, 1.20, 0.025)` | Sala nordeste |
| `part_green_2` | `collectible_cylinder_green` | `(1.10, 3.20, 0.025)` | Sala norte-central |
| `part_red_3` | `collectible_cube_red` | `(6.20, -4.30, 0.025)` | Sala sudeste |

---

## 5. Launch Files e Nós Iniciados

- **`launch/simulation.launch.py`**:
  - Exporta `GAZEBO_MODEL_PATH` apontando para `models/` antes de iniciar o simulador.
  - Expande `collector_robot.urdf.xacro` diretamente em Python (`xacro.process_file(...).toxml()`), evitando falhas de *shell quoting* causadas por espaços no caminho do workspace (`Robotica Movel`).
  - Inicia `gzserver` (com `collector_house.world`), `gzclient` (condicional a `gui`), `robot_state_publisher`, `spawn_entity.py` (`spawn_collector_robot`) e `rviz2` (condicional a `rviz`).
  - **Argumentos:** `use_sim_time:=true`, `gui:=true`, `rviz:=false`, `x_pose:=-2.0`, `y_pose:=0.8`, `z_pose:=0.01`, `yaw:=0.0`.
- **`launch/display.launch.py`**:
  - Inicia `robot_state_publisher` (`use_sim_time:=false`), `joint_state_publisher_gui` e `rviz2` com `rviz/model_inspection.rviz` para inspecionar geometria, colisões e frames TF sem abrir o Gazebo.

---

## 6. Build e Uso Isolado

```bash
source /opt/ros/humble/setup.bash
cd ros2_ws   # a partir da raiz do projeto
colcon build --symlink-install --packages-select collector_robot_sim
source install/setup.bash

# 1) Inspeção estática do URDF/TF no RViz2 (sem Gazebo)
ros2 launch collector_robot_sim display.launch.py

# 2) Simulação completa no Gazebo Classic 11 (opcional: rviz:=true, gui:=false)
ros2 launch collector_robot_sim simulation.launch.py rviz:=true

# 3) Teleoperação e teste manual do atuador de sucção (em outros terminais)
ros2 run teleop_twist_keyboard teleop_twist_keyboard
ros2 service call /vacuum_gripper/switch std_srvs/srv/SetBool "{data: true}"
ros2 topic echo /vacuum_gripper/grasping
ros2 service call /vacuum_gripper/switch std_srvs/srv/SetBool "{data: false}"
```
