# `collector_robot_control` — Controle Fino de Posicionamento e Sucção

Pacote ROS 2 Humble (`ament_python`) responsável exclusivamente pelo **controle de posicionamento fino em malha fechada $(x, y, \theta)$** e pelo **acionamento/confirmação da sucção** do robô diferencial `collector_robot_sim`.

O módulo é desacoplado da percepção visual (`/vision_node`, mantido em separado) e do planejador global (`Nav2` / `/mission_controller`).

---

## 1. Fundamentação Geométrica e Motivos de Projeto

A partir do modelo em `src/collector_robot_sim/urdf/`:
- **`base_footprint` ($z = 0$)** fica no centro do eixo das rodas (`wheel_separation = 0.286 m`, `wheel_radius = 0.035 m`).
- **Face física da ventosa (`suction_mount_link`)** termina em `x = +0.142 m`. Como cubos e cilindros têm meia-largura/raio de `0.025 m`, ocorre colisão rígida se o centro da peça chegar a `x_p <= 0.167 m`.
- **Ponto efetivo do vácuo (`vacuum_gripper_link`)** fica em `x = +0.165 m, y = 0.0, z = 0.032 m` (sem colisão, `max_distance = 0.10 m`).
- **Standoff escolhido (`x_target = 0.183 m`)**:
  - Garante `1,6 cm` de folga física antes do contato com a ventosa (não empurra nem arremessa a peça de `0,05 kg`).
  - Resulta em distância 3D nominal de `1,9 cm` (e máxima de `<= 2,9 cm` dentro das tolerâncias `±0,8 cm` em `x` e `±1,0 cm` em `y`) até `vacuum_gripper_link`, atendendo à métrica `<= 3 cm` da especificação e bem dentro de `max_distance = 0.10 m`.
- **Trava odométrica anti-oclusão (`FINAL_LOCKED_APPROACH`)**:
  - A câmera inclinada (`pitch = 0.50 rad`) enxerga o disco visual turquesa do `vacuum_gripper_link` na região `v ∈ [363, 445] px`.
  - Abaixo de `x_p ≈ 0.245 m` (cubo/cilindro alinhado) a `0.255 m` (cubo rotacionado a `45°`), a ventosa começa a ocluir a base da peça, puxando o centróide visual para cima (fazendo a peça parecer mais longe).
  - Por isso, `vision_node` usa EMA leve em `base_footprint` (`ema_alpha = 0.85`, evitando atraso de fase em movimento/giro), enquanto o controlador filtra a pose da peça no frame fixo `odom` (`ema_alpha = 0.35`, rejeição de saltos) enquanto `x_p >= lock_distance_x (0.260 m)` e **trava a pose em `odom`** para os últimos `~7,7 cm` finais até `x_target = 0.183 m` (`x_tolerance = 0.006 m`).

---

## 2. Cinemática e Sub-FSM de Aproximação

### Cinemática Diferencial e Ponto Deslocado
O robô é não-holonômico e recebe `(v, ω)` em `/cmd_vel`, convertidos pelo `libgazebo_ros_diff_drive.so` em:
$$\omega_L = \frac{2v - \omega L}{2r}, \qquad \omega_R = \frac{2v + \omega L}{2r}$$
Para o efetuador deslocado em $+d = 0.165\text{ m}$ no eixo $+X$ de `base_footprint`, a cinemática inversa do ponto é $(v, \omega) = (v_{x,\text{tip}}, v_{y,\text{tip}} / d)$.

### Fluxo da Máquina de Estados (`approach_controller`)
`IDLE` → `WAITING_TARGET` → `ALIGN` ↔ `APPROACH` → `FINAL_LOCKED_APPROACH` → `SETTLE` → `CATCH` → `SUCCEEDED` (ou `BACKOFF` / `FAILED`)

1. **`ALIGN`**: gira no lugar ($v = 0$) com histerese (`align_enter_rad = 0.14 rad` / `align_exit_rad = 0.05 rad`) para evitar perder a peça nas bordas do FOV de `60°` antes de avançar.
2. **`APPROACH`**: controla $v = k_p e_x \cos(\alpha)$ com perfil escalonado (`0.14 → 0.05 m/s`), limite cinemático de frenagem $\sqrt{2 a_{\max} e_x}$ e limitador de aceleração (*slew-rate*), mantendo $\omega = k_\omega \alpha$.
3. **`BACKOFF`**: se o robô se aproximar demais (`x < 0.24 m`) com desalinhamento lateral (`|y| > 0.030 m`) ou falhar a sucção, recua `0.14 m` em linha reta para realinhar sem varrer a ventosa na peça.
4. **`FINAL_LOCKED_APPROACH`**: fecha os últimos centímetros até `x_target = 0.183 m` com `v <= 0.04 m/s` sobre a pose travada em `odom`.
5. **`SETTLE` + `CATCH`**: zera velocidades e confirma repouso pela odometria (`0.30 s`) antes de chamar `/vacuum_gripper/switch` (`SetBool(true)`), aguardando confirmação contínua (`0.25 s`) em `/vacuum_gripper/grasping`.
6. **Hand-off limpo para o Nav2**: em `IDLE` e após emitir a parada ao entrar em `SUCCEEDED`/`FAILED`, o nó **para de publicar em `/cmd_vel`**.

### Escudo Reativo de Colisão via LiDAR 2D (`/scan`)
- Como o sensor `base_scan` está em `z = 0.155 m` (acima das peças de `0.05 m` de altura), o `/scan` ignora as peças coletáveis e enxerga apenas obstáculos reais (paredes, móveis, lixeiras).
- O nó assina `scan_topic` (`"/scan"`), projeta os raios válidos para `base_footprint` via TF2 e monitora o corredor `|y_bf| <= safety_corridor_half_width_m` (`0.175 m`):
  - **Proteção frontal (`front_obstacle_stop_x_bf: 0.25 m`)**: se houver obstáculo à frente durante avanço em `APPROACH`/`FINAL_LOCKED_APPROACH`, zera `v` imediatamente e aciona `BACKOFF` seguro (`reason="front_obstacle_detected"`). Ao atingir `max_front_obstacle_retries` (`1`), executa o recuo final para longe da parede antes de encerrar em `FAILED`, devolvendo o robô ao Nav2 fora da célula letal frontal (`0.22 m`) do `local_costmap`.
  - **Proteção traseira (`rear_obstacle_stop_dist_bf: 0.24 m`)**: interrompe a ré em `BACKOFF` (ou bloqueia `v < 0`) se houver obstáculo atrás do chassi (`-0.180 m`).
  - Se `enable_scan_safety: false` ou o `/scan` expirar (`scan_timeout_sec: 1.0 s`), o escudo assume `None` (fallback seguro).

---

## 3. Contrato de Interface ROS 2 (Integração)

### Entrada de Percepção (do `/vision_node`)
O `approach_controller` aceita `input_mode = "auto"` (tenta TF2 primeiro e usa o tópico como fallback):
- **Via TF2 (preferencial)**: publicar o frame `part_frame` (ex.: `camera_link -> part_frame` ou `base_footprint -> part_frame`) com o **timestamp da imagem** no cabeçalho, contendo a posição estimada do centro da peça (`z ≈ 0.025 m`).
- **Via tópico (`PoseStamped`)**: publicar `geometry_msgs/msg/PoseStamped` em `/detected_part/pose` com `header.frame_id` válido na árvore TF2 e timestamp da captura.

### Orquestração pela FSM Global (`/mission_controller`)
1. Ao detectar peça válida durante `PATRULHA`, cancelar a meta ativa do `Nav2` e aguardar parada.
2. Chamar o serviço **`/approach_controller/set_enabled`** (`std_srvs/srv/SetBool`, `data: true`).
3. Monitorar **`/approach_controller/state`** (`std_msgs/msg/String`):
   - `SUCCEEDED`: peça acoplada com sucesso; iniciar retorno `TRANSPORTE` via `Nav2` (e opcionalmente chamar `set_enabled(false)` — **não desliga o vácuo**).
   - `FAILED`: tratar falha de aproximação/captura e retomar `PATRULHA`.
4. Na zona de armazenamento (`ARMAZENAMENTO`), chamar `/vacuum_gripper/switch` (`data: false`) ou o atalho **`/approach_controller/release`** (`std_srvs/srv/Trigger`).

### Tópicos de Diagnóstico
- `/approach_controller/debug_error` (`geometry_msgs/msg/Vector3Stamped`): `(e_x, e_y, alpha)`.
- `/approach_controller/debug_markers` (`visualization_msgs/msg/MarkerArray`): standoff alvo, zona de `3 cm` e pose travada em `odom` para inspeção no RViz2.

---

## 4. Compilação e Testes

### Testes Unitários e Simulação em Malha Fechada (sem Gazebo)
```bash
PYTHONPATH="src/collector_robot_control" python3 -m pytest src/collector_robot_control/test -v
```

### Build ROS 2 Humble
```bash
source /opt/ros/humble/setup.bash
cd "/home/vinicius/Documents/utfpr/Disciplinas/Periodo_8/Robotica Movel/projeto_final"
colcon build --symlink-install --packages-select collector_robot_sim collector_robot_vision collector_robot_control
source install/setup.bash
```

### Execução Integrada Real (Visão + Controle, sem Mock)
**Terminal 1 (Simulação Gazebo 11):**
- Cenário padrão (`part_red_1` alinhada à frente do spawn):
  ```bash
  ros2 launch collector_robot_sim simulation.launch.py
  ```
- Cenário com desalinhamento lateral/angular:
  ```bash
  ros2 launch collector_robot_sim simulation.launch.py x_pose:=-2.0 y_pose:=0.65 yaw:=-0.15
  ```
- Cenário de aproximação curta (testando `BACKOFF`):
  ```bash
  ros2 launch collector_robot_sim simulation.launch.py x_pose:=-1.31 y_pose:=0.75 yaw:=0.0
  ```

**Terminal 2 (Percepção Visual `/vision_node` + Controlador `approach_controller`):**
```bash
ros2 launch collector_robot_control vision_approach.launch.py rviz:=true
```
(Inicia automaticamente com `auto_start:=true`, `input_mode:=auto`, `use_sim_time:=true` e `target_frame:=part_frame`; para inspeção sem RViz, use `rviz:=false`).

Monitoramento em tempo real:
```bash
ros2 topic echo /vision/part_detected
ros2 topic echo /detected_part/pose
ros2 topic echo /approach_controller/state
ros2 topic echo /vacuum_gripper/grasping
```
Para testar soltura na zona de armazenamento após `SUCCEEDED`:
```bash
ros2 service call /approach_controller/release std_srvs/srv/Trigger "{}"
```

### Cenários de Teste Isolado no Gazebo Classic 11 (com `mock_part_tf_publisher`)
**Terminal 1 (Simulação Gazebo + RViz2):**
- Cenário 1 (alinhado com `part_red_1` em `(-1.10, 0.80)`):
  ```bash
  ros2 launch collector_robot_sim simulation.launch.py rviz:=true
  ```
- Cenário 2 (desalinhamento lateral e angular):
  ```bash
  ros2 launch collector_robot_sim simulation.launch.py rviz:=true x_pose:=-2.0 y_pose:=0.65 yaw:=-0.15
  ```
- Cenário 3 (aproximação muito curta para testar `BACKOFF`):
  ```bash
  ros2 launch collector_robot_sim simulation.launch.py rviz:=true x_pose:=-1.31 y_pose:=0.75 yaw:=0.0
  ```

**Terminal 2 (Controlador + Mock de TF da Peça):**
- Padrão (testando `part_red_1`):
  ```bash
  ros2 launch collector_robot_control test_approach_mock.launch.py
  ```
- Cenário 4 (injetando oclusão artificial para validar a trava em `odom`):
  ```bash
  ros2 launch collector_robot_control test_approach_mock.launch.py simulate_occlusion:=true
  ```

Para acompanhar em tempo real:
```bash
ros2 topic echo /approach_controller/state
ros2 topic echo /vacuum_gripper/grasping
```
