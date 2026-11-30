# `collector_robot_vision` — Percepcao Visual (OpenCV + TF2)

Pacote ROS 2 Humble responsavel pela deteccao de pecas coletaveis no solo e publicacao da pose relativa 3D em tempo real para o robo coletor diferencial.

## Pipeline do `/vision_node`

1. Recebe `/camera/image_raw` (`sensor_msgs/msg/Image`) e `/camera/camera_info` (`sensor_msgs/msg/CameraInfo`) com QoS `RELIABLE` (`KEEP_LAST(1)`, configuravel via `image_qos_reliability` e `image_qos_depth`), `/scan` (`sensor_msgs/msg/LaserScan`, `BEST_EFFORT`) para fusao anti-falso-positivo e `/vacuum_gripper/grasping` (`std_msgs/msg/Bool`). A entrada decimada para `process_rate_hz` (padrao `15.0 Hz`) mantem baixa latencia e CPU livre sob carga de Nav2/AMCL, e um watchdog em relogio monotonico (`frame_watchdog_timeout_sec = 3.0 s`) sinaliza se a recepcao de frames parar.
2. Converte a imagem para `bgr8` via `cv_bridge`, aplica `GaussianBlur` leve e converte para HSV (`BGR2HSV`).
3. Segmenta as cores primarias das pecas (`red`, `green`, `blue`) usando faixas HSV recalibradas contra `Gazebo/Bricks` e `first_2015_trash_can` sob iluminacao/sombra do `collector_robot_sim`.
4. Limpa ruido e furos com operacoes morfologicas (`MORPH_OPEN` + `MORPH_CLOSE`), extrai contornos externos e filtra por area, solidez (`area / hull_area`) e razao de aspecto.
5. Calcula o centroide `(u, v)` por momentos de imagem (`cv2.moments`).
6. Interseta o raio optico normalizado (via matriz intrinseca $K$ e transformada `base_footprint <- camera_optical_frame`) com o plano horizontal $Z = 0{,}025\text{ m}$ (altura media das pecas de $5\text{ cm}$), evitando vies sistematico de distancia.
7. Valida a consistencia de tamanho fisico aparente (`<= 0.110 m`, rejeitando *speckles* e objetos grandes ao fundo) e aplica filtro geometrico por fusao Camera + LiDAR (`/scan`), descartando candidatos projetados sobre ou atras de paredes/moveis/lixeiras (`r_cand >= r_lidar - 0.06 m`).
8. Seleciona o candidato mais proximo de `vacuum_gripper_link` (`x = 0.165 m`), aplica confirmacao temporal (`3` frames), histerese de alvo, suavizacao EMA leve (`ema_alpha = 0.85` em `base_footprint` para minimizar atraso de fase quando acoplado ao filtro em `odom` do `approach_controller`) e supressao automatica enquanto `grasping = true`. Durante perdas breves (`HOLDING`, ate `max_lost_sec = 0.25 s`), `/vision/part_detected` permanece `true`, mas `/detected_part/pose` e a TF `part_frame` nao sao republicados com pose congelada.

## Topicos e TF2

| Tipo | Nome | Mensagem / Frames | Descricao |
| :--- | :--- | :--- | :--- |
| Sub | `/camera/image_raw` | `sensor_msgs/msg/Image` | Imagem RGB da camera inclinada |
| Sub | `/camera/camera_info` | `sensor_msgs/msg/CameraInfo` | Matriz intrinseca $K$ e distorcao $D$ |
| Sub | `/scan` | `sensor_msgs/msg/LaserScan` | Varredura LiDAR 2D para rejeicao de projecoes em paredes/obstaculos |
| Sub | `/vacuum_gripper/grasping` | `std_msgs/msg/Bool` | Pausa deteccao durante transporte |
| TF2 Pub | `base_footprint -> part_frame` | `TransformStamped` | Pose confirmada do alvo (publicada apenas em frames com deteccao fresca) |
| Pub | `/vision/part_detected` | `std_msgs/msg/Bool` | `true` quando ha alvo confirmado |
| Pub | `/detected_part/pose` | `geometry_msgs/msg/PoseStamped` | Pose suavizada da peca em `base_footprint` (configuravel via `part_pose_topic`) |
| Pub | `/vision/part_color` | `std_msgs/msg/String` | Cor da peca alvo (`red`, `green`, `blue`) |
| Pub | `/vision/part_marker` | `visualization_msgs/msg/Marker` | Marcador 3D (cubo/cilindro) no RViz2 |
| Pub | `/vision/debug_image` | `sensor_msgs/msg/Image` | Overlay visual com centroides e status (`RELIABLE`, `depth=1`, max `debug_publish_rate_hz`) |
| Pub | `/vision/mask` | `sensor_msgs/msg/Image` | Mascara binaria HSV combinada (`mono8`, `RELIABLE`, `depth=1`, max `debug_publish_rate_hz`) |

> **Nota sobre buffer UDP e CycloneDDS**: no Linux padrao (`net.core.rmem_max` ~208 KB), cada imagem `640x480x3` (~921 KB) e fragmentada em varios pacotes UDP. Por isso a entrada usa `RELIABLE` + `KEEP_LAST(1)` (evitando descarte total de frames por perda de 1 fragmento sem acumular fila) e os topicos `/vision/debug_image` e `/vision/mask` sao publicados com `depth=1` e limitados a `5.0 Hz` (`debug_publish_rate_hz`) para evitar saturacao de banda / backpressure na interface `lo` com RViz2 + Nav2.

## Build, Testes e Execucao

```bash
source /opt/ros/humble/setup.bash
cd "/home/vinicius/Documents/utfpr/Disciplinas/Periodo_8/Robotica Movel/projeto_final"
colcon build --symlink-install
source "install/setup.bash"

# Testes unitarios (sem precisar abrir o Gazebo)
pytest src/collector_robot_vision/test/test_vision_pipeline.py -v

# Execucao integrada (em dois terminais)
ros2 launch collector_robot_sim simulation.launch.py
ros2 launch collector_robot_vision vision.launch.py rviz:=true

# Execucao integrada com o controle fino de aproximacao e succao (sem mock):
ros2 launch collector_robot_control vision_approach.launch.py rviz:=true
```

> **Nota sobre `PYTHONNOUSERSITE=1`**: o arquivo `launch/vision.launch.py` ja define `PYTHONNOUSERSITE=1` no processo do `/vision_node` para garantir compatibilidade do `cv_bridge` e do OpenCV do ROS 2 Humble com o `numpy` do sistema caso haja uma versao `numpy>=2` instalada em `~/.local`. Caso execute o no manualmente via `ros2 run`, utilize `PYTHONNOUSERSITE=1 ros2 run collector_robot_vision vision_node`.
