# Guia de Execução e Coleta de Evidências (Seção 2.2)

Roteiro reproduzível para compilar, validar os testes automatizados, executar a missão autônoma completa no Gazebo Classic 11 + RViz2 e coletar todas as evidências dos 4 critérios da Seção 2.2 ([`docs/Especificacao_projeto_robo_coletor-1.pdf`](../docs/Especificacao_projeto_robo_coletor-1.pdf)).

---

## Execução Automatizada (Recomendado)

O script [`scripts/coletar_evidencias.sh`](../scripts/coletar_evidencias.sh) automatiza as Etapas 0, 1, 2, a captura da árvore TF2 (`view_frames`) da Etapa 3 e o resumo numérico da Etapa 4:

```bash
# Fluxo completo (pytest + mapas PNG + simulação + logs + TF2 + resumo_metricas.txt)
./scripts/coletar_evidencias.sh

# Ou por partes:
./scripts/coletar_evidencias.sh --offline                        # Apenas Etapa 0 (pytest + mapas PNG)
./scripts/coletar_evidencias.sh --run --auto-stop 7 --rqt-graph  # Simulação com parada automática após 7 peças e rqt_graph
./scripts/coletar_evidencias.sh --run --fastdds                  # Sem sudo (FastDDS + use_composition:=True)
./scripts/coletar_evidencias.sh --run --no-sudo --build          # Sem sudo (CycloneDDS fallback) + build prévio
./scripts/coletar_evidencias.sh --summarize                      # Apenas regenera evidencias/resumo_metricas.txt
```

> Use `./scripts/coletar_evidencias.sh --help` para ver todas as opções (`--out`, `--cyclonedds`, `--fastdds`, `--no-sudo`, `--build`, `--timeout`, `--no-tf`, `--verbose` e repasse de argumentos do launch após `--`).  
> Apenas a exportação visual no `rqt_graph` (`Nodes/Topics (all)` → `rosgraph.svg`/`.png`) e os prints do RViz2/Gazebo (Checklist da Etapa 3) continuam manuais.

---

## Pré-requisitos de Ambiente

1. **`tf2` / Nav2 atualizados (`tf2 >= 0.25.24`)** — evita o deadlock conhecido `ros2/geometry2#995`:
   ```bash
   sudo apt update
   sudo apt install --only-upgrade $(dpkg-query -W -f='${Package} ' 'ros-humble-tf2*' 'ros-humble-nav2*')
   ```
2. **Build do workspace (caso tenha alterado algo):**
   ```bash
   source /opt/ros/humble/setup.bash
   cd ros2_ws   # a partir da raiz do projeto
   colcon build --symlink-install
   source install/setup.bash
   ```

---

## Etapa 0 — Testes Automatizados (`76/76`) e Mapas PNG (Offline)

A partir da raiz do projeto:
```bash
mkdir -p evidencias

# 1) Executa e salva os 76 testes unitários/integração
PYTHONNOUSERSITE=1 \
PYTHONPATH="ros2_ws/src/collector_robot_common:ros2_ws/src/collector_robot_vision:ros2_ws/src/collector_robot_control:ros2_ws/src/collector_robot_mission" \
  python3 -m pytest \
    ros2_ws/src/collector_robot_common/test \
    ros2_ws/src/collector_robot_vision/test \
    ros2_ws/src/collector_robot_control/test \
    ros2_ws/src/collector_robot_navigation/test \
    ros2_ws/src/collector_robot_mission/test -v | tee evidencias/pytest_76.log

# 2) Converte mapa SLAM e máscara KeepoutFilter (.pgm -> .png)
PYTHONNOUSERSITE=1 python3 -c "
import cv2
cv2.imwrite('evidencias/mapa_slam_2d.png', cv2.imread('ros2_ws/src/collector_robot_navigation/maps/collector_house_map.pgm'))
cv2.imwrite('evidencias/keepout_mask.png', cv2.imread('ros2_ws/src/collector_robot_navigation/maps/keepout_mask.pgm'))
print('Mapas PNG salvos em evidencias/')
"
```

---

## Etapa 1 — Terminal 1: Missão Completa + Log da FSM

A partir da raiz do projeto:
```bash
sudo ip link set lo multicast on
sudo sysctl -w net.core.rmem_max=26214400 net.core.rmem_default=8388608
pkill -9 -f "gzserver|gzclient|component_container|nav2|amcl|controller_server|planner_server|bt_navigator|behavior_server|velocity_smoother|map_server|filter_mask_server|costmap_filter_info_server|rviz2|vision_node|approach_controller|mission_controller|robot_state_publisher|rqt" || true

source /opt/ros/humble/setup.bash
ros2 daemon stop || true
source ros2_ws/install/setup.bash

ros2 launch collector_robot_mission full_mission.launch.py use_composition:=False 2>&1 | tee evidencias/launch.log
```

---

## Etapa 2 — Terminal 2: Gravar `/mission/status` e `/approach_controller/debug_error`

A partir da raiz do projeto:
```bash
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash

ros2 topic echo /approach_controller/debug_error > evidencias/approach_error.log &
ERR_PID=$!
trap "kill $ERR_PID 2>/dev/null || true" EXIT

ros2 topic echo /mission/status | tee evidencias/mission_status.log
```

---

## Etapa 3 — Terminal 3: Árvore TF2, `rqt_graph` e Prints (Durante a Execução)

1. **Árvore TF2 (`frames_*.pdf`):**
   *(Rode de preferência durante uma aproximação para incluir `base_footprint -> part_frame`.)*
   ```bash
   source /opt/ros/humble/setup.bash
   source ros2_ws/install/setup.bash
   cd evidencias
   ros2 run tf2_tools view_frames
   ```

2. **Grafo de nós/tópicos (`rqt_graph`):**
   ```bash
   source /opt/ros/humble/setup.bash
   source ros2_ws/install/setup.bash
   PYTHONNOUSERSITE=1 rqt_graph
   ```
   - Selecione **`Nodes/Topics (all)`** e exporte como `evidencias/rosgraph.svg` / `evidencias/rosgraph.png`.

3. **Checklist de Prints:**
   - **`01_visao_mascara_tf.png`**: no painel *Displays* do RViz2, marque temporariamente `VisionMask` durante uma aproximação e capture `VisionDebugImage` + `VisionMask` + `part_frame`.
   - **`02_exploracao_nbv_rviz.png`**: RViz2 mostrando `exploration_coverage` (verde), `exploration_stations` (amarelo/verde), `LocalCostmap` e `GlobalPlan`.
   - **`03_keepout_desvio_mesa.png`**: na sala sudeste, capture o contorno pelo corredor oeste desviando de `cafe_table` / `cafe_table_0` (opcional: marcar `GlobalCostmap`).
   - **`04_storage_zone_final.png`**: vista de topo no Gazebo mostrando as 7 peças depositadas ordenadamente nos slots da `storage_zone`.

---

## Etapa 4 — Pós-execução: Extrair Resumo Numérico dos Logs

Após encerrar os Terminais 1 e 2 com `Ctrl+C`, a partir da raiz do projeto:

```bash
python3 -c "
import math, re
from pathlib import Path

launch = Path('evidencias/launch.log').read_text(errors='ignore')
status = Path('evidencias/mission_status.log').read_text(errors='ignore')
errs = Path('evidencias/approach_error.log').read_text(errors='ignore')

print('=== 1. TRANSICOES DA FSM GLOBAL ===')
fsm_lines = [l for l in launch.splitlines() if 'FSM Global:' in l]
print(f'Total de transicoes registradas: {len(fsm_lines)}')
for l in fsm_lines[:20]:
    print(' ', l.split('FSM Global: ')[-1])
if len(fsm_lines) > 20:
    print(f'  ... ({len(fsm_lines) - 20} transicoes restantes em evidencias/launch.log)')

print('\n=== 2. STATUS FINAL (/mission/status) ===')
data_lines = [l.replace('data: ', '').strip() for l in status.splitlines() if l.startswith('data: ')]
if data_lines:
    print('  Ultimo status:', data_lines[-1])

print('\n=== 3. ERRO FINAL DE APROXIMACAO POR COLETA (/approach_controller/debug_error) ===')
blocks = errs.split('---')
samples = []
for b in blocks:
    m_sec = re.search(r'sec:\s*(\d+)', b)
    m_x = re.search(r'x:\s*([-+0-9.eE]+)', b)
    m_y = re.search(r'y:\s*([-+0-9.eE]+)', b)
    m_z = re.search(r'z:\s*([-+0-9.eE]+)', b)
    if m_sec and m_x and m_y and m_z:
        samples.append((int(m_sec.group(1)), float(m_x.group(1)), float(m_y.group(1)), float(m_z.group(1))))

bursts = []
for s in samples:
    if not bursts or (s[0] - bursts[-1][-1][0]) > 3:
        bursts.append([s])
    else:
        bursts[-1].append(s)

for idx, b in enumerate(bursts, 1):
    t, ex, ey, alpha = b[-1]
    dist_cm = math.hypot(ex, ey) * 100.0
    print(f'  Aproximacao #{idx}: e_x={ex*100:+.2f} cm | e_y={ey*100:+.2f} cm | erro_xy={dist_cm:.2f} cm | alpha={math.degrees(alpha):+.1f} deg')

print('\n=== 4. OCORRENCIAS DE ERRO / COLISAO ===')
print('  Transform data too old:', launch.count('Transform data too old'))
print('  Extrapolation Error   :', launch.count('Extrapolation Error'))
print('  front_obstacle        :', launch.count('front_obstacle'))
print('  grasp_confirmed       :', launch.count('grasp_confirmed'))
" | tee evidencias/resumo_metricas.txt
```
