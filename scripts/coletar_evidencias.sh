#!/usr/bin/env bash
# ==============================================================================
# Coleta automatizada de evidências (Seção 2.2 - Robô Coletor Autônomo)
#
# Automatiza:
#   - Etapa 0 (--offline)   : pytest (76 testes) + conversão dos mapas .pgm -> .png
#   - Etapas 1-3 (--run)    : preparo de rede (se necessário), limpeza de processos,
#                             bringup da missão completa, gravação paralela de
#                             launch.log, mission_status.log, approach_error.log e
#                             captura automática da árvore TF2 (view_frames) na
#                             primeira aproximação visual (incluindo part_frame).
#   - Etapa 4 (--summarize) : extração de métricas em resumo_metricas.txt.
#
# Uso:
#   ./scripts/coletar_evidencias.sh                 # Fluxo completo (offline + run + summarize)
#   ./scripts/coletar_evidencias.sh --offline       # Apenas testes pytest e mapas PNG
#   ./scripts/coletar_evidencias.sh --run           # Apenas simulação + coleta + resumo
#   ./scripts/coletar_evidencias.sh --summarize     # Apenas gera resumo_metricas.txt dos logs
#   ./scripts/coletar_evidencias.sh --help          # Lista todas as opções
# ==============================================================================

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
ROS_WS="${PROJECT_ROOT}/ros2_ws"

# Padrões
OUT_DIR="${PROJECT_ROOT}/evidencias"
DO_OFFLINE=false
DO_RUN=false
DO_SUMMARIZE=false
MODE_SPECIFIED=false

AUTO_STOP_COLLECTED=0
TIMEOUT_SEC=0
CAPTURE_TF=true
DO_SYS_PREP=true
OPEN_RQT_GRAPH=false
VERBOSE_LAUNCH=false

# PIDs de processos em background gerenciados durante --run
LAUNCH_PID=""
ERR_ECHO_PID=""
STATUS_ECHO_PID=""
TAIL_PID=""
WATCHER_PID=""
RQT_PID=""
CLEANUP_DONE=false

usage() {
  cat <<'EOF'
Uso: ./scripts/coletar_evidencias.sh [MODO] [OPÇÕES]

Modos (podem ser combinados; sem modo informado executa o fluxo completo):
  --all                 Executa --offline, --run e --summarize (padrão)
  --offline             Executa pytest e converte mapas .pgm -> .png
  --run                 Executa a simulação completa e grava logs + árvore TF2
  --summarize           Gera resumo_metricas.txt a partir dos logs existentes

Opções:
  --out DIR             Diretório de saída (padrão: ./evidencias)
  --auto-stop N         Encerra a simulação automaticamente quando collected >= N
                        e o robô retornar a PATRULHA (ex.: --auto-stop 7)
  --timeout SEG         Tempo máximo em segundos para --run (0 = sem limite; use Ctrl+C)
  --no-tf               Não executa ros2 run tf2_tools view_frames automaticamente
  --no-sys-prep         Não checa/executa ip link multicast e sysctl (evita sudo)
  --rqt-graph           Abre rqt_graph automaticamente após subir a simulação
  --verbose             Exibe a saída completa do ros2 launch no terminal
  -h, --help            Exibe esta ajuda

Exemplos:
  ./scripts/coletar_evidencias.sh --offline
  ./scripts/coletar_evidencias.sh --run --auto-stop 7 --rqt-graph
  ./scripts/coletar_evidencias.sh --summarize
EOF
}

log_info() {
  printf '\033[1;34m[evidencias]\033[0m %s\n' "$*"
}

log_ok() {
  printf '\033[1;32m[evidencias]\033[0m %s\n' "$*"
}

log_warn() {
  printf '\033[1;33m[evidencias]\033[0m %s\n' "$*" >&2
}

log_err() {
  printf '\033[1;31m[evidencias]\033[0m %s\n' "$*" >&2
}

source_ros_env() {
  if [[ ! -f /opt/ros/humble/setup.bash ]]; then
    log_err "ROS 2 Humble não encontrado em /opt/ros/humble/setup.bash."
    exit 1
  fi
  if [[ ! -f "${ROS_WS}/install/setup.bash" ]]; then
    log_err "Workspace não compilado (${ROS_WS}/install/setup.bash ausente)."
    log_err "Compile primeiro: cd ros2_ws && colcon build --symlink-install"
    exit 1
  fi

  # Scripts setup.bash do ROS 2 podem referenciar variáveis não definidas sob set -u
  set +u
  # shellcheck disable=SC1091
  source /opt/ros/humble/setup.bash
  # shellcheck disable=SC1091
  source "${ROS_WS}/install/setup.bash"
  set -u
}

parse_args() {
  while [[ $# -gt 0 ]]; do
    case "$1" in
      --all)
        DO_OFFLINE=true
        DO_RUN=true
        DO_SUMMARIZE=true
        MODE_SPECIFIED=true
        shift
        ;;
      --offline)
        DO_OFFLINE=true
        MODE_SPECIFIED=true
        shift
        ;;
      --run)
        DO_RUN=true
        MODE_SPECIFIED=true
        shift
        ;;
      --summarize)
        DO_SUMMARIZE=true
        MODE_SPECIFIED=true
        shift
        ;;
      --out)
        [[ $# -lt 2 ]] && { log_err "Faltou o caminho após --out"; exit 2; }
        if [[ "$2" = /* ]]; then
          OUT_DIR="$2"
        else
          OUT_DIR="${PROJECT_ROOT}/$2"
        fi
        shift 2
        ;;
      --auto-stop)
        [[ $# -lt 2 ]] && { log_err "Faltou o número após --auto-stop"; exit 2; }
        if ! [[ "$2" =~ ^[0-9]+$ ]]; then
          log_err "--auto-stop espera um inteiro não-negativo (recebido: '$2')"
          exit 2
        fi
        AUTO_STOP_COLLECTED="$2"
        shift 2
        ;;
      --timeout)
        [[ $# -lt 2 ]] && { log_err "Faltou os segundos após --timeout"; exit 2; }
        if ! [[ "$2" =~ ^[0-9]+$ ]]; then
          log_err "--timeout espera um inteiro em segundos (recebido: '$2')"
          exit 2
        fi
        TIMEOUT_SEC="$2"
        shift 2
        ;;
      --no-tf)
        CAPTURE_TF=false
        shift
        ;;
      --no-sys-prep)
        DO_SYS_PREP=false
        shift
        ;;
      --rqt-graph)
        OPEN_RQT_GRAPH=true
        shift
        ;;
      --verbose)
        VERBOSE_LAUNCH=true
        shift
        ;;
      -h|--help)
        usage
        exit 0
        ;;
      *)
        log_err "Opção desconhecida: $1"
        usage
        exit 2
        ;;
    esac
  done

  if [[ "${MODE_SPECIFIED}" == false ]]; then
    DO_OFFLINE=true
    DO_RUN=true
    DO_SUMMARIZE=true
  fi
}

# ------------------------------------------------------------------------------
# Etapa 0: Testes automatizados (pytest) + conversão de mapas PGM -> PNG
# ------------------------------------------------------------------------------
run_offline() {
  mkdir -p "${OUT_DIR}"

  log_info "Etapa 0.1 — Executando suíte pytest nos 5 pacotes..."
  (
    cd "${PROJECT_ROOT}"
    PYTHONNOUSERSITE=1 \
    PYTHONPATH="ros2_ws/src/collector_robot_common:ros2_ws/src/collector_robot_vision:ros2_ws/src/collector_robot_control:ros2_ws/src/collector_robot_mission" \
      python3 -m pytest \
        ros2_ws/src/collector_robot_common/test \
        ros2_ws/src/collector_robot_vision/test \
        ros2_ws/src/collector_robot_control/test \
        ros2_ws/src/collector_robot_navigation/test \
        ros2_ws/src/collector_robot_mission/test \
        -v
  ) | tee "${OUT_DIR}/pytest_76.log"
  log_ok "Log pytest salvo em ${OUT_DIR}/pytest_76.log"

  log_info "Etapa 0.2 — Convertendo mapas SLAM e KeepoutFilter (.pgm -> .png)..."
  PYTHONNOUSERSITE=1 python3 - "${ROS_WS}" "${OUT_DIR}" <<'PY'
import sys
from pathlib import Path
import cv2

ros_ws = Path(sys.argv[1])
out_dir = Path(sys.argv[2])
maps_dir = ros_ws / "src" / "collector_robot_navigation" / "maps"

pairs = [
    (maps_dir / "collector_house_map.pgm", out_dir / "mapa_slam_2d.png"),
    (maps_dir / "keepout_mask.pgm", out_dir / "keepout_mask.png"),
]

for src, dst in pairs:
    img = cv2.imread(str(src))
    if img is None:
        raise FileNotFoundError(f"Não foi possível ler {src}")
    if not cv2.imwrite(str(dst), img):
        raise RuntimeError(f"Falha ao salvar {dst}")
    print(f"  Salvo: {dst} ({img.shape[1]}x{img.shape[0]})")
PY
  log_ok "Mapas PNG gerados em ${OUT_DIR}/"
}

# ------------------------------------------------------------------------------
# Preparo de sistema e limpeza de processos para --run
# ------------------------------------------------------------------------------
prepare_system() {
  if [[ "${DO_SYS_PREP}" == false ]]; then
    log_info "Pulando preparo de rede (--no-sys-prep)."
    return
  fi

  local need_multicast=false
  local need_sysctl=false

  if ! ip link show lo | grep -q "MULTICAST"; then
    need_multicast=true
  fi

  local cur_rmem_max cur_rmem_def
  cur_rmem_max="$(sysctl -n net.core.rmem_max 2>/dev/null || echo 0)"
  cur_rmem_def="$(sysctl -n net.core.rmem_default 2>/dev/null || echo 0)"
  if (( cur_rmem_max < 26214400 || cur_rmem_def < 8388608 )); then
    need_sysctl=true
  fi

  if [[ "${need_multicast}" == true || "${need_sysctl}" == true ]]; then
    log_info "Ajustando loopback multicast e buffers UDP (requer sudo)..."
    if [[ "${need_multicast}" == true ]]; then
      sudo ip link set lo multicast on
    fi
    if [[ "${need_sysctl}" == true ]]; then
      sudo sysctl -w net.core.rmem_max=26214400 net.core.rmem_default=8388608 >/dev/null
    fi
  else
    log_info "Loopback multicast e buffers UDP já configurados."
  fi
}

kill_stale_ros_processes() {
  log_info "Encerrando processos residuais de Gazebo / Nav2 / ROS 2..."
  pkill -9 -f "gzserver|gzclient|component_container|nav2|amcl|controller_server|planner_server|bt_navigator|behavior_server|velocity_smoother|map_server|filter_mask_server|costmap_filter_info_server|rviz2|vision_node|approach_controller|mission_controller|robot_state_publisher|rqt_graph" 2>/dev/null || true
  ros2 daemon stop >/dev/null 2>&1 || true
  sleep 1
}

cleanup_run() {
  if [[ "${CLEANUP_DONE}" == true ]]; then
    return
  fi
  CLEANUP_DONE=true

  echo ""
  log_info "Encerrando simulação e gravadores de tópicos..."

  for pid in "${WATCHER_PID}" "${TAIL_PID}" "${STATUS_ECHO_PID}" "${ERR_ECHO_PID}" "${RQT_PID}"; do
    if [[ -n "${pid}" ]] && kill -0 "${pid}" 2>/dev/null; then
      kill -TERM "${pid}" 2>/dev/null || true
    fi
  done

  if [[ -n "${LAUNCH_PID}" ]] && kill -0 "${LAUNCH_PID}" 2>/dev/null; then
    kill -INT "${LAUNCH_PID}" 2>/dev/null || true
    # Aguarda encerramento gracioso do ros2 launch por até 8s
    for _ in $(seq 1 16); do
      if ! kill -0 "${LAUNCH_PID}" 2>/dev/null; then
        break
      fi
      sleep 0.5
    done
    if kill -0 "${LAUNCH_PID}" 2>/dev/null; then
      kill -TERM "${LAUNCH_PID}" 2>/dev/null || true
      sleep 1
    fi
  fi

  pkill -9 -f "gzserver|gzclient|nav2|amcl|controller_server|planner_server|bt_navigator|behavior_server|velocity_smoother|map_server|filter_mask_server|costmap_filter_info_server|rviz2|vision_node|approach_controller|mission_controller|robot_state_publisher" 2>/dev/null || true
  wait 2>/dev/null || true
}

# ------------------------------------------------------------------------------
# Etapas 1, 2 e 3: Simulação completa + logs + captura automática de TF2
# ------------------------------------------------------------------------------
run_simulation() {
  mkdir -p "${OUT_DIR}"
  source_ros_env
  prepare_system
  kill_stale_ros_processes

  local launch_log="${OUT_DIR}/launch.log"
  local status_log="${OUT_DIR}/mission_status.log"
  local err_log="${OUT_DIR}/approach_error.log"
  : > "${launch_log}"
  : > "${status_log}"
  : > "${err_log}"

  CLEANUP_DONE=false
  trap 'cleanup_run' INT TERM

  log_info "Etapa 1 — Iniciando full_mission.launch.py (log em ${launch_log})..."
  ros2 launch collector_robot_mission full_mission.launch.py use_composition:=False >"${launch_log}" 2>&1 &
  LAUNCH_PID=$!

  sleep 2
  if ! kill -0 "${LAUNCH_PID}" 2>/dev/null; then
    log_err "ros2 launch encerrou prematuramente. Últimas linhas de ${launch_log}:"
    tail -n 40 "${launch_log}" >&2
    cleanup_run
    exit 1
  fi

  log_info "Etapa 2 — Gravando /approach_controller/debug_error e /mission/status..."
  ros2 topic echo /approach_controller/debug_error >"${err_log}" 2>/dev/null &
  ERR_ECHO_PID=$!

  ros2 topic echo /mission/status >"${status_log}" 2>/dev/null &
  STATUS_ECHO_PID=$!

  if [[ "${VERBOSE_LAUNCH}" == true ]]; then
    tail -F "${launch_log}" 2>/dev/null &
    TAIL_PID=$!
  else
    tail -F "${status_log}" 2>/dev/null &
    TAIL_PID=$!
  fi

  # Watcher em background: captura TF2 na 1ª aproximação, abre rqt_graph (se pedido)
  # e verifica critérios de --auto-stop / --timeout.
  (
    tf_captured=false
    rqt_opened=false
    start_ts="$(date +%s)"

    while kill -0 "${LAUNCH_PID}" 2>/dev/null; do
      now_ts="$(date +%s)"
      elapsed=$(( now_ts - start_ts ))

      if [[ "${OPEN_RQT_GRAPH}" == true && "${rqt_opened}" == false && "${elapsed}" -ge 15 ]]; then
        if grep -q "data:" "${status_log}" 2>/dev/null; then
          log_info "Abrindo rqt_graph (selecione 'Nodes/Topics (all)' e salve em ${OUT_DIR}/rosgraph.svg/.png)..."
          PYTHONNOUSERSITE=1 rqt_graph >/dev/null 2>&1 &
          rqt_opened=true
        fi
      fi

      if [[ "${CAPTURE_TF}" == true && "${tf_captured}" == false ]]; then
        if grep -q "APROXIMACAO_OBJETO:APPROACH_TRACKING" "${status_log}" 2>/dev/null; then
          log_info "Etapa 3 — Aproximação detectada! Capturando árvore TF2 (view_frames) em ${OUT_DIR}/..."
          (
            cd "${OUT_DIR}"
            ros2 run tf2_tools view_frames >/dev/null 2>&1 || true
          )
          log_ok "Árvore TF2 salva em ${OUT_DIR}/frames_*.pdf"
          tf_captured=true
        fi
      fi

      if (( AUTO_STOP_COLLECTED > 0 )); then
        last_line="$(grep "^data: " "${status_log}" 2>/dev/null | tail -n 1 || true)"
        if [[ "${last_line}" =~ ^data:\ PATRULHA:.*collected=([0-9]+) ]]; then
          cur_collected="${BASH_REMATCH[1]}"
          if (( cur_collected >= AUTO_STOP_COLLECTED )); then
            log_ok "Critério --auto-stop atingido (collected=${cur_collected} e retorno a PATRULHA). Encerrando..."
            kill -INT "${LAUNCH_PID}" 2>/dev/null || true
            break
          fi
        fi
      fi

      if (( TIMEOUT_SEC > 0 && elapsed >= TIMEOUT_SEC )); then
        log_warn "Tempo limite (--timeout ${TIMEOUT_SEC}s) atingido. Encerrando simulação..."
        kill -INT "${LAUNCH_PID}" 2>/dev/null || true
        break
      fi

      sleep 1
    done
  ) &
  WATCHER_PID=$!

  log_info "Simulação em andamento. Pressione Ctrl+C quando desejar encerrar e gerar o resumo."
  if (( AUTO_STOP_COLLECTED > 0 )); then
    log_info "Parada automática ativa para collected >= ${AUTO_STOP_COLLECTED} (após recuo para PATRULHA)."
  fi
  if (( TIMEOUT_SEC > 0 )); then
    log_info "Timeout ativo: ${TIMEOUT_SEC}s."
  fi

  # Aguarda término do ros2 launch (normal, Ctrl+C, auto-stop ou timeout)
  set +e
  wait "${LAUNCH_PID}"
  set -e

  trap - INT TERM
  cleanup_run
  log_ok "Logs salvos em ${OUT_DIR}/ (launch.log, mission_status.log, approach_error.log)"
}

# ------------------------------------------------------------------------------
# Etapa 4: Pós-processamento e resumo numérico
# ------------------------------------------------------------------------------
run_summarize() {
  mkdir -p "${OUT_DIR}"
  log_info "Etapa 4 — Gerando resumo numérico em ${OUT_DIR}/resumo_metricas.txt..."

  python3 - "${OUT_DIR}" <<'PY' | tee "${OUT_DIR}/resumo_metricas.txt"
import math
import re
import sys
from pathlib import Path

out_dir = Path(sys.argv[1])
launch_path = out_dir / "launch.log"
status_path = out_dir / "mission_status.log"
errs_path = out_dir / "approach_error.log"

missing = [p.name for p in (launch_path, status_path, errs_path) if not p.exists()]
if missing:
    print(f"[aviso] Arquivos ausentes em {out_dir}: {', '.join(missing)}", file=sys.stderr)

launch = launch_path.read_text(errors="ignore") if launch_path.exists() else ""
status = status_path.read_text(errors="ignore") if status_path.exists() else ""
errs = errs_path.read_text(errors="ignore") if errs_path.exists() else ""

print("=== 1. TRANSICOES DA FSM GLOBAL ===")
fsm_lines = [l for l in launch.splitlines() if "FSM Global:" in l]
print(f"Total de transicoes registradas: {len(fsm_lines)}")
for l in fsm_lines[:20]:
    print(" ", l.split("FSM Global: ")[-1])
if len(fsm_lines) > 20:
    print(f"  ... ({len(fsm_lines) - 20} transicoes restantes em {launch_path.name})")

print("\n=== 2. STATUS FINAL (/mission/status) ===")
data_lines = [
    l.replace("data: ", "").strip()
    for l in status.splitlines()
    if l.startswith("data: ")
]
if data_lines:
    print("  Ultimo status:", data_lines[-1])
else:
    print("  Nenhum status registrado.")

print("\n=== 3. ERRO FINAL DE APROXIMACAO POR COLETA (/approach_controller/debug_error) ===")
blocks = errs.split("---")
samples = []
for b in blocks:
    m_sec = re.search(r"sec:\s*(\d+)", b)
    m_x = re.search(r"x:\s*([-+0-9.eE]+)", b)
    m_y = re.search(r"y:\s*([-+0-9.eE]+)", b)
    m_z = re.search(r"z:\s*([-+0-9.eE]+)", b)
    if m_sec and m_x and m_y and m_z:
        samples.append(
            (int(m_sec.group(1)), float(m_x.group(1)), float(m_y.group(1)), float(m_z.group(1)))
        )

bursts = []
for s in samples:
    if not bursts or (s[0] - bursts[-1][-1][0]) > 3:
        bursts.append([s])
    else:
        bursts[-1].append(s)

if bursts:
    for idx, b in enumerate(bursts, 1):
        t, ex, ey, alpha = b[-1]
        dist_cm = math.hypot(ex, ey) * 100.0
        print(
            f"  Aproximacao #{idx}: e_x={ex*100:+.2f} cm | e_y={ey*100:+.2f} cm | "
            f"erro_xy={dist_cm:.2f} cm | alpha={math.degrees(alpha):+.1f} deg"
        )
else:
    print("  Nenhuma amostra registrada.")

print("\n=== 4. OCORRENCIAS DE ERRO / COLISAO ===")
print("  Transform data too old:", launch.count("Transform data too old"))
print("  Extrapolation Error   :", launch.count("Extrapolation Error"))
print("  front_obstacle        :", launch.count("front_obstacle"))
print("  grasp_confirmed       :", launch.count("grasp_confirmed"))
PY

  log_ok "Resumo salvo em ${OUT_DIR}/resumo_metricas.txt"
}

main() {
  parse_args "$@"

  if [[ "${DO_OFFLINE}" == true ]]; then
    run_offline
  fi

  if [[ "${DO_RUN}" == true ]]; then
    run_simulation
    # Gera resumo automaticamente ao final de --run mesmo se --summarize não foi passado explicitamente
    DO_SUMMARIZE=true
  fi

  if [[ "${DO_SUMMARIZE}" == true ]]; then
    run_summarize
  fi
}

main "$@"
