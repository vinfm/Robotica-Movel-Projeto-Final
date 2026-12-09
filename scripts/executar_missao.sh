#!/usr/bin/env bash
# ==============================================================================
# Execução completa e segura da missão autônoma (Robô Coletor Autônomo)
#
# Automatiza todas as pré-etapas necessárias antes de lançar full_mission.launch.py:
#   1. Verifica ROS 2 Humble e compila o workspace se ausente (ou com --build)
#   2. Aplica preparo de rede (lo multicast + sysctl UDP) ou modo sem sudo (--fastdds / --no-sudo)
#   3. Encerra processos residuais de Gazebo / Nav2 / ROS 2 e reinicia ros2 daemon
#   4. Faz source de /opt/ros/humble e ros2_ws/install e lança full_mission.launch.py
#   5. Com --metricas, grava launch.log, mission_status.log e approach_error.log e
#      gera resumo_metricas.txt ao encerrar (reutilizando coletar_evidencias.sh --summarize)
#   6. Garante encerramento limpo ao pressionar Ctrl+C (evitando nós zumbis)
#
# Uso:
#   ./scripts/executar_missao.sh                                 # Padrão (CycloneDDS + preparo de rede)
#   ./scripts/executar_missao.sh --metricas                      # Executa gravando logs e gera resumo_metricas.txt
#   ./scripts/executar_missao.sh --fastdds                       # Sem sudo (FastDDS + use_composition:=True)
#   ./scripts/executar_missao.sh --no-sudo                       # Sem sudo (CycloneDDS com MaxAutoParticipantIndex=64)
#   ./scripts/executar_missao.sh --build                         # Recompila ros2_ws antes de executar
#   ./scripts/executar_missao.sh -- gui:=false rviz:=false       # Repassa argumentos extras ao ros2 launch
#   ./scripts/executar_missao.sh --help                          # Lista todas as opções
# ==============================================================================

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
ROS_WS="${PROJECT_ROOT}/ros2_ws"

RMW_MODE="cyclonedds"  # cyclonedds | fastdds
ALLOW_SUDO=true
DO_BUILD=false
DO_CLEAN=true
RECORD_METRICS=false
METRICS_DIR="${PROJECT_ROOT}/evidencias"
EXTRA_LAUNCH_ARGS=()

LAUNCH_PID=""
ERR_ECHO_PID=""
STATUS_ECHO_PID=""
TAIL_PID=""
CLEANUP_DONE=false

ROS_STALE_PATTERN="gzserver|gzclient|component_container|nav2|amcl|controller_server|planner_server|bt_navigator|behavior_server|velocity_smoother|map_server|filter_mask_server|costmap_filter_info_server|rviz2|vision_node|approach_controller|mission_controller|robot_state_publisher"

usage() {
  cat <<'EOF'
Uso: ./scripts/executar_missao.sh [OPÇÕES] [-- ARGS_DO_LAUNCH...]

Opções:
  --cyclonedds    Usa CycloneDDS + use_composition:=False (padrão; configura lo multicast e UDP)
  --fastdds       Usa FastDDS (rmw_fastrtps_cpp) + use_composition:=True (não requer sudo)
  --no-sudo       Não pede sudo; com CycloneDDS aplica CYCLONEDDS_URI (MaxAutoParticipantIndex=64)
  --metricas      Grava launch.log, mission_status.log e approach_error.log e gera resumo_metricas.txt ao final
  --out DIR       Diretório de saída das métricas (ativa --metricas; padrão: ./evidencias)
  --build         Executa 'colcon build --symlink-install' em ros2_ws antes de iniciar
  --no-clean      Não encerra processos ROS/Gazebo residuais antes de iniciar
  -h, --help      Exibe esta ajuda

Exemplos:
  ./scripts/executar_missao.sh
  ./scripts/executar_missao.sh --metricas
  ./scripts/executar_missao.sh --metricas --out ./evidencias_teste
  ./scripts/executar_missao.sh --fastdds
  ./scripts/executar_missao.sh --no-sudo
  ./scripts/executar_missao.sh --build -- gui:=true rviz:=true
  ./scripts/executar_missao.sh -- auto_start:=false x_pose:=-2.0 y_pose:=0.8
EOF
}

log_info() { printf '\033[1;34m[missao]\033[0m %s\n' "$*"; }
log_ok()   { printf '\033[1;32m[missao]\033[0m %s\n' "$*"; }
log_warn() { printf '\033[1;33m[missao]\033[0m %s\n' "$*" >&2; }
log_err()  { printf '\033[1;31m[missao]\033[0m %s\n' "$*" >&2; }

parse_args() {
  while [[ $# -gt 0 ]]; do
    case "$1" in
      --cyclonedds)
        RMW_MODE="cyclonedds"
        shift
        ;;
      --fastdds)
        RMW_MODE="fastdds"
        ALLOW_SUDO=false
        shift
        ;;
      --no-sudo)
        ALLOW_SUDO=false
        shift
        ;;
      --metricas)
        RECORD_METRICS=true
        shift
        ;;
      --out)
        [[ $# -lt 2 ]] && { log_err "Faltou o caminho após --out"; exit 2; }
        RECORD_METRICS=true
        if [[ "$2" = /* ]]; then
          METRICS_DIR="$2"
        else
          METRICS_DIR="${PROJECT_ROOT}/$2"
        fi
        shift 2
        ;;
      --build)
        DO_BUILD=true
        shift
        ;;
      --no-clean)
        DO_CLEAN=false
        shift
        ;;
      -h|--help)
        usage
        exit 0
        ;;
      --)
        shift
        EXTRA_LAUNCH_ARGS+=("$@")
        break
        ;;
      *)
        if [[ "$1" == *":="* ]]; then
          EXTRA_LAUNCH_ARGS+=("$1")
          shift
        else
          log_err "Opção desconhecida: $1 (use '--' antes de argumentos extras do launch)"
          usage
          exit 2
        fi
        ;;
    esac
  done
}

source_ros_base() {
  if [[ ! -f /opt/ros/humble/setup.bash ]]; then
    log_err "ROS 2 Humble não encontrado em /opt/ros/humble/setup.bash."
    exit 1
  fi
  set +u
  # shellcheck disable=SC1091
  source /opt/ros/humble/setup.bash
  set -u
}

build_workspace_if_needed() {
  if [[ "${DO_BUILD}" == true || ! -f "${ROS_WS}/install/setup.bash" ]]; then
    if [[ ! -f "${ROS_WS}/install/setup.bash" ]]; then
      log_warn "Workspace ainda não compilado (${ROS_WS}/install/setup.bash ausente). Compilando..."
    else
      log_info "Compilando workspace em ${ROS_WS}..."
    fi
    (
      cd "${ROS_WS}"
      colcon build --symlink-install
    )
    log_ok "Compilação concluída."
  fi
}

source_workspace() {
  set +u
  # shellcheck disable=SC1091
  source "${ROS_WS}/install/setup.bash"
  set -u
}

kill_stale_ros_processes() {
  local pids
  pids="$(
    ps -eo pid=,args= | awk \
      -v self="$$" \
      -v parent="${PPID:-0}" \
      -v pat="${ROS_STALE_PATTERN}" \
      '$1 != self && $1 != parent && $0 !~ /awk|executar_missao\.sh|coletar_evidencias\.sh/ && $0 ~ pat { print $1 }' \
      || true
  )"
  if [[ -n "${pids}" ]]; then
    # shellcheck disable=SC2086
    kill -9 ${pids} 2>/dev/null || true
  fi
  ros2 daemon stop >/dev/null 2>&1 || true
}

prepare_network_and_rmw() {
  if [[ "${RMW_MODE}" == "fastdds" ]]; then
    export RMW_IMPLEMENTATION="rmw_fastrtps_cpp"
    log_info "Modo FastDDS ativo (RMW_IMPLEMENTATION=rmw_fastrtps_cpp, sem necessidade de sudo)."
    if ! "${SCRIPT_DIR}/configurar_ambiente.sh" --check >/dev/null; then
      log_warn "Buffers UDP estão no padrão do sistema; se notar descarte de frames RGB, rode ./scripts/configurar_ambiente.sh."
    fi
    return
  fi

  # Modo CycloneDDS
  export RMW_IMPLEMENTATION="rmw_cyclonedds_cpp"

  if "${SCRIPT_DIR}/configurar_ambiente.sh" --check >/dev/null; then
    log_ok "Ambiente de rede (lo multicast + buffers UDP) já está pronto."
    return
  fi

  if [[ "${ALLOW_SUDO}" == true ]]; then
    "${SCRIPT_DIR}/configurar_ambiente.sh" --no-daemon-stop
  else
    log_warn "Executando com --no-sudo sem lo multicast/buffers UDP elevados."
    if [[ -z "${CYCLONEDDS_URI:-}" ]]; then
      export CYCLONEDDS_URI='<CycloneDDS><Domain><Discovery><MaxAutoParticipantIndex>64</MaxAutoParticipantIndex></Discovery></Domain></CycloneDDS>'
      log_warn "Aplicado fallback CYCLONEDDS_URI (MaxAutoParticipantIndex=64) para evitar falha de criação de nós."
    fi
    log_warn "Aviso: sem sudo o buffer UDP do kernel permanece em 208 KB (pode haver descarte de frames RGB ou perdas em /scan)."
  fi
}

cleanup() {
  if [[ "${CLEANUP_DONE}" == true ]]; then
    return
  fi
  CLEANUP_DONE=true

  echo ""
  log_info "Encerrando simulação e nós ROS 2..."

  for pid in "${TAIL_PID}" "${STATUS_ECHO_PID}" "${ERR_ECHO_PID}"; do
    if [[ -n "${pid}" ]] && kill -0 "${pid}" 2>/dev/null; then
      kill -TERM "${pid}" 2>/dev/null || true
    fi
  done

  if [[ -n "${LAUNCH_PID}" ]] && kill -0 "${LAUNCH_PID}" 2>/dev/null; then
    # Processos em background em bash não-interativo ignoram SIGINT (POSIX); SIGTERM dispara shutdown gracioso no ros2 launch
    kill -TERM "${LAUNCH_PID}" 2>/dev/null || true
    for _ in $(seq 1 16); do
      if ! kill -0 "${LAUNCH_PID}" 2>/dev/null; then
        break
      fi
      sleep 0.5
    done
    if kill -0 "${LAUNCH_PID}" 2>/dev/null; then
      kill -KILL "${LAUNCH_PID}" 2>/dev/null || true
      sleep 1
    fi
  fi

  kill_stale_ros_processes
  wait 2>/dev/null || true
  log_ok "Encerramento concluído sem processos residuais."
}

has_launch_arg() {
  local prefix="$1"
  local arg
  for arg in "${EXTRA_LAUNCH_ARGS[@]}"; do
    if [[ "${arg}" == "${prefix}:="* ]]; then
      return 0
    fi
  done
  return 1
}

main() {
  parse_args "$@"
  source_ros_base
  build_workspace_if_needed
  source_workspace
  prepare_network_and_rmw

  if [[ "${DO_CLEAN}" == true ]]; then
    log_info "Limpando processos residuais de Gazebo / Nav2 / ROS 2..."
    kill_stale_ros_processes
    sleep 1
  fi

  local launch_args=()
  if ! has_launch_arg "use_composition"; then
    if [[ "${RMW_MODE}" == "fastdds" ]]; then
      launch_args+=("use_composition:=True")
    else
      launch_args+=("use_composition:=False")
    fi
  fi
  if (( ${#EXTRA_LAUNCH_ARGS[@]} > 0 )); then
    launch_args+=("${EXTRA_LAUNCH_ARGS[@]}")
  fi

  CLEANUP_DONE=false
  trap 'cleanup' INT TERM

  if [[ "${RECORD_METRICS}" == true ]]; then
    mkdir -p "${METRICS_DIR}"
    local launch_log="${METRICS_DIR}/launch.log"
    local status_log="${METRICS_DIR}/mission_status.log"
    local err_log="${METRICS_DIR}/approach_error.log"
    : > "${launch_log}"
    : > "${status_log}"
    : > "${err_log}"

    log_info "Iniciando full_mission.launch.py (${launch_args[*]}, RMW=${RMW_IMPLEMENTATION}) com gravação de métricas em ${METRICS_DIR}/..."
    ros2 launch collector_robot_mission full_mission.launch.py "${launch_args[@]}" >"${launch_log}" 2>&1 &
    LAUNCH_PID=$!

    tail -F "${launch_log}" 2>/dev/null &
    TAIL_PID=$!

    PYTHONUNBUFFERED=1 ros2 topic echo /approach_controller/debug_error geometry_msgs/msg/Vector3Stamped >"${err_log}" 2>/dev/null &
    ERR_ECHO_PID=$!

    PYTHONUNBUFFERED=1 ros2 topic echo /mission/status std_msgs/msg/String >"${status_log}" 2>/dev/null &
    STATUS_ECHO_PID=$!
  else
    log_info "Iniciando full_mission.launch.py (${launch_args[*]}) com RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION}..."
    ros2 launch collector_robot_mission full_mission.launch.py "${launch_args[@]}" &
    LAUNCH_PID=$!
  fi

  set +e
  wait "${LAUNCH_PID}"
  local rc=$?
  set -e

  trap - INT TERM
  cleanup

  if [[ "${RECORD_METRICS}" == true ]]; then
    log_info "Gerando resumo de métricas em ${METRICS_DIR}/resumo_metricas.txt..."
    "${SCRIPT_DIR}/coletar_evidencias.sh" --summarize --out "${METRICS_DIR}"
    log_ok "Logs e métricas salvos em ${METRICS_DIR}/"
    exit 0
  fi

  exit "${rc}"
}

main "$@"
