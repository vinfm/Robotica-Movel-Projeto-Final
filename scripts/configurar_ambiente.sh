#!/usr/bin/env bash
# ==============================================================================
# Preparo de ambiente para o Robô Coletor Autônomo (ROS 2 Humble / CycloneDDS)
#
# Verifica e aplica:
#   - Flag MULTICAST na interface de loopback (lo)
#   - Buffers de recepção UDP (net.core.rmem_max=26214400, rmem_default=8388608)
#   - Alerta para versão problemática ros-humble-tf2 0.25.23 (deadlock #995)
#   - Reinício do ros2 daemon para não reter slots DDS residuais
#
# Uso:
#   ./scripts/configurar_ambiente.sh            # Aplica apenas na sessão atual
#   ./scripts/configurar_ambiente.sh --persist  # Torna permanente no Ubuntu (boot)
#   ./scripts/configurar_ambiente.sh --check    # Apenas verifica sem alterar nada
#   ./scripts/configurar_ambiente.sh --help     # Exibe ajuda
# ==============================================================================

set -euo pipefail

REQ_RMEM_MAX=26214400
REQ_RMEM_DEF=8388608

MODE="session"
STOP_DAEMON=true

usage() {
  cat <<'EOF'
Uso: ./scripts/configurar_ambiente.sh [OPÇÕES]

Modos:
  (padrão)          Aplica multicast em lo e sysctl UDP apenas na sessão atual
  --persist         Grava configuração permanente no Ubuntu (/etc/sysctl.d/ e systemd)
  --check           Apenas verifica o ambiente e retorna 0 (ok) ou 1 (pendente)

Opções:
  --no-daemon-stop  Não executa 'ros2 daemon stop' ao final
  -h, --help        Exibe esta ajuda
EOF
}

log_info() { printf '\033[1;34m[ambiente]\033[0m %s\n' "$*"; }
log_ok()   { printf '\033[1;32m[ambiente]\033[0m %s\n' "$*"; }
log_warn() { printf '\033[1;33m[ambiente]\033[0m %s\n' "$*" >&2; }
log_err()  { printf '\033[1;31m[ambiente]\033[0m %s\n' "$*" >&2; }

parse_args() {
  while [[ $# -gt 0 ]]; do
    case "$1" in
      --persist)
        MODE="persist"
        shift
        ;;
      --check)
        MODE="check"
        shift
        ;;
      --no-daemon-stop)
        STOP_DAEMON=false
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
}

check_tf2_version() {
  if command -v dpkg-query >/dev/null 2>&1; then
    local tf2_ver
    tf2_ver="$(dpkg-query -W -f='${Version}' ros-humble-tf2 2>/dev/null || true)"
    if [[ "${tf2_ver}" == 0.25.23* ]]; then
      log_warn "Detectado ros-humble-tf2 ${tf2_ver} (regressão conhecida de deadlock ros2/geometry2#995)."
      log_warn "Atualize com: sudo apt update && sudo apt install --only-upgrade \$(dpkg-query -W -f='\${Package} ' 'ros-humble-tf2*' 'ros-humble-nav2*')"
    fi
  fi
}

check_network_state() {
  NEED_MULTICAST=false
  NEED_SYSCTL=false

  if ! ip link show lo 2>/dev/null | grep -q "MULTICAST"; then
    NEED_MULTICAST=true
  fi

  CUR_RMEM_MAX="$(sysctl -n net.core.rmem_max 2>/dev/null || echo 0)"
  CUR_RMEM_DEF="$(sysctl -n net.core.rmem_default 2>/dev/null || echo 0)"
  if (( CUR_RMEM_MAX < REQ_RMEM_MAX || CUR_RMEM_DEF < REQ_RMEM_DEF )); then
    NEED_SYSCTL=true
  fi
}

stop_ros_daemon_if_requested() {
  if [[ "${STOP_DAEMON}" == false ]]; then
    return
  fi
  if command -v ros2 >/dev/null 2>&1; then
    ros2 daemon stop >/dev/null 2>&1 || true
  elif [[ -f /opt/ros/humble/setup.bash ]]; then
    set +u
    # shellcheck disable=SC1091
    source /opt/ros/humble/setup.bash
    set -u
    ros2 daemon stop >/dev/null 2>&1 || true
  fi
}

apply_session() {
  if [[ "${NEED_MULTICAST}" == false && "${NEED_SYSCTL}" == false ]]; then
    log_ok "Loopback multicast e buffers UDP já estão configurados (rmem_max=${CUR_RMEM_MAX}, rmem_default=${CUR_RMEM_DEF})."
    stop_ros_daemon_if_requested
    return
  fi

  log_info "Aplicando ajustes de rede para a sessão atual (requer sudo)..."
  if [[ "${NEED_MULTICAST}" == true ]]; then
    sudo ip link set lo multicast on
    log_ok "Flag MULTICAST habilitada em lo."
  fi
  if [[ "${NEED_SYSCTL}" == true ]]; then
    sudo sysctl -w "net.core.rmem_max=${REQ_RMEM_MAX}" "net.core.rmem_default=${REQ_RMEM_DEF}" >/dev/null
    log_ok "Buffers UDP ajustados (rmem_max=${REQ_RMEM_MAX}, rmem_default=${REQ_RMEM_DEF})."
  fi
  stop_ros_daemon_if_requested
}

apply_persist() {
  log_info "Gravando configuração permanente de buffers UDP e multicast em lo (requer sudo)..."

  sudo tee /etc/sysctl.d/99-ros2-cyclonedds.conf >/dev/null <<EOF
net.core.rmem_max=${REQ_RMEM_MAX}
net.core.rmem_default=${REQ_RMEM_DEF}
EOF
  sudo sysctl --system >/dev/null
  log_ok "Arquivo /etc/sysctl.d/99-ros2-cyclonedds.conf instalado e aplicado."

  local ip_bin
  ip_bin="$(command -v ip || echo /usr/sbin/ip)"
  sudo tee /etc/systemd/system/lo-multicast.service >/dev/null <<EOF
[Unit]
Description=Enable multicast on loopback for ROS 2 CycloneDDS
After=network-pre.target

[Service]
Type=oneshot
ExecStart=${ip_bin} link set lo multicast on
RemainAfterExit=yes

[Install]
WantedBy=multi-user.target
EOF
  sudo systemctl daemon-reload
  sudo systemctl enable --now lo-multicast.service
  log_ok "Serviço /etc/systemd/system/lo-multicast.service habilitado e iniciado."

  stop_ros_daemon_if_requested
}

main() {
  parse_args "$@"
  check_tf2_version
  check_network_state

  case "${MODE}" in
    check)
      if [[ "${NEED_MULTICAST}" == true ]]; then
        log_info "PENDENTE: interface lo está SEM a flag MULTICAST."
      else
        log_ok "Interface lo está com MULTICAST ativo."
      fi
      if [[ "${NEED_SYSCTL}" == true ]]; then
        log_info "PENDENTE: buffers UDP abaixo do recomendado (rmem_max=${CUR_RMEM_MAX}, rmem_default=${CUR_RMEM_DEF}; esperado >= ${REQ_RMEM_MAX} / ${REQ_RMEM_DEF})."
      else
        log_ok "Buffers UDP adequados (rmem_max=${CUR_RMEM_MAX}, rmem_default=${CUR_RMEM_DEF})."
      fi
      if [[ "${NEED_MULTICAST}" == true || "${NEED_SYSCTL}" == true ]]; then
        exit 1
      fi
      exit 0
      ;;
    session)
      apply_session
      ;;
    persist)
      apply_persist
      ;;
  esac
}

main "$@"
