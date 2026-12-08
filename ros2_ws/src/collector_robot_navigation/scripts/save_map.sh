#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PKG_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"

if [[ $# -ge 1 ]]; then
  MAP_PREFIX="$1"
else
  # Se executado a partir do diretorio fonte, salva em maps/collector_house_map
  if [[ -d "${PKG_DIR}/maps" && -f "${PKG_DIR}/package.xml" ]]; then
    MAP_PREFIX="${PKG_DIR}/maps/collector_house_map"
  else
    MAP_PREFIX="$(pwd)/collector_house_map"
  fi
fi

MAP_DIR="$(dirname "${MAP_PREFIX}")"
MAP_BASE="$(basename "${MAP_PREFIX}")"
mkdir -p "${MAP_DIR}"

echo "[save_map] Salvando mapa SLAM em: ${MAP_PREFIX}.yaml / ${MAP_PREFIX}.pgm"

# Usa caminho relativo temporario no diretorio de destino para garantir que
# `image:` no arquivo YAML permaneca portatil (`<nome>.pgm`).
(
  cd "${MAP_DIR}"
  ros2 run nav2_map_server map_saver_cli \
    -f "${MAP_BASE}" \
    --ros-args \
    -p save_map_timeout:=10.0 \
    -p use_sim_time:=true
)

if [[ ! -f "${MAP_PREFIX}.yaml" || ! -f "${MAP_PREFIX}.pgm" ]]; then
  echo "[save_map] ERRO: arquivos ${MAP_PREFIX}.yaml / .pgm nao foram gerados." >&2
  exit 1
fi

echo "[save_map] Mapa salvo com sucesso:"
ls -lh "${MAP_PREFIX}.yaml" "${MAP_PREFIX}.pgm"
grep -E "^(image|resolution|origin):" "${MAP_PREFIX}.yaml" || true
