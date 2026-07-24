#!/bin/bash
# ============================================================================
#  build-docker.sh -- Firmware-Build im Container, ohne lokale Toolchain
# ----------------------------------------------------------------------------
#  Baut (einmalig) das Devcontainer-Image aus .devcontainer/ und kompiliert
#  darin Firmware + AxeOS-Frontend. Ergebnis: build/esp-miner.bin (Firmware,
#  OTA via POST /api/system/OTA) und build/www.bin (Web-UI, /api/system/OTAWWW).
#
#    ./build-docker.sh            # Build
#    ./build-docker.sh clean      # idf.py fullclean + Build
# ============================================================================
set -euo pipefail
cd "$(dirname "$0")"

IMAGE=espminer-build
docker image inspect "$IMAGE" >/dev/null 2>&1 || {
  echo ">> Baue Build-Image $IMAGE (einmalig) ..."
  docker build -t "$IMAGE" .devcontainer
}

CMD="git config --global --add safe.directory /project && idf.py build"
[ "${1:-}" = "clean" ] && CMD="git config --global --add safe.directory /project && idf.py fullclean && idf.py build"

docker run --rm -v "$PWD":/project -w /project -e HOME=/tmp "$IMAGE" \
  bash -lc "$CMD"

echo
echo ">> Artefakte:"
ls -la build/esp-miner.bin build/www.bin
