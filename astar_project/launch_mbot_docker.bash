#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
if [[ $# -eq 0 ]]; then
    echo "Usage: bash launch_mbot_docker.bash --host MBOT_HOST --port 5005 --goal X Y [--execute]" >&2
    exit 2
fi
docker build --file Dockerfile.mbot --tag autorob-mbot .
exec docker run --rm --init autorob-mbot "$@"
