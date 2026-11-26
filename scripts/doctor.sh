#!/usr/bin/env bash
# Check both environments and the robot link. Exits non-zero if anything is missing.
set -u
cd "$(dirname "$0")/.."
fail=0
MAMBA=/opt/homebrew/opt/micromamba/bin/micromamba
ROBOT_IP="${ROBOT_IP:-10.42.0.1}"
OLLAMA="${OLLAMA_HOST:-http://localhost:11434}"

check() {
    local label="$1"; shift
    printf "  %-46s " "$label"
    if "$@" >/dev/null 2>&1; then echo "OK"; else echo "FAIL"; fail=1; fi
}

has_model() {
    curl -sf "$OLLAMA/api/tags" | grep -q "\"name\":\"$1\""
}

echo "The app (uv):"
check "uv installed"                      which uv
check ".venv exists"                      test -x .venv/bin/python
check "app imports"                       .venv/bin/python -c 'import fastapi, uvicorn, httpx, websockets, ollama'

echo
echo "Ollama:"
check "Ollama answers"                    curl -sf "$OLLAMA/api/tags"
check "lfm3-omni pulled"                  has_model "lfm3-omni:latest"
check "embeddinggemma-2:440m-nvfp4-text-vision pulled" \
                                          has_model "embeddinggemma-2:440m-nvfp4-text-vision"

echo
echo "ros_env (micromamba, the bridge):"
check "micromamba installed"              test -x "$MAMBA"
check "ros_env exists"                    bash -c "$MAMBA env list | grep -q '^ *ros_env[[:space:]]'"
check "rospy"                             $MAMBA run -n ros_env python -c 'import rospy'
check "fastapi"                           $MAMBA run -n ros_env python -c 'import fastapi'
check "uvicorn"                           $MAMBA run -n ros_env python -c 'import uvicorn'
check "pydantic"                          $MAMBA run -n ros_env python -c 'import pydantic'
check "catkin_ws built (make build-bridge)" test -f catkin_ws/devel/setup.bash

echo
echo "The robot (only when he is switched on):"
check "hosts entry: $ROBOT_IP linaro-alip" bash -c "grep -Eq '^[[:space:]]*$ROBOT_IP[[:space:]]+.*linaro-alip' /etc/hosts"
check "robot answers ping ($ROBOT_IP)"    ping -c1 -t1 "$ROBOT_IP"

if [[ $fail -ne 0 ]]; then
    echo
    echo "Some checks failed."
    echo "  The app            → make sync"
    echo "  Ollama models      → ollama pull <name>"
    echo "  ros_env, catkin_ws → make sync-bridge, then make build-bridge"
    echo "  hosts entry        → add '$ROBOT_IP linaro-alip' to /etc/hosts"
    exit 1
fi
echo
echo "All good."
