#!/usr/bin/env bash
# =============================================================================
# @file    keys.sh
# @brief   工程部署或主机控制入口脚本
# @author  white
# @date    2026-12-28
# @version v1.0.0
# =============================================================================
set -eu
cd "$(dirname "$0")"
export OPENBLAS_NUM_THREADS=1
if [[ "$#" == 1 && "$1" == --axes ]]; then
    exec "$HOME/microduck_pi4_deploy/.venv/bin/python" -B -m microduck_host.axis_check
fi
exec "$HOME/microduck_pi4_deploy/.venv/bin/python" -B -m microduck_host.motion_keys "$@"
