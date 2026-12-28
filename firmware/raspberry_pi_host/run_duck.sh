#!/usr/bin/env bash
# =============================================================================
# @file    run_duck.sh
# @brief   工程部署或主机控制入口脚本
# @author  white
# @date    2026-12-28
# @version v1.0.0
# =============================================================================
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PYTHON_BIN="${MICRODUCK_PYTHON:-$HOME/microduck_pi4_deploy/.venv/bin/python}"

if [[ ! -x "$PYTHON_BIN" ]]; then
  PYTHON_BIN="$(command -v python3)"
fi

cmd="${1:-help}"
shift || true

case "$cmd" in
  verify)
    exec "$PYTHON_BIN" "$ROOT_DIR/scripts/verify_link.py" "$@"
    ;;
  calibrate-imu)
    exec "$PYTHON_BIN" "$ROOT_DIR/scripts/calibrate_imu_bias.py" "$@"
    ;;
  run)
    exec "$PYTHON_BIN" "$ROOT_DIR/scripts/run_rl.py" "$@"
    ;;
  *)
    echo "Usage: $0 {verify|calibrate-imu|run} [args...]"
    echo "  verify        : Ping baseboard, scan ID 0..14, benchmark >=50Hz SYNC rate"
    echo "  calibrate-imu : Measure stationary ICM-42670-P gyro bias & gravity alignment"
    echo "  run           : Run RL closed-loop controller (--mode monitor|stand|walk)"
    exit 1
    ;;
esac
