#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DEBUG_DIR="${SCRIPT_DIR}/agv_vision/stm32_debug"
VENV_DIR="${HOME}/.venvs/agv-stm32-debug"
CONDA_ENV_NAME="agv-stm32-debug"
REQ_FILE="${DEBUG_DIR}/requirements.txt"

usage() {
    cat <<'EOF'
用法: ./start_stm32_debug.sh [面板] [传输方式]

面板（默认 debug）:
  debug     通用调参 / 波形 / UART4 屏幕记录 (dbg_panel.py)
  mission   跑点与全流程面板 (mission_panel.py)
  action    四状态机 Case 调参面板 (action_tuner.py)
  sim       跑点离线仿真 (mission_panel.py --simulate)

传输方式（默认 ble，sim 模式忽略）:
  ble       BLE GATT 蓝牙调试（不占用串口，默认）
  spp       蓝牙串口 SPP / 115200 USB (--bt04)
  usb       USB 串口直连

示例:
  ./start_stm32_debug.sh                # 启动通用调参面板 (BLE)
  ./start_stm32_debug.sh mission        # 启动跑点面板 (BLE)
  ./start_stm32_debug.sh action         # 启动四状态机调参面板 (BLE)
  ./start_stm32_debug.sh sim            # 启动离线仿真
EOF
}

if [[ "${1:-}" == "-h" || "${1:-}" == "--help" ]]; then
    usage
    exit 0
fi

PANEL="${1:-debug}"
TRANSPORT="${2:-ble}"

case "${PANEL}" in
    debug)   TARGET_SCRIPT="${DEBUG_DIR}/dbg_panel.py" ;;
    mission) TARGET_SCRIPT="${DEBUG_DIR}/mission_panel.py" ;;
    action)  TARGET_SCRIPT="${DEBUG_DIR}/action_tuner.py" ;;
    sim)     TARGET_SCRIPT="${DEBUG_DIR}/mission_panel.py" ;;
    *)
        echo "未知面板: ${PANEL}" >&2
        usage
        exit 1
        ;;
esac

EXTRA_ARGS=()
if [[ "${PANEL}" == "sim" ]]; then
    EXTRA_ARGS+=("--simulate")
else
    case "${TRANSPORT}" in
        ble) EXTRA_ARGS+=("--ble") ;;
        spp) EXTRA_ARGS+=("--bt04") ;;
        usb) ;;
        *)
            echo "未知传输方式: ${TRANSPORT}" >&2
            usage
            exit 1
            ;;
    esac
fi

deps_ok() {
    "$1" -c "import PyQt5, pyqtgraph, serial, numpy, bleak" >/dev/null 2>&1
}

find_conda_bin() {
    if command -v conda >/dev/null 2>&1; then
        command -v conda
        return 0
    fi
    for candidate in "${HOME}/miniconda3/bin/conda" "${HOME}/anaconda3/bin/conda"; do
        if [[ -x "${candidate}" ]]; then
            echo "${candidate}"
            return 0
        fi
    done
    return 1
}

PYTHON_BIN="${AGV_DEBUG_PYTHON:-}"

# 1. 若未显式指定 AGV_DEBUG_PYTHON，优先检查已可用的 venv 或 conda 环境
if [[ -z "${PYTHON_BIN}" ]]; then
    if [[ -x "${VENV_DIR}/bin/python" ]] && deps_ok "${VENV_DIR}/bin/python"; then
        PYTHON_BIN="${VENV_DIR}/bin/python"
    elif CONDA_BIN="$(find_conda_bin)"; then
        CONDA_BASE="$("${CONDA_BIN}" info --base)"
        CONDA_PY="${CONDA_BASE}/envs/${CONDA_ENV_NAME}/bin/python"
        if [[ ! -x "${CONDA_PY}" ]]; then
            echo "[stm32_debug] 正在通过 conda 创建环境 ${CONDA_ENV_NAME}..."
            "${CONDA_BIN}" create -y -n "${CONDA_ENV_NAME}" python=3.10
        fi
        if ! deps_ok "${CONDA_PY}"; then
            echo "[stm32_debug] 正在安装面板依赖到 ${CONDA_ENV_NAME}..."
            "${CONDA_PY}" -m pip install -r "${REQ_FILE}"
        fi
        PYTHON_BIN="${CONDA_PY}"
    else
        # 无 conda 时使用 python3 -m venv，若残缺则重建
        if [[ -d "${VENV_DIR}" ]] && ! "${VENV_DIR}/bin/python" -m pip --version >/dev/null 2>&1; then
            echo "[stm32_debug] 检测到残缺虚拟环境 ${VENV_DIR}，正在清理重建..."
            rm -rf "${VENV_DIR}"
        fi
        if [[ ! -x "${VENV_DIR}/bin/python" ]]; then
            echo "[stm32_debug] 正在创建虚拟环境 ${VENV_DIR}..."
            if ! python3 -m venv "${VENV_DIR}"; then
                rm -rf "${VENV_DIR}"
                echo "[stm32_debug] 创建 venv 失败，请先执行: sudo apt install -y python3-venv" >&2
                exit 1
            fi
        fi
        if ! deps_ok "${VENV_DIR}/bin/python"; then
            "${VENV_DIR}/bin/python" -m pip install -r "${REQ_FILE}"
        fi
        PYTHON_BIN="${VENV_DIR}/bin/python"
    fi
fi

export PYQTGRAPH_QT_LIB="PyQt5"

# 若未设置 AGV_STM32_ROOT，自动探测本机 STM32 固件工程目录（用于离线仿真及源码参数读写）
if [[ -z "${AGV_STM32_ROOT:-}" ]]; then
    for candidate in \
        "${HOME}/下载/agv_stm32_v1.0_0x42grab" \
        "${HOME}/Downloads/agv_stm32_v1.0_0x42grab"; do
        if [[ -f "${candidate}/USER/dbg_link.c" && -d "${candidate}/RCSLIB" ]]; then
            export AGV_STM32_ROOT="${candidate}"
            break
        fi
    done
fi

exec "${PYTHON_BIN}" "${TARGET_SCRIPT}" "${EXTRA_ARGS[@]}"
