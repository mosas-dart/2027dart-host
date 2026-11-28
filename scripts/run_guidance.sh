#!/usr/bin/env bash

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
BUILD_DIR="${PROJECT_ROOT}/build/guidance-app"
BUILD_DIR_SPECIFIED=0
SKIP_BUILD=0
APP_ARGUMENTS=()

usage() {
    cat <<'EOF'
用法：run_guidance.sh [构建选项] [--config PATH]

选项：
  --config PATH     选择配置文件；相对路径基于调用目录，不复制或覆盖文件
  --build-dir PATH   构建目录，默认 build/guidance-app
  --skip-build       跳过 CMake 配置和编译
  -h, --help         显示帮助

不指定 --config 时，源码版读取 config/mosas_guidance.conf，
安装版读取安装配置目录中的 mosas_guidance.conf（默认 <prefix>/etc/mosas/）。
设备、算法、输出和耗时统计开关均在对应文件中修改；构建选项仅用于源码树。
EOF
}

while (($# > 0)); do
    case "$1" in
        --config)
            [[ $# -ge 2 && -n "$2" && ${#APP_ARGUMENTS[@]} -eq 0 ]] || {
                echo "--config 需要一个非空路径，且只能指定一次" >&2; exit 2;
            }
            CONFIG_PATH="$2"
            [[ "${CONFIG_PATH}" = /* ]] || CONFIG_PATH="${PWD}/${CONFIG_PATH}"
            [[ -f "${CONFIG_PATH}" ]] || {
                echo "配置文件不存在：${CONFIG_PATH}" >&2; exit 2;
            }
            APP_ARGUMENTS=(--config "${CONFIG_PATH}")
            shift 2
            ;;
        --build-dir)
            [[ $# -ge 2 ]] || { echo "--build-dir 缺少值" >&2; exit 2; }
            BUILD_DIR="$2"
            BUILD_DIR_SPECIFIED=1
            shift 2
            ;;
        --skip-build)
            SKIP_BUILD=1
            shift
            ;;
        --help|-h)
            usage
            exit 0
            ;;
        *)
            echo "未知参数：$1；使用 --config PATH 选择配置文件" >&2
            usage >&2
            exit 2
            ;;
    esac
done

if [[ -f "${PROJECT_ROOT}/CMakeLists.txt" ]]; then
    # 切换工作目录前保留调用方指定的相对构建路径。
    [[ "${BUILD_DIR}" = /* ]] || BUILD_DIR="${PWD}/${BUILD_DIR}"
    if [[ "${SKIP_BUILD}" -eq 0 ]]; then
        cmake -S "${PROJECT_ROOT}" -B "${BUILD_DIR}" -DCMAKE_BUILD_TYPE=Release
        cmake --build "${BUILD_DIR}" --target mosas_guidance_app --parallel
    fi
    APP="${BUILD_DIR}/mosas_guidance_app"
else
    if [[ "${BUILD_DIR_SPECIFIED}" -ne 0 ]]; then
        echo "安装版不接受 --build-dir，请直接启动已安装程序" >&2
        exit 2
    fi
    APP="${SCRIPT_DIR}/mosas_guidance_app"
fi
if [[ ! -x "${APP}" ]]; then
    echo "找不到可执行文件：${APP}，请检查构建目录或安装是否完整" >&2
    exit 1
fi

cd "${PROJECT_ROOT}"
exec "${APP}" "${APP_ARGUMENTS[@]}"
