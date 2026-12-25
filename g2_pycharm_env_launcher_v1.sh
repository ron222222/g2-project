#!/usr/bin/env bash
# G2 4.1.5 PyCharm project-scoped launcher, v1.
# 中文说明：这是 IDE 启动层的 Expat 修复，不修改 GDK/ROS/Ubuntu 系统库。
# 用法: bash g2_pycharm_env_launcher_v1.sh /actual/path/to/pycharm
# 或:  PYCHARM_EXECUTABLE=/actual/path/to/pycharm bash g2_pycharm_env_launcher_v1.sh
# 注意：先完全退出所有现有 PyCharm 进程，再使用本入口启动。
set -euo pipefail

EXPAT=/usr/lib/x86_64-linux-gnu/libexpat.so.1
if [[ ! -r "$EXPAT" ]]; then
    printf 'HARD_BLOCKED: System Expat not readable: %s\n' "$EXPAT" >&2
    exit 70
fi

# 不污染普通 shell；只调整子进程 PyCharm及它创建的进程的环境。
# 先清除 IDE 自身从终端继承的 GDK LD_LIBRARY_PATH；201/203/205 的已验证
# Python bootstrap 会在自己的子进程内重新设置 GDK 搜索路径。
# LD_PRELOAD 必须在其重启新 Python 时仍可见。
preloads=()
if [[ -n "${LD_PRELOAD:-}" ]]; then
    # Linux loader LD_PRELOAD 支持空格与冒号分隔。
    original_preloads="${LD_PRELOAD//:/ }"
    read -r -a current_preloads <<< "$original_preloads"
    for token in "${current_preloads[@]}"; do
        [[ -n "$token" ]] || continue
        case "${token##*/}" in
            libexpat.so*)
                # 不接受路径未知或竞争版本，防止“看似修复、实际混库”。
                if [[ "$token" != "$EXPAT" ]]; then
                    printf 'HARD_BLOCKED: conflicting Expat preload: %s\n' "$token" >&2
                    exit 71
                fi
                ;;
            *) preloads+=("$token") ;;
        esac
    done
fi
# 显式拼接，避免数组为空时留下一些不可预期的分隔符。
new_preload="$EXPAT"
for token in "${preloads[@]}"; do new_preload+=" $token"; done

# 参数优先，其次环境变量，最后尝试 PATH 中常用 PyCharm 命令。
pycharm_bin="${1:-${PYCHARM_EXECUTABLE:-}}"
if [[ -n "$pycharm_bin" ]]; then
    if [[ "$pycharm_bin" == */* ]]; then
        [[ -x "$pycharm_bin" ]] || { printf 'HARD_BLOCKED: PyCharm launcher is not executable: %s\n' "$pycharm_bin" >&2; exit 72; }
    else
        pycharm_bin="$(command -v "$pycharm_bin" || true)"
        [[ -n "$pycharm_bin" ]] || { printf 'HARD_BLOCKED: PyCharm command unavailable\n' >&2; exit 72; }
    fi
else
    for candidate in pycharm pycharm-professional pycharm-community charm; do
        if command -v "$candidate" >/dev/null 2>&1; then
            pycharm_bin="$(command -v "$candidate")"
            break
        fi
    done
fi
if [[ -z "$pycharm_bin" ]]; then
    printf 'HARD_BLOCKED: Cannot locate PyCharm. Supply its launcher executable as argument.\n' >&2
    exit 72
fi

printf '[G2 IDE ENV] PyCharm launcher: %s\n' "$pycharm_bin"
printf '[G2 IDE ENV] Expat preload: %s\n' "$EXPAT"
printf '[G2 IDE ENV] LD_LIBRARY_PATH removed only for PyCharm process tree\n'
printf '[G2 IDE ENV] No robot command; no system or project source modification\n'
# 只为 PyCharm 及从它继承环境的运行配置设置 LD_PRELOAD。
# 不手工猜测 GDK binding 路径或网络变量；复用程序自身验证过的 bootstrap/env.sh。
unset LD_LIBRARY_PATH
export LD_PRELOAD="$new_preload"
shift_count=0
if [[ $# -gt 0 ]]; then shift_count=1; fi
if [[ "$shift_count" -eq 1 ]]; then shift; fi
exec "$pycharm_bin" "$@"
