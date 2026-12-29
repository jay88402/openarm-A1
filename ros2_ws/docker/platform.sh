#!/usr/bin/env bash
# 平台偵測（給 docker/build.sh、docker/run.sh source 用，不單獨執行）。
#
# 輸出其中一個：
#   thor  —— Jetson AGX Thor（JetPack 7 / L4T R38+，主機 Ubuntu 24.04）
#            CUDA 13 base + nvidia runtime，可本機 GPU 推論
#   orin  —— Jetson AGX Orin（JetPack 6 / L4T R36，主機 Ubuntu 22.04）
#            ubuntu:24.04 base、絕不掛 nvidia runtime（掛了容器會秒退）
#   pc    —— 一般 x86_64 / arm64 電腦（筆電、桌機；主機 22.04 或 24.04 都可）
#            ubuntu:24.04 base；有 NVIDIA 顯卡 + nvidia-container-toolkit 時自動掛 GPU
#
# 不管哪個平台，容器內一律是 Ubuntu 24.04 + ROS 2 Jazzy + Python 3.12。
# 主機是 22.04 還是 24.04 只影響「主機要裝 Docker」這件事，程式碼完全不用分版本。
#
# 判斷錯了或想強制：PLATFORM=orin ./run.sh

detect_platform() {
    if [ -n "${PLATFORM:-}" ]; then
        case "${PLATFORM}" in
            thor|orin|pc) echo "${PLATFORM}"; return 0 ;;
            *) echo "✗ PLATFORM=${PLATFORM} 不認得（可用：thor / orin / pc）" >&2; return 1 ;;
        esac
    fi

    # 1) 裝置樹的機型字串最直接（Jetson 都有）
    # 兩個探測檔的路徑可用環境變數換掉，只為了測試用
    local model_file="${_OPENARM_DT_MODEL:-/proc/device-tree/model}"
    local tegra_file="${_OPENARM_TEGRA_RELEASE:-/etc/nv_tegra_release}"
    local model=""
    if [ -r "${model_file}" ]; then
        model="$(tr -d '\0' < "${model_file}" 2>/dev/null || true)"
    fi
    case "${model}" in
        *Thor*) echo thor; return 0 ;;
        *Orin*) echo orin; return 0 ;;
    esac

    # 2) 退而求其次：L4T 版本號（R36 = JetPack 6 = Orin 世代，R38+ = JetPack 7 = Thor）
    if [ -r "${tegra_file}" ]; then
        local rel
        rel="$(sed -n 's/^# R\([0-9][0-9]*\).*/\1/p' "${tegra_file}" | head -n1)"
        if [ -n "${rel}" ] && [ "${rel}" -ge 38 ]; then echo thor; else echo orin; fi
        return 0
    fi

    # 3) 其餘一律當一般電腦
    echo pc
}

# 一般電腦是否能掛 NVIDIA GPU（給 pc 平台用；Jetson 不走這裡）
pc_has_nvidia_gpu() {
    command -v nvidia-smi >/dev/null 2>&1 || return 1
    nvidia-smi -L >/dev/null 2>&1 || return 1
    docker info 2>/dev/null | grep -qiE 'Runtimes:.*nvidia' || return 1
    return 0
}
