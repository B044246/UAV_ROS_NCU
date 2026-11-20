#!/usr/bin/env bash
# ==============================================================================
# 翔大 H7V1 實體飛控板 Linux / Dev Container 串口權限與環境配置腳本
# 專案：UAV_ROS_NCU (國立中央大學無人機專題)
# ==============================================================================

set -e

echo -e "\033[1;36m====================================================================\033[0m"
echo -e "\033[1;33m       🛸 翔大 H7V1 飛控板 (STM32H7) Linux 串口診斷與配置工具         \033[0m"
echo -e "\033[1;36m====================================================================\033[0m"

echo -e "\n\033[1;32m[1/3] 檢查當前系統串口裝置...\033[0m"
SERIAL_DEVS=$(ls /dev/ttyACM* /dev/ttyUSB* 2>/dev/null || true)

if [ -z "$SERIAL_DEVS" ]; then
    echo -e "  \033[1;33mℹ️ 尚未偵測到硬體直通 /dev/ttyACM*，正在啟動免 usbipd 虛擬串口橋接守護程序...\033[0m"
    SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
    if [ -f "$SCRIPT_DIR/h7v1_com_udp_bridge.py" ]; then
        if [ -d /run/systemd/system ] && sudo -n systemctl status h7v1-wsl-pty.service >/dev/null 2>&1; then
            sudo -n systemctl restart h7v1-wsl-pty.service 2>/dev/null || true
        else
            sudo -n pkill -f "[h]7v1_com_udp_bridge.py" 2>/dev/null || pkill -f "[h]7v1_com_udp_bridge.py" 2>/dev/null || true
            nohup sudo -n python3 "$SCRIPT_DIR/h7v1_com_udp_bridge.py" --wsl-pty </dev/null >/tmp/h7v1_wsl_pty.log 2>&1 &
        fi
        sleep 1
        SERIAL_DEVS=$(ls /dev/ttyACM* /dev/ttyUSB* 2>/dev/null || true)
    fi
fi

if [ -z "$SERIAL_DEVS" ]; then
    echo -e "  \033[1;31m⚠️ 尚未偵測到任何 /dev/ttyACM* 或 /dev/ttyUSB* 裝置！\033[0m"
    echo -e "  提示："
    echo -e "  • 若在 Windows + WSL2 環境，請在 Windows 執行："
    echo -e "    \033[1;36mpython scripts\\h7v1_com_udp_bridge.py --port COM3\033[0m"
    echo -e "  • 或使用 usbipd 透傳設備：\033[1;36musbipd attach --wsl --busid <BUSID>\033[0m"
else
    echo -e "  \033[1;32m✅ 偵測到以下可用串口：\033[0m"
    for dev in $SERIAL_DEVS; do
        echo -e "    👉 $dev ($(readlink -f "$dev"))"
    done
fi

echo -e "\n\033[1;32m[2/3] 配置串口讀寫權限 (chmod 666 & dialout)...\033[0m"
for dev in $SERIAL_DEVS; do
    echo "  正在檢查/賦予讀寫權限: $dev"
    if [ ! -r "$dev" ] || [ ! -w "$dev" ]; then
        sudo -n chmod 666 "$dev" 2>/dev/null || chmod 666 "$dev" 2>/dev/null || true
    fi
done

CURRENT_USER=$(whoami)
if groups "$CURRENT_USER" | grep &>/dev/null '\bdialout\b'; then
    echo -e "  \033[1;32m✅ 使用者 $CURRENT_USER 已在 dialout 群組中。\033[0m"
else
    echo "  正在將使用者 $CURRENT_USER 加入 dialout 群組..."
    sudo -n usermod -aG dialout "$CURRENT_USER" 2>/dev/null || true
fi

echo -e "\n\033[1;32m[3/3] 測試啟動指令指引...\033[0m"
TARGET_PORT=$(echo "$SERIAL_DEVS" | head -n 1)
if [ -z "$TARGET_PORT" ]; then
    TARGET_PORT="/dev/ttyACM0"
fi

echo -e "  一鍵啟動 翔大 H7V1 實機對接節點與即時儀表板："
echo -e "  \033[1;33mros2 launch drone_description hardware_h7v1.launch.py port:=$TARGET_PORT baud:=921600\033[0m"
echo -e "\033[1;36m====================================================================\033[0m\n"
