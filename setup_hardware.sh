#!/bin/bash
# AgileX RANGER MINI 3.0 + Livox Mid-360 (Mid360s) 实车硬件环境检查与配置脚本
# 依据《松灵 RANGER MINI 3.0 底盘与 Livox Mid-360 激光雷达集成配置全指南》适配 ROS 2 Humble 工作空间
set -u

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MID360_CFG="${SCRIPT_DIR}/ros2_ws/src/ranger_nav/config/MID360_config.json"

CAN_IFACE="can0"
CAN_BITRATE="500000"
HOST_IP="192.168.1.50"
HOST_PREFIX="24"
LIDAR_IP="192.168.1.113"

usage() {
    cat <<EOF
用法:
  ./setup_hardware.sh [--check]              仅只读检查实车硬件/网络/CAN/配置状态 (默认)
  ./setup_hardware.sh --check --strict       若任意关键硬件未就绪则返回非0退出码
  ./setup_hardware.sh --can [can0]           加载 gs_usb 并激活 CAN (bitrate 500000)
  ./setup_hardware.sh --net <eth_iface>      为有线网卡配置 ${HOST_IP}/${HOST_PREFIX}、广播/组播路由及 UFW 端口
  ./setup_hardware.sh --all <eth_iface>      同时配置 CAN (--can) 与有线网络 (--net <eth_iface>)

示例:
  ./setup_hardware.sh
  ./setup_hardware.sh --can
  ./setup_hardware.sh --net enp3s0
  ./setup_hardware.sh --all enp3s0
EOF
}

setup_can() {
    local iface="${1:-$CAN_IFACE}"
    echo ">>> [CAN] 加载 gs_usb 并配置 ${iface} (bitrate=${CAN_BITRATE})..."
    sudo modprobe can || true
    sudo modprobe can_raw || true
    sudo modprobe gs_usb
    sudo ip link set "${iface}" down 2>/dev/null || true
    sudo ip link set "${iface}" up type can bitrate "${CAN_BITRATE}"
    ip -details link show "${iface}"
    echo "✓ CAN 接口 ${iface} 已配置完成"
}

setup_net() {
    local eth_iface="$1"
    if [ -z "${eth_iface}" ]; then
        echo "✗ 请指定有线网卡名称，例如: ./setup_hardware.sh --net enp3s0"
        ip -br link show
        exit 1
    fi
    if ! ip link show "${eth_iface}" >/dev/null 2>&1; then
        echo "✗ 未找到网卡接口: ${eth_iface}"
        ip -br link show
        exit 1
    fi
    echo ">>> [NET] 为有线网卡 ${eth_iface} 配置 IP ${HOST_IP}/${HOST_PREFIX}..."
    if ! ip -4 addr show dev "${eth_iface}" | grep -q "${HOST_IP}/${HOST_PREFIX}"; then
        sudo ip addr add "${HOST_IP}/${HOST_PREFIX}" dev "${eth_iface}" || true
    fi
    sudo ip link set "${eth_iface}" up
    echo ">>> [NET] 配置多网卡共存静态路由 (255.255.255.255/32 & 224.0.0.0/4 -> ${eth_iface})..."
    sudo ip route replace 255.255.255.255/32 dev "${eth_iface}"
    sudo ip route replace 224.0.0.0/4 dev "${eth_iface}"
    if command -v ufw >/dev/null 2>&1; then
        echo ">>> [NET] 放行 Livox UDP 端口 56000:56501..."
        sudo ufw allow 56000:56501/udp >/dev/null 2>&1 || true
    fi
    echo "✓ 网卡 ${eth_iface} 与静态路由已就绪"
}

check_all() {
    local strict="${1:-false}"
    local failures=0

    echo "============================================================"
    echo " Ranger Mini 3.0 + Livox Mid-360 (Mid360s) 实车联调检查"
    echo "============================================================"

    # 1. Config JSON check
    if [ -f "${MID360_CFG}" ] && grep -q '"Mid360s"' "${MID360_CFG}" && grep -q "${LIDAR_IP}" "${MID360_CFG}" && grep -q "${HOST_IP}" "${MID360_CFG}"; then
        echo "✓ [配置] MID360_config.json 已适配 Mid360s (${LIDAR_IP} <-> ${HOST_IP})"
    else
        echo "✗ [配置] MID360_config.json 缺失或未包含 Mid360s/${LIDAR_IP}/${HOST_IP}: ${MID360_CFG}"
        failures=$((failures + 1))
    fi

    # 2. CAN interface check
    if ip link show "${CAN_IFACE}" >/dev/null 2>&1; then
        local can_info
        can_info="$(ip -details link show "${CAN_IFACE}" 2>/dev/null)"
        if echo "${can_info}" | grep -q "state UP" && echo "${can_info}" | grep -q "bitrate ${CAN_BITRATE}"; then
            echo "✓ [CAN]  ${CAN_IFACE} 已处于 UP 状态 (bitrate=${CAN_BITRATE})"
        else
            echo "⚠ [CAN]  ${CAN_IFACE} 存在但未正常 UP/500000；请运行: ./setup_hardware.sh --can"
            failures=$((failures + 1))
        fi
    else
        echo "⚠ [CAN]  未检测到 ${CAN_IFACE} (请插好 USB-CAN 适配器后运行 ./setup_hardware.sh --can)"
        failures=$((failures + 1))
    fi

    # 3. Wired Ethernet IP & static routes check
    local net_iface=""
    net_iface="$(ip -o -4 addr show | awk -v ip="${HOST_IP}/" '$0 ~ ip {print $2; exit}')"
    if [ -n "${net_iface}" ]; then
        echo "✓ [网络] 检测到有线网口 ${net_iface} 已配置 ${HOST_IP}"
        if ip route show | grep -q "255.255.255.255.*dev ${net_iface}" && ip route show | grep -q "224.0.0.0/4.*dev ${net_iface}"; then
            echo "✓ [路由] 已存在 255.255.255.255 与 224.0.0.0/4 静态路由 (${net_iface})"
        else
            echo "⚠ [路由] 建议补充静态路由防止多网卡发现超时: ./setup_hardware.sh --net ${net_iface}"
        fi
    else
        echo "⚠ [网络] 未检测到 ${HOST_IP}；可用有线网口列表:"
        ip -br link show | sed 's/^/         /'
        echo "         请运行: ./setup_hardware.sh --net <你的有线网卡名>"
        failures=$((failures + 1))
    fi

    # 4. LiDAR ping check
    if ping -c 1 -W 1 "${LIDAR_IP}" >/dev/null 2>&1; then
        echo "✓ [雷达] Livox Mid-360 (${LIDAR_IP}) ICMP 连通正常"
    else
        echo "⚠ [雷达] ping ${LIDAR_IP} 不通 (未插雷达或尚未配置 ${HOST_IP} 网段)"
        failures=$((failures + 1))
    fi

    # 5. Built packages check
    if [ -x "${SCRIPT_DIR}/install/livox_ros_driver2/lib/livox_ros_driver2/livox_ros_driver2_node" ] \
       && [ -x "${SCRIPT_DIR}/ros2_ws/install/ranger_base/lib/ranger_base/ranger_base_node" ]; then
        echo "✓ [编译] livox_ros_driver2 与 ranger_base 节点均已就绪"
    else
        echo "✗ [编译] 缺少已编译节点 (livox_ros_driver2_node 或 ranger_base_node)"
        failures=$((failures + 1))
    fi

    echo "============================================================"
    echo "安全提示: 自动导航前请确认遥控器 SWB=上拨(指令控制模式), SWC=上拨(解除驻车)"
    echo "启动命令:"
    echo "  source ${SCRIPT_DIR}/setup_env.sh"
    echo "  建图: ros2 launch ranger_nav real_mapping.launch.py"
    echo "  导航: ros2 launch ranger_nav real_icp_navigation.launch.py"
    echo "============================================================"

    if [ "${strict}" = "true" ] && [ "${failures}" -gt 0 ]; then
        return 1
    fi
    return 0
}

DO_CAN="false"
DO_NET="false"
DO_CHECK="false"
STRICT="false"
ETH_IFACE=""

if [ "$#" -eq 0 ]; then
    DO_CHECK="true"
fi

while [ "$#" -gt 0 ]; do
    case "$1" in
        -h|--help)
            usage
            exit 0
            ;;
        --check)
            DO_CHECK="true"
            shift
            ;;
        --strict)
            STRICT="true"
            shift
            ;;
        --can)
            DO_CAN="true"
            if [ "${2:-}" != "" ] && [[ "${2:-}" != -* ]]; then
                CAN_IFACE="$2"
                shift
            fi
            shift
            ;;
        --net)
            DO_NET="true"
            ETH_IFACE="${2:-}"
            if [ -z "${ETH_IFACE}" ]; then
                echo "✗ --net 需要参数 <eth_iface>"
                exit 1
            fi
            shift 2
            ;;
        --all)
            DO_CAN="true"
            DO_NET="true"
            ETH_IFACE="${2:-}"
            if [ -z "${ETH_IFACE}" ]; then
                echo "✗ --all 需要参数 <eth_iface>"
                exit 1
            fi
            shift 2
            ;;
        *)
            echo "未知参数: $1"
            usage
            exit 1
            ;;
    esac
done

if [ "${DO_CAN}" = "true" ]; then
    setup_can "${CAN_IFACE}"
fi
if [ "${DO_NET}" = "true" ]; then
    setup_net "${ETH_IFACE}"
fi
if [ "${DO_CHECK}" = "true" ] || { [ "${DO_CAN}" = "false" ] && [ "${DO_NET}" = "false" ]; }; then
    check_all "${STRICT}"
fi
