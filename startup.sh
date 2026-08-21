#!/bin/bash

# ==========================================
# LiDAR Network + CAN Initialization Script
# 先接底盘CAN，再接OpenArm CAN-FD
# ==========================================

# Configuration parameters

NET_IF="enp2s0"
LOCAL_IP="192.168.1.100/24"
LIDAR_IP="192.168.1.176"

CAN_IF="can0"
CAN_BITRATE="500000"


echo "========== Starting network configuration =========="

# Add IP address to network interface
sudo ip addr add ${LOCAL_IP} dev ${NET_IF} 2>/dev/null

# Enable network interface
sudo ip link set ${NET_IF} up


# ==========================================
# Check network interface configuration
# ==========================================

if ip addr show ${NET_IF} | grep -q "192.168.1.100"; then
    echo "✅ Network interface ${NET_IF} configured successfully: ${LOCAL_IP}"
else
    echo "❌ Failed to configure network interface ${NET_IF}"
    exit 1
fi


# ==========================================
# Check LiDAR connection
# ==========================================

echo "Checking LiDAR connection (${LIDAR_IP}) ..."

if ping -c 3 -W 1 ${LIDAR_IP} > /dev/null 2>&1
then
    echo "✅ LiDAR connection established (${LIDAR_IP})"
else
    echo "❌ Unable to reach LiDAR (${LIDAR_IP})"
    exit 1
fi



# ==========================================
# Configure CAN interface
# ==========================================

echo "========== Configuring CAN interface =========="


# Disable CAN interface
sudo ip link set ${CAN_IF} down

# Set CAN bitrate
sudo ip link set ${CAN_IF} type can bitrate ${CAN_BITRATE}

# Enable CAN interface
sudo ip link set ${CAN_IF} up


# Check CAN interface status

if ip link show ${CAN_IF} | grep -q "UP"; then
    echo "✅ CAN interface configured successfully: ${CAN_IF}, bitrate=${CAN_BITRATE}"
else
    echo "❌ Failed to start CAN interface"
    exit 1
fi


# ==========================================
# Configure OpenArm CAN-FD (can1 / can2) if present
# ==========================================

if ip link show can0 &>/dev/null \
    && ip link show can1 &>/dev/null \
    && ip link show can2 &>/dev/null; then
    echo "========== Configuring OpenArm CAN-FD (can1, can2) =========="

    sudo ip link set can1 down 2>/dev/null
    sudo ip link set can2 down 2>/dev/null

    sudo ip link set can1 type can bitrate 1000000 dbitrate 5000000 fd on
    sudo ip link set can2 type can bitrate 1000000 dbitrate 5000000 fd on
    sudo ip link set can1 up
    sudo ip link set can2 up

    if ip link show can1 | grep -q "UP" && ip link show can2 | grep -q "UP"; then
        echo "✅ CAN-FD configured: can1/can2 @ 1M/5M"
    else
        echo "❌ Failed to start can1/can2 CAN-FD"
        exit 1
    fi
else
    echo "ℹ️  can0/can1/can2 not all present; skip OpenArm CAN-FD setup"
fi


echo "========== All initialization completed successfully =========="
