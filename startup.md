sudo ip addr add 192.168.1.100/24 dev enp2s0
sudo ip link set enp2s0 up        #需根据实际网卡配置

ping 192.168.1.176        #激光雷达ip

sudo ip link set can0 down
sudo ip link set can0 type can bitrate 500000
sudo ip link set can0 up