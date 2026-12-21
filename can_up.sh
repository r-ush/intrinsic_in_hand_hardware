#!/bin/bash
# Bring up both CANable adapters (slcan firmware) at 1 Mbps with fixed names:
#   serial ...A15650 -> can0,  serial ...725650 -> can1
# Run:  sudo bash ~/kotaiho/in_hand_project/can_up.sh
set -u
declare -A NAMES=([207335A15650]=can0 [207835725650]=can1)

pkill slcand 2>/dev/null
sleep 0.5
for serial in "${!NAMES[@]}"; do
    name=${NAMES[$serial]}
    dev=$(ls /dev/serial/by-id/*CANable*"$serial"* 2>/dev/null | head -1)
    if [ -z "$dev" ]; then
        echo "$name: CANable $serial 이 안 보입니다 (USB 확인)"
        continue
    fi
    slcand -o -c -s8 "$dev" "$name"
    sleep 0.5
    ip link set "$name" up && echo "$name: UP ($(readlink -f "$dev"), 1 Mbps)"
done
sleep 1  # slcan needs a moment before the link reports UP
ip -br link | grep can
