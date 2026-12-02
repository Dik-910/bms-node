#!/usr/bin/env bash
# 从 can-node 同步协议栈与参数区源码。改协议栈时用，不要手改 bms-node 里的副本。
set -euo pipefail

CAN=${1:-/home/dikl/work/can-node}
DST=$(cd "$(dirname "$0")/.." && pwd)

[ -d "$CAN/src" ] || { echo "can-node not found at $CAN"; exit 1; }

mkdir -p "$DST/src/nvm" "$DST/src/util"

# CAN 驱动与协议栈
cp "$CAN/src/can/can_driver.h" "$CAN/src/can/can_driver.c" \
   "$CAN/src/can/can_driver_stub.c" "$CAN/src/can/can_driver_socketcan.c" "$DST/src/can/"
cp "$CAN/src/net/isotp.h" "$CAN/src/net/isotp.c" "$DST/src/net/"
cp "$CAN/src/uds/uds.h" "$CAN/src/uds/uds.c" \
   "$CAN/src/uds/dtc.h" "$CAN/src/uds/dtc.c" "$DST/src/uds/"
cp "$CAN/src/app/node_health.h" "$CAN/src/app/node_health.c" "$DST/src/app/"

# 参数区：nvm_store 负责双页交替与掉电回退，nvm_file 是 PC 侧块设备，
# crc32 被 nvm_store 用来校验页头。这三样是一组，少一样都编不过。
cp "$CAN/src/nvm/nvm.h" "$CAN/src/nvm/nvm_store.h" "$CAN/src/nvm/nvm_store.c" \
   "$CAN/src/nvm/nvm_file.h" "$CAN/src/nvm/nvm_file.c" "$DST/src/nvm/"
cp "$CAN/src/util/crc32.h" "$CAN/src/util/crc32.c" "$DST/src/util/"

SHA=$(git -C "$CAN" rev-parse --short HEAD)
sed -i "s/\*\*[0-9a-f]\{7,\}\*\*/**$SHA**/" "$DST/src/PROTOCOL_STACK.md"

echo "synced protocol stack from can-node@$SHA"
echo "now run: make test"
