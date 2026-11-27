#!/usr/bin/env bash
set -euo pipefail
imu_backup_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
cmake -S "$imu_backup_root/native" -B "$imu_backup_root/.build" -DCMAKE_BUILD_TYPE=Release
cmake --build "$imu_backup_root/.build" -j2
