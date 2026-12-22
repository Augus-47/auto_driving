#!/usr/bin/env bash
# [新增代码-开始] 默认回放 mapping_bag_02，每次输出到独立目录。
set -eo pipefail
# [旧代码-已注释] workspace=/home/nvidia/auto_driving
root="$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")"
workspace="$(cd "$root/../../.." && pwd)"
# [旧代码-已注释] config="$workspace/src/localization/lightning-lm/config/rslidar16_corridor.yaml"
# [旧代码-已注释] bag="$workspace/mapping_bag_02"
config="$root/config/default.yaml"
bag="${1:-$workspace/mapping_bag_02}"
if (( $# > 1 )) || [[ ! -r "$bag/metadata.yaml" ]]; then
  printf '请提供包含 metadata.yaml 的 ROS 2 bag 目录。当前路径为 %s\n' "$bag" >&2
  exit 1
fi
bag="$(cd "$bag" && pwd)"
[[ -r "$config" ]] || { echo "找不到配置文件 $config" >&2; exit 1; }
cd "$workspace"
source /opt/ros/humble/setup.bash
source install/setup.bash
# [旧代码-已注释] test -r "$config" && test -r "$bag/metadata.yaml" || { echo "找不到走廊配置或数据包" >&2; exit 1; }
mkdir -p "$workspace/data"
run_dir="$(mktemp -d "$workspace/data/corridor_$(date +%Y%m%d_%H%M%S)_XXXXXX")"
cd "$run_dir"
# [旧代码-已注释] printf '本次配置 %s\n本次地图目录 %s/data/new_map\n' "$config" "$run_dir"
printf '本次配置 %s\n输入数据 %s\n本次地图目录 %s/data/new_map\n' "$config" "$bag" "$run_dir"
cp "$config" used.yaml
# [旧代码-已注释] 旧版依赖程序在当前目录下生成 data/new_map。
# OMP_NUM_THREADS=3 OPENBLAS_NUM_THREADS=1 ros2 run lightning run_slam_offline \
#   --logtostderr --config "$config" --input_bag "$bag" 2>&1 | tee slam.log
# [新增代码-开始] 显式使用独立输出目录，兼容原来的脚本调用。
OMP_NUM_THREADS=3 OPENBLAS_NUM_THREADS=1 ros2 run lightning run_slam_offline \
  --logtostderr --config "$config" --input_bag "$bag" \
  --output_dir "$run_dir/data/new_map" 2>&1 | tee slam.log
# [新增代码-结束]
test -s data/new_map/map.pgm
grep -E 'init laser mapping from|success:|loop outliers:|Final XY distance' slam.log || true
printf '本次地图 %s/data/new_map/map.pgm\n' "$run_dir"
# [新增代码-结束]
