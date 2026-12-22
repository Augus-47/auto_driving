# 原配置 + 时间软同步

以保留的 mapping_package 源码备份为基线恢复：RTAB-Map 原参数、相邻帧 ICP=true、原 EKF 配置。EKF 直接订阅 /wheel_odom 和 /imu_msg，不启动 motion_inputs。恢复备份中的 Grid 栅格生成参数；odom_sensor_sync 仍保留原 launch 默认值。

同步仅按 header 时间戳以 50ms 上限配对，原图原点云转发到 /sync/img 与 /sync/lidar；依据原 front_camera.yaml 发布同图像时间戳的 /sync/camera_info。不做额外去畸变，不覆盖传感器时间戳。取消重图像处理工作线程及其丢旧组逻辑。

保留已有 DDS 传输修复、Reliable 原始数据订阅、离线 use_sim_time 参数、进程级 Domain 7 隔离和已有数据库拒绝误追加保护。原车默认环境仍为 Domain 0，不需要手动 source。

以下命令需先关闭上一轮四个离线终端的任务，等数据库保存完毕。各命令各占一个新终端，最后才回放。不启动实时硬件。原始 bag、旧数据库均保留。

## 终端一：软同步
```bash
ROS_DOMAIN_ID=7 ros2 launch multisensor_mapping sync.launch.py use_sim_time:=true
```
## 终端二：原 EKF
```bash
ROS_DOMAIN_ID=7 ros2 launch multisensor_mapping ekf.launch.py use_sim_time:=true
```
## 终端三：原建图配置
```bash
mkdir -p ~/maps/rtabmap
ROS_DOMAIN_ID=7 ros2 launch multisensor_mapping mapping.launch.py use_sim_time:=true database_path:=$HOME/maps/rtabmap/original_sync.db
```
数据库已存在时换新文件名；不要为了重跑添加 resume_mapping:=true。该参数只用于明确续建原地图。

## 终端四：回放
```bash
ROS_DOMAIN_ID=7 ros2 bag play ~/bags/mapping_test --clock --rate 0.25 --topics /image_raw /rslidar_points /imu_msg /wheel_odom /tf_static
```
不播放旧 /odom、动态 /tf、/sync/...。回放未开始前，同步无配对和建图空白正常。回放后 pairs_published 应持续增加。

检查同步可在额外终端运行：
```bash
ROS_DOMAIN_ID=7 ros2 topic echo /sync/status --once --full-length
```

## 保存栅格
回放结束保持建图节点运行，确认 /rtabmap/map 非空后：
```bash
ROS_DOMAIN_ID=7 ros2 run nav2_map_server map_saver_cli -f "$HOME/maps/rtabmap/original_sync" --fmt pgm --ros-args -r map:=/rtabmap/map -p map_subscribe_transient_local:=true -p save_map_timeout:=10.0
```
然后在建图终端 Ctrl+C 等待数据库保存。图片和 yaml 一起保留。

本次验证：编译、启动参数解析、原 RTAB-Map 参数串和 EKF YAML 备份一致性、原图和点云原样转发、内参与原图 header 一致、20ms 配对测试、防误追加数据库测试通过。未启动硬件或重新建图；尚未验证整图精度。
之前针对 motion_inputs/rectification 的测试面向已撤回链路，不代表当前原配置版本的测试。

## 仅恢复栅格生成参数
已恢复备份中的地面法向分割、地面高度 -0.6～0.25m、障碍最高 1.5m、距离 0.3～8m、射线清空和 0.05m 分辨率。同步、EKF、图像和 ICP/闭环参数不变。该配置尚未验证本轮地图质量，尤其需要检查低障碍是否保留。
下次启动才生效，旧 PGM 不会自动改变。重新回放时选择新数据库，例如 original_sync_grid.db；重新运行 map_saver 不会重算旧数据库的局部栅格。
