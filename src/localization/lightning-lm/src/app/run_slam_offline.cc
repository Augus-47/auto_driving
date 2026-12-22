//
// Created by xiang on 25-3-18.
//

#include <gflags/gflags.h>
#include <glog/logging.h>

#include "core/system/slam.h"
#include "ui/pangolin_window.h"
#include "utils/timer.h"
#include "wrapper/bag_io.h"
#include "wrapper/ros_utils.h"

/* [旧代码-已注释] 改用 YAML 节点读取可选的离线路径。 */
// #include "io/yaml_io.h"
/* [新增代码-开始] */
#include <filesystem>
#include <yaml-cpp/yaml.h>
/* [新增代码-结束] */

DEFINE_string(input_bag, "", "输入数据包");
/* [新增代码-开始] 与定位参数 --map_path 区分。 */
DEFINE_string(output_dir, "", "离线建图的最终输出目录，优先于 offline.output_dir");
/* [新增代码-结束] */
DEFINE_string(config, "./config/default.yaml", "配置文件");

/// 运行一个LIO前端，带可视化
// [旧代码-已注释] int main(int argc, char** argv) {
/* [新增代码-开始] 报告配置、读包或保存失败，返回非零状态。 */
int main(int argc, char** argv) try {
    namespace fs = std::filesystem;
    /* [新增代码-结束] */
    // 初始化 glog
    google::InitGoogleLogging(argv[0]);
    FLAGS_colorlogtostderr = true;
    FLAGS_stderrthreshold = google::INFO;

    // 解析命令行参数，把 --input_bag、--config 的值填入对应变量。
    google::ParseCommandLineFlags(&argc, &argv, true);
    /* [旧代码-已注释] 原来只能从命令行指定数据包。 */
    // if (FLAGS_input_bag.empty()) {
    //     LOG(ERROR) << "未指定输入数据";
    /* [新增代码-开始] 命令行逐项覆盖 YAML。兼容没有 offline 节的旧配置。 */
    const auto yaml = YAML::LoadFile(FLAGS_config);
    const auto offline = yaml["offline"];
    const std::string input = !FLAGS_input_bag.empty() ? FLAGS_input_bag
        : (offline ? offline["input_bag"].as<std::string>("") : "");
    const std::string output = !FLAGS_output_dir.empty() ? FLAGS_output_dir
        : (offline ? offline["output_dir"].as<std::string>("./data/new_map") : "./data/new_map");
    if (input.empty() || output.empty()) {
        LOG(ERROR) << "请设置 --input_bag 和 --output_dir，或填写配置中的 offline 路径";
        return -1;
    }
    const auto input_bag = fs::absolute(input);
    const auto output_dir = fs::absolute(output);
    LOG(INFO) << "读取数据包 " << input_bag.string();
    LOG(INFO) << "地图输出目录 " << output_dir.string();
    if (!fs::is_regular_file(input_bag) && !fs::is_regular_file(input_bag / "metadata.yaml")) {
        LOG(ERROR) << "找不到 bag 文件或包含 metadata.yaml 的目录 " << input_bag.string();
        return -1;
    }
    if (fs::exists(output_dir)) {
        LOG(ERROR) << "输出路径已存在，请指定一个新目录 " << output_dir.string();
        return -1;
    }
    /* [新增代码-结束] */

    using namespace lightning;

    // 创建一个 RosbagIO 对象，用于读取指定 bag 文件。
    // [旧代码-已注释] RosbagIO rosbag(FLAGS_input_bag);
    /* [新增代码-开始] */
    RosbagIO rosbag(input_bag.string());
    /* [新增代码-结束] */

    SlamSystem::Options options;
    options.online_mode_ = false;

    SlamSystem slam(options);

    /// 实时模式好像掉帧掉的比较厉害？

    if (!slam.Init(FLAGS_config)) {
        LOG(ERROR) << "failed to init slam";
        return -1;
    }

    slam.StartSLAM("new_map");

    /* [旧代码-已注释] 复用已读取的 YAML。
    lightning::YAML_IO yaml(FLAGS_config);
    std::string lidar_topic = yaml.GetValue<std::string>("common", "lidar_topic");
    std::string imu_topic = yaml.GetValue<std::string>("common", "imu_topic");
    */
    /* [新增代码-开始] */
    const auto lidar_topic = yaml["common"]["lidar_topic"].as<std::string>();
    const auto imu_topic = yaml["common"]["imu_topic"].as<std::string>();
    /* [新增代码-结束] */

    rosbag
        /// IMU 的处理
        .AddImuHandle(imu_topic,
                      [&slam](IMUPtr imu) {
                          slam.ProcessIMU(imu);
                          return true;
                      })

        /// lidar 的处理
        .AddPointCloud2Handle(lidar_topic,
                              [&slam](sensor_msgs::msg::PointCloud2::SharedPtr msg) {
                                  slam.ProcessLidar(msg);
                                  return true;
                              })
        /// livox 的处理
        .AddLivoxCloudHandle("/livox/lidar",
                             [&slam](livox_ros_driver2::msg::CustomMsg::SharedPtr cloud) {
                                 slam.ProcessLidar(cloud);
                                 return true;
                             })
        .Go();

    // [旧代码-已注释] slam.SaveMap("");
    /* [新增代码-开始] 直接保存到最终目录，不再追加 data/new_map。 */
    slam.SaveMap(output_dir.string());
    if (!fs::is_regular_file(output_dir / "global.pcd") || !fs::is_regular_file(output_dir / "index.txt") ||
        (yaml["system"]["with_g2p5"].as<bool>() &&
         (!fs::is_regular_file(output_dir / "map.pgm") || !fs::is_regular_file(output_dir / "map.yaml")))) {
        LOG(ERROR) << "地图文件不完整，请检查 " << output_dir.string();
        return -1;
    }
    LOG(INFO) << "地图已保存到 " << output_dir.string();
    /* [新增代码-结束] */
    Timer::PrintAll();

    LOG(INFO) << "done";

    return 0;
/* [新增代码-开始] */
} catch (const std::exception& e) {
    LOG(ERROR) << "离线建图失败 " << e.what();
    return 1;
/* [新增代码-结束] */
}
