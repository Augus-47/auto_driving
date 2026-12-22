#include <bag_convert/utils.hpp>

void save_pose_data_to_file(const std::vector<car_msg::msg::OrinPose>& pose_data) {
    
    std::ofstream file("pose_full_data.txt");
    if (!file.is_open()) {
        std::cerr << "Failed to open file: pose_full_data.txt" << std::endl;
        return;
    }

    // 设置输出格式，保留足够的小数位数
    file << std::fixed << std::setprecision(10);

    // 遍历 Pose 数组并写入数据
    for (const auto& pose : pose_data) {
        file << pose.pose.position.x << " " << pose.pose.position.y << " " << pose.pose.position.z << " "
             << pose.pose.orientation.x << " " << pose.pose.orientation.y << " "
             << pose.pose.orientation.z << " " << pose.pose.orientation.w
             << std::endl;
    }

    file.close();
}