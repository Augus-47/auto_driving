#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <iostream>
#include <fstream>
#include <string>
#include <vector>
#include <cmath>
#include <iomanip> // 用于设置输出格式


class PathDataPublisher : public rclcpp::Node
{
public:
    
    PathDataPublisher() : Node("path_data_pub_node"){
        publisher_ = this->create_publisher<nav_msgs::msg::Path>("/planned_trajectory", 10);
    }

public:

    /**
     * 读取enu点
     */
    void readPositionData(std::string &file_path) {
        // 打开文件
        std::ifstream file(file_path);
        if (!file.is_open()) {
            std::cout << "Failed to open the file: " << std::endl;
            return;
        }
        // 轨迹读取
        double esp = 1.0;// 阈值
        double curcount = 0.0;

        std::string line;
        int i = 0;
        auto pose = geometry_msgs::msg::PoseStamped();
        auto lastPose = geometry_msgs::msg::PoseStamped();
        while (std::getline(file, line)) {
            size_t start = 0;
            size_t end = line.find(' ');
            std::vector<double> parts;
            while (end != std::string::npos) {
                parts.push_back(std::stod(line.substr(start, end - start)));
                start = end + 1;
                end = line.find(' ', start);
            }
            parts.push_back(std::stod(line.substr(start)));
            // 行数据大于等于3,赋值，每隔20个加入全局路径点
            if (parts.size() >= 7) {
                pose.header.frame_id = "base_link";
                pose.pose.position.x = parts[0]; //x
                pose.pose.position.y = parts[1]; //y
                pose.pose.position.z = parts[2]; //z
                pose.pose.orientation.x = parts[3]; //qx
                pose.pose.orientation.y = parts[4]; //qy    
                pose.pose.orientation.z = parts[5]; //qz
                pose.pose.orientation.w = parts[6]; //qw
                
                allPathPoint_.push_back(pose);
                if(i == 0){
                    GlobalENUPurSuitPoint.poses.push_back(pose);
                    lastPose = pose;
                }
                // 当前点与上一个点的距离
                double dx = pose.pose.position.x - lastPose.pose.position.x;
                double dy = pose.pose.position.y - lastPose.pose.position.y;
                double distance = std::sqrt(dx * dx + dy * dy);
                curcount += distance;//当前累计距离
                // 累计距离大于0.5，加入全局
                if(curcount >= esp){
                    GlobalENUPurSuitPoint.poses.push_back(pose);
                    curcount = 0.0;
                }
                // 更新上一个点
                lastPose = pose;
                i++;
            }
        }
    }

    /**
     * 发布全局路径
     */
    void publishPath() {

        geometry_msgs::msg::PoseStamped goal_pose;
        publisher_->publish(GlobalENUPurSuitPoint);
        
    }

private:
    
    std::vector<geometry_msgs::msg::PoseStamped> allPathPoint_;  // 全部路径点
    nav_msgs::msg::Path GlobalENUPurSuitPoint; // 全局路径

    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr publisher_; // 发布
    rclcpp::TimerBase::SharedPtr timer_;
    size_t index_ = 0;
};



int main(int argc, char *argv[]) {

    rclcpp::init(argc, argv);

    auto path_pub = std::make_shared<PathDataPublisher>();

    // --------2026.10.19改了这里，跑了自建的地图----------------
    // std::string file_path = "/home/nvidia/lc/nav2/pose_full_data.txt "; // 路径点数据文件路径
    std::string file_path = "/home/nvidia/auto_driving_new/trajectory.txt"; // 路径点数据文件路径
    // ------------------------------------------------------

    path_pub->readPositionData(file_path); // 读取路径点数据
    for(int i = 0; i < 10; i++){
        path_pub->publishPath(); // 发布路径点
    }
    
    std::cout << "Path data published successfully." << std::endl;
    rclcpp::spin(path_pub);
    rclcpp::shutdown();
    return 0;
}
