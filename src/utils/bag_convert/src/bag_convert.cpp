#include <bag_convert/bag_convert.hpp>
#include "rclcpp/rclcpp.hpp"


BagConvert::BagConvert(const rclcpp::NodeOptions &options) 
: Node("bag_convert_node", options) 
{

     // 定义参数
    this->declare_parameter<std::string>("pose", "/orin_pose");

     // 获取初始参数值
    this->get_parameter("pose", pose_topic_);

     // 创建订阅者
    pose_subscription_ = this->create_subscription<car_msg::msg::OrinPose>(
        pose_topic_, 10, std::bind(&BagConvert::pose_callback, this, std::placeholders::_1));
}

void BagConvert::pose_callback(const car_msg::msg::OrinPose::SharedPtr msg)
{
    allPose_.push_back(*msg); 
     p = p + 1;
    RCLCPP_INFO(this->get_logger(), "Pose 数量: %d", p);
}

    

int main(int argc, char *argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::NodeOptions options;
    auto bag_convert = std::make_shared<BagConvert>(options);
    rclcpp::spin(bag_convert);

    std::vector<car_msg::msg::OrinPose> pose_data = bag_convert->get_all_pose_data();

    if(!pose_data.empty()) {
        // 打印 pose 数据
        save_pose_data_to_file(pose_data);
    }

    // 根据imu数据得到全局路径
    rclcpp::shutdown();
    return 0;
}
