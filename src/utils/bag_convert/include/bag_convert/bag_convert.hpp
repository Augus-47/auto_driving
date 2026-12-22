#include <bag_convert/utils.hpp>
#include <bag_convert/data_struct.hpp>


class BagConvert : public rclcpp::Node
{
public:
    explicit BagConvert(const rclcpp::NodeOptions &options);
    std::vector<car_msg::msg::OrinPose> get_all_pose_data() const {return allPose_;}
    
private:

    void pose_callback(const car_msg::msg::OrinPose::SharedPtr msg);

    int p = 0;  // Pose计数器

    std::vector<car_msg::msg::OrinPose> allPose_;  // 全部Pose路径点
    std::string pose_topic_;
    rclcpp::Subscription<car_msg::msg::OrinPose>::SharedPtr pose_subscription_;

};
