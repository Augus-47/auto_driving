#include <bag_convert/data_struct.hpp>
#include <rclcpp/rclcpp.hpp>
#include <car_msg/msg/orin_pose.hpp>
#include <iostream>
#include <fstream>
#include <string>
#include <vector>
#include <cmath>
#include <iomanip> // 用于设置输出格式

void save_pose_data_to_file(const std::vector<car_msg::msg::OrinPose>& pose_data);