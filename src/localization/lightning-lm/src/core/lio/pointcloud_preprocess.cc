#include "pointcloud_preprocess.h"
#include <execution>
/* [新增代码-开始] 时间戳检查和 ROS 时间换算。 */
#include <algorithm>
#include <cmath>
#include <limits>
#include "wrapper/ros_utils.h"
/* [新增代码-结束] */

#include <glog/logging.h>

namespace lightning {

void PointCloudPreprocess::Set(LidarType lid_type, double bld, int pfilt_num) {
    lidar_type_ = lid_type;
    blind_ = bld;
    point_filter_num_ = pfilt_num;
}

void PointCloudPreprocess::Process(const sensor_msgs::msg::PointCloud2 ::SharedPtr &msg, PointCloudType::Ptr &pcl_out) {
    /* [新增代码-开始] 项目内部的点云头使用纳秒，统一保存扫描起点，供建图和定位共用。 */
    cloud_out_.header.stamp = ToNanoSec(msg->header.stamp);
    /* [新增代码-结束] */
    switch (lidar_type_) {
        case LidarType::OUST64:
            Oust64Handler(msg);
            break;

        case LidarType::VELO32:
            VelodyneHandler(msg);
            break;

        default:
            LOG(ERROR) << "Error LiDAR Type";
            break;
    }
    *pcl_out = cloud_out_;
}

void PointCloudPreprocess::Process(const livox_ros_driver2::msg::CustomMsg::SharedPtr &msg,
                                   PointCloudType::Ptr &pcl_out) {
    cloud_out_.clear();
    cloud_full_.clear();

    int plsize = msg->point_num;

    cloud_out_.reserve(plsize);
    cloud_full_.resize(plsize);

    std::vector<bool> is_valid_pt(plsize, false);
    std::vector<uint> index(plsize - 1);
    for (uint i = 0; i < plsize - 1; ++i) {
        index[i] = i + 1;  // 从1开始
    }

    std::for_each(std::execution::par_unseq, index.begin(), index.end(), [&](const uint &i) {
        if ((msg->points[i].line < num_scans_) &&
            ((msg->points[i].tag & 0x30) == 0x10 || (msg->points[i].tag & 0x30) == 0x00)) {
            if (i % point_filter_num_ == 0) {
                cloud_full_[i].x = msg->points[i].x;
                cloud_full_[i].y = msg->points[i].y;
                cloud_full_[i].z = msg->points[i].z;
                cloud_full_[i].intensity = msg->points[i].reflectivity;

                // use curvature as time of each laser points, curvature unit: ms
                cloud_full_[i].time = msg->points[i].offset_time / double(1000000);

                if ((abs(cloud_full_[i].x - cloud_full_[i - 1].x) > 1e-7) ||
                    (abs(cloud_full_[i].y - cloud_full_[i - 1].y) > 1e-7) ||
                    (abs(cloud_full_[i].z - cloud_full_[i - 1].z) > 1e-7) &&
                        (cloud_full_[i].x * cloud_full_[i].x + cloud_full_[i].y * cloud_full_[i].y +
                             cloud_full_[i].z * cloud_full_[i].z >
                         (blind_ * blind_))) {
                    is_valid_pt[i] = true;
                }
            }
        }
    });

    for (uint i = 1; i < plsize; i++) {
        if (is_valid_pt[i]) {
            cloud_out_.points.push_back(cloud_full_[i]);
        }
    }

    cloud_out_.width = cloud_out_.size();
    cloud_out_.height = 1;
    cloud_out_.is_dense = false;
    *pcl_out = cloud_out_;
}

void PointCloudPreprocess::Oust64Handler(const sensor_msgs::msg::PointCloud2::SharedPtr &msg) {
    cloud_out_.clear();
    cloud_full_.clear();
    pcl::PointCloud<ouster_ros::Point> pl_orig;
    pcl::fromROSMsg(*msg, pl_orig);
    int plsize = pl_orig.size();
    cloud_out_.reserve(plsize);

    for (int i = 0; i < pl_orig.points.size(); i++) {
        if (i % point_filter_num_ != 0) {
            continue;
        }

        double range = pl_orig.points[i].x * pl_orig.points[i].x + pl_orig.points[i].y * pl_orig.points[i].y +
                       pl_orig.points[i].z * pl_orig.points[i].z;

        if (range < (blind_ * blind_)) {
            continue;
        }

        PointType added_pt;
        added_pt.x = pl_orig.points[i].x;
        added_pt.y = pl_orig.points[i].y;
        added_pt.z = pl_orig.points[i].z;
        added_pt.intensity = pl_orig.points[i].intensity;
        added_pt.time = pl_orig.points[i].t / 1e6;  // curvature unit: ms

        cloud_out_.points.push_back(added_pt);
    }

    cloud_out_.width = cloud_out_.size();
    cloud_out_.height = 1;
    cloud_out_.is_dense = false;
}

void PointCloudPreprocess::VelodyneHandler(const sensor_msgs::msg::PointCloud2::SharedPtr &msg) {
    cloud_out_.clear();
    cloud_full_.clear();

    pcl::PointCloud<velodyne_ros::Point> pl_orig;
    pcl::fromROSMsg(*msg, pl_orig);
    int plsize = pl_orig.points.size();
    /* [新增代码-开始] 空点云不能访问首尾点。 */
    if (plsize == 0) {
        cloud_out_.width = 0;
        cloud_out_.height = 1;
        cloud_out_.is_dense = false;
        return;
    }
    /* [新增代码-结束] */
    cloud_out_.reserve(plsize);

    /*** These variables only works when no point timestamps given ***/
    double omega_l = 3.61;  // scan angular velocity
    std::vector<bool> is_first(num_scans_, true);
    std::vector<double> yaw_fp(num_scans_, 0.0);    // yaw of first scan point
    std::vector<float> yaw_last(num_scans_, 0.0);   // yaw of last scan point
    std::vector<float> time_last(num_scans_, 0.0);  // last offset time
    /*****************************************************************/

    /* [旧代码-已注释] 仅检查末点无法区分绝对秒和帧内偏移。 */
    // if (pl_orig.points[plsize - 1].time > 0) {
    /* [新增代码-开始] 速腾 timestamp 是绝对秒，消息头可能标记扫描起点或终点。
     * 只采用与消息头同一时钟、相差不超过 1 秒的点。按最早时刻定起点，
     * 避免线束交错、盲区过滤和抽点改变时间基准。 */
    constexpr double max_scan_seconds = 1.0;
    const double header_time = ToSec(msg->header.stamp);
    const auto is_absolute = [header_time](double t) {
        return t > 0.0 && std::abs(t - header_time) <= max_scan_seconds;
    };
    double first_point_time = std::numeric_limits<double>::infinity();
    for (const auto &pt : pl_orig.points) {
        if (is_absolute(pt.time)) {
            first_point_time = std::min(first_point_time, pt.time);
        }
    }
    const bool absolute_point_time = std::isfinite(first_point_time);
    if (absolute_point_time) {
        cloud_out_.header.stamp = static_cast<uint64_t>(std::llround(first_point_time * 1e9));
    }
    const double last_point_time = pl_orig.points.back().time;
    if (absolute_point_time || (std::isfinite(last_point_time) && last_point_time > 0.0 &&
                                last_point_time * time_scale_ <= max_scan_seconds * 1000.0)) {
        /* [新增代码-结束] */
        given_offset_time_ = true;
    } else {
        given_offset_time_ = false;
        double yaw_first = atan2(pl_orig.points[0].y, pl_orig.points[0].x) * 57.29578;
        double yaw_end = yaw_first;
        int layer_first = pl_orig.points[0].ring;
        for (uint i = plsize - 1; i > 0; i--) {
            if (pl_orig.points[i].ring == layer_first) {
                yaw_end = atan2(pl_orig.points[i].y, pl_orig.points[i].x) * 57.29578;
                break;
            }
        }
    }

    for (int i = 0; i < plsize; i++) {
        PointType added_pt;

        added_pt.x = pl_orig.points[i].x;
        added_pt.y = pl_orig.points[i].y;
        added_pt.z = pl_orig.points[i].z;
        added_pt.intensity = pl_orig.points[i].intensity;
        /* [旧代码-已注释] 直接缩放只适用于相对时间，不能用于绝对秒。 */
        // added_pt.time = pl_orig.points[i].time * time_scale_;  // curvature unit: ms
        /* [新增代码-开始] 先用双精度做差再转成毫秒。无时间戳时仍按方位角估算。 */
        if (given_offset_time_) {
            const double t = pl_orig.points[i].time;
            if (absolute_point_time && !is_absolute(t)) {
                continue;
            }
            added_pt.time = absolute_point_time ? (t - first_point_time) * 1000.0 : t * time_scale_;
            if (!std::isfinite(added_pt.time) || added_pt.time < 0.0 || added_pt.time > max_scan_seconds * 1000.0) {
                continue;
            }
        }
        /* [新增代码-结束] */

        if (!given_offset_time_) {
            int layer = pl_orig.points[i].ring;
            /* [新增代码-开始] 无有效点时间时，防止线号超出方位角缓存。 */
            if (layer >= num_scans_) {
                continue;
            }
            /* [新增代码-结束] */
            double yaw_angle = atan2(added_pt.y, added_pt.x) * 57.2957;

            if (is_first[layer]) {
                yaw_fp[layer] = yaw_angle;
                is_first[layer] = false;
                added_pt.time = 0.0;
                yaw_last[layer] = yaw_angle;
                time_last[layer] = added_pt.time;
                continue;
            }

            // compute offset time
            if (yaw_angle <= yaw_fp[layer]) {
                added_pt.time = (yaw_fp[layer] - yaw_angle) / omega_l;
            } else {
                added_pt.time = (yaw_fp[layer] - yaw_angle + 360.0) / omega_l;
            }

            if (added_pt.time < time_last[layer]) {
                added_pt.time += 360.0 / omega_l;
            }

            yaw_last[layer] = yaw_angle;
            time_last[layer] = added_pt.time;
        }

        if (i % point_filter_num_ == 0) {
            if (added_pt.x * added_pt.x + added_pt.y * added_pt.y + added_pt.z * added_pt.z > (blind_ * blind_)) {
                cloud_out_.points.push_back(added_pt);
            }
        }
    }

    cloud_out_.width = cloud_out_.size();
    cloud_out_.height = 1;
    cloud_out_.is_dense = false;
}

}  // namespace lightning
