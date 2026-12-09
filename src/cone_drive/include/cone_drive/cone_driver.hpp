#ifndef CONE_DRIVE__CONE_DRIVER_HPP_
#define CONE_DRIVE__CONE_DRIVER_HPP_

#include <cmath>
#include <vector>

#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

namespace cone_drive
{

struct PolarPoint
{
  double angle;
  double distance;
};

class ConeDriver : public rclcpp::Node
{
public:
  ConeDriver();

private:
  void declareTuningParameters();
  void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr scan_msg);
  void controlLoop();

  std::vector<PolarPoint> extractFrontPoints(
    const sensor_msgs::msg::LaserScan::SharedPtr & scan_msg) const;
  double computeTargetGapAngle(const std::vector<PolarPoint> & points) const;
  double computeAvoidanceCorrection(const std::vector<PolarPoint> & points) const;
  bool isFrontBlocked(const std::vector<PolarPoint> & points) const;
  double computeFallbackDirection(const std::vector<PolarPoint> & points) const;
  void publishVelocity(double linear_x, double angular_z);

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
  rclcpp::TimerBase::SharedPtr control_timer_;

  sensor_msgs::msg::LaserScan::SharedPtr latest_scan_;
  rclcpp::Time last_scan_time_;
  bool track_started_{false};
  int empty_front_count_{0};
};

}  // namespace cone_drive

#endif  // CONE_DRIVE__CONE_DRIVER_HPP_