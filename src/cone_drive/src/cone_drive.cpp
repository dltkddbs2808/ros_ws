// cone_drive — 360도 전방위 콘 군집화 + 좌우 게이트 중앙 추종 + 270도 광각 통로(V자 코너) 탐색 + 종료 정지
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <optional>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

using namespace std::chrono_literals;

struct Point
{
  double x;
  double y;
};

class ConeDrive : public rclcpp::Node
{
public:
  ConeDrive()
  : Node("cone_drive"), last_scan_time_(this->now())
  {
    this->declare_parameter("range_min", 0.16);
    this->declare_parameter("range_max", 8.0);
    this->declare_parameter("look_distance", 1.10);      // 360도 콘 군집화 반경 (m)
    this->declare_parameter("max_side_dist", 0.55);      // 일반 직선/종료 판정 좌우 폭 (m, 50cm + 여유)
    this->declare_parameter("min_steer_x", 0.12);        // 이미 옆으로 지나친 콘 제외 거리 (m)
    this->declare_parameter("cluster_dist", 0.10);       // 같은 콘으로 묶을 점 사이 거리 (m)
    this->declare_parameter("max_cone_width", 0.25);     // 콘 1개 최대 폭 (m, 벽 제외)
    this->declare_parameter("min_cluster_points", 2);    // 콘 최소 점 개수
    this->declare_parameter("robot_radius", 0.13);       // 차체 반폭 + 여유 (m, 통로 충돌 판정용)
    this->declare_parameter("safety_radius", 0.19);      // 인코너 스침 방지 반경 (m)
    this->declare_parameter("speed", 0.22);              // 최대 직진 속도 (m/s, 터틀봇3 버거 최대)
    this->declare_parameter("kp", 2.0);                  // 조향 비례 게인
    this->declare_parameter("stop_distance", 0.23);      // 정면 충돌 방지 거리 (m)
    this->declare_parameter("side_back_margin", 0.15);   // 종료 판정 시 옆 콘 뒤쪽 여유 (m)
    this->declare_parameter("finish_empty_ticks", 10);   // 앞·옆 콘 미감지 연속 횟수 (10 = 0.5초)

    range_min_ = this->get_parameter("range_min").as_double();
    range_max_ = this->get_parameter("range_max").as_double();
    look_distance_ = this->get_parameter("look_distance").as_double();
    max_side_dist_ = this->get_parameter("max_side_dist").as_double();
    min_steer_x_ = this->get_parameter("min_steer_x").as_double();
    cluster_dist_ = this->get_parameter("cluster_dist").as_double();
    max_cone_width_ = this->get_parameter("max_cone_width").as_double();
    min_cluster_points_ = this->get_parameter("min_cluster_points").as_int();
    robot_radius_ = this->get_parameter("robot_radius").as_double();
    safety_radius_ = this->get_parameter("safety_radius").as_double();
    speed_ = this->get_parameter("speed").as_double();
    kp_ = this->get_parameter("kp").as_double();
    stop_distance_ = this->get_parameter("stop_distance").as_double();
    side_back_margin_ = this->get_parameter("side_back_margin").as_double();
    finish_empty_ticks_ = this->get_parameter("finish_empty_ticks").as_int();

    points_.reserve(360);
    cones_.reserve(32);

    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::LaserScan::ConstSharedPtr msg) {
        latest_scan_ = std::move(msg);
        last_scan_time_ = this->now();
      });
    cmd_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>("/cmd_vel", 10);
    timer_ = this->create_wall_timer(50ms, [this]() { on_timer(); });

    RCLCPP_INFO(
      this->get_logger(),
      "cone_drive(360도 전방위) 시작: look=%.2fm, side=%.2fm, speed=%.2fm/s",
      look_distance_, max_side_dist_, speed_);
  }

  void publish_stop()
  {
    geometry_msgs::msg::TwistStamped cmd;
    cmd.header.stamp = this->now();
    cmd.header.frame_id = "base_link";
    cmd_pub_->publish(cmd);
  }

private:
  static constexpr int kBinDeg = 5;
  static constexpr int kMaxFovDeg = 135;                         // 뒤쪽(±135~180도) 유턴 제외
  static constexpr int kNumBins = (2 * kMaxFovDeg) / kBinDeg + 1;  // -135 ~ +135도 (55개)

  void on_timer()
  {
    if (finished_) {
      publish_stop();
      RCLCPP_INFO_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000, "주행 완료 — 정지 상태 유지");
      return;
    }

    if (!latest_scan_ || (this->now() - last_scan_time_).seconds() > scan_timeout_) {
      publish_stop();
      RCLCPP_INFO_THROTTLE(
        this->get_logger(), *this->get_clock(), 1000, "스캔이 오지 않습니다 — 정지");
      return;
    }

    const auto & scan = *latest_scan_;
    extract_and_cluster_360(scan);

    // 앞·옆 콘 존재 여부 확인 (주행 완료 정지 조건)
    if (has_front_or_side_cone()) {
      track_started_ = true;
      empty_ticks_ = 0;
    } else if (track_started_) {
      if (++empty_ticks_ >= finish_empty_ticks_) {
        finished_ = true;
        publish_stop();
        RCLCPP_INFO(this->get_logger(), "앞·옆 콘 미감지 — 주행 완료 정지");
        return;
      }
    }

    // 1순위: 정상 좌우 게이트(50cm 도로)가 있고 그 정면이 막히지 않았으면 게이트 중앙 추종
    // 2순위: V자 코너 등으로 게이트가 없거나 정면이 막히면 270도(-135~+135도) 중 가장 깊게 트인 출구 통로 선택
    double heading = 0.0;
    const char * mode = "콘 없음 — 직진";
    const auto gate = find_best_gate();
    const bool front_blocked = has_front_blocker(0.38, robot_radius_);

    if (gate && !front_blocked) {
      const double mid_x = std::max(0.22, 0.5 * (gate->first.x + gate->second.x));
      const double mid_y = 0.5 * (gate->first.y + gate->second.y);
      heading = std::atan2(mid_y, mid_x) + compute_avoidance_bias();
      mode = "좌우 게이트 중앙 추종";
    } else if (!cones_.empty()) {
      heading = find_best_corridor_angle(scan);
      mode = (std::abs(heading) > 0.85) ? "V자/급코너 출구 탐색 선회" : "광각 통로 추종";
    }

    const double raw_angular_z = std::clamp(kp_ * heading, -2.4, 2.4);
    const double angular_z = (std::abs(heading) > 0.85)
      ? raw_angular_z
      : (0.70 * raw_angular_z + 0.30 * prev_angular_z_);
    prev_angular_z_ = angular_z;
    prev_heading_ = heading;

    double linear_x = 0.0;
    if (has_front_blocker(stop_distance_, robot_radius_) || std::abs(heading) > 0.90) {
      linear_x = 0.0;  // V자 급선회 또는 정면 근접 시 제자리 회전으로 콘 충돌 방지
    } else if (cones_.empty()) {
      linear_x = speed_ * 0.6;
    } else {
      linear_x = speed_ * std::max(0.25, 1.0 - 0.75 * std::abs(heading));
      if (min_front_cone_dist() < 0.32) {
        linear_x = std::min(linear_x, speed_ * 0.5);
      }
    }

    geometry_msgs::msg::TwistStamped cmd;
    cmd.header.stamp = this->now();
    cmd.header.frame_id = "base_link";
    cmd.twist.linear.x = linear_x;
    cmd.twist.angular.z = angular_z;
    cmd_pub_->publish(cmd);

    RCLCPP_INFO_THROTTLE(
      this->get_logger(), *this->get_clock(), 1000,
      "%s | 전체콘 %zu개 | 목표각 %.1f도 | 속도 %.2f m/s, %.2f rad/s",
      mode, cones_.size(), heading * 180.0 / M_PI, linear_x, angular_z);
  }

  // 360도 전체 유효 점을 복사 없이 버퍼에 채우고 군집화해 cones_를 갱신한다
  void extract_and_cluster_360(const sensor_msgs::msg::LaserScan & scan)
  {
    points_.clear();
    cones_.clear();

    for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
      const float r = scan.ranges[i];
      if (!std::isfinite(r) || r < range_min_ || r > range_max_ || r > look_distance_) {
        continue;
      }
      const double theta = scan.angle_min + static_cast<double>(i) * scan.angle_increment;
      points_.push_back({r * std::cos(theta), r * std::sin(theta)});
    }

    if (points_.empty()) {
      return;
    }

    std::sort(points_.begin(), points_.end(), [](const Point & a, const Point & b) {
      return std::atan2(a.y, a.x) < std::atan2(b.y, b.x);
    });

    // 인덱스 구간 [start, end)만으로 군집화해 중간 벡터 복사를 없앤다
    std::size_t start = 0;
    for (std::size_t i = 1; i <= points_.size(); ++i) {
      const bool split = (i == points_.size()) ||
        (std::hypot(points_[i].x - points_[i - 1].x, points_[i].y - points_[i - 1].y) > cluster_dist_);
      if (!split) {
        continue;
      }
      const std::size_t count = i - start;
      if (static_cast<int>(count) >= min_cluster_points_) {
        const double span = std::hypot(
          points_[i - 1].x - points_[start].x,
          points_[i - 1].y - points_[start].y);
        if (span <= max_cone_width_) {
          double sx = 0.0;
          double sy = 0.0;
          for (std::size_t k = start; k < i; ++k) {
            sx += points_[k].x;
            sy += points_[k].y;
          }
          const double inv_n = 1.0 / static_cast<double>(count);
          cones_.push_back({sx * inv_n, sy * inv_n});
        }
      }
      start = i;
    }
  }

  bool has_front_or_side_cone() const
  {
    for (const auto & c : cones_) {
      if (c.x >= -side_back_margin_ && std::abs(c.y) <= max_side_dist_) {
        return true;
      }
    }
    return false;
  }

  // 앞쪽(x >= min_steer_x_, |y| <= max_side_dist_)에서 좌우 폭이 50cm 도로에 맞는 가장 가까운 쌍을 찾는다
  std::optional<std::pair<Point, Point>> find_best_gate() const
  {
    std::optional<std::pair<Point, Point>> best;
    double best_score = std::numeric_limits<double>::max();

    for (const auto & l : cones_) {
      if (l.x < min_steer_x_ || l.y <= 0.0 || l.y > max_side_dist_) {
        continue;
      }
      for (const auto & r : cones_) {
        if (r.x < min_steer_x_ || r.y >= 0.0 || -r.y > max_side_dist_) {
          continue;
        }
        const double dx = std::abs(l.x - r.x);
        const double width = l.y - r.y;
        if (dx > 0.30 || width < 0.28 || width > 0.78) {
          continue;
        }
        const double score = std::hypot(0.5 * (l.x + r.x), 0.5 * (l.y + r.y)) + 0.5 * dx;
        if (score < best_score) {
          best_score = score;
          best = std::make_pair(l, r);
        }
      }
    }
    return best;
  }

  // -135 ~ +135도(270도) 각 방향에 대해 차체 반폭(robot_radius_)을 고려한 최대 직진 가능 거리를 계산해 최적 출구각을 반환
  double find_best_corridor_angle(const sensor_msgs::msg::LaserScan & scan)
  {
    constexpr double kMaxClear = 1.30;
    clearance_.fill(kMaxClear);

    // 1) 군집화된 콘과 차체 반폭 기준으로 각 방향의 통로 깊이 제한
    for (int b = 0; b < kNumBins; ++b) {
      const double deg = static_cast<double>(-kMaxFovDeg + b * kBinDeg);
      const double rad = deg * M_PI / 180.0;
      const double ux = std::cos(rad);
      const double uy = std::sin(rad);

      double min_clear = kMaxClear;
      for (const auto & c : cones_) {
        const double along = c.x * ux + c.y * uy;
        if (along <= 0.0 || along >= min_clear) {
          continue;
        }
        const double perp = std::abs(-c.x * uy + c.y * ux);
        if (perp < robot_radius_ + 0.04) {
          min_clear = std::min(min_clear, std::max(0.0, along - robot_radius_));
        }
      }
      clearance_[b] = min_clear;
    }

    // 2) 원본 스캔의 벽/큰 장애물도 해당 방향 통로 깊이에 반영
    for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
      const float r = scan.ranges[i];
      if (!std::isfinite(r) || r < range_min_ || r > kMaxClear) {
        continue;
      }
      const double deg = std::remainder(
        scan.angle_min + static_cast<double>(i) * scan.angle_increment, 2.0 * M_PI) * 180.0 / M_PI;
      if (deg < -kMaxFovDeg || deg > kMaxFovDeg) {
        continue;
      }
      const int b = static_cast<int>(std::lround((deg + kMaxFovDeg) / kBinDeg));
      if (b >= 0 && b < kNumBins) {
        clearance_[b] = std::min(clearance_[b], static_cast<double>(r));
      }
    }

    // 3) 인접 3개 빈(±5도) 평균으로 가장 넓고 깊게 트인 방향 선택 (+ 직전 조향 연속성 가중)
    double best_score = -1.0;
    double best_rad = 0.0;
    for (int b = 1; b + 1 < kNumBins; ++b) {
      const double deg = static_cast<double>(-kMaxFovDeg + b * kBinDeg);
      const double rad = deg * M_PI / 180.0;
      const double smooth_clear = (clearance_[b - 1] + clearance_[b] + clearance_[b + 1]) / 3.0;
      const double continuity_penalty = 0.12 * std::abs(rad - prev_heading_);
      const double score = smooth_clear - continuity_penalty;
      if (score > best_score) {
        best_score = score;
        best_rad = rad;
      }
    }
    return best_rad;
  }

  bool has_front_blocker(double max_x, double half_y) const
  {
    for (const auto & c : cones_) {
      if (c.x > 0.0 && c.x < max_x && std::abs(c.y) < half_y) {
        return true;
      }
    }
    return false;
  }

  double min_front_cone_dist() const
  {
    double min_d = std::numeric_limits<double>::max();
    for (const auto & c : cones_) {
      if (c.x > 0.0) {
        min_d = std::min(min_d, std::hypot(c.x, c.y));
      }
    }
    return min_d;
  }

  double compute_avoidance_bias() const
  {
    double bias = 0.0;
    for (const auto & c : cones_) {
      if (c.x < -side_back_margin_) {
        continue;
      }
      const double d = std::hypot(c.x, c.y);
      if (d < safety_radius_) {
        const double ratio = (safety_radius_ - d) / safety_radius_;
        bias += (c.y >= 0.0) ? -0.55 * ratio : 0.55 * ratio;
      }
    }
    return std::clamp(bias, -0.7, 0.7);
  }

  double range_min_ = 0.16;
  double range_max_ = 8.0;
  double look_distance_ = 1.10;
  double max_side_dist_ = 0.55;
  double min_steer_x_ = 0.12;
  double cluster_dist_ = 0.10;
  double max_cone_width_ = 0.25;
  int min_cluster_points_ = 2;
  double robot_radius_ = 0.13;
  double safety_radius_ = 0.19;
  double speed_ = 0.22;
  double kp_ = 2.0;
  double stop_distance_ = 0.23;
  double side_back_margin_ = 0.15;
  int finish_empty_ticks_ = 10;
  const double scan_timeout_ = 0.5;

  bool track_started_ = false;
  bool finished_ = false;
  int empty_ticks_ = 0;
  double prev_angular_z_ = 0.0;
  double prev_heading_ = 0.0;

  std::vector<Point> points_;
  std::vector<Point> cones_;
  std::array<double, kNumBins> clearance_{};

  sensor_msgs::msg::LaserScan::ConstSharedPtr latest_scan_;
  rclcpp::Time last_scan_time_;

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ConeDrive>();
  rclcpp::on_shutdown([node]() { node->publish_stop(); });
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
