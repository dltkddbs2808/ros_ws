// cone_drive — 라이다 점 군집화로 콘을 찾고, 앞뒤 간격은 무시한 채 좌우 콘 폭의 중앙으로 고속 조향 주행한다
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <optional>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"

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
    this->declare_parameter("look_distance", 0.80);      // 전방 탐색 거리 (m, 앞뒤 40cm 기준 2쌍 탐색)
    this->declare_parameter("max_side_dist", 0.55);      // 좌우 탐색 폭 제한 (m, 좌우 50cm + 오차 여유)
    this->declare_parameter("cluster_dist", 0.10);       // 같은 콘으로 묶을 점 사이 최대 거리 (m)
    this->declare_parameter("max_cone_width", 0.25);     // 콘 1개의 최대 폭 (m, 이보다 크면 벽으로 보고 제외)
    this->declare_parameter("min_cluster_points", 2);    // 콘으로 인정할 최소 점 개수
    this->declare_parameter("track_half_width", 0.25);   // 한쪽 콘만 보일 때 안쪽으로 띄울 반폭 (m, 50cm의 절반)
    this->declare_parameter("safety_radius", 0.18);      // 인코너 콘 스침 방지 반경 (m)
    this->declare_parameter("speed", 0.22);              // 기본 직진 속도 (m/s, 터틀봇3 버거 최대)
    this->declare_parameter("kp", 2.0);                  // 조향 비례 게인
    this->declare_parameter("stop_distance", 0.22);      // 정면 충돌 방지 거리 (m)
    this->declare_parameter("side_back_margin", 0.15);   // 옆 콘 감지 시 뒤쪽 여유 (m)
    this->declare_parameter("finish_empty_ticks", 10);   // 앞·옆 콘 미감지 연속 횟수 (10 = 0.5초)

    range_min_ = this->get_parameter("range_min").as_double();
    range_max_ = this->get_parameter("range_max").as_double();
    look_distance_ = this->get_parameter("look_distance").as_double();
    max_side_dist_ = this->get_parameter("max_side_dist").as_double();
    cluster_dist_ = this->get_parameter("cluster_dist").as_double();
    max_cone_width_ = this->get_parameter("max_cone_width").as_double();
    min_cluster_points_ = this->get_parameter("min_cluster_points").as_int();
    track_half_width_ = this->get_parameter("track_half_width").as_double();
    safety_radius_ = this->get_parameter("safety_radius").as_double();
    speed_ = this->get_parameter("speed").as_double();
    kp_ = this->get_parameter("kp").as_double();
    stop_distance_ = this->get_parameter("stop_distance").as_double();
    side_back_margin_ = this->get_parameter("side_back_margin").as_double();
    finish_empty_ticks_ = this->get_parameter("finish_empty_ticks").as_int();

    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::LaserScan::ConstSharedPtr msg) { on_scan(msg); });
    cmd_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>("/cmd_vel", 10);
    timer_ = this->create_wall_timer(50ms, [this]() { on_timer(); });

    RCLCPP_INFO(
      this->get_logger(),
      "cone_drive 시작: look=%.2fm, side=%.2fm, half_width=%.2fm, speed=%.2fm/s, kp=%.2f",
      look_distance_, max_side_dist_, track_half_width_, speed_, kp_);
  }

  void publish_stop()
  {
    geometry_msgs::msg::TwistStamped cmd;
    cmd.header.stamp = this->now();
    cmd.header.frame_id = "base_link";
    cmd_pub_->publish(cmd);
  }

private:
  void on_scan(sensor_msgs::msg::LaserScan::ConstSharedPtr msg)
  {
    latest_scan_ = msg;
    last_scan_time_ = this->now();
  }

  void on_timer()
  {
    geometry_msgs::msg::TwistStamped cmd;
    cmd.header.stamp = this->now();
    cmd.header.frame_id = "base_link";

    if (finished_) {
      cmd_pub_->publish(cmd);
      RCLCPP_INFO_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "주행 완료 — 정지 상태 유지");
      return;
    }

    if (!latest_scan_ || (this->now() - last_scan_time_).seconds() > scan_timeout_) {
      cmd_pub_->publish(cmd);
      RCLCPP_INFO_THROTTLE(
        this->get_logger(), *this->get_clock(), 1000,
        "스캔이 오지 않습니다 — 정지");
      return;
    }

    const std::vector<Point> points = extract_points(*latest_scan_, -side_back_margin_);
    const std::vector<Point> near_cones = cluster_cones(points);

    if (!near_cones.empty()) {
      track_started_ = true;
      empty_ticks_ = 0;
    } else if (track_started_) {
      ++empty_ticks_;
      if (empty_ticks_ >= finish_empty_ticks_) {
        finished_ = true;
        cmd_pub_->publish(cmd);
        RCLCPP_INFO(this->get_logger(), "앞·옆 콘 미감지 — 주행 완료 정지");
        return;
      }
    }

    // 조향에는 전방(x > 0) 콘만 사용한다
    std::vector<Point> cones;
    for (const auto & c : near_cones) {
      if (c.x > 0.0) {
        cones.push_back(c);
      }
    }

    // 좌측(y > 0)과 우측(y < 0)에서 각각 가장 가까운 콘 1개씩만 선택해 앞뒤 콘 간격을 무시한다
    const std::optional<Point> left_cone = find_nearest_side_cone(cones, true);
    const std::optional<Point> right_cone = find_nearest_side_cone(cones, false);

    double target_x = 0.4;
    double target_y = 0.0;
    const char * state = "콘 없음 — 직진";

    if (left_cone && right_cone) {
      target_x = std::max(0.20, 0.5 * (left_cone->x + right_cone->x));
      target_y = 0.5 * (left_cone->y + right_cone->y);
      state = "좌우 콘 중앙 추종";
    } else if (left_cone) {
      target_x = std::max(0.20, left_cone->x);
      target_y = left_cone->y - track_half_width_;
      state = "좌측 콘만 감지 — 우측으로 회피";
    } else if (right_cone) {
      target_x = std::max(0.20, right_cone->x);
      target_y = right_cone->y + track_half_width_;
      state = "우측 콘만 감지 — 좌측으로 회피";
    }

    // 인코너 콘이 안전 반경 안으로 바짝 붙으면 반대 방향으로 회피 보정각 추가
    double heading = std::atan2(target_y, target_x) + compute_avoidance_bias(near_cones);
    double raw_angular_z = std::clamp(kp_ * heading, -2.5, 2.5);

    double linear_x = 0.0;
    const std::optional<Point> blocker = find_front_blocker(cones);
    if (blocker) {
      linear_x = 0.0;
      // 정면 콘 때문에 제자리 회전할 때 angular_z가 0 근처로 멈추지 않도록 반대 방향 최소 회전 보장
      if (std::abs(raw_angular_z) < 0.9) {
        raw_angular_z = (blocker->y >= 0.0) ? -1.2 : 1.2;
      }
      state = "정면 근접 — 회피 제자리 회전";
    } else if (!left_cone && !right_cone) {
      linear_x = speed_ * 0.6;
    } else {
      // 고속(0.22 m/s)에서 급커브 진입 시 감속해 코너 이탈 방지
      linear_x = speed_ * std::max(0.25, 1.0 - 0.75 * std::abs(heading));
    }

    // 콘 쌍 전환 시 급격한 조향 튐(진동) 완화
    const double angular_z = 0.65 * raw_angular_z + 0.35 * prev_angular_z_;
    prev_angular_z_ = angular_z;

    cmd.twist.linear.x = linear_x;
    cmd.twist.angular.z = angular_z;
    cmd_pub_->publish(cmd);

    RCLCPP_INFO_THROTTLE(
      this->get_logger(), *this->get_clock(), 1000,
      "%s | 콘 %zu개 | 조향각 %.1f도 | 속도 %.2f m/s, %.2f rad/s",
      state, cones.size(), heading * 180.0 / M_PI, linear_x, angular_z);
  }

  std::vector<Point> extract_points(const sensor_msgs::msg::LaserScan & scan, double min_x) const
  {
    std::vector<Point> points;
    for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
      const float r = scan.ranges[i];
      if (!std::isfinite(r) || r < range_min_ || r > range_max_ || r > look_distance_) {
        continue;
      }
      const double theta = scan.angle_min + static_cast<double>(i) * scan.angle_increment;
      const Point p{r * std::cos(theta), r * std::sin(theta)};
      if (p.x >= min_x && std::abs(p.y) <= max_side_dist_) {
        points.push_back(p);
      }
    }

    std::sort(points.begin(), points.end(), [](const Point & a, const Point & b) {
      return std::atan2(a.y, a.x) < std::atan2(b.y, b.x);
    });
    return points;
  }

  std::vector<Point> cluster_cones(const std::vector<Point> & points) const
  {
    std::vector<Point> cones;
    if (points.empty()) {
      return cones;
    }

    std::vector<std::vector<Point>> clusters;
    clusters.push_back({points.front()});

    for (std::size_t i = 1; i < points.size(); ++i) {
      const Point & prev = clusters.back().back();
      const Point & curr = points[i];
      if (std::hypot(curr.x - prev.x, curr.y - prev.y) <= cluster_dist_) {
        clusters.back().push_back(curr);
      } else {
        clusters.push_back({curr});
      }
    }

    for (const auto & cluster : clusters) {
      if (static_cast<int>(cluster.size()) < min_cluster_points_) {
        continue;
      }
      const double span = std::hypot(
        cluster.back().x - cluster.front().x,
        cluster.back().y - cluster.front().y);
      if (span > max_cone_width_) {
        continue;
      }

      double sum_x = 0.0;
      double sum_y = 0.0;
      for (const auto & p : cluster) {
        sum_x += p.x;
        sum_y += p.y;
      }
      const double n = static_cast<double>(cluster.size());
      cones.push_back({sum_x / n, sum_y / n});
    }

    return cones;
  }

  std::optional<Point> find_nearest_side_cone(const std::vector<Point> & cones, bool left_side) const
  {
    std::optional<Point> best;
    double best_dist = std::numeric_limits<double>::max();

    for (const auto & c : cones) {
      if (left_side && c.y <= 0.0) {
        continue;
      }
      if (!left_side && c.y >= 0.0) {
        continue;
      }
      const double d = std::hypot(c.x, c.y);
      if (d < best_dist) {
        best_dist = d;
        best = c;
      }
    }
    return best;
  }

  std::optional<Point> find_front_blocker(const std::vector<Point> & cones) const
  {
    std::optional<Point> closest;
    double min_dist = std::numeric_limits<double>::max();
    for (const auto & c : cones) {
      if (c.x < stop_distance_ && std::abs(c.y) < 0.13) {
        const double d = std::hypot(c.x, c.y);
        if (d < min_dist) {
          min_dist = d;
          closest = c;
        }
      }
    }
    return closest;
  }

  double compute_avoidance_bias(const std::vector<Point> & cones) const
  {
    double bias = 0.0;
    for (const auto & c : cones) {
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
  double look_distance_ = 0.80;
  double max_side_dist_ = 0.55;
  double cluster_dist_ = 0.10;
  double max_cone_width_ = 0.25;
  int min_cluster_points_ = 2;
  double track_half_width_ = 0.25;
  double safety_radius_ = 0.18;
  double speed_ = 0.22;
  double kp_ = 2.0;
  double stop_distance_ = 0.22;
  double side_back_margin_ = 0.15;
  int finish_empty_ticks_ = 10;
  const double scan_timeout_ = 0.5;

  bool track_started_ = false;
  bool finished_ = false;
  int empty_ticks_ = 0;
  double prev_angular_z_ = 0.0;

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
