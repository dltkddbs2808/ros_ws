// cone_drive — 기본 원칙 기반: 근거리 좌/우 콘 안쪽 중심(M1->M2) 주행 + 코너 외벽 인식 회전 (C++17)
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <optional>
#include <queue>
#include <vector>

#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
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
  : Node("cone_drive"),
    last_scan_time_(this->now()),
    first_scan_time_(this->now())
  {
    // 근거리 트랙 인식 범위 (건너편 트랙 오인식 방지를 위해 2칸 앞까지만 탐색)
    this->declare_parameter("roi_x_min", -0.08);       // 측면 콘 유지 최소 X (m)
    this->declare_parameter("roi_x_max", 0.92);        // 전방 탐색 최대 X (m, 약 2칸 앞)
    this->declare_parameter("roi_y_max", 0.55);        // 좌우 탐색 최대 |Y| (m, 외부 물체 차단)
    this->declare_parameter("cluster_dist", 0.14);     // 같은 콘으로 묶을 점 거리 (m)
    this->declare_parameter("max_cone_width", 0.18);   // 콘 1개 최대 폭 (m, 벽/의자 제외)
    this->declare_parameter("track_half_width", 0.25); // 도로 반폭 (m, 좌우 50cm 기준)

    // 주행 제어 파라미터 (기록 단축 고속 모드)
    this->declare_parameter("max_speed", 0.22);        // 직선 최고 속도 (m/s, Burger 최대치)
    this->declare_parameter("min_curve_speed", 0.14);  // 커브 최소 전진 속도 (m/s)
    this->declare_parameter("max_angular", 2.45);      // 최대 회전 각속도 (rad/s)
    this->declare_parameter("heading_gain", 2.10);     // 조향 P 게인
    this->declare_parameter("cone_clearance", 0.20);   // 콘 밑판(14cm) 근접 회피 반경 (m)
    this->declare_parameter("blocker_x", 0.30);        // 정면 코너 외벽 감지 거리 (m)
    this->declare_parameter("wall_turn_dist", 0.45);   // 정면 방 벽(폭>35cm) 회피 시작 거리 (m)
    this->declare_parameter("wall_stop_dist", 0.34);   // 정면 방 벽 전진 정지 거리 (m)
    this->declare_parameter("angular_trim", 0.06);     // 우측 쏠림 보정 트림 (rad/s)
    this->declare_parameter("start_entry_sec", 0.8);   // 첫 스캔 수신 후 직진 진입 시간 (s)

    roi_x_min_ = this->get_parameter("roi_x_min").as_double();
    roi_x_max_ = this->get_parameter("roi_x_max").as_double();
    roi_y_max_ = this->get_parameter("roi_y_max").as_double();
    cluster_dist_ = this->get_parameter("cluster_dist").as_double();
    max_cone_width_ = this->get_parameter("max_cone_width").as_double();
    track_half_width_ = this->get_parameter("track_half_width").as_double();

    max_speed_ = std::clamp(this->get_parameter("max_speed").as_double(), 0.0, 0.22);
    min_curve_speed_ = std::clamp(this->get_parameter("min_curve_speed").as_double(), 0.04, max_speed_);
    max_angular_ = std::clamp(this->get_parameter("max_angular").as_double(), 0.2, 2.84);
    heading_gain_ = this->get_parameter("heading_gain").as_double();
    cone_clearance_ = this->get_parameter("cone_clearance").as_double();
    blocker_x_ = this->get_parameter("blocker_x").as_double();
    wall_turn_dist_ = this->get_parameter("wall_turn_dist").as_double();
    wall_stop_dist_ = this->get_parameter("wall_stop_dist").as_double();
    angular_trim_ = this->get_parameter("angular_trim").as_double();
    start_entry_sec_ = this->get_parameter("start_entry_sec").as_double();

    pts_.reserve(260);
    all_cones_.reserve(36);
    track_cones_.reserve(30);
    cones_.reserve(24);

    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::LaserScan::ConstSharedPtr msg) {
        const rclcpp::Time now = this->now();
        if (!has_first_scan_) {
          has_first_scan_ = true;
          first_scan_time_ = now;
        }
        latest_scan_ = std::move(msg);
        last_scan_time_ = now;
      });
    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/odom", 10,
      [this](const nav_msgs::msg::Odometry::ConstSharedPtr msg) {
        odom_x_ = msg->pose.pose.position.x;
        odom_y_ = msg->pose.pose.position.y;
        const auto & q = msg->pose.pose.orientation;
        odom_yaw_ = std::atan2(
          2.0 * (q.w * q.z + q.x * q.y),
          1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        has_odom_ = true;
        if (trail_.empty() ||
          std::hypot(odom_x_ - trail_.back().x, odom_y_ - trail_.back().y) >= 0.12)
        {
          trail_.push_back({odom_x_, odom_y_});
          if (trail_.size() > 50) {
            trail_.erase(trail_.begin());
          }
        }
      });
    cmd_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>("/cmd_vel", 10);
    timer_ = this->create_wall_timer(50ms, [this]() { on_timer(); });

    RCLCPP_INFO(
      this->get_logger(),
      "cone_drive(기본 안쪽 중심선 M1->M2 모드) 시작 | ROI x=[%.2f, %.2f] |y|<=%.2f, v=[%.2f, %.2f]m/s",
      roi_x_min_, roi_x_max_, roi_y_max_, min_curve_speed_, max_speed_);
  }

  void publish_stop()
  {
    prev_v_ = 0.0;
    prev_w_ = 0.0;
    curve_hint_ = 0.0;
    corner_dir_ = 0;
    corner_turn_ticks_ = 0;
    corner_cooldown_ticks_ = 0;
    reverse_dir_ = 0;
    reverse_ticks_ = 0;
    reverse_cooldown_ticks_ = 0;
    no_next_gate_ticks_ = 0;
    geometry_msgs::msg::TwistStamped cmd;
    cmd.header.stamp = this->now();
    cmd.header.frame_id = "base_link";
    cmd_pub_->publish(cmd);
  }

private:
  void on_timer()
  {
    const rclcpp::Time now = this->now();
    if (!latest_scan_ || (now - last_scan_time_).seconds() > 0.5) {
      publish_stop();
      return;
    }

    if (finished_) {
      publish_stop();
      RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1500, "완주 정지 유지");
      return;
    }

    // 첫 스캔 수신 후 start_entry_sec_ 동안 출발선 안쪽으로 직진 진입
    if ((now - first_scan_time_).seconds() < start_entry_sec_) {
      const double cmd_v = 0.78 * max_speed_ + 0.22 * prev_v_;
      const double cmd_w = angular_trim_;
      prev_v_ = cmd_v;
      prev_w_ = cmd_w;
      publish_cmd(now, cmd_v, cmd_w);
      RCLCPP_INFO_THROTTLE(
        this->get_logger(), *this->get_clock(), 500,
        "출발 직진 진입 | 경과=%.1f/%.1fs | 속도=(%.2f,%.2f)",
        (now - first_scan_time_).seconds(), start_entry_sec_, cmd_v, cmd_w);
      return;
    }

    // 1. 근거리 ROI 안의 콘만 군집화 (건너편 트랙 차단)
    cluster_local_cones(*latest_scan_);

    // 2. 전방 콘 개수 및 정면 초근접 외벽(blocker) 감지 (안쪽 피벗 콘 오감지 방지를 위해 |y|<0.12m만)
    int forward_cones = 0;
    double min_blocker_x = std::numeric_limits<double>::max();
    double blocker_y = 0.0;
    for (const auto & c : cones_) {
      if (c.x > 0.05) { ++forward_cones; }
      if (c.x >= 0.08 && c.x < 0.36 && std::abs(c.y) < 0.12) {
        if (c.x < min_blocker_x) {
          min_blocker_x = c.x;
          blocker_y = c.y;
        }
      }
    }

    // 완주 정지 판정 (최소 5초 주행 후 전방 콘이 0.8초간 완전히 없을 때)
    if (forward_cones > 0) {
      ++valid_ticks_;
      no_cone_time_ = 0.0;
    } else if (valid_ticks_ >= 100) {
      no_cone_time_ += 0.05;
      if (no_cone_time_ >= 0.80) {
        finished_ = true;
        publish_stop();
        RCLCPP_INFO(this->get_logger(), "완주 정지! (전방 콘 없음)");
        return;
      }
    }

    // 3. 현재 게이트(L1, R1) 탐색: 가장 가까운 좌/우 콘 1개씩
    const auto l1_idx = find_near_side_cone(true);
    const auto r1_idx = find_near_side_cone(false);

    // 4. 다음 게이트(L2, R2) 탐색: L1/R1에서 40cm 앞(0.22~0.56m)에 이어진 콘 1개씩
    const auto l2_idx = l1_idx ? find_next_wall_cone(*l1_idx, r1_idx) : std::nullopt;
    const auto r2_idx = r1_idx ? find_next_wall_cone(*r1_idx, l1_idx) : std::nullopt;

    // 5. 현재 중심점 M1 & 다음 중심점 M2 계산 (양쪽 콘 중점을 최우선으로 신뢰)
    const bool has_both_1 = (l1_idx.has_value() && r1_idx.has_value());
    std::optional<Point> m1;
    if (has_both_1) {
      const Point & lp = cones_[*l1_idx];
      const Point & rp = cones_[*r1_idx];
      m1 = Point{0.5 * (lp.x + rp.x), 0.5 * (lp.y + rp.y)};
    } else if (l1_idx) {
      const Point & lp = cones_[*l1_idx];
      // 좌측 콘만 보일 때(우측 커브 진입 등) 좌측 벽 쪽(+y)으로 절대 쏠리지 않도록 <= 0.0 제한
      const double y_safe = std::clamp(lp.y - track_half_width_, -0.22, 0.0);
      m1 = Point{std::max(0.24, lp.x), y_safe};
    } else if (r1_idx) {
      const Point & rp = cones_[*r1_idx];
      // 우측 콘만 보일 때(좌측 커브 진입 등) 우측 벽 쪽(-y)으로 절대 쏠리지 않도록 >= 0.0 제한
      const double y_safe = std::clamp(rp.y + track_half_width_, 0.0, 0.22);
      m1 = Point{std::max(0.24, rp.x), y_safe};
    }

    std::optional<Point> m2;
    if (l2_idx && r2_idx) {
      const Point & lp2 = cones_[*l2_idx];
      const Point & rp2 = cones_[*r2_idx];
      const double w = std::hypot(lp2.x - rp2.x, lp2.y - rp2.y);
      // 커브 구간에서 대각선 쌍 폭이 넓어지는 점을 감안해 0.85m까지 허용
      if (w >= 0.32 && w <= 0.85) {
        m2 = Point{0.5 * (lp2.x + rp2.x), 0.5 * (lp2.y + rp2.y)};
      }
    }
    // 단벽 M2 추정: (1) M1이 단벽이거나, (2) 외벽이 진행 방향 안쪽으로 꺾여 들어올 때(코너 확실)만 허용
    if (!m2 && l1_idx && l2_idx) {
      const Point & p1 = cones_[*l1_idx];
      const Point & p2 = cones_[*l2_idx];
      const bool bending_inward = (p2.y < p1.y - 0.05);  // 좌측 벽이 우측(안쪽)으로 꺾임 -> 우회전 코너
      if (!has_both_1 || bending_inward) {
        const double dx = p2.x - p1.x;
        const double dy = p2.y - p1.y;
        const double len = std::hypot(dx, dy);
        if (len > 1e-3) {
          const double nx = dy / len;
          const double ny = -dx / len;
          m2 = Point{p2.x + track_half_width_ * nx, p2.y + track_half_width_ * ny};
        }
      }
    }
    if (!m2 && r1_idx && r2_idx) {
      const Point & p1 = cones_[*r1_idx];
      const Point & p2 = cones_[*r2_idx];
      const bool bending_inward = (p2.y > p1.y + 0.05);  // 우측 벽이 좌측(안쪽)으로 꺾임 -> 좌회전 코너
      if (!has_both_1 || bending_inward) {
        const double dx = p2.x - p1.x;
        const double dy = p2.y - p1.y;
        const double len = std::hypot(dx, dy);
        if (len > 1e-3) {
          const double nx = -dy / len;
          const double ny = dx / len;
          m2 = Point{p2.x + track_half_width_ * nx, p2.y + track_half_width_ * ny};
        }
      }
    }

    // 6. 커브 굴곡도(좌우 비대칭) & 안쪽/바깥쪽 콘 개수 분석
    //    - 우회전 커브: 좌측(외곽) 콘이 더 많고(local_L > local_R), 벽이 우측(Δy < 0)으로 굴곡
    //    - 좌회전 커브: 우측(외곽) 콘이 더 많고(local_R > local_L), 벽이 좌측(Δy > 0)으로 굴곡
    int local_left = 0;
    int local_right = 0;
    for (const auto & c : cones_) {
      if (c.x < 0.02 || c.x > 0.85) { continue; }
      if (c.y > 0.08) { ++local_left; }
      if (c.y < -0.08) { ++local_right; }
    }

    // 벽 굴곡도(wall_bend): L1->L2, R1->R2의 y 변화량 (+면 좌회전 굴곡, -면 우회전 굴곡)
    double bend_sum = 0.0;
    int bend_cnt = 0;
    if (l1_idx && l2_idx) {
      bend_sum += (cones_[*l2_idx].y - cones_[*l1_idx].y);
      ++bend_cnt;
    }
    if (r1_idx && r2_idx) {
      bend_sum += (cones_[*r2_idx].y - cones_[*r1_idx].y);
      ++bend_cnt;
    }
    const double wall_bend = (bend_cnt > 0) ? (bend_sum / static_cast<double>(bend_cnt)) : 0.0;

    // 현재 게이트 좌우 비대칭(gate_asym = L1.y + R1.y): +면 왼쪽이 넓음(좌회전), -면 오른쪽이 넓음(우회전)
    const double gate_asym = has_both_1 ? (cones_[*l1_idx].y + cones_[*r1_idx].y) : 0.0;

    // 코너 진입 전 굴곡/비대칭 신호를 부드럽게 누적 기억
    if (bend_cnt > 0 || has_both_1) {
      const double inst_hint = 0.65 * wall_bend + 0.35 * gate_asym;
      curve_hint_ = 0.40 * inst_hint + 0.60 * curve_hint_;
    }

    if (corner_cooldown_ticks_ > 0) {
      --corner_cooldown_ticks_;
    }
    if (reverse_cooldown_ticks_ > 0) {
      --reverse_cooldown_ticks_;
    }

    const bool has_next_gate = (l2_idx.has_value() || r2_idx.has_value());
    if (!has_next_gate) {
      ++no_next_gate_ticks_;
    } else {
      no_next_gate_ticks_ = 0;
    }

    // 지나온 경로(/odom 궤적) 기반 방향별 방문 점수: 0 = 안 지나간 길, >0 = 왔던 길
    const int visited_ahead = count_visited_along(0.0);
    const int visited_left = count_visited_along(70.0 * M_PI / 180.0);
    const int visited_right = count_visited_along(-70.0 * M_PI / 180.0);

    // 정면 실제 방 벽(폭>35cm, 점>=6개) 감지 (콘은 절대 벽으로 오인식하지 않음)
    const bool wall_ahead = (raw_wall_front_ < wall_turn_dist_);

    // 역주행 감지: 최소 0.7m 이상 주행 후 정면 바로 앞에 지나온 궤적이 2개 이상 겹칠 때
    const bool start_reverse_fix =
      has_odom_ && (trail_.size() >= 6) &&
      (reverse_dir_ == 0) && (reverse_cooldown_ticks_ == 0) &&
      (corner_dir_ == 0) && (visited_ahead >= 2);

    bool in_reverse_fix = false;
    if (reverse_dir_ != 0) {
      if (reverse_ticks_ >= 28 || (reverse_ticks_ >= 8 && visited_ahead == 0 && !wall_ahead)) {
        reverse_dir_ = 0;
        reverse_ticks_ = 0;
        reverse_cooldown_ticks_ = 25;  // 1.25초간 재발동 방지
      } else {
        in_reverse_fix = true;
      }
    }

    // 새 통로 정렬 완료 여부: 좌/우 콘이 양쪽에 모두 보이고(L1, R1) 정면 콘·벽이 비어 있을 때
    const bool corridor_aligned =
      has_both_1 && has_next_gate &&
      (min_blocker_x >= blocker_x_ + 0.04) &&
      (raw_wall_front_ >= wall_turn_dist_ + 0.06);

    // 90도 코너 / 벽 회피 진입 조건
    const bool start_corner =
      (corner_dir_ == 0) &&
      (wall_ahead ||
      (!cones_.empty() && (corner_cooldown_ticks_ == 0) &&
      (min_blocker_x < blocker_x_ ||
      ((no_next_gate_ticks_ >= 2) &&
      (std::abs(curve_hint_) > 0.06 || std::abs(local_left - local_right) >= 2)))));

    // 코너 회전 유지 조건: 최소 0.25초(5틱), 최대 0.75초(15틱, 약 92도) 빠른 코너 탈출
    bool in_corner_turn = false;
    if (corner_dir_ != 0) {
      const bool hit_max = (corner_turn_ticks_ >= 15) && (raw_wall_front_ >= wall_stop_dist_ + 0.04);
      if (hit_max || (corner_turn_ticks_ >= 5 && corridor_aligned)) {
        corner_dir_ = 0;
        corner_turn_ticks_ = 0;
        corner_cooldown_ticks_ = 16;  // 0.8초간 새 통로로 고속 진입 보장
        curve_hint_ = 0.0;
      } else {
        in_corner_turn = true;
      }
    }

    double target_x = 0.38;
    double target_y = 0.0;
    double target_v = max_speed_;
    double raw_w = 0.0;
    double heading = 0.0;
    const char * state = "전방 탐색 직진";

    if (start_reverse_fix || in_reverse_fix) {
      if (reverse_dir_ == 0) {
        // 왔던 길(역주행)에서 벗어날 때 안 지나간 쪽으로 제자리 회전
        if (visited_left != visited_right) {
          reverse_dir_ = (visited_left < visited_right) ? 1 : -1;
        } else if (std::abs(gate_asym) > 0.05) {
          reverse_dir_ = (gate_asym >= 0.0) ? 1 : -1;
        } else {
          reverse_dir_ = 1;
        }
        reverse_ticks_ = 0;
      }
      ++reverse_ticks_;
      target_v = 0.0;
      raw_w = static_cast<double>(reverse_dir_) * 2.15;
      target_x = 0.25;
      target_y = static_cast<double>(reverse_dir_) * 0.30;
      heading = std::atan2(target_y, target_x);
      state = (reverse_dir_ > 0) ? "역주행 방지 좌회전" : "역주행 방지 우회전";
    } else if (start_corner || in_corner_turn) {
      if (corner_dir_ == 0) {
        // 코너/벽 회피 방향 결정 우선순위:
        // 1) 벽 감지 또는 한쪽이 명확히 '왔던 길'이면 무조건 '안 지나간 길' 선택!
        // 2) 정면 외벽 콘(blocker_y)의 반대쪽
        // 3) 현재 게이트 좌우 비대칭(gate_asym: 더 넓게 열린 쪽)
        // 4) 코너 진입 전 감지한 벽 굴곡 방향(curve_hint_)
        // 5) 안쪽 코너는 콘 개수가 더 적음 (local_left < local_right -> 좌회전, 반대 -> 우회전)
        const bool one_side_visited =
          has_odom_ && (trail_.size() >= 6) &&
          ((visited_left == 0 && visited_right >= 1) || (visited_right == 0 && visited_left >= 1));
        if (one_side_visited && (wall_ahead || visited_left >= 2 || visited_right >= 2)) {
          corner_dir_ = (visited_left < visited_right) ? 1 : -1;
        } else if (wall_ahead && std::abs(curve_hint_) > 0.05) {
          // 벽 감지 시 직전 커브 굴곡 방향을 우선 유지해 좌<->우 왕복 시간 손실 방지
          corner_dir_ = (curve_hint_ >= 0.0) ? 1 : -1;
        } else if (min_blocker_x < blocker_x_ && std::abs(blocker_y) > 0.04) {
          corner_dir_ = (blocker_y >= 0.0) ? -1 : 1;
        } else if (std::abs(gate_asym) > 0.08) {
          corner_dir_ = (gate_asym >= 0.0) ? 1 : -1;
        } else if (std::abs(curve_hint_) > 0.05) {
          corner_dir_ = (curve_hint_ >= 0.0) ? 1 : -1;
        } else if (local_left != local_right) {
          corner_dir_ = (local_left < local_right) ? 1 : -1;
        } else if (l1_idx && !r1_idx) {
          corner_dir_ = -1;
        } else {
          corner_dir_ = 1;
        }
        corner_turn_ticks_ = 0;
      }
      ++corner_turn_ticks_;
      // 정면 벽(<=0.34m) 또는 초근접 콘(<=0.20m) 앞에서는 전진 완전 차단(0.0m/s), 그 외 고속 호 회전
      target_v = (raw_wall_front_ < wall_stop_dist_ || min_blocker_x < 0.20) ? 0.0 : 0.13;
      raw_w = static_cast<double>(corner_dir_) * 2.15;
      target_x = 0.28;
      target_y = static_cast<double>(corner_dir_) * 0.28;
      heading = std::atan2(target_y, target_x);
      if (wall_ahead) {
        state = (corner_dir_ > 0) ? "벽 감지(미방문) 좌회전" : "벽 감지(미방문) 우회전";
      } else {
        state = (corner_dir_ > 0) ? "코너 감지 좌회전" : "코너 감지 우회전";
      }
    } else {

      if (m1 || m2) {
        if (m1 && m2) {
          // 현재 중앙(M1)을 유지하면서 다음 칸 코너 중앙(M2)으로 부드럽게 선행 조향
          target_x = 0.40 * m1->x + 0.60 * m2->x;
          target_y = 0.40 * m1->y + 0.60 * m2->y;
          state = "M1->M2 중심 주행";
        } else if (m1) {
          target_x = m1->x;
          target_y = m1->y;
          state = "M1 단일게이트 중심";
        } else {
          target_x = m2->x;
          target_y = m2->y;
          state = "M2 전방 중심";
        }

        target_x = std::max(0.22, target_x);
        const double avoid_bias = compute_cone_clearance_bias();
        // 벽 굴곡(wall_bend)이 뚜렷하면 커브 진입 전에 미리 선행 조향 + 조기 감속
        const double bend_ff = (std::abs(wall_bend) > 0.07)
          ? std::clamp(0.75 * wall_bend, -0.30, 0.30) : 0.0;
        const double dist2 = std::max(0.06, target_x * target_x + target_y * target_y);
        const double curvature = 2.0 * target_y / dist2;
        heading = std::atan2(target_y, target_x) + avoid_bias + bend_ff;

        // 18도(0.32rad) 이하 완만 커브는 최고속도 0.22m/s 유지, 급커브만 최소 감속
        const double abs_h = std::abs(heading);
        if (abs_h <= 0.32) {
          target_v = max_speed_;
        } else if (abs_h >= 0.80) {
          target_v = 0.10;
        } else {
          const double ratio = (abs_h - 0.32) / (0.80 - 0.32);
          target_v = max_speed_ - ratio * (max_speed_ - min_curve_speed_);
        }
        raw_w = std::clamp(
          target_v * curvature + heading_gain_ * heading,
          -max_angular_, max_angular_);
      } else {
        target_v = 0.20;
        raw_w = 0.0;
        curve_hint_ *= 0.85;
        state = "전방 탐색 고속직진";
      }
    }

    const double cmd_v = (target_v == 0.0) ? 0.0 : (0.88 * target_v + 0.12 * prev_v_);
    const double trim = (cmd_v > 0.05) ? angular_trim_ : 0.0;
    const double cmd_w = std::clamp(0.88 * raw_w + 0.12 * prev_w_ + trim, -max_angular_, max_angular_);
    prev_v_ = cmd_v;
    prev_w_ = cmd_w;

    publish_cmd(now, cmd_v, cmd_w);

    RCLCPP_INFO_THROTTLE(
      this->get_logger(), *this->get_clock(), 500,
      "%s | 콘=%zu(L=%d R=%d 굴곡=%.2f) 벽F=%.2f 방문(F%d/L%d/R%d) | 목표=(%.2f,%.2f) %.1f도 | 속도=(%.2f,%.2f)",
      state, cones_.size(), local_left, local_right, wall_bend,
      std::min(raw_wall_front_, 9.99), visited_ahead, visited_left, visited_right,
      target_x, target_y, heading * 180.0 / M_PI, cmd_v, cmd_w);
  }

  int count_visited_along(double local_angle) const
  {
    if (!has_odom_ || trail_.size() < 4) { return 0; }
    const double world_ang = odom_yaw_ + local_angle;
    const double ca = std::cos(world_ang);
    const double sa = std::sin(world_ang);
    // 방금 서 있던 바로 직전 2개 점은 제외하고 과거 지나온 길과 겹치는지 확인
    const std::size_t limit = trail_.size() - 2;
    int hits = 0;
    for (double r : {0.35, 0.55, 0.75}) {
      const double px = odom_x_ + r * ca;
      const double py = odom_y_ + r * sa;
      for (std::size_t i = 0; i < limit; ++i) {
        if (std::hypot(px - trail_[i].x, py - trail_[i].y) < 0.28) {
          ++hits;
          break;
        }
      }
    }
    return hits;
  }

  void publish_cmd(const rclcpp::Time & now, double v, double w)
  {
    geometry_msgs::msg::TwistStamped cmd;
    cmd.header.stamp = now;
    cmd.header.frame_id = "base_link";
    cmd.twist.linear.x = v;
    cmd.twist.angular.z = w;
    cmd_pub_->publish(cmd);
  }

  std::optional<std::size_t> find_near_side_cone(bool left) const
  {
    std::optional<std::size_t> best;
    double best_d = std::numeric_limits<double>::max();

    // 1차: 전방(x >= 0.02m)에서 가장 가까운 좌/우 콘
    for (std::size_t i = 0; i < cones_.size(); ++i) {
      const auto & c = cones_[i];
      if (c.x < 0.02 || c.x > 0.65) { continue; }
      if (left && (c.y < 0.08 || c.y > 0.50)) { continue; }
      if (!left && (c.y > -0.08 || c.y < -0.50)) { continue; }
      const double d = std::hypot(c.x, c.y);
      if (d < best_d) {
        best_d = d;
        best = i;
      }
    }
    if (best) { return best; }

    // 2차: 코너 도중 바로 옆(x in [-0.08, 0.02])에 걸친 콘 보조 탐색
    for (std::size_t i = 0; i < cones_.size(); ++i) {
      const auto & c = cones_[i];
      if (c.x < roi_x_min_ || c.x > 0.65) { continue; }
      if (left && (c.y < 0.08 || c.y > 0.50)) { continue; }
      if (!left && (c.y > -0.08 || c.y < -0.50)) { continue; }
      const double d = std::hypot(c.x, c.y);
      if (d < best_d) {
        best_d = d;
        best = i;
      }
    }
    return best;
  }

  std::optional<std::size_t> find_next_wall_cone(
    std::size_t base_idx,
    const std::optional<std::size_t> & opp_idx) const
  {
    const Point & base = cones_[base_idx];
    std::optional<std::size_t> best;
    double best_cost = std::numeric_limits<double>::max();

    for (std::size_t i = 0; i < cones_.size(); ++i) {
      if (i == base_idx || (opp_idx && i == *opp_idx)) { continue; }
      const Point & cand = cones_[i];
      const double dx = cand.x - base.x;
      const double dy = cand.y - base.y;
      const double d = std::hypot(dx, dy);

      // 앞뒤 콘 간격 40cm 기준 (오차 감안 22~55cm, 전방 방향만 허용)
      if (d < 0.22 || d > 0.55) { continue; }
      if (dx < 0.0) { continue; }
      // 반대쪽 벽 기준 콘과 너무 가까우면 반대쪽 벽 콘이므로 제외
      if (opp_idx) {
        const Point & opp = cones_[*opp_idx];
        if (std::hypot(cand.x - opp.x, cand.y - opp.y) < 0.34) { continue; }
      }

      const double cost = std::abs(d - 0.40) + 0.25 * std::max(0.0, -dx);
      if (cost < best_cost) {
        best_cost = cost;
        best = i;
      }
    }
    return best;
  }

  double compute_cone_clearance_bias() const
  {
    double bias = 0.0;
    for (const auto & c : cones_) {
      if (c.x < 0.0 || c.x > 0.45) { continue; }
      const double d = std::hypot(c.x, c.y);
      if (d < cone_clearance_) {
        const double ratio = (cone_clearance_ - d) / cone_clearance_;
        bias += (c.y >= 0.0) ? -0.45 * ratio : 0.45 * ratio;
      }
    }
    return std::clamp(bias, -0.45, 0.45);
  }

  void cluster_local_cones(const sensor_msgs::msg::LaserScan & scan)
  {
    pts_.clear();
    all_cones_.clear();
    track_cones_.clear();
    cones_.clear();
    raw_wall_front_ = 9.99;

    // 1) 전방+측면(r <= 1.50m, x >= -0.18m) 스캔 수집
    for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
      const float r = scan.ranges[i];
      if (!std::isfinite(r) || r < 0.14f || r > 1.50f) { continue; }
      const double th = scan.angle_min + static_cast<double>(i) * scan.angle_increment;
      const double x = r * std::cos(th) - 0.032;
      const double y = r * std::sin(th);
      if (x >= -0.18) {
        pts_.push_back({x, y});
      }
    }

    if (pts_.empty()) { return; }

    std::sort(pts_.begin(), pts_.end(), [](const Point & a, const Point & b) {
      return std::atan2(a.y, a.x) < std::atan2(b.y, b.x);
    });

    std::size_t start = 0;
    for (std::size_t i = 1; i <= pts_.size(); ++i) {
      const bool split = (i == pts_.size()) ||
        (std::hypot(pts_[i].x - pts_[i - 1].x, pts_[i].y - pts_[i - 1].y) > cluster_dist_);
      if (!split) { continue; }

      const std::size_t count = i - start;
      const double width = std::hypot(
        pts_[i - 1].x - pts_[start].x, pts_[i - 1].y - pts_[start].y);
      if (width <= max_cone_width_) {
        double sx = 0.0;
        double sy = 0.0;
        for (std::size_t k = start; k < i; ++k) {
          sx += pts_[k].x;
          sy += pts_[k].y;
        }
        const double inv = 1.0 / static_cast<double>(count);
        all_cones_.push_back({sx * inv, sy * inv});
      } else if (width > 0.35 && count >= 6) {
        // 폭 35cm 초과 & 점 6개 이상 = 확실한 방 벽(콘 절대 오인식 불가) -> 정면 벽 거리 측정
        for (std::size_t k = start; k < i; ++k) {
          if (pts_[k].x > 0.05 && std::abs(pts_[k].y) < 0.25) {
            raw_wall_front_ = std::min(raw_wall_front_, std::hypot(pts_[k].x, pts_[k].y));
          }
        }
      }
      start = i;
    }

    if (all_cones_.empty()) { return; }

    // 2) 로봇 주변(r <= 0.78m)에서 0.68m 간격으로 이어진 실제 트랙 콘만 연결 성분으로 추출
    std::vector<bool> visited(all_cones_.size(), false);
    std::queue<std::size_t> q;
    for (std::size_t i = 0; i < all_cones_.size(); ++i) {
      if (std::hypot(all_cones_[i].x, all_cones_[i].y) <= 0.78) {
        visited[i] = true;
        q.push(i);
      }
    }
    while (!q.empty()) {
      const std::size_t u = q.front();
      q.pop();
      track_cones_.push_back(all_cones_[u]);
      for (std::size_t v = 0; v < all_cones_.size(); ++v) {
        if (visited[v]) { continue; }
        if (std::hypot(all_cones_[u].x - all_cones_[v].x, all_cones_[u].y - all_cones_[v].y) <= 0.68) {
          visited[v] = true;
          q.push(v);
        }
      }
    }

    // 3) 게이트(M1->M2) 계산에는 근거리 ROI 안의 트랙 콘만 사용 (건너편 트랙 오인식 차단)
    for (const auto & c : track_cones_) {
      if (c.x >= roi_x_min_ && c.x <= roi_x_max_ && std::abs(c.y) <= roi_y_max_) {
        cones_.push_back(c);
      }
    }
  }

  double roi_x_min_ = -0.08;
  double roi_x_max_ = 0.92;
  double roi_y_max_ = 0.55;
  double cluster_dist_ = 0.14;
  double max_cone_width_ = 0.18;
  double track_half_width_ = 0.25;

  double max_speed_ = 0.22;
  double min_curve_speed_ = 0.14;
  double max_angular_ = 2.45;
  double heading_gain_ = 2.10;
  double cone_clearance_ = 0.20;
  double blocker_x_ = 0.30;
  double wall_turn_dist_ = 0.45;
  double wall_stop_dist_ = 0.34;
  double angular_trim_ = 0.06;
  double start_entry_sec_ = 0.8;

  bool has_first_scan_ = false;
  bool has_odom_ = false;
  double odom_x_ = 0.0;
  double odom_y_ = 0.0;
  double odom_yaw_ = 0.0;
  std::vector<Point> trail_;
  int corner_dir_ = 0;
  int corner_turn_ticks_ = 0;
  int corner_cooldown_ticks_ = 0;
  int reverse_dir_ = 0;
  int reverse_ticks_ = 0;
  int reverse_cooldown_ticks_ = 0;
  int no_next_gate_ticks_ = 0;
  double raw_wall_front_ = 9.99;
  bool finished_ = false;
  int valid_ticks_ = 0;
  double no_cone_time_ = 0.0;
  double prev_v_ = 0.0;
  double prev_w_ = 0.0;
  double curve_hint_ = 0.0;

  std::vector<Point> pts_;
  std::vector<Point> all_cones_;
  std::vector<Point> track_cones_;
  std::vector<Point> cones_;

  sensor_msgs::msg::LaserScan::ConstSharedPtr latest_scan_;
  rclcpp::Time last_scan_time_;
  rclcpp::Time first_scan_time_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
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
