// cone_drive — 고속 완주 모드: 직선·완만커브 최대속도(0.22m/s) 레코드라인 + 빠른 V코너 호 회전 (C++17)
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <optional>
#include <queue>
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
  : Node("cone_drive"),
    start_time_(this->now()),
    corner_release_time_(this->now() - rclcpp::Duration::from_seconds(5.0)),
    last_scan_time_(this->now())
  {
    // 앞 한 칸 콘 군집화 범위 + 연결 트랙 콘 범위
    this->declare_parameter("min_x", 0.10);             // 앞 한 칸 최소 전방 거리 (m)
    this->declare_parameter("max_x", 0.75);             // 앞 한 칸 최대 전방 거리 (m)
    this->declare_parameter("max_y", 0.52);             // 앞 한 칸 좌우 폭 제한 (m)
    this->declare_parameter("wide_max_r", 1.05);        // 다음 코스 트랙 콘 최대 탐색 반경 (m)
    this->declare_parameter("connect_dist", 0.55);      // 트랙 콘 연결 최대 간격 (m, 예비콘·의자 차단)
    this->declare_parameter("cluster_dist", 0.15);      // 같은 물체로 묶을 점 거리 (m, 흰 벽 쪼개짐 방지)
    this->declare_parameter("max_cone_width", 0.18);    // 콘 1개 최대 폭 (m, 흰 벽·책상 제외)
    this->declare_parameter("track_half_width", 0.25);  // 한쪽 콘만 보일 때 안쪽 오프셋 (m)

    // 고속 주파 설정: 완만한 코너는 감속 없이 0.22m/s 돌파, 급격한 V코너만 빠르게 회전
    this->declare_parameter("speed", 0.22);             // 최대 직진 속도 (m/s)
    this->declare_parameter("kp", 2.2);                 // 조향 비례 게인
    this->declare_parameter("max_angular", 1.75);       // 최대 회전 각속도 (rad/s)
    this->declare_parameter("corner_detect_x", 0.34);   // 진짜 V코너 외벽 진입 거리 (m, 직선 오감지 방지)
    this->declare_parameter("corner_corridor_y", 0.11); // V코너 감지 정면 중앙 통로 반폭 (m)
    this->declare_parameter("front_stop_dist", 0.23);   // 정면 초근접 시 제자리 회전 거리 (m)
    this->declare_parameter("cone_clearance", 0.20);    // 콘 밑판(14cm) 회피 반경 (m)
    this->declare_parameter("angular_trim", 0.06);      // 우측 쏠림(배터리 무게 편향) 보정용 좌측 트림 (rad/s)

    min_x_ = this->get_parameter("min_x").as_double();
    max_x_ = this->get_parameter("max_x").as_double();
    max_y_ = this->get_parameter("max_y").as_double();
    wide_max_r_ = this->get_parameter("wide_max_r").as_double();
    connect_dist_ = this->get_parameter("connect_dist").as_double();
    cluster_dist_ = this->get_parameter("cluster_dist").as_double();
    max_cone_width_ = this->get_parameter("max_cone_width").as_double();
    track_half_width_ = this->get_parameter("track_half_width").as_double();

    speed_ = std::clamp(this->get_parameter("speed").as_double(), 0.0, 0.22);
    kp_ = this->get_parameter("kp").as_double();
    max_angular_ = std::clamp(this->get_parameter("max_angular").as_double(), 0.2, 2.84);
    corner_detect_x_ = this->get_parameter("corner_detect_x").as_double();
    corner_corridor_y_ = this->get_parameter("corner_corridor_y").as_double();
    front_stop_dist_ = this->get_parameter("front_stop_dist").as_double();
    cone_clearance_ = this->get_parameter("cone_clearance").as_double();
    angular_trim_ = this->get_parameter("angular_trim").as_double();

    pts_.reserve(240);
    all_cones_.reserve(32);
    track_cones_.reserve(24);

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
      "cone_drive(M1->M2 고속+완주정지) 시작 | speed=%.2fm/s, max_w=%.2f, corner_x=%.2fm",
      speed_, max_angular_, corner_detect_x_);
  }

  void publish_stop()
  {
    prev_v_ = 0.0;
    prev_w_ = 0.0;
    corner_turn_dir_ = 0;
    corner_repositioning_ = false;
    reposition_time_ = 0.0;
    last_corner_dir_ = 0;
    turned_angle_ = 0.0;
    track_bias_ = 0.0;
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
      RCLCPP_INFO_THROTTLE(
        this->get_logger(), *this->get_clock(), 1000,
        "완주 정지 유지 (%s)", finish_reason_);
      return;
    }

    cluster_track_cones(*latest_scan_);

    // 1. 현재 콘 쌍(L1, R1 -> 중점 M1)과 다음 콘 쌍(L2, R2 -> 중점 M2)을 기하학적으로 엄격히 매칭
    //    (앞뒤 간격 40cm를 좌우 폭 50cm 길로 착각하는 오류 원천 차단)
    struct Gate
    {
      Point l;
      Point r;
      Point mid;
      std::size_t li;
      std::size_t ri;
    };

    std::optional<Gate> gate1;
    std::optional<Gate> gate2;
    double best_g1_score = std::numeric_limits<double>::max();

    for (std::size_t i = 0; i < track_cones_.size(); ++i) {
      const auto & a = track_cones_[i];
      if (a.x < min_x_ || a.x > 0.75 || std::abs(a.y) > 0.58) { continue; }
      for (std::size_t j = i + 1; j < track_cones_.size(); ++j) {
        const auto & b = track_cones_[j];
        if (b.x < min_x_ || b.x > 0.75 || std::abs(b.y) > 0.58) { continue; }

        const bool a_is_left = (a.y >= b.y);
        const Point & lc = a_is_left ? a : b;
        const Point & rc = a_is_left ? b : a;
        const std::size_t li = a_is_left ? i : j;
        const std::size_t ri = a_is_left ? j : i;

        // 반드시 로봇 기준 왼쪽(y > +0.05)과 오른쪽(y < -0.05)에 각각 1개씩 있어야 함
        if (lc.y < 0.05 || rc.y > -0.05) { continue; }

        const double dy = lc.y - rc.y;
        const double dx = std::abs(lc.x - rc.x);
        const double dist = std::hypot(dx, dy);

        // 진짜 좌우 콘 쌍(50cm): 거리 42~66cm, 좌우차 >= 36cm, 앞뒤차 <= 24cm (40cm 앞뒤 콘 배제)
        if (dist < 0.42 || dist > 0.66 || dy < 0.36 || dx > 0.24) { continue; }

        const Point mid{0.5 * (lc.x + rc.x), 0.5 * (lc.y + rc.y)};
        if (mid.x < 0.14) { continue; }
        // 로봇 정면에 가장 가깝고 중앙에 가까운 현재 콘 쌍 선택
        const double score = mid.x + 0.35 * std::abs(mid.y);
        if (score < best_g1_score) {
          best_g1_score = score;
          gate1 = Gate{lc, rc, mid, li, ri};
        }
      }
    }

    if (gate1) {
      // Gate 1의 좌/우 벽 방향을 따라 이어지는 다음 콘 쌍(L2, R2 -> 중점 M2) 탐색
      // Gate 1 진행 방향 법선 벡터(R1->L1을 시계방향 90도 회전 = 전방)
      const double g1_vx = gate1->l.x - gate1->r.x;
      const double g1_vy = gate1->l.y - gate1->r.y;
      const double g1_len = std::hypot(g1_vx, g1_vy);
      const double fwd_x = g1_vy / g1_len;
      const double fwd_y = -g1_vx / g1_len;

      double best_g2_dist = std::numeric_limits<double>::max();
      for (std::size_t i = 0; i < track_cones_.size(); ++i) {
        for (std::size_t j = 0; j < track_cones_.size(); ++j) {
          if (i == j) { continue; }
          // 두 콘 모두 Gate 1과 같으면 제외 (최소 1개 이상 새 콘, 정상 직선은 둘 다 새 콘)
          if (i == gate1->li && j == gate1->ri) { continue; }
          if (i == gate1->ri || j == gate1->li) { continue; }

          const Point & l2 = track_cones_[i];
          const Point & r2 = track_cones_[j];

          // 다음 게이트 폭(L2-R2): 42~68cm
          const double w2 = std::hypot(l2.x - r2.x, l2.y - r2.y);
          if (w2 < 0.42 || w2 > 0.68) { continue; }

          // 왼쪽 벽(L1->L2) 및 오른쪽 벽(R1->R2) 간격: 0(코너 축 공유) 또는 24~60cm
          const double dl = std::hypot(l2.x - gate1->l.x, l2.y - gate1->l.y);
          const double dr = std::hypot(r2.x - gate1->r.x, r2.y - gate1->r.y);
          const bool l_ok = (i == gate1->li) || (dl >= 0.24 && dl <= 0.60);
          const bool r_ok = (j == gate1->ri) || (dr >= 0.24 && dr <= 0.60);
          if (!l_ok || !r_ok) { continue; }

          const Point m2{0.5 * (l2.x + r2.x), 0.5 * (l2.y + r2.y)};
          const double mvx = m2.x - gate1->mid.x;
          const double mvy = m2.y - gate1->mid.y;
          const double m_dist = std::hypot(mvx, mvy);
          if (m_dist < 0.18 || m_dist > 0.62) { continue; }

          // M2는 반드시 M1의 전방 방향에 있어야 함
          const double forward_proj = mvx * fwd_x + mvy * fwd_y;
          if (forward_proj < 0.12) { continue; }

          // 방향 일관성(외적 > 0): L2가 진행방향(M1->M2)의 왼쪽, R2가 오른쪽에 있어야 함
          const double g2_vx = l2.x - r2.x;
          const double g2_vy = l2.y - r2.y;
          const double cross = mvx * g2_vy - mvy * g2_vx;
          if (cross < 0.08) { continue; }

          if (m_dist < best_g2_dist) {
            best_g2_dist = m_dist;
            gate2 = Gate{l2, r2, m2, i, j};
          }
        }
      }
    }

    // 보조용 앞 한 칸 좌/우 최근접 콘 & 정면 차단 콘 탐색
    std::optional<Point> left_cone;
    std::optional<Point> right_cone;
    double best_l = std::numeric_limits<double>::max();
    double best_r = std::numeric_limits<double>::max();

    bool front_corridor_blocked = false;
    double min_block_x = std::numeric_limits<double>::max();
    double blocker_y = 0.0;

    // 2. 연결 트랙 콘 좌/우 분포 및 전방 시야(레코드라인) 계산
    double left_score = 0.0;
    double right_score = 0.0;
    double far_sum_x = 0.0;
    double far_sum_y = 0.0;
    int far_cnt = 0;

    for (const auto & c : track_cones_) {
      if (c.x >= min_x_ && c.x <= max_x_ && std::abs(c.y) <= max_y_) {
        const double d = std::hypot(c.x, c.y);
        if (c.y > 0.0 && d < best_l) {
          best_l = d;
          left_cone = c;
        } else if (c.y < 0.0 && d < best_r) {
          best_r = d;
          right_cone = c;
        }
      }

      // 게이트가 끊긴 V코너에서는 감지 폭을 넓혀 외벽을 놓치지 않고, 게이트 유지 직선에서는 좁게 유지
      const double det_x = gate1 ? corner_detect_x_ : 0.40;
      const double det_y = gate1 ? corner_corridor_y_ : 0.15;
      if (c.x >= 0.08 && c.x < det_x && std::abs(c.y) < det_y) {
        front_corridor_blocked = true;
        if (c.x < min_block_x) {
          min_block_x = c.x;
          blocker_y = c.y;
        }
      }

      if (c.x >= 0.05 && std::abs(c.y) >= 0.16) {
        const double w = (std::abs(c.y) >= 0.28) ? 1.0 : 0.5;
        if (c.y > 0.0) {
          left_score += w;
        } else {
          right_score += w;
        }
      }

      if (c.x >= 0.28 && c.x <= 1.00) {
        far_sum_x += c.x;
        far_sum_y += c.y;
        ++far_cnt;
      }
    }

    const double instant_diff = left_score - right_score;
    track_bias_ = 0.78 * track_bias_ + 0.22 * instant_diff;
    const double combined_diff = instant_diff + 0.60 * track_bias_;
    const double far_avg_y = (far_cnt > 0) ? (far_sum_y / static_cast<double>(far_cnt)) : 0.0;

    // 2.5 끝점 완주 및 180도 역주행 방지 판정
    int forward_cone_cnt = 0;
    for (const auto & c : track_cones_) {
      if (c.x > 0.12) { ++forward_cone_cnt; }
    }
    if (gate1) {
      ++gate_seen_ticks_;
    }

    if (gate_seen_ticks_ >= 40) {  // 최소 2초 이상 정상 게이트 주행 이후부터 끝점 판정 활성화
      if (forward_cone_cnt == 0) {
        no_cone_time_ += 0.05;
      } else {
        no_cone_time_ = 0.0;
      }

      if (!gate1 && front_wall_ahead_ && forward_cone_cnt <= 2) {
        dead_end_time_ += 0.05;
      } else {
        dead_end_time_ = 0.0;
      }

      if (no_cone_time_ >= 0.80) {
        finished_ = true;
        finish_reason_ = "전방 콘 없음";
      } else if (dead_end_time_ >= 0.30) {
        finished_ = true;
        finish_reason_ = "끝점 벽/박스 도달";
      }

      if (finished_) {
        publish_stop();
        RCLCPP_INFO(this->get_logger(), "완주 정지! 사유: %s", finish_reason_);
        return;
      }
    }

    // 3. V코너 회전 래치 관리 (빠른 이탈 + 1.5초 이내 재진입 시 같은 방향 유지로 좌우 핑퐁 제거)
    if (corner_turn_dir_ != 0 && !corner_repositioning_) {
      turned_angle_ += std::abs(prev_w_) * 0.05;
      const bool has_pair = gate1.has_value();
      if (turned_angle_ >= 1.25 ||
        (!front_corridor_blocked && turned_angle_ >= 0.75 && (has_pair || turned_angle_ >= 1.00)))
      {
        last_corner_dir_ = corner_turn_dir_;
        corner_turn_dir_ = 0;
        turned_angle_ = 0.0;
        corner_release_time_ = now;
      }
    }

    const bool in_start_gate = (now - start_time_).seconds() < 2.0;
    const double since_release = (now - corner_release_time_).seconds();
    const bool allow_latch =
      !in_start_gate && ((since_release > 0.80) || (front_corridor_blocked && min_block_x < 0.20));
    if (corner_turn_dir_ == 0 && front_corridor_blocked && allow_latch) {
      if (since_release < 1.50 && last_corner_dir_ != 0) {
        // 같은 V코너에서 직후 재진입 시 반대 방향으로 뒤집히는 핑퐁 방지
        corner_turn_dir_ = last_corner_dir_;
      } else if (std::abs(combined_diff) >= 0.6) {
        corner_turn_dir_ = (combined_diff > 0.0) ? 1 : -1;
      } else if (std::abs(far_avg_y) > 0.06) {
        corner_turn_dir_ = (far_avg_y >= 0.0) ? 1 : -1;
      } else {
        corner_turn_dir_ = (blocker_y >= 0.0) ? -1 : 1;
      }
      turned_angle_ = 0.0;
      // V코너 진입 시 바로 돌지 않고, 콘에 가까우면 먼저 위치 조정(짧은 후진) 단계 진입
      corner_repositioning_ = true;
      reposition_time_ = 0.0;
    }

    double target_x = 0.45;
    double target_y = 0.0;
    double heading = 0.0;
    double raw_w = 0.0;
    double target_v = speed_;
    const char * state = "콘 없음(최대 직진)";

    if (corner_turn_dir_ != 0) {
      // 안쪽 콘 밑판 밟힘 방지 거리 체크
      double inner_min_d = std::numeric_limits<double>::max();
      for (const auto & c : track_cones_) {
        if (c.x >= -0.05 && c.x <= 0.28 && (c.y * static_cast<double>(corner_turn_dir_) > 0.0)) {
          inner_min_d = std::min(inner_min_d, std::hypot(c.x, c.y));
        }
      }

      if (corner_repositioning_) {
        const bool need_backoff =
          (front_corridor_blocked && min_block_x < 0.25) || (inner_min_d < 0.21);
        if (!need_backoff || rear_blocked_ || reposition_time_ >= 0.35) {
          corner_repositioning_ = false;
        } else {
          reposition_time_ += 0.05;
          target_v = -0.10;
          raw_w = 0.0;
          target_x = 0.35;
          target_y = static_cast<double>(corner_turn_dir_) * 0.35;
          heading = 0.0;
          state = "V코너 위치 조정(후진)";
        }
      }

      if (!corner_repositioning_) {
        const bool too_close =
          (front_corridor_blocked && (min_block_x < front_stop_dist_)) || (inner_min_d < 0.20);
        target_v = too_close ? 0.0 : 0.08;
        raw_w = static_cast<double>(corner_turn_dir_) * max_angular_;
        target_x = 0.35;
        target_y = static_cast<double>(corner_turn_dir_) * 0.35;
        heading = std::atan2(target_y, target_x);
        if (too_close) {
          state = (corner_turn_dir_ > 0) ? "V코너 제자리 좌회전" : "V코너 제자리 우회전";
        } else {
          state = (corner_turn_dir_ > 0) ? "V코너 고속 호 좌회전" : "V코너 고속 호 우회전";
        }
      }
    } else {
      bool outer_wall_turn = false;
      if (gate1) {
        if (gate2 && !in_start_gate) {
          // 현재 콘 쌍 중점(M1)과 다음 콘 쌍 중점(M2)을 최단 직선으로 잇는 경로 추종
          const Point & m1 = gate1->mid;
          const Point & m2 = gate2->mid;
          if (m1.x <= 0.25) {
            // M1 통과 직전/직후에는 M2를 향해 최단 직선으로 직진
            target_x = std::max(0.32, m2.x);
            target_y = m2.y;
          } else {
            // M1 접근 중에는 M1->M2 선분 위 전방 주시점(0.42m)을 추종해 최단거리로 연결
            const double seg_dx = m2.x - m1.x;
            const double seg_dy = m2.y - m1.y;
            const double seg_len = std::hypot(seg_dx, seg_dy);
            const double t = (seg_len > 1e-3)
              ? std::clamp((0.42 - std::hypot(m1.x, m1.y)) / seg_len, 0.0, 1.0)
              : 0.0;
            target_x = std::max(0.32, m1.x + t * seg_dx);
            target_y = m1.y + t * seg_dy;
          }
          state = "M1->M2 최단경로 주행";
        } else {
          target_x = std::max(0.35, gate1->mid.x);
          target_y = gate1->mid.y;
          state = in_start_gate ? "출발 진입(직진)" : "M1 게이트 주행";
        }
      } else if (left_cone && right_cone) {
        target_x = std::max(0.38, 0.5 * (left_cone->x + right_cone->x));
        target_y = 0.5 * (left_cone->y + right_cone->y);
        state = "좌우 보조 중앙";
      } else if (left_cone) {
        if (left_cone->x < 0.45 && combined_diff > 1.0) {
          target_x = 0.36;
          target_y = std::clamp(far_avg_y, 0.22, 0.35);
          state = "좌측 인코너 — 좌회전";
        } else {
          // 게이트가 끊기고 좌측 외벽만 보이면 회전 반경을 줄여 확실히 우회전
          target_x = 0.35;
          target_y = std::min(left_cone->y - (track_half_width_ + 0.08), -0.26);
          outer_wall_turn = true;
          state = "좌측 외벽 기준 우회전";
        }
      } else if (right_cone) {
        if (right_cone->x < 0.45 && combined_diff < -1.0) {
          target_x = 0.36;
          target_y = std::clamp(far_avg_y, -0.35, -0.22);
          state = "우측 인코너 — 우회전";
        } else {
          // 게이트가 끊기고 우측 외벽만 보이면 회전 반경을 줄여 확실히 좌회전 (2번 V코너 이탈 방지)
          target_x = 0.35;
          target_y = std::max(right_cone->y + (track_half_width_ + 0.08), 0.26);
          outer_wall_turn = true;
          state = "우측 외벽 기준 좌회전";
        }
      } else if (far_cnt > 0) {
        target_x = std::max(0.38, far_sum_x / static_cast<double>(far_cnt));
        target_y = std::clamp(far_avg_y, -0.32, 0.32);
        state = "다음 코스 추종";
      }

      // 콘 밑판(14cm) + 바퀴 폭 고려: 0.20m 이내로 근접한 콘만 부드럽게 밀어냄
      double avoid_bias = 0.0;
      for (const auto & c : track_cones_) {
        if (c.x < 0.02 || c.x > max_x_) { continue; }
        const double d = std::hypot(c.x, c.y);
        if (d < cone_clearance_) {
          const double ratio = (cone_clearance_ - d) / cone_clearance_;
          avoid_bias += (c.y >= 0.0) ? -0.55 * ratio : 0.55 * ratio;
        }
      }

      heading = std::atan2(target_y, target_x) + std::clamp(avoid_bias, -0.55, 0.55);
      raw_w = std::clamp(kp_ * heading, -max_angular_, max_angular_);

      // 20도(0.35rad) 이하 완만 커브까지는 최대속도 0.22 m/s 유지, 외벽 회전·급커브에서만 감속
      const double abs_h = std::abs(heading);
      if (abs_h <= 0.35) {
        target_v = speed_;
      } else {
        const double ratio = std::clamp((abs_h - 0.35) / 0.45, 0.0, 1.0);
        target_v = speed_ - ratio * (speed_ - 0.12);
      }
      if (outer_wall_turn) {
        target_v = std::min(target_v, 0.12);
      }
    }

    const double cmd_v = (target_v == 0.0) ? 0.0 : (0.80 * target_v + 0.20 * prev_v_);
    // 전진 시 뒤쪽 배터리 무게 편향에 의한 우측 쏠림 보정(angular_trim_) 적용
    const double trim = (cmd_v > 0.05) ? angular_trim_ : 0.0;
    const double cmd_w = std::clamp(0.80 * raw_w + 0.20 * prev_w_ + trim, -max_angular_, max_angular_);
    prev_v_ = cmd_v;
    prev_w_ = cmd_w;

    geometry_msgs::msg::TwistStamped cmd;
    cmd.header.stamp = now;
    cmd.header.frame_id = "base_link";
    cmd.twist.linear.x = cmd_v;
    cmd.twist.angular.z = cmd_w;
    cmd_pub_->publish(cmd);

    RCLCPP_INFO_THROTTLE(
      this->get_logger(), *this->get_clock(), 500,
      "%s | 콘=%zu (L=%.1f R=%.1f B=%.1f) | 목표=(%.2f,%.2f) %.1f도 | 속도=(%.2f,%.2f)",
      state, track_cones_.size(), left_score, right_score, track_bias_,
      target_x, target_y, heading * 180.0 / M_PI, cmd_v, cmd_w);
  }

  void cluster_track_cones(const sensor_msgs::msg::LaserScan & scan)
  {
    pts_.clear();
    all_cones_.clear();
    track_cones_.clear();
    rear_blocked_ = false;
    front_wall_ahead_ = false;

    for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
      const float r = scan.ranges[i];
      if (!std::isfinite(r) || r < 0.14f || r > static_cast<float>(wide_max_r_ + 0.10)) { continue; }
      const double th = scan.angle_min + static_cast<double>(i) * scan.angle_increment;
      const double x = r * std::cos(th) - 0.032;
      const double y = r * std::sin(th);
      if (x <= -0.16 && x >= -0.32 && std::abs(y) < 0.18) {
        rear_blocked_ = true;
      }
      if (x >= -0.05 && std::hypot(x, y) <= wide_max_r_) {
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

      const double width = std::hypot(
        pts_[i - 1].x - pts_[start].x, pts_[i - 1].y - pts_[start].y);
      double sx = 0.0;
      double sy = 0.0;
      for (std::size_t k = start; k < i; ++k) {
        sx += pts_[k].x;
        sy += pts_[k].y;
      }
      const double inv = 1.0 / static_cast<double>(i - start);
      const double cx = sx * inv;
      const double cy = sy * inv;

      if (width <= max_cone_width_) {
        all_cones_.push_back({cx, cy});
      } else if (width >= 0.25 && cx >= 0.15 && cx <= 0.55 && std::abs(cy) < 0.22) {
        // 정면 가까이 넓은 벽/박스/공기청정기 감지 (끝점 판정용)
        front_wall_ahead_ = true;
      }
      start = i;
    }

    if (all_cones_.empty()) { return; }

    std::vector<bool> visited(all_cones_.size(), false);
    std::queue<std::size_t> q;
    for (std::size_t i = 0; i < all_cones_.size(); ++i) {
      if (std::hypot(all_cones_[i].x, all_cones_[i].y) <= 0.65) {
        visited[i] = true;
        q.push(i);
      }
    }

    if (q.empty()) {
      std::size_t best_i = 0;
      double best_d = std::numeric_limits<double>::max();
      for (std::size_t i = 0; i < all_cones_.size(); ++i) {
        const double d = std::hypot(all_cones_[i].x, all_cones_[i].y);
        if (d < best_d) {
          best_d = d;
          best_i = i;
        }
      }
      visited[best_i] = true;
      q.push(best_i);
    }

    while (!q.empty()) {
      const std::size_t u = q.front();
      q.pop();
      track_cones_.push_back(all_cones_[u]);
      for (std::size_t v = 0; v < all_cones_.size(); ++v) {
        if (visited[v]) { continue; }
        const double d = std::hypot(
          all_cones_[u].x - all_cones_[v].x, all_cones_[u].y - all_cones_[v].y);
        if (d <= connect_dist_) {
          visited[v] = true;
          q.push(v);
        }
      }
    }
  }

  double min_x_ = 0.10;
  double max_x_ = 0.75;
  double max_y_ = 0.52;
  double wide_max_r_ = 1.05;
  double connect_dist_ = 0.55;
  double cluster_dist_ = 0.15;
  double max_cone_width_ = 0.18;
  double track_half_width_ = 0.25;

  double speed_ = 0.22;
  double kp_ = 2.2;
  double max_angular_ = 1.75;
  double corner_detect_x_ = 0.34;
  double corner_corridor_y_ = 0.11;
  double front_stop_dist_ = 0.23;
  double cone_clearance_ = 0.20;
  double angular_trim_ = 0.06;

  rclcpp::Time start_time_;
  int corner_turn_dir_ = 0;
  bool corner_repositioning_ = false;
  double reposition_time_ = 0.0;
  bool rear_blocked_ = false;
  bool front_wall_ahead_ = false;
  bool finished_ = false;
  const char * finish_reason_ = "";
  int gate_seen_ticks_ = 0;
  double no_cone_time_ = 0.0;
  double dead_end_time_ = 0.0;
  int last_corner_dir_ = 0;
  double turned_angle_ = 0.0;
  rclcpp::Time corner_release_time_;
  double track_bias_ = 0.0;
  double prev_v_ = 0.0;
  double prev_w_ = 0.0;

  std::vector<Point> pts_;
  std::vector<Point> all_cones_;
  std::vector<Point> track_cones_;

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
