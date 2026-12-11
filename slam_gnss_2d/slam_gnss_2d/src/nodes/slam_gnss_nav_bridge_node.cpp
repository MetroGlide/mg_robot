#include <chrono>
#include <cmath>
#include <fstream>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <yaml-cpp/yaml.h>

#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_updater/diagnostic_updater.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <ublox_msgs/msg/nav_pvt.hpp>

#include "slam_gnss_2d/gnss/nav_bridge_core.hpp"
#include "slam_gnss_2d/gnss/utm.hpp"

namespace slam_gnss_2d {

geometry_msgs::msg::Quaternion euler_to_quaternion(double roll, double pitch, double yaw) {
  double qx = std::sin(roll / 2) * std::cos(pitch / 2) * std::cos(yaw / 2) -
              std::cos(roll / 2) * std::sin(pitch / 2) * std::sin(yaw / 2);
  double qy = std::cos(roll / 2) * std::sin(pitch / 2) * std::cos(yaw / 2) +
              std::sin(roll / 2) * std::cos(pitch / 2) * std::sin(yaw / 2);
  double qz = std::cos(roll / 2) * std::cos(pitch / 2) * std::sin(yaw / 2) -
              std::sin(roll / 2) * std::sin(pitch / 2) * std::cos(yaw / 2);
  double qw = std::cos(roll / 2) * std::cos(pitch / 2) * std::cos(yaw / 2) +
              std::sin(roll / 2) * std::sin(pitch / 2) * std::sin(yaw / 2);
  geometry_msgs::msg::Quaternion q;
  q.x = qx; q.y = qy; q.z = qz; q.w = qw;
  return q;
}

double quaternion_to_yaw(const geometry_msgs::msg::Quaternion& q) {
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

class SlamGnssNavBridgeNode : public rclcpp::Node {
 public:
  SlamGnssNavBridgeNode() : rclcpp::Node("slam_gnss_nav_bridge_node") {
    declare_parameter("gnss_transform_file", "");
    declare_parameter("gnss_input", "navpvt");
    declare_parameter("gnss_topic", "/navpvt");
    declare_parameter("map_frame_id", "map");
    declare_parameter("base_frame_id", "base_footprint");
    declare_parameter("gps_frame_id", "gps_link");
    declare_parameter("heading_source", "computed");
    declare_parameter("heading_min_distance", 0.6);
    declare_parameter("heading_smoothing_alpha", 0.6);
    declare_parameter("min_publish_distance", 1.0);
    // 動いた量を測るもの: odom (車体のオドメトリ。止まっている間は出さない) / gnss (GNSS の移動)
    declare_parameter("publish_distance_source", "odom");
    declare_parameter("odom_frame_id", "odom");
    // 動いた量に使う TF (odom -> base) がこれより古いときは、オドメトリが分からないものとして扱う
    declare_parameter("odom_max_age_sec", 1.0);
    // GNSS の移動量とオドメトリの移動量の差の許容 (motion_tolerance_m + motion_tolerance_ratio × 移動量)。
    // motion_tolerance_m が負なら比べない
    declare_parameter("motion_tolerance_m", 1.0);
    declare_parameter("motion_tolerance_ratio", 0.2);
    // 食い違った後、続けて合う測位がこの数だけ揃ったら、出すのを再開する
    declare_parameter("motion_resume_consecutive", 3);
    declare_parameter("max_covariance_threshold", 49.0);
    // アンテナ位置 (車体座標系)。URDF の base_footprint -> gps_link の x, y と合わせる
    declare_parameter("lever_arm_compensation", true);
    declare_parameter("lever_arm_x", 0.26);
    declare_parameter("lever_arm_y", -0.13);
    // 車体の向きに使う TF (map -> base) がこれより古いときは、向きが分からないものとして扱う
    declare_parameter("yaw_max_age_sec", 1.0);
    // 受信してから /odom/gps のスタンプを付けるまでの遅れの補正。スタンプは now() からこの秒数を引く
    declare_parameter("time_offset_sec", 0.0);
    // 解の種類ごとの分散の決め方 (hAcc の下限 [m] と、分散にかける係数)
    declare_parameter("fix_floor_m", 0.02);
    declare_parameter("fix_scale", 1.0);
    declare_parameter("float_floor_m", 0.02);
    declare_parameter("float_scale", 1.0);
    declare_parameter("single_floor_m", 0.02);
    declare_parameter("single_scale", 1.0);
    declare_parameter("accept_single", true);

    transform_file_ = get_parameter("gnss_transform_file").as_string();
    gnss_input_ = get_parameter("gnss_input").as_string();
    gnss_topic_ = get_parameter("gnss_topic").as_string();
    map_frame_id_ = get_parameter("map_frame_id").as_string();
    base_frame_id_ = get_parameter("base_frame_id").as_string();
    gps_frame_id_ = get_parameter("gps_frame_id").as_string();
    heading_source_ = get_parameter("heading_source").as_string();
    heading_min_dist_ = get_parameter("heading_min_distance").as_double();
    heading_alpha_ = get_parameter("heading_smoothing_alpha").as_double();
    gnss::PublishGateConfig gate_config;
    gate_config.min_distance_m = get_parameter("min_publish_distance").as_double();
    const std::string distance_source = get_parameter("publish_distance_source").as_string();
    if (distance_source != "odom" && distance_source != "gnss") {
      throw std::invalid_argument("publish_distance_source は odom か gnss: " + distance_source);
    }
    gate_config.use_odometry = distance_source == "odom";
    gate_config.motion_tolerance_m = get_parameter("motion_tolerance_m").as_double();
    gate_config.motion_tolerance_ratio = get_parameter("motion_tolerance_ratio").as_double();
    gate_config.resume_consecutive =
        static_cast<int>(get_parameter("motion_resume_consecutive").as_int());
    publish_gate_ = gnss::PublishGate(gate_config);
    odom_frame_id_ = get_parameter("odom_frame_id").as_string();
    odom_max_age_sec_ = get_parameter("odom_max_age_sec").as_double();
    quality_.max_covariance_threshold = get_parameter("max_covariance_threshold").as_double();
    lever_arm_compensation_ = get_parameter("lever_arm_compensation").as_bool();
    lever_x_ = get_parameter("lever_arm_x").as_double();
    lever_y_ = get_parameter("lever_arm_y").as_double();
    yaw_max_age_sec_ = get_parameter("yaw_max_age_sec").as_double();
    time_offset_sec_ = get_parameter("time_offset_sec").as_double();
    quality_.fix_floor_m = get_parameter("fix_floor_m").as_double();
    quality_.fix_scale = get_parameter("fix_scale").as_double();
    quality_.float_floor_m = get_parameter("float_floor_m").as_double();
    quality_.float_scale = get_parameter("float_scale").as_double();
    quality_.single_floor_m = get_parameter("single_floor_m").as_double();
    quality_.single_scale = get_parameter("single_scale").as_double();
    quality_.accept_single = get_parameter("accept_single").as_bool();
    // GNSS を主に使う間 (~/set_gnss_primary) の単独測位の係数と採否の上限
    gnss::GnssPrimaryConfig primary;
    primary.single_scale = declare_parameter("gnss_primary.single_scale", quality_.single_scale);
    primary.max_covariance_threshold =
        declare_parameter("gnss_primary.max_covariance_threshold", quality_.max_covariance_threshold);
    primary_quality_ = gnss::WithGnssPrimary(quality_, primary);
    // GNSS を主に使う状態がこの秒数を超えて続いたら、診断を WARN にする (戻し忘れに気づくため)。0 以下なら見ない
    gnss_primary_warn_sec_ = declare_parameter("gnss_primary.warn_after_sec", 600.0);

    // 位置の分散にかける倍率を、外 (自己位置監視) から受け取る。トピックが空なら受け取らない
    const std::string variance_scale_topic = declare_parameter("variance_scale_topic", std::string(""));
    variance_scale_ = gnss::VarianceScale(
        declare_parameter("variance_scale_timeout_sec", 10.0),
        declare_parameter("variance_scale_max", 100.0));

    // GNSS を地図に使えているか (使えない理由つき) を、診断とイベントで知らせる。
    // 変換ファイルが読めずにノードが動かない場合も、診断に出す
    adoption_timeout_sec_ = declare_parameter("adoption_timeout_sec", 5.0);
    // 使える測位が無いときの診断のレベル。停止中は方位を求められないなど、無いのが正常な環境では ok にする
    const std::string not_adopting_level = declare_parameter("not_adopting_level", std::string("warn"));
    if (not_adopting_level == "warn") {
      not_adopting_level_ = diagnostic_msgs::msg::DiagnosticStatus::WARN;
    } else if (not_adopting_level == "ok") {
      not_adopting_level_ = diagnostic_msgs::msg::DiagnosticStatus::OK;
    } else {
      throw std::invalid_argument("not_adopting_level は warn か ok: " + not_adopting_level);
    }
    updater_ = std::make_unique<diagnostic_updater::Updater>(this);
    updater_->setHardwareID("slam_gnss_nav_bridge");
    updater_->add("adoption", this, &SlamGnssNavBridgeNode::produce_adoption_diagnostics);
    adoption_timer_ = create_wall_timer(std::chrono::seconds(1), [this]() { check_adoption(); });

    if (!load_transform()) {
      RCLCPP_ERROR(get_logger(), "Failed to load GNSS transform. Node will not publish.");
      return;
    }
    transform_loaded_ = true;

    transformer_ = gnss::UtmTransformer{utm_zone_, utm_hemisphere_ == "north"};

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, this, false);

    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("/odom/gps", 10);

    // /odom/gps の配信の有効・無効の現在値 (起動時と切り替えたときだけ配信する。UI などが状態を知るため)
    rclcpp::QoS state_qos(rclcpp::KeepLast(1));
    state_qos.reliable();
    state_qos.transient_local();
    publish_state_pub_ = create_publisher<std_msgs::msg::Bool>("~/publish_state", state_qos);
    publish_publish_state();
    // GNSS を主に使う状態の現在値 (同じく起動時と切り替えたときだけ配信する)
    gnss_primary_state_pub_ = create_publisher<std_msgs::msg::Bool>("~/gnss_primary_state", state_qos);
    publish_gnss_primary_state();

    // /odom/gps の配信の有効・無効 (ウェイポイントの gps_on / gps_off から使う)
    publish_service_ = create_service<std_srvs::srv::SetBool>(
        "~/change_publish_state",
        [this](const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
               std::shared_ptr<std_srvs::srv::SetBool::Response> response) {
          publish_enabled_ = request->data;
          publish_publish_state();
          response->success = true;
          response->message = publish_enabled_ ? "publishing /odom/gps" : "stopped /odom/gps";
          RCLCPP_INFO(get_logger(), "%s", response->message.c_str());
        });

    // GNSS を主に使う状態の切り替え (ウェイポイントの区間の入口と出口、自己位置監視の戻し忘れの防止から使う)
    gnss_primary_service_ = create_service<std_srvs::srv::SetBool>(
        "~/set_gnss_primary",
        [this](const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
               std::shared_ptr<std_srvs::srv::SetBool::Response> response) {
          set_gnss_primary(request->data);
          response->success = true;
          response->message = gnss_primary_ ? "GNSS primary" : "GNSS normal";
        });

    if (!variance_scale_topic.empty()) {
      variance_scale_sub_ = create_subscription<std_msgs::msg::Float64>(
          variance_scale_topic, 10, [this](const std_msgs::msg::Float64::SharedPtr msg) {
            variance_scale_.Update(msg->data, now().seconds());
          });
    }

    rclcpp::QoS map_qos(rclcpp::KeepLast(1));
    map_qos.reliable();
    map_qos.transient_local();
    anchor_pub_ = create_publisher<sensor_msgs::msg::NavSatFix>("/slam_gnss_2d/anchor", map_qos);
    publish_anchor();

    if (gnss_input_ == "navpvt") {
      navpvt_sub_ = create_subscription<ublox_msgs::msg::NavPVT>(
          gnss_topic_, 10, [this](const ublox_msgs::msg::NavPVT::SharedPtr msg) {
            this->on_navpvt(msg);
          });
    } else {
      navsatfix_sub_ = create_subscription<sensor_msgs::msg::NavSatFix>(
          gnss_topic_, 10, [this](const sensor_msgs::msg::NavSatFix::SharedPtr msg) {
            this->on_navsatfix(msg);
          });
    }

    RCLCPP_INFO(get_logger(),
                "SlamGnssNavBridgeNode initialized. Input: %s (%s), lever_arm_compensation=%s "
                "(%.2f, %.2f), time_offset=%.3f s",
                gnss_input_.c_str(), gnss_topic_.c_str(),
                lever_arm_compensation_ ? "true" : "false", lever_x_, lever_y_, time_offset_sec_);
  }

 private:
  std::string transform_file_;
  std::string gnss_input_;
  std::string gnss_topic_;
  std::string map_frame_id_;
  std::string base_frame_id_;
  std::string gps_frame_id_;
  std::string heading_source_;
  double heading_min_dist_;
  double heading_alpha_;
  gnss::PublishGate publish_gate_{gnss::PublishGateConfig{}};
  std::string odom_frame_id_;
  double odom_max_age_sec_{1.0};
  // GNSS の移動がオドメトリと食い違って、出すのを止めているか (イベントを変わったときだけ出す)
  bool motion_rejecting_{false};
  gnss::PositionQualityConfig quality_;
  bool lever_arm_compensation_;
  double lever_x_;
  double lever_y_;
  double yaw_max_age_sec_;
  double time_offset_sec_;

  double anchor_lat_{0.0};
  double anchor_lon_{0.0};
  double anchor_easting_{0.0};
  double anchor_northing_{0.0};
  int utm_zone_{0};
  std::string utm_hemisphere_;
  double rotation_rad_{0.0};
  gnss::UtmTransformer transformer_;

  std::optional<double> last_map_x_;
  std::optional<double> last_map_y_;
  std::optional<double> last_heading_;

  bool publish_enabled_{true};

  // GNSS を主に使う状態 (単独測位を緩めた設定で採り、外からの分散の倍率をかけない)
  bool gnss_primary_{false};
  gnss::PositionQualityConfig primary_quality_;
  double gnss_primary_warn_sec_{600.0};
  std::optional<rclcpp::Time> gnss_primary_since_;

  const gnss::PositionQualityConfig& active_quality() const {
    return gnss_primary_ ? primary_quality_ : quality_;
  }

  // 変わったときだけ、イベント (evt=gnss.primary_changed) を出す
  void set_gnss_primary(bool enabled) {
    if (enabled == gnss_primary_) {
      return;
    }
    gnss_primary_ = enabled;
    gnss_primary_since_ = enabled ? std::optional<rclcpp::Time>(now()) : std::nullopt;
    publish_gnss_primary_state();
    RCLCPP_INFO(get_logger(), "evt=gnss.primary_changed enabled=%s", enabled ? "true" : "false");
  }

  // 位置の分散にかける倍率 (外から受け取る)
  gnss::VarianceScale variance_scale_{10.0, 100.0};

  // GNSS の採用の状態
  double adoption_timeout_sec_{5.0};
  unsigned char not_adopting_level_{diagnostic_msgs::msg::DiagnosticStatus::WARN};
  bool transform_loaded_{false};
  std::optional<rclcpp::Time> last_adopted_;
  std::string last_reject_reason_{"no GNSS data yet"};
  std::optional<bool> adopting_;
  std::unique_ptr<diagnostic_updater::Updater> updater_;
  rclcpp::TimerBase::SharedPtr adoption_timer_;

  // 地図に使える測位が、adoption_timeout_sec_ 以内にあったか
  bool is_adopting() {
    return last_adopted_.has_value() &&
           (now() - *last_adopted_).seconds() < adoption_timeout_sec_;
  }
  void mark_adopted() { last_adopted_ = now(); }
  void reject(const std::string& reason) { last_reject_reason_ = reason; }

  // 採用の有無が変わったときだけ、イベント (evt=gnss.adoption_changed) を出す。
  // 書式は doc/monitoring.md (このパッケージは mg_utils に依存しないので、同じ書式を自分で守る)
  void check_adoption() {
    const bool adopting = is_adopting();
    const bool changed = adopting_.has_value() && *adopting_ != adopting;
    adopting_ = adopting;
    if (!changed) {
      return;
    }
    if (adopting) {
      RCLCPP_INFO(get_logger(), "evt=gnss.adoption_changed adopting=true");
    } else {
      RCLCPP_WARN(
          get_logger(), "evt=gnss.adoption_changed adopting=false reason=\"%s\"",
          last_reject_reason_.c_str());
    }
  }

  void produce_adoption_diagnostics(diagnostic_updater::DiagnosticStatusWrapper& stat) {
    using diagnostic_msgs::msg::DiagnosticStatus;
    if (!transform_loaded_) {
      stat.summary(DiagnosticStatus::ERROR, "GNSS transform not loaded");
    } else if (!publish_enabled_) {
      stat.summary(DiagnosticStatus::OK, "publishing disabled");
    } else if (is_adopting()) {
      stat.summary(DiagnosticStatus::OK, "adopting GNSS");
    } else {
      stat.summary(not_adopting_level_, "not adopting GNSS: " + last_reject_reason_);
    }
    stat.add("publish_enabled", publish_enabled_);
    stat.add("last_reject_reason", last_reject_reason_);
    stat.add("variance_scale", variance_scale_.Current(now().seconds()));
    stat.add("gnss_primary", gnss_primary_);
    if (gnss_primary_since_.has_value() && gnss_primary_warn_sec_ > 0.0 &&
        (now() - *gnss_primary_since_).seconds() > gnss_primary_warn_sec_ &&
        stat.level < DiagnosticStatus::WARN) {
      stat.summary(DiagnosticStatus::WARN, "GNSS primary for a long time (not restored?)");
    }
  }

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr publish_service_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr gnss_primary_service_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr anchor_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr publish_state_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr gnss_primary_state_pub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr variance_scale_sub_;
  rclcpp::Subscription<ublox_msgs::msg::NavPVT>::SharedPtr navpvt_sub_;
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr navsatfix_sub_;

  bool load_transform() {
    if (transform_file_.empty()) {
      return false;
    }
    try {
      YAML::Node data = YAML::LoadFile(transform_file_);
      anchor_lat_ = data["anchor"]["latitude"].as<double>();
      anchor_lon_ = data["anchor"]["longitude"].as<double>();
      anchor_easting_ = data["anchor_utm"]["easting"].as<double>();
      anchor_northing_ = data["anchor_utm"]["northing"].as<double>();
      utm_zone_ = data["anchor_utm"]["zone"].as<int>();
      utm_hemisphere_ = data["anchor_utm"]["hemisphere"].as<std::string>();
      // SLAMマップはすでにUTM座標系にアライメントされて生成されているため、回転は不要（0.0）とする。
      // 東・北に揃った地図 (シミュレータ) や位置合わせで回した地図 (waypoint-tool) では、
      // UTM のグリッドとのずれを map_rotation_rad で補正する。
      // rotation_rad は SLAM の初期方位の記録値なので使わない。
      const bool has_map_rotation = static_cast<bool>(data["map_rotation_rad"]);
      rotation_rad_ = has_map_rotation ? data["map_rotation_rad"].as<double>() : 0.0;
      RCLCPP_INFO(
          get_logger(),
          "Loaded transform: anchor=(%.7f, %.7f), applied_rot=%.3frad (%s)",
          anchor_lat_, anchor_lon_, rotation_rad_,
          has_map_rotation ? "map_rotation_rad" : "no map_rotation_rad");
      return true;
    } catch (const std::exception& e) {
      RCLCPP_ERROR(get_logger(), "Failed to read transform file: %s", e.what());
      return false;
    }
  }

  void publish_gnss_primary_state() {
    std_msgs::msg::Bool msg;
    msg.data = gnss_primary_;
    gnss_primary_state_pub_->publish(msg);
  }

  void publish_publish_state() {
    std_msgs::msg::Bool msg;
    msg.data = publish_enabled_;
    publish_state_pub_->publish(msg);
  }

  void publish_anchor() {
    sensor_msgs::msg::NavSatFix msg;
    msg.header.stamp = now();
    msg.header.frame_id = map_frame_id_;
    msg.latitude = anchor_lat_;
    msg.longitude = anchor_lon_;
    anchor_pub_->publish(msg);
    RCLCPP_INFO(get_logger(), "Published anchor: lat=%.7f, lon=%.7f", anchor_lat_, anchor_lon_);
  }

  std::pair<double, double> convert_to_map(double lat, double lon) {
    auto [utm_e, utm_n] = gnss::transform_latlon(transformer_, lat, lon);
    double local_x = utm_e - anchor_easting_;
    double local_y = utm_n - anchor_northing_;
    double cos_r = std::cos(rotation_rad_);
    double sin_r = std::sin(rotation_rad_);
    double map_x = cos_r * local_x - sin_r * local_y;
    double map_y = sin_r * local_x + cos_r * local_y;
    return {map_x, map_y};
  }

  std::optional<double> compute_heading(double map_x, double map_y) {
    if (!last_map_x_.has_value()) {
      last_map_x_ = map_x;
      last_map_y_ = map_y;
      return std::nullopt;
    }
    double dx = map_x - *last_map_x_;
    double dy = map_y - *last_map_y_;
    double dist = std::hypot(dx, dy);

    if (dist >= heading_min_dist_) {
      double new_heading = std::atan2(dy, dx);
      if (!last_heading_.has_value()) {
        last_heading_ = new_heading;
      } else {
        double diff = std::remainder(new_heading - *last_heading_, 2.0 * M_PI);
        *last_heading_ = std::remainder(*last_heading_ + heading_alpha_ * diff, 2.0 * M_PI);
      }
      last_map_x_ = map_x;
      last_map_y_ = map_y;
    }
    return last_heading_;
  }

  // EKF が出している map -> base の最新の向き。TF が無い、または古いときは std::nullopt。
  std::optional<double> lookup_base_yaw() {
    try {
      const auto transform =
          tf_buffer_->lookupTransform(map_frame_id_, base_frame_id_, tf2::TimePointZero);
      const double age = (now() - rclcpp::Time(transform.header.stamp)).seconds();
      if (age > yaw_max_age_sec_) {
        return std::nullopt;
      }
      return quaternion_to_yaw(transform.transform.rotation);
    } catch (const tf2::TransformException&) {
      return std::nullopt;
    }
  }

  // 車体のオドメトリの位置 (odom -> base の TF)。TF が無い、または古いときは std::nullopt。
  std::optional<gnss::Point2> lookup_odom_position() {
    try {
      const auto transform =
          tf_buffer_->lookupTransform(odom_frame_id_, base_frame_id_, tf2::TimePointZero);
      const double age = (now() - rclcpp::Time(transform.header.stamp)).seconds();
      if (age > odom_max_age_sec_) {
        return std::nullopt;
      }
      return gnss::Point2{transform.transform.translation.x, transform.transform.translation.y};
    } catch (const tf2::TransformException&) {
      return std::nullopt;
    }
  }

  // この測位を /odom/gps に出してよいか。出さない測位の採用の扱いと、食い違いのイベントもここで決める。
  bool pass_publish_gate(double map_x, double map_y) {
    const auto verdict = publish_gate_.Check({map_x, map_y}, lookup_odom_position());
    switch (verdict) {
      case gnss::PublishVerdict::kNotMoved:
        // 使える測位なので採用とする (止まっている間に診断を WARN にしない)
        mark_adopted();
        return false;
      case gnss::PublishVerdict::kInconsistent:
      case gnss::PublishVerdict::kResuming:
        if (!motion_rejecting_) {
          motion_rejecting_ = true;
          RCLCPP_WARN(get_logger(), "evt=gnss.motion_rejected x=%.2f y=%.2f", map_x, map_y);
        }
        reject("GNSS motion disagrees with odometry");
        return false;
      case gnss::PublishVerdict::kPublish:
        break;
    }
    if (motion_rejecting_) {
      motion_rejecting_ = false;
      RCLCPP_INFO(get_logger(), "evt=gnss.motion_resumed x=%.2f y=%.2f", map_x, map_y);
    }
    return true;
  }

  rclcpp::Time measurement_stamp() {
    return now() - rclcpp::Duration::from_seconds(time_offset_sec_);
  }

  void on_navpvt(const ublox_msgs::msg::NavPVT::SharedPtr msg) {
    if (!(msg->flags & 0x01) || msg->fix_type < 2) {
      reject("no fix");
      return;
    }

    const double hacc = static_cast<double>(msg->h_acc) / 1000.0;
    const auto variance = gnss::PositionVariance(
        active_quality(), gnss::CarrierFromFlags(msg->flags), hacc);
    if (!variance.has_value()) {
      reject("low quality (not RTK or accuracy too low)");
      return;
    }

    double lat = static_cast<double>(msg->lat) * 1e-7;
    double lon = static_cast<double>(msg->lon) * 1e-7;
    auto [map_x, map_y] = convert_to_map(lat, lon);

    if (!pass_publish_gate(map_x, map_y)) {
      return;
    }

    std::optional<double> heading;
    if (heading_source_ == "navpvt") {
      double heading_deg = static_cast<double>(msg->heading) * 1e-5;
      double h = heading_deg * M_PI / 180.0 + rotation_rad_;
      h = -h + (M_PI / 2.0);
      heading = std::remainder(h, 2.0 * M_PI);
    } else {
      heading = compute_heading(map_x, map_y);
    }

    if (!heading.has_value()) {
      reject("heading unavailable");
      return;
    }

    std_msgs::msg::Header header;
    header.stamp = measurement_stamp();
    header.frame_id = gps_frame_id_;

    mark_adopted();
    publish_odom(header, map_x, map_y, *heading, *variance);
  }

  void on_navsatfix(const sensor_msgs::msg::NavSatFix::SharedPtr msg) {
    if (msg->status.status < 0) {
      reject("no fix");
      return;
    }

    // NavSatFix には搬送波位相の解の種類がないため、RTK (GBAS_FIX) だけを Fix として扱う
    const auto carrier = msg->status.status >= sensor_msgs::msg::NavSatStatus::STATUS_GBAS_FIX
                             ? gnss::CarrierSolution::kFixed
                             : gnss::CarrierSolution::kNone;
    const double h_acc = std::sqrt(msg->position_covariance[0]);
    const auto variance = gnss::PositionVariance(active_quality(), carrier, h_acc);
    if (!variance.has_value()) {
      reject("low quality (not RTK or accuracy too low)");
      return;
    }

    auto [map_x, map_y] = convert_to_map(msg->latitude, msg->longitude);

    if (!pass_publish_gate(map_x, map_y)) {
      return;
    }

    auto heading = compute_heading(map_x, map_y);
    if (!heading.has_value()) {
      reject("heading unavailable");
      return;
    }

    std_msgs::msg::Header header = msg->header;
    header.stamp = rclcpp::Time(msg->header.stamp) - rclcpp::Duration::from_seconds(time_offset_sec_);
    mark_adopted();
    publish_odom(header, map_x, map_y, *heading, *variance);
  }

  // antenna_x, antenna_y はアンテナの map 座標。アンテナ位置の補正が有効で車体の向きが分かれば、
  // 車体中心 (base_frame) の位置に直して出す。分からないときはアンテナ位置のまま、
  // レバーアームの分だけ分散を増やして出す。
  void publish_odom(
      const std_msgs::msg::Header& header,
      double antenna_x, double antenna_y, double yaw, double pos_var) {
    if (!publish_enabled_) {
      return;
    }
    gnss::Point2 position{antenna_x, antenna_y};
    std::string child_frame = gps_frame_id_;
    if (lever_arm_compensation_) {
      const auto base_yaw = lookup_base_yaw();
      if (base_yaw.has_value()) {
        position = gnss::AntennaToBase(position, *base_yaw, lever_x_, lever_y_);
        child_frame = base_frame_id_;
      } else {
        pos_var += gnss::LeverArmUncertaintyVariance(lever_x_, lever_y_);
      }
    }

    pos_var = gnss::ApplyVarianceScale(
        pos_var, gnss::EffectiveVarianceScale(gnss_primary_, variance_scale_.Current(now().seconds())));

    nav_msgs::msg::Odometry odom;
    odom.header.stamp = header.stamp;
    odom.header.frame_id = map_frame_id_;
    odom.child_frame_id = child_frame;

    odom.pose.pose.position.x = position.x;
    odom.pose.pose.position.y = position.y;
    odom.pose.pose.position.z = 0.0;
    odom.pose.pose.orientation = euler_to_quaternion(0, 0, yaw);

    odom.pose.covariance.fill(0.0);
    odom.pose.covariance[0] = pos_var;
    odom.pose.covariance[7] = pos_var;
    odom.pose.covariance[14] = 99999.0;
    odom.pose.covariance[21] = 99999.0;
    odom.pose.covariance[28] = 99999.0;
    odom.pose.covariance[35] = 0.1;

    odom_pub_->publish(odom);
  }
};

}  // namespace slam_gnss_2d

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<slam_gnss_2d::SlamGnssNavBridgeNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
