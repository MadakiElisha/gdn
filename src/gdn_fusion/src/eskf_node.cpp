// Thin ROS 2 wrapper around the ROS-free navigation core (gdn::NavCore, R1.11).
// The decisions live in include/gdn/nav_core.hpp; this file bridges topics, parameters,
// telemetry and the run log (src/run_log.hpp). Design record: docs/test_reports/.
#include <rclcpp/rclcpp.hpp>
#include <px4_msgs/msg/sensor_combined.hpp>
#include <px4_msgs/msg/vehicle_attitude.hpp>
#include <px4_msgs/msg/vehicle_land_detected.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <std_msgs/msg/float64.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <gdn_msgs/msg/odom_health.hpp>
#include <chrono>
#include <cstdio>
#include <cmath>
#include <ctime>
#include <filesystem>
#include <limits>
#include <memory>
#include <string>
#include <variant>
#include <vector>
#include "gdn/map_db.hpp"
#include "gdn/eskf.hpp"
#include "gdn/filter_config.hpp"
#include "gdn/nav_core.hpp"
#include "gdn/paths.hpp"
#include "gdn/vehicle_profile.hpp"
#include "gdn_version.hpp"
#include "run_log.hpp"

class EskfNode : public rclcpp::Node {
public:
    EskfNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions()) : Node("gdn_eskf_node", options) {
        // Relative map paths resolve against $GDN_ROOT (exported by env.sh).
        const std::string map_path = gdn::DataPath(declare_parameter("map_path", std::string(gdn::kDefaultMap)));
        // R1.10: every filter setting comes from a config file, the same one the MC loads.
        // Each key is also a parameter defaulting to the file's value, so -p KEY:=VALUE
        // overrides it (e.g. sim_run.sh passes the Gazebo world's mag_ref_*). The log names the
        // file, a fingerprint of the values run and the overrides.
        // R2.5a: the vehicle profile (config/vehicles/<airframe>.yaml) names the filter config
        // and may override values in it; it also says which aiding to use. Without one,
        // everything is on, as before profiles.
        std::string err;
        const std::string profile_arg = declare_parameter("vehicle_profile", std::string(""));
        if (!profile_arg.empty()) {
            if (!gdn::LoadVehicleProfile(gdn::DataPath(profile_arg), &profile_, &err)) {
                RCLCPP_FATAL(get_logger(), "vehicle profile: %s", err.c_str());
                throw std::runtime_error("vehicle profile load failed");
            }
            have_profile_ = true;
        }
        std::string config_arg = declare_parameter("filter_config", std::string(gdn::kDefaultFilterConfig));
        if (have_profile_) {
            if (config_arg != gdn::kDefaultFilterConfig && config_arg != profile_.filter_config) {
                RCLCPP_FATAL(get_logger(), "filter_config %s, but the vehicle profile %s names %s: give one",
                             config_arg.c_str(), profile_arg.c_str(), profile_.filter_config.c_str());
                throw std::runtime_error("filter config and vehicle profile disagree");
            }
            config_arg = profile_.filter_config;
        }
        gdn::FilterConfig file_cfg;
        if (!gdn::LoadFilterConfig(gdn::DataPath(config_arg), &file_cfg, &err)) {
            RCLCPP_FATAL(get_logger(),
                         "filter config: %s\n  -> run `source env.sh` from the repo root, or pass "
                         "--ros-args -p filter_config:=/abs/path/to/config.yaml",
                         err.c_str());
            throw std::runtime_error("filter config load failed");
        }
        fc_ = file_cfg;
        if (have_profile_ && !gdn::ApplyProfileFilter(profile_, &fc_, &err)) {
            RCLCPP_FATAL(get_logger(), "%s", err.c_str());
            throw std::runtime_error("bad vehicle profile");
        }
        // Each value's parameter defaults to the file's value plus the profile's override.
        for (const gdn::ConfigField& f : gdn::ConfigFields(&fc_)) {
            rcl_interfaces::msg::ParameterDescriptor d;
            d.dynamic_typing = true;  // so -p r_agl:=50 (an integer) can set a double
            const std::string bad = std::string("parameter ") + f.key + " has the wrong type";
            if (auto* p = std::get_if<double*>(&f.ptr)) {
                const rclcpp::ParameterValue v = declare_parameter(f.key, rclcpp::ParameterValue(**p), d);
                if (v.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE)
                    **p = v.get<double>();
                else if (v.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER)
                    **p = static_cast<double>(v.get<int64_t>());
                else
                    throw std::runtime_error(bad);
            } else if (auto* n = std::get_if<int*>(&f.ptr)) {
                const rclcpp::ParameterValue v =
                    declare_parameter(f.key, rclcpp::ParameterValue(static_cast<int64_t>(**n)), d);
                if (v.get_type() != rclcpp::ParameterType::PARAMETER_INTEGER) throw std::runtime_error(bad);
                **n = static_cast<int>(v.get<int64_t>());
            } else {
                std::string* str = std::get<std::string*>(f.ptr);
                const rclcpp::ParameterValue v = declare_parameter(f.key, rclcpp::ParameterValue(*str), d);
                if (v.get_type() != rclcpp::ParameterType::PARAMETER_STRING) throw std::runtime_error(bad);
                *str = v.get<std::string>();
            }
        }
        if (!gdn::ValidateFilterConfig(fc_, &err)) {
            RCLCPP_FATAL(get_logger(), "filter config after parameter overrides: %s", err.c_str());
            throw std::runtime_error("bad filter config");
        }
        if (have_profile_)
            RCLCPP_INFO(get_logger(), "vehicle profile: %s",
                        gdn::DescribeVehicleProfile(profile_, profile_arg).c_str());
        else
            RCLCPP_INFO(get_logger(),
                        "vehicle profile: none (-p vehicle_profile:=config/vehicles/<airframe>.yaml); "
                        "all aiding on");
        RCLCPP_INFO(get_logger(), "filter: %s", gdn::DescribeFilterConfig(fc_, config_arg, &file_cfg).c_str());
        // "agl": real altimeter model, /gdn/agl_meas + baro (R1.1, default).
        // "ideal": legacy oracle, /gdn/trn_meas is terrain height directly.
        // (Which measurement topic the node listens to, not filter tuning.)
        const std::string trn_model = declare_parameter("trn_model", std::string("agl"));
        if (trn_model != "agl" && trn_model != "ideal") throw std::runtime_error("trn_model must be 'agl' or 'ideal'");
        if (!map_.Load(map_path)) {
            RCLCPP_FATAL(get_logger(),
                         "map load failed: %s\n  -> run `source env.sh` from the repo root, or pass "
                         "--ros-args -p map_path:=/abs/path/to/map.bin",
                         map_path.c_str());
            throw std::runtime_error("map load failed");
        }
        // Local-frame origin (R1.3). Default: the map's grid centre. When the onboard map
        // differs from the map the world or simulator uses, pass that frame's origin here so
        // both name the same place by the same coordinates (bench.sh does, for GDN_DB_MAP).
        const double o_lat = declare_parameter("origin_lat", std::numeric_limits<double>::quiet_NaN());
        const double o_lon = declare_parameter("origin_lon", std::numeric_limits<double>::quiet_NaN());
        if (std::isfinite(o_lat) && std::isfinite(o_lon)) map_.SetOrigin(o_lat, o_lon);
        // R2.6a: a scenario's start error (tools/run_scenario.py via sim_run.sh's
        // GDN_START_ERROR): GDN's first estimate is this far off, once heading is aligned.
        start_n_ = declare_parameter("start_error_north_m", 0.0);
        start_e_ = declare_parameter("start_error_east_m", 0.0);
        if (!std::isfinite(start_n_) || !std::isfinite(start_e_))
            throw std::runtime_error("start_error_north_m and start_error_east_m must be finite");
        RCLCPP_INFO(get_logger(), "DEM loaded %dx%d from %s (origin %.6f, %.6f), r_trn=%.0f", map_.rows(), map_.cols(),
                    map_path.c_str(), map_.lat_c(), map_.lon_c(), fc_.eskf.r_trn);

        // R1.11: the run log, one MCAP per run: every input as received, every update
        // and gate decision, the state after every input, start-up events, and what is
        // needed to replay it (gdn_replay LOG). On unless log_enable is false.
        if (declare_parameter("log_enable", true)) {
            const std::string log_dir = gdn::DataPath(declare_parameter("log_dir", std::string("log/gdn_runs")));
            const std::time_t now_t = std::time(nullptr);
            char stamp[32];
            std::strftime(stamp, sizeof stamp, "%Y%m%d_%H%M%S", std::gmtime(&now_t));
            std::string dir = log_dir + "/gdn_" + stamp;
            for (int i = 2; std::filesystem::exists(dir); ++i)
                dir = log_dir + "/gdn_" + stamp + "_" + std::to_string(i);
            std::filesystem::create_directories(log_dir);
            if (!log_.Open(dir, &err)) {
                RCLCPP_FATAL(get_logger(), "run log: cannot open %s: %s (log_enable:=false to run without)",
                             dir.c_str(), err.c_str());
                throw std::runtime_error("run log open failed");
            }
            gdn_msgs::msg::RunInfo info;
            info.start_time = now();
            info.gdn_version = GDN_VERSION;
            info.config_name = fc_.name;
            info.config_path = config_arg;
            info.config_fingerprint = gdn::FilterFingerprint(fc_);
            info.config_overrides = gdn::FilterOverrides(file_cfg, fc_);
            info.config_text = gdn::DumpFilterConfig(fc_, "eskf_node run log");
            info.map_path = std::filesystem::absolute(map_path).string();
            info.map_fingerprint = gdn::FileFingerprint(map_path);
            info.origin_lat = o_lat;  // NaN: the map's centre
            info.origin_lon = o_lon;
            info.trn_model = trn_model;
            info.state_size = gdn::kStateSize;
            log_.Write(info, gdn::kTopicRunInfo, Clock());
            if (have_profile_) {  // R2.5a: right after RunInfo, for gdn_replay
                gdn_msgs::msg::VehicleProfileInfo pi;
                pi.name = profile_.name;
                pi.path = profile_arg;
                pi.fingerprint = profile_.fingerprint;
                pi.text = profile_.text;
                log_.Write(pi, gdn::kTopicProfile, Clock());
            }
            if (start_n_ != 0.0 || start_e_ != 0.0) {  // R2.6a, for gdn_replay
                gdn_msgs::msg::StartError se;
                se.north_m = start_n_;
                se.east_m = start_e_;
                se.sigma_m = gdn::NavCore::StartErrorSigma(start_n_, start_e_);
                log_.Write(se, gdn::kTopicStartError, Clock());
            }
            RCLCPP_INFO(get_logger(), "run log: %s (version %s)", dir.c_str(), GDN_VERSION);
        } else {
            RCLCPP_WARN(get_logger(), "run log off (log_enable:=false): this run can't be replayed");
        }
        sink_ = std::make_unique<gdn::RunLogSink>(&log_, [] { return Clock(); });
        sink_->on_event = [this](gdn::EventLevel level, const std::string& text, bool console) {
            if (!console) return;
            if (level == gdn::EventLevel::kError)
                RCLCPP_ERROR(get_logger(), "%s", text.c_str());
            else if (level == gdn::EventLevel::kWarn)
                RCLCPP_WARN(get_logger(), "%s", text.c_str());
            else
                RCLCPP_INFO(get_logger(), "%s", text.c_str());
        };
        sink_->on_update = [this](const gdn::Eskf::UpdateInfo& u) {
            // The first few TRN / AGL updates on the console, as before R1.11.
            const bool trn = u.sensor == gdn::Eskf::Sensor::kTrn, agl = u.sensor == gdn::Eskf::Sensor::kAgl;
            if ((!trn && !agl) || u.dim == 0 || (trn ? n_trn_print_++ >= 40 : n_agl_print_++ >= 20)) return;
            RCLCPP_INFO(get_logger(), "%s innov=%.2f S=%.1f %s alt=%.1f bb=%.2f", trn ? "UPD" : "AGL", u.y[0], u.s[0],
                        u.reason == gdn::Eskf::Reason::kApplied ? "applied" : "gated", core_->eskf().altitude_amsl(),
                        core_->eskf().baro_bias());
        };
        core_ = std::make_unique<gdn::NavCore>(fc_, map_,
                                               trn_model == "ideal" ? gdn::TrnModel::kIdeal : gdn::TrnModel::kAgl,
                                               sink_.get(), have_profile_ ? profile_.aiding : gdn::Aiding{});
        core_->SetStartError(start_n_, start_e_);
        // R3.2: the odometry sensor's mount, from the profile (its gdn_input odom sensor).
        // R3.6b: or two, a lidar's LIO (first, on /gdn/odom_meas) and a camera IMU's VIO
        // (second, on /gdn/vio_odom_meas), cross-checked.
        const std::vector<const gdn::VehicleSensor*> odom_sensors =
            have_profile_ ? gdn::OdomSensors(profile_) : std::vector<const gdn::VehicleSensor*>{};
        for (std::size_t k = 0; k < odom_sensors.size(); ++k) {
            const gdn::VehicleSensor* os = odom_sensors[k];
            Eigen::Matrix3d r_bs;
            Eigen::Vector3d lever;
            gdn::OdomMountFrd(*os, &r_bs, &lever);
            const bool two = odom_sensors.size() == 2;
            core_->SetOdomMount(static_cast<int>(k), r_bs, lever, two ? (os->kind == "lidar" ? "LIO" : "VIO") : "");
            RCLCPP_INFO(get_logger(), "odometry: %s on %s (%s), lever %.3f %.3f %.3f m FRD; aiding.odom %s",
                        os->id.c_str(), k == 0 ? gdn::kTopicOdomIn : gdn::kTopicOdom2In, os->frame_id.c_str(),
                        lever.x(), lever.y(), lever.z(), profile_.aiding.odom ? "on" : "off");
            // R3.3: the odometry's health judges the geometry of that lidar's scans; R3.5b: a
            // VIO's (its odometry sensor is the camera's IMU), its status's SLAM features.
            if (os->kind == "lidar" && profile_.aiding.odom && core_->odom_health_on()) scan_topic_ = os->topic;
            if (os->kind == "imu" && profile_.aiding.odom && core_->odom_health_on()) vio_health_ = true;
        }
        if (core_->odom_two() && profile_.aiding.odom) {
            char b[160];
            std::snprintf(b, sizeof b, "%.2f m/s, its own speed over %.1f m/s the strongest sign", fc_.odom_cross_mps,
                          fc_.odom_cross_speed_mps);
            RCLCPP_INFO(get_logger(), "odometry: LIO and VIO cross-checked (%s)",
                        core_->odom_cross().on() ? b : "off: each by its own health");
        }
        if (start_n_ != 0.0 || start_e_ != 0.0)
            RCLCPP_WARN(get_logger(), "start error asked: %.1f m north, %.1f m east, applied once heading is aligned",
                        start_n_, start_e_);

        rclcpp::SensorDataQoS qos;
        imu_sub_ = create_subscription<px4_msgs::msg::SensorCombined>(
            "/fmu/out/sensor_combined", qos, std::bind(&EskfNode::ImuCb, this, std::placeholders::_1));
        lpos_sub_ = create_subscription<px4_msgs::msg::VehicleLocalPosition>(
            "/fmu/out/vehicle_local_position", qos, std::bind(&EskfNode::LposCb, this, std::placeholders::_1));
        att_sub_ = create_subscription<px4_msgs::msg::VehicleAttitude>(
            "/fmu/out/vehicle_attitude", qos, std::bind(&EskfNode::AttCb, this, std::placeholders::_1));
        // R2.5b: the flight regime from PX4 (gdn/flight_regime.hpp).
        status_sub_ = create_subscription<px4_msgs::msg::VehicleStatus>(
            "/fmu/out/vehicle_status_v1", qos, std::bind(&EskfNode::StatusCb, this, std::placeholders::_1));
        land_sub_ = create_subscription<px4_msgs::msg::VehicleLandDetected>(
            "/fmu/out/vehicle_land_detected", qos, std::bind(&EskfNode::LandCb, this, std::placeholders::_1));
        mag_sub_ = create_subscription<geometry_msgs::msg::Vector3>(
            "/gdn/mag_meas", qos, std::bind(&EskfNode::MagCb, this, std::placeholders::_1));
        trn_sub_ = create_subscription<std_msgs::msg::Float64>(
            "/gdn/trn_meas", 10, std::bind(&EskfNode::TrnCb, this, std::placeholders::_1));
        agl_sub_ = create_subscription<std_msgs::msg::Float64>(
            "/gdn/agl_meas", 10, std::bind(&EskfNode::AglCb, this, std::placeholders::_1));
        baro_sub_ = create_subscription<std_msgs::msg::Float64>(
            "/gdn/baro_meas", qos, std::bind(&EskfNode::BaroCb, this, std::placeholders::_1));
        // R3.2: odometry in (LIO's nav_msgs/Odometry); used where the profile has aiding.odom.
        odom_in_sub_ = create_subscription<nav_msgs::msg::Odometry>(
            gdn::kTopicOdomIn, qos, std::bind(&EskfNode::OdomInCb, this, std::placeholders::_1));
        if (core_->odom_two())  // R3.6b: the VIO beside the LIO
            odom2_in_sub_ = create_subscription<nav_msgs::msg::Odometry>(
                gdn::kTopicOdom2In, qos, std::bind(&EskfNode::Odom2InCb, this, std::placeholders::_1));
        if (vio_health_) {
            // R3.5b: reliable, as the scans: a missing status takes the odometry out.
            vio_sub_ = create_subscription<gdn_msgs::msg::VioStatus>(
                gdn::kTopicVioIn, rclcpp::QoS(10).reliable(), std::bind(&EskfNode::VioCb, this, std::placeholders::_1));
            RCLCPP_INFO(get_logger(), "odometry health: VIO status from %s (min SLAM features %d)", gdn::kTopicVioIn,
                        fc_.odom_min_slam);
        }
        if (!scan_topic_.empty()) {
#ifdef GDN_HAVE_LIVOX
            // Reliable, not the sensor-data QoS: a best-effort reader lost most scans after a
            // LIO restart (TEST-053's first batch: down to 2.8 Hz for minutes, while the LIO and
            // the bag, both reliable, got them all), and a missing scan takes the odometry out
            // and starts the restart clock again. The Livox driver and SITL publish reliable.
            scan_sub_ = create_subscription<livox_ros_driver2::msg::CustomMsg>(
                scan_topic_, rclcpp::QoS(5).reliable(), std::bind(&EskfNode::ScanCb, this, std::placeholders::_1));
            RCLCPP_INFO(get_logger(), "odometry health: scan geometry from %s (min info %.2f)", scan_topic_.c_str(),
                        fc_.odom_min_info);
#else
            RCLCPP_WARN(get_logger(),
                        "odometry health: built without the Livox messages, so the geometry of %s isn't checked",
                        scan_topic_.c_str());
#endif
        }
        odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("/gdn/odom", 10);
        sig_pub_ = create_publisher<std_msgs::msg::Float64>("/gdn/sigma", 10);
        health_pub_ = create_publisher<gdn_msgs::msg::OdomHealth>("/gdn/odom_health", 10);  // R3.3b
        sig_timer_ = create_wall_timer(std::chrono::seconds(1), [this]() {
            std_msgs::msg::Float64 m;
            m.data = core_->eskf().sigma_pos();
            sig_pub_->publish(m);
        });
        dbg_timer_ = create_wall_timer(std::chrono::seconds(1), [this]() {
            const gdn::Eskf& e = core_->eskf();
            if (!e.aligned()) return;
            // ZYX Euler angles: yaw in (-180, 180], pitch in [-90, 90]. Eigen's eulerAngles()
            // keeps the first angle in [0, 180] and shows yaw 242 as "62, pitch 180, roll 180".
            const Eigen::Quaterniond& q = e.q();
            const Eigen::Vector3d rpy =
                Eigen::Vector3d(
                    std::atan2(2.0 * (q.w() * q.z() + q.x() * q.y()), 1.0 - 2.0 * (q.y() * q.y() + q.z() * q.z())),
                    std::asin(std::clamp(2.0 * (q.w() * q.y() - q.z() * q.x()), -1.0, 1.0)),
                    std::atan2(2.0 * (q.w() * q.x() + q.y() * q.z()), 1.0 - 2.0 * (q.x() * q.x() + q.y() * q.y()))) /
                gdn::Eskf::kDeg;
            RCLCPP_INFO(get_logger(),
                        "DBG t=%.0f pos=(%.0f,%.0f,%.0f) zt=%.0f |v|=%.1f yaw=%.1f pit=%.1f rol=%.1f "
                        "ba=%.4f bg=%.4f bb=%.1f mb=(%.1f,%.1f,%.1f) sp=%.1f spz=%.1f st=%.2f pa=%.1e pe=%.1e pbz=%.1e "
                        "rej=%d(m%d b%d t%d a%d) alt=%.1f zu=%d mi=%.2f mhz=%d dp=%d",
                        core_->t(), e.pos().x(), e.pos().y(), e.pos().z(), z_truth_, e.vel().norm(), rpy.x(), rpy.y(),
                        rpy.z(), e.accel_bias().norm(), e.gyro_bias().norm() / gdn::Eskf::kDeg, e.baro_bias(),
                        e.mag_bias().x(), e.mag_bias().y(), e.mag_bias().z(), e.sigma_pos(), e.sigma_pos_z(),
                        e.sigma_att_deg(), e.p_asym(), e.p_mineig(), e.p_bgz(), e.rejects(), e.rej_mag(), e.rej_baro(),
                        e.rej_trn(), e.rej_agl(), e.altitude_amsl(), e.zupt(), e.mag_innov_rms(), mag_cb_,
                        core_->drops());
            mag_cb_ = 0;
        });
        RCLCPP_INFO(get_logger(), "ESKF v3 started; collecting static samples (hold still)");
    }

private:
    static std::int64_t Clock() {
        return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now().time_since_epoch())
            .count();
    }
    template <typename MsgT>
    void LogInput(const MsgT& msg, const char* topic) {
        log_.Write(msg, topic, Clock());
    }

    void ImuCb(const px4_msgs::msg::SensorCombined::ConstSharedPtr& msg) {
        LogInput(*msg, "/fmu/out/sensor_combined");
        const Eigen::Vector3d a_m(msg->accelerometer_m_s2[0], msg->accelerometer_m_s2[1], msg->accelerometer_m_s2[2]);
        const Eigen::Vector3d w_m(msg->gyro_rad[0], msg->gyro_rad[1], msg->gyro_rad[2]);
        if (!core_->Imu(msg->timestamp, a_m, w_m, msg->gyro_integral_dt)) return;
        const gdn::Eskf& e = core_->eskf();
        nav_msgs::msg::Odometry o;
        o.header.stamp = now();
        o.header.frame_id = "map";
        o.child_frame_id = "base_link";
        o.pose.pose.position.x = e.pos().x();
        o.pose.pose.position.y = e.pos().y();
        o.pose.pose.position.z = e.pos().z();
        o.pose.pose.orientation.w = e.q().w();
        o.pose.pose.orientation.x = e.q().x();
        o.pose.pose.orientation.y = e.q().y();
        o.pose.pose.orientation.z = e.q().z();
        o.twist.twist.linear.x = e.vel().x();
        o.twist.twist.linear.y = e.vel().y();
        o.twist.twist.linear.z = e.vel().z();
        odom_pub_->publish(o);
    }

    // vehicle_local_position is PX4's GNSS-aided estimate and vehicle_attitude PX4's
    // attitude: reference for the DBG line and the run log only, never fed to the filter
    // (R1.2).
    void LposCb(const px4_msgs::msg::VehicleLocalPosition::ConstSharedPtr& msg) {
        LogInput(*msg, "/fmu/out/vehicle_local_position");
        if (msg->z_valid) z_truth_ = msg->z;
    }

    void AttCb(const px4_msgs::msg::VehicleAttitude::ConstSharedPtr& msg) {
        LogInput(*msg, "/fmu/out/vehicle_attitude");
    }

    // R2.5b: PX4's status and land detector set the flight regime.
    void StatusCb(const px4_msgs::msg::VehicleStatus::ConstSharedPtr& msg) {
        LogInput(*msg, "/fmu/out/vehicle_status_v1");
        core_->Px4Status(msg->arming_state, msg->vehicle_type, msg->in_transition_mode);
    }

    void LandCb(const px4_msgs::msg::VehicleLandDetected::ConstSharedPtr& msg) {
        LogInput(*msg, "/fmu/out/vehicle_land_detected");
        core_->LandDetected(msg->landed);
    }

    void MagCb(const geometry_msgs::msg::Vector3::ConstSharedPtr& msg) {
        LogInput(*msg, "/gdn/mag_meas");
        if (core_->eskf().aligned()) mag_cb_++;
        core_->Mag(Eigen::Vector3d(msg->x, msg->y, msg->z));
    }

    void TrnCb(const std_msgs::msg::Float64::ConstSharedPtr& msg) {
        LogInput(*msg, "/gdn/trn_meas");
        core_->Trn(msg->data);
    }

    void AglCb(const std_msgs::msg::Float64::ConstSharedPtr& msg) {
        LogInput(*msg, "/gdn/agl_meas");
        const gdn::Eskf& e = core_->eskf();
        const bool updating = core_->model() == gdn::TrnModel::kAgl && e.aligned() && e.yaw_aligned() && e.datum_set();
        core_->Agl(msg->data);
        // AGL alone is one equation in altitude and position: without a barometer the
        // filter can't tell "higher" from "over lower ground" (TEST-017, 67 m RMS).
        const rclcpp::Time now_t = now();
        if (updating && (!core_->have_baro() || (now_t - last_baro_time_).seconds() > 2.0) &&
            (now_t - last_no_baro_warn_).seconds() > 10.0) {
            RCLCPP_WARN(get_logger(),
                        "AGL updates running without a barometer: altitude and "
                        "position are not separable; expect large horizontal error");
            last_no_baro_warn_ = now_t;
        }
    }

    void OdomInCb(const nav_msgs::msg::Odometry::ConstSharedPtr& msg) {
        LogInput(*msg, gdn::kTopicOdomIn);
        core_->Odom(gdn::OdomStamp(*msg), gdn::OdomPosition(*msg), gdn::OdomOrientation(*msg));
    }

    // R3.6b: the second odometry (a VIO beside the LIO).
    void Odom2InCb(const nav_msgs::msg::Odometry::ConstSharedPtr& msg) {
        LogInput(*msg, gdn::kTopicOdom2In);
        core_->Odom(gdn::NavCore::kOdomSecond, gdn::OdomStamp(*msg), gdn::OdomPosition(*msg),
                    gdn::OdomOrientation(*msg));
    }

    // R3.5b: a VIO update's status (tools/vio_bridge.py), logged as an input.
    void VioCb(const gdn_msgs::msg::VioStatus::ConstSharedPtr& msg) {
        LogInput(*msg, gdn::kTopicVioIn);
        core_->Vio(gdn::StampS(msg->stamp), static_cast<int>(msg->slam_features));
        PublishHealth(msg->stamp);
    }

    // R3.3b: the health, for the LIO's supervisor (restart_requests); R3.5b: after VIO statuses too.
    void PublishHealth(const builtin_interfaces::msg::Time& stamp) {
        const gdn::OdomHealth& h = core_->odom_health();
        gdn_msgs::msg::OdomHealth m;
        m.stamp = stamp;
        m.odom_in = h.in();
        m.why = gdn::OdomWhyName(h.why());
        m.info = h.info();
        m.disagree_mps = h.disagree();
        m.restart_requests = static_cast<std::uint32_t>(h.restarts());
        m.slam_features = core_->odom_two() ? core_->odom_health(gdn::NavCore::kOdomSecond).slam() : h.slam();
        m.second_in = core_->odom_two() && core_->odom_health(gdn::NavCore::kOdomSecond).in();  // R3.6b
        m.cross_mps = core_->odom_cross().disagree();
        health_pub_->publish(m);
    }

#ifdef GDN_HAVE_LIVOX
    // R3.3: the scan itself isn't logged (2 GB a flight), what it measured is, as the input.
    void ScanCb(const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr& msg) {
        const gdn_msgs::msg::ScanGeometry g = gdn::ScanGeometryMsg(msg->header.stamp, gdn::MeasureLivox(*msg));
        LogInput(g, gdn::kTopicScanIn);
        core_->Scan(gdn::StampS(g.stamp), gdn::FromMsg(g));
        PublishHealth(g.stamp);
    }
#endif

    void BaroCb(const std_msgs::msg::Float64::ConstSharedPtr& msg) {
        LogInput(*msg, "/gdn/baro_meas");
        last_baro_time_ = now();
        core_->Baro(msg->data);
    }

    rclcpp::Subscription<px4_msgs::msg::SensorCombined>::SharedPtr imu_sub_;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr baro_sub_;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr agl_sub_;
    rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr lpos_sub_;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr trn_sub_;
    rclcpp::Subscription<px4_msgs::msg::VehicleAttitude>::SharedPtr att_sub_;
    rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr status_sub_;
    rclcpp::Subscription<px4_msgs::msg::VehicleLandDetected>::SharedPtr land_sub_;
    rclcpp::Subscription<geometry_msgs::msg::Vector3>::SharedPtr mag_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_in_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom2_in_sub_;  // R3.6b
#ifdef GDN_HAVE_LIVOX
    rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr scan_sub_;
#endif
    std::string scan_topic_;  // R3.3: the odometry lidar's scans, if its health uses them
    rclcpp::Subscription<gdn_msgs::msg::VioStatus>::SharedPtr vio_sub_;  // R3.5b
    bool vio_health_ = false;  // R3.5b: the odometry is a VIO and its health judges its status
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr sig_pub_;
    rclcpp::Publisher<gdn_msgs::msg::OdomHealth>::SharedPtr health_pub_;  // R3.3b
    rclcpp::TimerBase::SharedPtr sig_timer_, dbg_timer_;

    gdn::MapDb map_;
    gdn::FilterConfig fc_;
    gdn::RunLogWriter log_;  // declared before core_ and sink_: closed last
    std::unique_ptr<gdn::RunLogSink> sink_;
    std::unique_ptr<gdn::NavCore> core_;
    gdn::VehicleProfile profile_;
    bool have_profile_ = false;
    double start_n_ = 0.0, start_e_ = 0.0;  // R2.6a
    double z_truth_ = 0.0;
    int mag_cb_ = 0;
    int n_trn_print_ = 0, n_agl_print_ = 0;
    rclcpp::Time last_baro_time_{0, 0, RCL_ROS_TIME};
    rclcpp::Time last_no_baro_warn_{0, 0, RCL_ROS_TIME};
};

// Component registration for ROS 2 composition
#include <rclcpp_components/register_node_macro.hpp>
// cppcheck-suppress unknownMacro ; defined by rclcpp_components, which cppcheck does not read
RCLCPP_COMPONENTS_REGISTER_NODE(EskfNode)

// Standalone executable entry point (only compiled into the eskf_node
// executable, not into the component library).
#ifdef GDN_STANDALONE_MAIN
int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<EskfNode>());
    rclcpp::shutdown();
    return 0;
}
#endif
