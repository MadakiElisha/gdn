#pragma once
// The node's navigation logic, ROS-free (R1.11). ROS-free.
//
// eskf_node used to make its decisions inside the ROS callbacks: when to align, when the
// vehicle is still (ZUPT), when to set the altitude datum, which magnetometer update to
// run, what to do with a dropped or missing IMU sample. They live here now, so the node
// and the offline replay (gdn_replay) run the same code: fed the inputs a run logged, in
// the logged order, NavCore reproduces that run's states bit for bit. Nothing here reads
// a clock; time is the IMU timestamps.
//
// Every input is reported to a NavSink: one State after each input, one Update record
// for each measurement (skipped ones too, with the reason) and each ZUPT, and Events for
// start-up steps, IMU holes and dropped samples. The node's sink writes them to the run
// log (MCAP); the replay's sink compares them with the log.
#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include "gdn/eskf.hpp"
#include "gdn/flight_regime.hpp"
#include "gdn/filter_config.hpp"
#include "gdn/ground_monitor.hpp"
#include "gdn/map_db.hpp"
#include "gdn/odom_cross.hpp"
#include "gdn/odom_health.hpp"
#include "gdn/scan_geometry.hpp"
#include "gdn/vehicle_profile.hpp"

namespace gdn {

enum class TrnModel : std::uint8_t { kAgl, kIdeal };  // node parameter trn_model
enum class EventLevel : std::uint8_t { kInfo, kWarn, kError };

// The state as logged: t, position (3), velocity (3), attitude quaternion w x y z (4),
// accel bias (3), gyro bias (3), baro bias, mag bias (3), covariance diagonal (19), the
// north-east covariance P(0,1), and flags (1 aligned, 2 heading aligned, 4 altitude
// datum set, 8 airborne).
inline constexpr int kStateSize = 42;
using StateVec = std::array<double, kStateSize>;

class NavCore;
struct NavSink {
    virtual ~NavSink() = default;
    // seq: the input's number (0, 1, ...); every record carries the input that caused it.
    virtual void State(std::uint64_t seq, const NavCore& core) {
        (void)seq;
        (void)core;
    }
    virtual void Update(std::uint64_t seq, double t, const Eskf::UpdateInfo& u) {
        (void)seq;
        (void)t;
        (void)u;
    }
    // console: whether the node prints it too (repeated warnings are thinned on the
    // console; the log keeps every one).
    virtual void Event(std::uint64_t seq, double t, EventLevel level, const std::string& text, bool console) {
        (void)seq;
        (void)t;
        (void)level;
        (void)text;
        (void)console;
    }
};

class NavCore {
public:
    using V3 = Eigen::Vector3d;
    using Sensor = Eskf::Sensor;
    using Reason = Eskf::Reason;

    // aid: which aiding to use (R2.5a, the vehicle profile's); all on by default, as before.
    NavCore(const FilterConfig& fc, const MapDb& map, TrnModel model, NavSink* sink = nullptr, const Aiding& aid = {})
        : odom_{OdomChannel(HealthConfig(fc)), OdomChannel(HealthConfig(fc))},
          fc_(fc),
          map_(map),
          model_(model),
          sink_(sink),
          eskf_(fc.eskf),
          ground_(fc.ground),
          cross_(CrossConfig(fc)),
          health_on_(fc.schema >= 3),
          aid_(aid) {}

    // IMU sample: PX4 timestamp (us), specific force (m/s^2), rate (rad/s), and the time
    // the sample's mean covers (sensor_combined gyro_integral_dt, us). Returns true when
    // the filter was propagated (the node publishes odometry then).
    bool Imu(std::uint64_t t_us, const V3& a_m, const V3& w_m, std::uint32_t integral_us) {
        bool propagated = false;
        last_w_ = w_m;  // R3.2: the odometry lever arm's rate
        if (!eskf_.aligned()) {
            if (eskf_.FeedStatic(a_m, w_m)) {
                char b[160];
                std::snprintf(b, sizeof b, "static alignment: ba=%.4f m/s2, bg=%.4f deg/s", eskf_.accel_bias().norm(),
                              eskf_.gyro_bias().norm() / Eskf::kDeg);
                Emit(EventLevel::kInfo, b, true);
                // R1.2: on-ground detection is referenced to the aligned rest state.
                ground_.Start(eskf_.RestSpecificForce(), eskf_.gyro_bias());
            }
            return Done(propagated);
        }
        t_cur_ = static_cast<double>(t_us) * 1e-6;
        if (last_t_ == 0) {
            last_t_ = t_us;
            return Done(propagated);
        }
        // Signed difference: a timestamp going backwards gives dt < 0 (dropped), not an
        // unsigned wrap to about 1.8e13 s (R1.9).
        double dt = static_cast<double>(static_cast<std::int64_t>(t_us - last_t_)) * 1e-6;
        last_t_ = t_us;
        if (dt <= 0.0 || dt > 0.25) {  // wrap/stall: skip, never fabricate
            n_drop_++;
            char b[120];
            std::snprintf(b, sizeof b, "IMU sample dropped: dt %.3f s (count %d)", dt, n_drop_);
            Emit(EventLevel::kWarn, b, false);
            return Done(propagated);
        }
        if (dt > 0.1) {
            n_stall_++;
            char b[120];
            std::snprintf(b, sizeof b, "IMU gap absorbed %.3f s (count %d)", dt, n_stall_);
            Emit(EventLevel::kWarn, b, n_stall_ % 10 == 1);
        }
        // Each sensor_combined message holds the mean rate over gyro_integral_dt. If that's
        // much shorter than the spacing between messages, samples are being dropped on the
        // way (e.g. uXRCE-DDS's 100 Hz cap with PX4 integrating at 250 Hz), and most of the
        // motion never reaches the filter. Say so loudly; the fix is IMU_INTEG_RATE.
        if (integral_us > 0 && dt * 1e6 > 1.5 * integral_us) {
            if (++n_undercover_ == 200) {
                char b[300];
                std::snprintf(b, sizeof b,
                              "IMU messages cover only %.0f%% of the time between them "
                              "(integral %.1f ms, spacing %.1f ms): samples are dropped upstream. "
                              "On PX4 set IMU_INTEG_RATE to the DDS rate (100).",
                              100.0 * integral_us * 1e-6 / dt, integral_us * 1e-3, dt * 1e3);
                Emit(EventLevel::kError, b, true);
            }
        }
        const V3 v_before = eskf_.vel();
        eskf_.Propagate(a_m, w_m, dt);
        imu_dv_ += eskf_.vel() - v_before;  // R3.3: the IMU's own velocity change, for odometry health
        // R3.3b: how steady the vehicle is, for asking for a LIO restart (gdn/odom_health.hpp).
        if (health_on_) {
            const V3 acc = eskf_.q() * (a_m - eskf_.accel_bias()) + V3(0, 0, Eskf::kG);
            for (OdomChannel& ch : odom_) ch.health.Imu((w_m - eskf_.gyro_bias()).norm(), acc.norm(), dt);
        }
        propagated = true;
        // Time not covered by this message's integral means IMU data was lost. The
        // propagation above guessed the motion in the hole from this one sample, so widen
        // the attitude and velocity uncertainty by what could have happened in it
        // (config gap_*: by default twice the current rate times the hole, plus 1 degree;
        // 2 m/s^2 for velocity).
        const double covered = integral_us > 0 ? integral_us * 1e-6 : dt;
        const double hole = dt - covered;
        if (hole > 0.02) {
            eskf_.InflateForGap(
                fc_.gap_att_rate_scale * (w_m - eskf_.gyro_bias()).norm() * hole + fc_.gap_att_floor_deg * Eskf::kDeg,
                fc_.gap_vel_accel * hole);
            char b[160];
            std::snprintf(b, sizeof b, "IMU hole of %.0f ms (rate %.0f dps): attitude uncertainty widened (count %d)",
                          hole * 1e3, w_m.norm() / Eskf::kDeg, eskf_.gaps());
            Emit(EventLevel::kWarn, b, eskf_.gaps() % 20 == 1);
        }
        // R1.2: ZUPT while the IMU says the vehicle is still; sustained motion sets the
        // airborne latch. No GNSS input (gdn/ground_monitor.hpp, TEST-018).
        const bool was_airborne = ground_.airborne();
        if (ground_.Update(a_m, w_m, dt)) {
            // R2.5b: with a regime from the autopilot, ZUPT only on the ground (and only if
            // the profile's rule allows it); in flight never, however still the IMU looks
            // (a steady hover). Without one, the IMU's stillness and latch decide, as before.
            const bool regime_ok =
                regime_ == Regime::kUnknown || (regime_ == Regime::kGround && aid_.rules.ground_zupt);
            if (aid_.zupt && regime_ok) {
                eskf_.ApplyZupt();
                Record(eskf_.last_update());
            } else {
                Skip(Sensor::kZupt, Reason::kNotUsed);  // the profile: aiding.zupt false, or not on the ground
            }
        }
        if (ground_.airborne() && !was_airborne) {
            char b[120];
            std::snprintf(b, sizeof b, "airborne latch set at t=%.1f (IMU motion for %.1f s): ZUPT off", t_cur_,
                          fc_.ground.latch_s);
            Emit(EventLevel::kInfo, b, true);
        }
        return Done(propagated);
    }

    // Magnetometer, body frame, uT.
    void Mag(const V3& z) {
        const Sensor s = fc_.mag_fusion == "heading" ? Sensor::kMagHeading : Sensor::kMag3;
        if (!eskf_.aligned()) {
            Skip(s, Reason::kNotAligned);
        } else if (!eskf_.yaw_aligned()) {
            eskf_.AlignYawFromMag(z);
            Skip(s, Reason::kInit);
            char b[80];
            std::snprintf(b, sizeof b, "heading from magnetometer at t=%.1f", t_cur_);
            Emit(EventLevel::kInfo, b, true);
            ApplyStartError();
        } else if (!aid_.mag || !Allowed(&RegimeAid::mag) || fc_.mag_fusion == "align") {
            // Initial heading only: the profile's aiding.mag false or its regime rule, or
            // mag_fusion "align".
            Skip(s, Reason::kNotUsed);
        } else if (fc_.mag_fusion == "auto") {
            eskf_.ApplyMagAuto(z);
            Record(eskf_.last_update());
        } else if (fc_.mag_fusion == "heading") {
            eskf_.ApplyMagHeading(z);
            Record(eskf_.last_update());
        } else {  // "full" (ValidateFilterConfig allows only these four)
            eskf_.ApplyMag(z);
            Record(eskf_.last_update());
        }
        Done(false);
    }

    // Terrain height directly ("ideal" model only), m.
    void Trn(double h) {
        if (model_ != TrnModel::kIdeal) {
            Skip(Sensor::kTrn, Reason::kNotUsed);
        } else {
            eskf_.ApplyTrn(h, map_.Query(eskf_.pos().x(), eskf_.pos().y()));
            Record(eskf_.last_update());
        }
        Done(false);
    }

    // R1.1: height above ground (tilt-corrected, metres). The first reading after heading
    // alignment fixes the altitude datum: AMSL height of p_z = 0 = map height under the
    // estimate + AGL + current p_z. The baro bias is calibrated at the same moment.
    void Agl(double agl) {
        if (model_ != TrnModel::kAgl || !aid_.agl || !Allowed(&RegimeAid::agl)) {
            Skip(Sensor::kAgl, Reason::kNotUsed);
        } else if (!eskf_.aligned() || !eskf_.yaw_aligned()) {
            Skip(Sensor::kAgl, !eskf_.aligned() ? Reason::kNotAligned : Reason::kNoHeading);
        } else {
            const MapQuery mq = map_.Query(eskf_.pos().x(), eskf_.pos().y());
            if (!mq.ok) {
                Skip(Sensor::kAgl, Reason::kOffMap);
            } else if (!eskf_.datum_set()) {
                eskf_.SetAltitudeDatum(mq.h + agl + eskf_.pos().z(), fc_.datum_sigma_m);
                if (have_baro_) eskf_.InitBaroBias(last_baro_, fc_.baro_init_sigma_m);
                z_initialized_ = true;
                Skip(Sensor::kAgl, Reason::kInit);
                char b[160];
                std::snprintf(b, sizeof b, "altitude datum %.1f m AMSL (map %.1f + AGL %.1f), baro bias %.2f m",
                              eskf_.altitude_datum(), mq.h, agl, eskf_.baro_bias());
                Emit(EventLevel::kInfo, b, true);
            } else {
                eskf_.ApplyAgl(agl, mq);
                Record(eskf_.last_update());
            }
        }
        Done(false);
    }

    // Baro altitude, NED z (m): z_true + bias + noise.
    void Baro(double z) {
        if (!aid_.baro || !Allowed(&RegimeAid::baro)) {  // the profile: not even the bias's start value
            Skip(Sensor::kBaro, Reason::kNotUsed);
            Done(false);
            return;
        }
        last_baro_ = z;
        have_baro_ = true;
        // R1.2, "ideal" mode: the local frame's origin is the start point, so the vehicle
        // starts at z = 0 and the first baro reading after alignment sets the baro bias.
        // In "agl" mode Agl() sets the altitude datum and the bias instead.
        if (model_ == TrnModel::kIdeal && !z_initialized_ && eskf_.aligned()) {
            eskf_.InitBaroBias(z, fc_.baro_init_sigma_m);
            z_initialized_ = true;
            Skip(Sensor::kBaro, Reason::kInit);
            char b[120];
            std::snprintf(b, sizeof b, "start altitude z=%.2f m, baro bias %.2f m from first baro", eskf_.pos().z(),
                          eskf_.baro_bias());
            Emit(EventLevel::kInfo, b, true);
        } else if (z_initialized_ && eskf_.aligned()) {
            eskf_.ApplyBaro(z);
            Record(eskf_.last_update());
        } else {
            Skip(Sensor::kBaro, !eskf_.aligned() ? Reason::kNotAligned : Reason::kNoDatum);
        }
        Done(false);
    }

    // R2.5b: PX4's vehicle_status (arming state, vehicle type, VTOL transition) and
    // vehicle_land_detected (landed). Once both have arrived they set the flight regime
    // (gdn/flight_regime.hpp); each change is an event, and a landing re-arms ZUPT.
    void Px4Status(std::uint8_t arming_state, std::uint8_t vehicle_type, bool in_transition) {
        arming_ = arming_state;
        vehicle_type_ = vehicle_type;
        in_transition_ = in_transition;
        have_status_ = true;
        UpdateRegime();
        Done(false);
    }
    void LandDetected(bool landed) {
        landed_ = landed;
        have_land_ = true;
        UpdateRegime();
        Done(false);
    }

    // R3.6b: which odometry. The first, on /gdn/odom_meas, is the only one, or the LIO when
    // there are two; the second, on /gdn/vio_odom_meas, a VIO beside that LIO. With two,
    // the cross-check (gdn/odom_cross.hpp) decides which is in while both publish.
    enum OdomCh : std::uint8_t { kOdomFirst = 0, kOdomSecond = 1 };

    // R3.2: the odometry sensor's mount (OdomMountFrd): rotation from the sensor's frame to
    // body FRD, and its origin from the IMU in body FRD, m. Set before the first input.
    // R3.6b: for odometry k, with a name for its events once there are two ("LIO", "VIO");
    // setting the second's makes two.
    void SetOdomMount(const Eigen::Matrix3d& r_body_sensor, const V3& lever_body) {
        SetOdomMount(kOdomFirst, r_body_sensor, lever_body, "");
    }
    void SetOdomMount(int k, const Eigen::Matrix3d& r_body_sensor, const V3& lever_body, const std::string& name) {
        OdomChannel& ch = odom_[k];
        ch.r_bs = r_body_sensor;
        ch.lever = lever_body;
        ch.name = name;
        if (k == kOdomSecond) two_ = true;
    }

    // R3.2: one odometry pose (nav_msgs/Odometry as received, e.g. FAST-LIO2's): its stamp
    // (s), and the sensor frame's position and orientation in the odometry's own frame.
    // That frame is wherever the odometry started and drifts with it (TEST-049), so only
    // the motion between two consecutive poses is used: the sensor's velocity in its own
    // axes, v_s = R_mid^T (p_k - p_k-1) / dt (R_mid halfway between the two attitudes),
    // turned into body axes with the mount and applied as Eskf::ApplyOdom. The first pose,
    // and the first after a gap of more than odom_max_dt (or a stamp going backwards),
    // only start the next difference. R3.6b: of odometry k.
    void Odom(double stamp_s, const V3& p, const Eigen::Quaterniond& q) { Odom(kOdomFirst, stamp_s, p, q); }
    void Odom(int k, double stamp_s, const V3& p, const Eigen::Quaterniond& q) {
        OdomChannel& ch = odom_[k];
        const Sensor sensor = k == kOdomFirst ? Sensor::kOdom : Sensor::kOdom2;
        if (!aid_.odom || (k == kOdomSecond && !two_)) {
            Skip(sensor, Reason::kNotUsed);
            Done(false);
            return;
        }
        const std::string what = ch.name.empty() ? std::string("odometry") : ch.name + " odometry";
        const double dt = stamp_s - ch.t;
        if (!ch.have || !(dt > 0.0) || dt > fc_.odom_max_dt || !p.allFinite() || !q.coeffs().allFinite()) {
            if (ch.have) {
                ++ch.n_restart;
                char b[200];
                std::snprintf(b, sizeof b, "%s: %.3f s since its last pose, restarted from this one (count %d)",
                              what.c_str(), dt, ch.n_restart);
                Emit(EventLevel::kWarn, b, ch.n_restart % 20 == 1);
            } else {
                char b[120];
                std::snprintf(b, sizeof b, "%s: first pose at t=%.1f", what.c_str(), t_cur_);
                Emit(EventLevel::kInfo, b, true);
            }
            const bool ok = p.allFinite() && q.coeffs().allFinite();
            ch.have = ok;
            if (ok) {
                ch.t = stamp_s;
                ch.p = p;
                ch.q = q.normalized();
            }
            Skip(sensor, ok ? Reason::kInit : Reason::kBadInput);
            Done(false);
            return;
        }
        const Eigen::Quaterniond qn = q.normalized();
        const Eigen::Quaterniond q_mid = ch.q.slerp(0.5, qn);
        const V3 v_sensor = q_mid.conjugate() * ((p - ch.p) / dt);
        ch.t = stamp_s;
        ch.p = p;
        ch.q = qn;
        const V3 v_body = ch.r_bs * v_sensor;
        if (!health_on_ || !eskf_.aligned() || !eskf_.yaw_aligned()) {
            eskf_.ApplyOdom(v_body, ch.lever, last_w_, Eskf::OdomMode::kApply, sensor);  // schema 2: every sample
            Record(eskf_.last_update());
            Done(false);
            return;
        }
        // R3.3: its health decides (gdn/odom_health.hpp). c: the odometry's velocity in the
        // navigation frame (the IMU's, without the lever arm's rotation) minus the IMU's
        // integrated velocity change.
        const V3 v_imu = v_body - (last_w_ - eskf_.gyro_bias()).cross(ch.lever);
        const V3 c = eskf_.q() * v_imu - imu_dv_;
        const bool was_in = ch.health.in();
        const OdomHealth::Verdict hv = ch.health.Sample(stamp_s, c);
        bool use = hv.use, went_out = hv.went_out, readmitted = hv.readmitted;
        // R3.6b: with the other publishing too, the cross-check decides; the health follows.
        OdomCross::Verdict cv;
        if (two_ && cross_.on()) {
            cv = cross_.Sample(k, stamp_s, eskf_.q() * v_imu, v_body.norm(), hv.sign != OdomWhy::kNone, was_in);
            if (cv.cross) {
                use = cv.in;
                went_out = was_in && !use;
                readmitted = !was_in && use;
                ch.health.Set(stamp_s, use, cv.judged ? OdomWhy::kCross : ch.health.why());
            }
        }
        char b[240];
        if (went_out) {
            ++ch.n_out;
            if (cv.cross) {
                std::snprintf(b, sizeof b, "%s out at t=%.1f: %s (%.2f m/s; its sign %s, the %s's %s) (count %d)",
                              what.c_str(), t_cur_, OdomWhyName(OdomWhy::kCross), cv.disagree, CrossSignName(cv.level),
                              odom_[1 - k].name.c_str(), CrossSignName(cv.other_level), ch.n_out);
            } else {
                std::snprintf(b, sizeof b, "%s out at t=%.1f: %s (%s %.2f) (count %d)", what.c_str(), t_cur_,
                              OdomWhyName(hv.why),
                              hv.why == OdomWhy::kGeometry  ? "info"
                              : hv.why == OdomWhy::kNoScans ? "s since a scan"
                              : hv.why == OdomWhy::kNoSlam  ? "SLAM features"
                              : hv.why == OdomWhy::kNoVio   ? "s since a VIO status"
                                                            : "m/s",
                              hv.value, ch.n_out);
            }
            Emit(EventLevel::kWarn, b, true);
        }
        if (!use) {
            eskf_.ApplyOdom(v_body, ch.lever, last_w_, Eskf::OdomMode::kHold, sensor);
            Record(eskf_.last_update());
            Done(false);
            return;
        }
        const int resets = eskf_.odom_resets();
        const V3 v_gdn = eskf_.vel();
        const Eskf::UpdResult r = eskf_.ApplyOdom(v_body, ch.lever, last_w_,
                                                  readmitted ? Eskf::OdomMode::kReset : Eskf::OdomMode::kApply, sensor);
        Record(eskf_.last_update());
        if (readmitted) {
            ++ch.n_in;
            const bool reset = eskf_.odom_resets() != resets;
            const double out_s = cv.cross ? stamp_s - ch.health.out_since() : hv.value;
            // In by the cross-check: within its limit, or past it with the other's sign stronger.
            const bool agree = cv.disagree <= cross_.config().limit_mps;
            std::snprintf(b, sizeof b, "%s back in at t=%.1f after %.1f s out%s%s (count %d)", what.c_str(), t_cur_,
                          out_s,
                          !cv.cross ? ""
                          : agree   ? ", agreeing with the other odometry"
                                    : ", the other's sign stronger",
                          reset ? ", GDN's velocity reset to it" : "", ch.n_in);
            std::string text = b;
            if (cv.cross) {
                std::snprintf(b, sizeof b, " (%.2f m/s apart)", cv.disagree);
                text += b;
            }
            if (reset) {
                std::snprintf(b, sizeof b, " by %.2f m/s", (eskf_.vel() - v_gdn).norm());
                text += b;
            }
            Emit(EventLevel::kInfo, text, true);
        }
        if (ch.health.Gated(r == Eskf::UpdResult::kInnovGate)) {
            ++ch.n_out;
            std::snprintf(b, sizeof b, "%s out at t=%.1f: %s (%d updates in a row) (count %d)", what.c_str(), t_cur_,
                          OdomWhyName(OdomWhy::kRejects), fc_.odom_out_rejects, ch.n_out);
            Emit(EventLevel::kWarn, b, true);
        }
        Done(false);
    }
    int odom_restarts() const { return odom_[kOdomFirst].n_restart; }
    int odom_restarts(int k) const { return odom_[k].n_restart; }  // R3.6b

    // R3.3: one scan's geometry (gdn/scan_geometry.hpp), from the lidar the odometry comes
    // from, with the scan's stamp (s, the odometry's clock). Odometry health only. R3.6b:
    // the first odometry's (the lidar is first when there are two).
    void Scan(double stamp_s, const ScanGeometry& g) {
        OdomHealth& h = odom_[kOdomFirst].health;
        if (aid_.odom && health_on_ && h.Scan(stamp_s, g)) {
            // R3.3b: a restart of the LIO asked for; a supervisor does it (odom_restarts_asked()).
            char b[200];
            std::snprintf(b, sizeof b, "odometry: LIO restart asked at t=%.1f: out %.1f s with good scans (count %d)",
                          t_cur_, h.restart_value(), h.restarts());
            Emit(EventLevel::kWarn, b, true);
        }
        Done(false);
    }
    // R3.5b: one VIO update's status (tools/vio_bridge.py): its SLAM features, with its
    // pose's stamp (s, the odometry's clock). Odometry health only. R3.6b: the second
    // odometry's when there are two.
    void Vio(double stamp_s, int slam) {
        if (aid_.odom && health_on_) odom_[two_ ? kOdomSecond : kOdomFirst].health.Vio(stamp_s, slam);
        Done(false);
    }
    int odom_restarts_asked() const { return odom_[kOdomFirst].health.restarts(); }  // R3.3b
    const OdomHealth& odom_health() const { return odom_[kOdomFirst].health; }
    const OdomHealth& odom_health(int k) const { return odom_[k].health; }  // R3.6b
    bool odom_two() const { return two_; }                                  // R3.6b: two odometries
    const OdomCross& odom_cross() const { return cross_; }                  // R3.6b
    bool odom_health_on() const { return health_on_; }

    // R2.6a: a start error (a scenario's; R1.7's in the Monte Carlo): once heading is
    // aligned, the position estimate moves this far from where GDN starts, and the filter is
    // told sigma = max(distance, 10 m) per axis, as mc_campaign --start-error. Set before
    // the first input.
    void SetStartError(double north_m, double east_m) {
        start_n_ = north_m;
        start_e_ = east_m;
    }
    static double StartErrorSigma(double north_m, double east_m) { return std::max(std::hypot(north_m, east_m), 10.0); }

    const Eskf& eskf() const { return eskf_; }
    const GroundMonitor& ground() const { return ground_; }
    const FilterConfig& config() const { return fc_; }
    TrnModel model() const { return model_; }
    const Aiding& aiding() const { return aid_; }
    Regime regime() const { return regime_; }
    std::uint64_t inputs() const { return seq_; }  // inputs processed so far
    double t() const { return t_cur_; }            // last IMU time, s
    bool have_baro() const { return have_baro_; }
    int drops() const { return n_drop_; }
    int stalls() const { return n_stall_; }

    StateVec State() const {
        StateVec v{};
        int k = 0;
        v[k++] = t_cur_;
        for (int i = 0; i < 3; ++i) v[k++] = eskf_.pos()(i);
        for (int i = 0; i < 3; ++i) v[k++] = eskf_.vel()(i);
        v[k++] = eskf_.q().w();
        v[k++] = eskf_.q().x();
        v[k++] = eskf_.q().y();
        v[k++] = eskf_.q().z();
        for (int i = 0; i < 3; ++i) v[k++] = eskf_.accel_bias()(i);
        for (int i = 0; i < 3; ++i) v[k++] = eskf_.gyro_bias()(i);
        v[k++] = eskf_.baro_bias();
        for (int i = 0; i < 3; ++i) v[k++] = eskf_.mag_bias()(i);
        for (int i = 0; i < 19; ++i) v[k++] = eskf_.P()(i, i);
        v[k++] = eskf_.P()(0, 1);
        v[k++] = (eskf_.aligned() ? 1 : 0) + (eskf_.yaw_aligned() ? 2 : 0) + (eskf_.datum_set() ? 4 : 0) +
                 (ground_.airborne() ? 8 : 0) + 16 * static_cast<int>(regime_);  // R2.5b: regime in bits 4-6
        return v;
    }

private:
    static OdomHealthConfig HealthConfig(const FilterConfig& fc) {
        OdomHealthConfig h;
        if (fc.schema < 3) return h;
        h.min_info = fc.odom_min_info;
        h.scan_max_age_s = fc.odom_scan_max_age_s;
        h.check_s = fc.odom_check_s;
        h.check_mps = fc.odom_check_mps;
        h.out_rejects = fc.odom_out_rejects;
        h.readmit_s = fc.odom_readmit_s;
        if (fc.schema < 4) return h;  // R3.3b: no restarts asked (restart_s 0)
        h.restart_s = fc.odom_restart_s;
        h.steady_s = fc.odom_restart_steady_s;
        h.steady_rate = fc.odom_restart_max_rate_dps * Eskf::kDeg;
        h.steady_accel = fc.odom_restart_max_accel;
        if (fc.schema < 5) return h;  // R3.5b: the VIO's SLAM features not checked (min_slam 0)
        h.min_slam = fc.odom_min_slam;
        return h;
    }
    // R3.6b: the cross-check, from a schema 6 config (before: none, each its own health).
    static OdomCrossConfig CrossConfig(const FilterConfig& fc) {
        OdomCrossConfig c;
        if (fc.schema < 6) return c;
        c.limit_mps = fc.odom_cross_mps;
        c.speed_mps = fc.odom_cross_speed_mps;
        c.fresh_s = fc.odom_scan_max_age_s;
        return c;
    }
    static const char* CrossSignName(int level) {
        return level == OdomCross::kSpeed ? "impossible speed" : level == OdomCross::kWeak ? "weak" : "none";
    }
    // The current regime's rule for one aiding (no regime: no rule, allowed).
    bool Allowed(bool RegimeAid::*which) const {
        const RegimeAid* ra = aid_.rules.For(regime_);
        return ra == nullptr || ra->*which;
    }
    void ApplyStartError() {
        if (start_n_ == 0.0 && start_e_ == 0.0) return;
        const double sigma = StartErrorSigma(start_n_, start_e_);
        eskf_.SetHorizontalPosition(eskf_.pos().head<2>() + V3(start_n_, start_e_, 0.0).head<2>(), sigma);
        char b[200];
        std::snprintf(b, sizeof b, "start error: %.2f m north, %.2f m east (%.1f m), sigma %.1f m, as asked", start_n_,
                      start_e_, std::hypot(start_n_, start_e_), sigma);
        Emit(EventLevel::kInfo, b, true);
    }
    void UpdateRegime() {
        if (!have_status_ || !have_land_) return;
        const Regime r = RegimeFromPx4(arming_, vehicle_type_, in_transition_, landed_);
        if (r == regime_) return;
        const Regime prev = regime_;
        regime_ = r;
        char b[200];
        std::snprintf(b, sizeof b, "regime: %s -> %s at t=%.1f (PX4: %s, %s%s, %s)", RegimeName(prev), RegimeName(r),
                      t_cur_, arming_ == kPx4ArmingArmed ? "armed" : "disarmed",
                      vehicle_type_ == kPx4VehicleFixedWing ? "fixed wing" : "rotary wing",
                      in_transition_ ? ", in transition" : "", landed_ ? "landed" : "airborne");
        Emit(EventLevel::kInfo, b, true);
        // A landing: re-arm ZUPT, with the rest reference at the attitude the filter has now.
        const bool was_flying = prev == Regime::kHover || prev == Regime::kTransition || prev == Regime::kCruise;
        if (r == Regime::kGround && (was_flying || ground_.airborne()) && ground_.started() && eskf_.aligned()) {
            ground_.Rearm(eskf_.RestSpecificForce(), eskf_.gyro_bias());
            std::snprintf(b, sizeof b, "ZUPT re-armed at t=%.1f (landed; rest reference from the current attitude)",
                          t_cur_);
            Emit(EventLevel::kInfo, b, true);
        }
    }
    bool Done(bool propagated) {
        if (sink_) sink_->State(seq_, *this);
        ++seq_;
        return propagated;
    }
    void Record(const Eskf::UpdateInfo& u) {
        if (sink_) sink_->Update(seq_, t_cur_, u);
    }
    void Skip(Sensor s, Reason r) {
        Eskf::UpdateInfo u;
        u.sensor = s;
        u.reason = r;
        Record(u);
    }
    void Emit(EventLevel level, const std::string& text, bool console) {
        if (sink_) sink_->Event(seq_, t_cur_, level, text, console);
    }

    // R3.2: one odometry's state (R3.6b: there may be two). Member order keeps the padding
    // down (clang-tidy's Padding check): the 16-byte-aligned quaternion first.
    struct OdomChannel {
        explicit OdomChannel(const OdomHealthConfig& c) : health(c) {}
        Eigen::Quaterniond q = Eigen::Quaterniond::Identity();  // the last pose
        Eigen::Matrix3d r_bs = Eigen::Matrix3d::Identity();     // the mount
        V3 lever = V3::Zero();
        V3 p = V3::Zero();
        OdomHealth health;  // R3.3
        std::string name;   // R3.6b: for its events, with two
        double t = 0.0;
        int n_restart = 0, n_out = 0, n_in = 0;
        bool have = false;
    };

    // Member order keeps the padding down (clang-tidy's Padding check): the odometries (with
    // their 16-byte-aligned quaternions) first, the aiding switches last.
    std::array<OdomChannel, 2> odom_;
    FilterConfig fc_;
    const MapDb& map_;
    TrnModel model_;
    NavSink* sink_;
    Eskf eskf_;
    GroundMonitor ground_;
    OdomCross cross_;  // R3.6b
    std::uint64_t seq_ = 0;
    std::uint64_t last_t_ = 0;
    double t_cur_ = 0.0;
    int n_drop_ = 0, n_stall_ = 0, n_undercover_ = 0;
    bool have_baro_ = false, z_initialized_ = false;
    double start_n_ = 0.0, start_e_ = 0.0;  // R2.6a
    // R2.5b: the regime from PX4.
    Regime regime_ = Regime::kUnknown;
    std::uint8_t arming_ = 0, vehicle_type_ = 0;
    bool in_transition_ = false, landed_ = false, have_status_ = false, have_land_ = false;
    double last_baro_ = 0.0;
    // R3.2: odometry.
    V3 last_w_ = V3::Zero();
    V3 imu_dv_ = V3::Zero();  // R3.3: the IMU's integrated velocity change since alignment
    bool two_ = false;        // R3.6b: two odometries (the second's mount set)
    bool health_on_;          // R3.3: a schema 3 config
    Aiding aid_;
};

// R3.2: a profile sensor's mount as NavCore::SetOdomMount wants it. The profile gives the
// pose of the sensor's frame in base_link, ROS convention (x forward, y left, z up; roll,
// pitch, yaw about the fixed x, y, z axes); GDN's body frame is FRD (PX4's), the same
// origin with y and z flipped.
inline void OdomMountFrd(const VehicleSensor& s, Eigen::Matrix3d* r_body_sensor, Eigen::Vector3d* lever_body) {
    const double k = M_PI / 180.0;
    const Eigen::Matrix3d r_flu = (Eigen::AngleAxisd(s.rpy_deg[2] * k, Eigen::Vector3d::UnitZ()) *
                                   Eigen::AngleAxisd(s.rpy_deg[1] * k, Eigen::Vector3d::UnitY()) *
                                   Eigen::AngleAxisd(s.rpy_deg[0] * k, Eigen::Vector3d::UnitX()))
                                      .toRotationMatrix();
    const Eigen::Matrix3d f = Eigen::Vector3d(1.0, -1.0, -1.0).asDiagonal();  // FLU <-> FRD
    *r_body_sensor = f * r_flu;
    *lever_body = f * Eigen::Vector3d(s.xyz[0], s.xyz[1], s.xyz[2]);
}

}  // namespace gdn
