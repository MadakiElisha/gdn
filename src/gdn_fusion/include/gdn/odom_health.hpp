#pragma once
// R3.3: odometry health. Decides, per odometry sample, whether GDN uses it. ROS-free.
//
// TEST-051: GDN's innovation gate doesn't protect it from a LIO that slides. FAST-LIO2's
// velocity error grows over seconds; each update moves GDN's velocity with it, so the
// innovations stay small and all of it is applied. When FAST-LIO2 is right again GDN is
// the one that's off, and the gate refuses the good odometry. So health comes from
// outside the innovations, and odometry is out until it shows it's good again:
//
//   - Geometry (the lidar's own scan, gdn/scan_geometry.hpp): the scan's weakest
//     direction under min_info, or no scan for scan_max_age_s once scans have come
//     (out of range, a lidar that stopped). Without any scans the geometry isn't checked.
//   - The gate: out_rejects updates in a row outside it.
//
// Out at the start. Back in once the geometry was good and the odometry agreed with the
// IMU for readmit_s (and the agreement could be judged):
//   - Agreement with the IMU: c = the odometry's velocity in the navigation frame minus
//     the velocity change the IMU integrated (NavCore keeps the sum). While both are
//     right c stays constant: what one measures, the other does. A sliding or broken LIO
//     makes it move. Its mean over the last kOdomCheckAvgS against its mean check_s
//     earlier may differ by check_mps. This doesn't depend on GDN's velocity, which
//     drifts by metres per second without odometry (TEST-051's runs without it: median 1
//     to 3 m/s, 35 m/s once lost), so it judges a LIO that's out: one that broke and
//     still sees enough geometry isn't let back in.
//   - It decides only while out. It also moves with GDN's own tilt (g x 1 deg is 0.17
//     m/s^2, 0.85 m/s over 5 s), and with odometry out nothing corrects that tilt: in
//     TEST-052 a 0.9 deg pitch error took good odometry out and kept it out for 40 s (Zurich,
//     4.9 km after 5 min). The geometry flagged every onset of FAST-LIO2's failures in
//     TEST-051's flights before its velocity was 1 m/s off, and with this check deciding
//     only while out, TEST-051's and TEST-052's 20 flights replayed apply no update in a
//     second FAST-LIO2 was over 1 m/s off. A slide in good geometry is left to the gate.
// NavCore then lets the first update reset GDN's velocity if the gate would refuse it
// (that's GDN having drifted while it was out).
//
// R3.3b: a restart of the LIO, asked for, not done (GDN manages no processes: a
// supervisor, tools/lio_supervisor.py, restarts it when the count of requests goes up).
// TEST-049 and TEST-052: once FAST-LIO2 is lost it doesn't come back, even over good
// geometry. Asked when the odometry has been out for restart_s with the scans good all
// that time (it's lost, not blind: over weak geometry a new one would fail as well), and
// the vehicle has been steady for restart_steady_s: FAST-LIO2 takes its gyro bias and
// gravity from its first scan's IMU, and restarted in a turn (58 to 67 deg/s, 3 to 5
// m/s^2) it never converged, while in steady flight it did within seconds (TEST-053's
// restarts replayed on TEST-052's bags). Then again at most every restart_s. Checked on
// every scan, so a LIO that stopped publishing is restarted too. The IMU agreement
// starts over: what's in its window is the old LIO's.
//
// R3.5b: VIO in place of the lidar's geometry. With VIO as the odometry there's no scan;
// its status (one per VIO update, from tools/vio_bridge.py) says how many SLAM features
// its state holds. TEST-060: OpenVINS broke in slow vertical moves with none (83% of
// such 10 s windows drifted over 10%, 2% moving forward with some), and its covariance
// didn't show it. So, like a weak scan: fewer than min_slam takes it out and keeps it
// out, and no status for scan_max_age_s (once statuses have come) does too. Without any
// status the features aren't checked. No restart is asked for a VIO: OpenVINS starts only
// when still.
//
// R3.6b: with a LIO and a VIO both publishing, the cross-check (gdn/odom_cross.hpp)
// decides which is in, not this: each sample's own sign (Verdict::sign, the geometry or
// the status) only ranks them when they disagree. Set() keeps this health where the
// cross-check leaves it, so a lone one (the other stopped, or restarting) carries on from
// there under the rules above.
#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include "gdn/scan_geometry.hpp"

namespace gdn {

inline constexpr double kOdomCheckAvgS = 0.5;  // s averaged at each end of the IMU agreement window

struct OdomHealthConfig {
    double min_info = 0.0;  // odom_min_info: the scan's weakest direction, planes' worth (0: geometry not checked)
    double scan_max_age_s = 0.0;  // odom_scan_max_age_s
    double check_s = 0.0;         // odom_check_s: the IMU agreement window
    double check_mps = 0.0;       // odom_check_mps
    int out_rejects = 0;          // odom_out_rejects
    double readmit_s = 0.0;       // odom_readmit_s
    double restart_s = 0.0;       // odom_restart_s: out this long with good scans asks for a restart (0: never)
    double steady_s = 0.0;        // odom_restart_steady_s: steady this long before
    double steady_rate = 0.0;     // odom_restart_max_rate_dps, as rad/s: steady is under this rate
    double steady_accel = 0.0;    // odom_restart_max_accel: and under this acceleration, m/s^2
    int min_slam = 0;             // odom_min_slam (R3.5b): the VIO's SLAM features at least this (0: not checked)
};

enum class OdomWhy : std::uint8_t { kNone, kStart, kGeometry, kNoScans, kImu, kRejects, kNoSlam, kNoVio, kCross };

inline const char* OdomWhyName(OdomWhy w) {
    switch (w) {
        case OdomWhy::kNone:
            return "in";
        case OdomWhy::kStart:
            return "start";
        case OdomWhy::kGeometry:
            return "weak geometry";
        case OdomWhy::kNoScans:
            return "no scans";
        case OdomWhy::kImu:
            return "disagrees with the IMU";
        case OdomWhy::kRejects:
            return "outside the gate";
        case OdomWhy::kNoSlam:
            return "no SLAM features";
        case OdomWhy::kNoVio:
            return "no VIO status";
        case OdomWhy::kCross:
            return "disagrees with the other odometry";
    }
    return "?";
}

class OdomHealth {
public:
    using V3 = Eigen::Vector3d;
    struct Verdict {
        bool use = false;                                         // apply this sample
        bool readmitted = false;                                  // first sample back in
        bool went_out = false;                                    // this sample took it out
        OdomWhy why = OdomWhy::kStart;                            // why out (kNone when in)
        double value = std::numeric_limits<double>::quiet_NaN();  // the number that decided it, if any
        OdomWhy sign = OdomWhy::kNone;  // R3.6b: its own sign this sample (geometry or status), in or out
    };

    explicit OdomHealth(const OdomHealthConfig& c) : c_(c) {}

    // One scan's geometry at t (its stamp, s). Returns true if this asks for a restart of
    // the LIO (restarts() has gone up).
    bool Scan(double t, const ScanGeometry& g) {
        have_scan_ = true;
        if (scan_t_ > 0.0 && t - scan_t_ > c_.scan_max_age_s) weak_t_ = t;  // a gap in the scans
        scan_t_ = t;
        info_ = g.info[0];
        if (c_.min_info > 0.0 && info_ < c_.min_info) weak_t_ = t;
        if (c_.restart_s <= 0.0 || !started_ || in_) return false;
        const double since = t - std::max({out_t_, weak_t_, restart_t_});
        if (since < c_.restart_s || steady_for_ < c_.steady_s) return false;
        restart_t_ = t;
        ++restarts_;
        restart_value_ = since;
        buf_.clear();
        return true;
    }

    // R3.5b: one VIO update's status at t (its pose's stamp, s): the SLAM features in its
    // state. tools/vio_bridge.py sends it just before that pose, so a sample is judged on
    // its own update's features.
    void Vio(double t, int slam) {
        have_vio_ = true;
        vio_t_ = t;
        slam_ = slam;
    }

    // One IMU sample: its rate (bias taken out, rad/s), acceleration (navigation frame,
    // gravity taken out, m/s^2) and the time it covers (s). For the restart's steadiness.
    void Imu(double rate, double accel, double dt) {
        steady_for_ = rate < c_.steady_rate && accel < c_.steady_accel ? steady_for_ + dt : 0.0;
    }

    // One odometry sample at t (its stamp, s), with c as above (m/s).
    Verdict Sample(double t, const V3& c) {
        buf_.push_back({t, c});
        while (!buf_.empty() && buf_.front().t < t - c_.check_s - 2.0 * kOdomCheckAvgS) buf_.pop_front();
        if (!started_) {
            started_ = true;
            out_t_ = t;
            bad_t_ = t;
        }
        last_t_ = t;
        Verdict v;
        // The geometry.
        OdomWhy bad = OdomWhy::kNone;
        double val = std::numeric_limits<double>::quiet_NaN();
        if (have_scan_ && t - scan_t_ > c_.scan_max_age_s) {
            bad = OdomWhy::kNoScans;
            val = t - scan_t_;
        } else if (have_scan_ && c_.min_info > 0.0 && info_ < c_.min_info) {
            bad = OdomWhy::kGeometry;
            val = info_;
        } else if (have_vio_ && t - vio_t_ > c_.scan_max_age_s) {  // R3.5b
            bad = OdomWhy::kNoVio;
            val = t - vio_t_;
        } else if (have_vio_ && c_.min_slam > 0 && slam_ < c_.min_slam) {
            bad = OdomWhy::kNoSlam;
            val = slam_;
        }
        v.sign = bad;
        // The IMU agreement: judged always (the trace), decides only while out.
        V3 now = V3::Zero(), then = V3::Zero();
        int n_now = 0, n_then = 0;
        for (const Item& it : buf_) {
            if (it.t > t - kOdomCheckAvgS) now += it.c, ++n_now;
            if (it.t > t - c_.check_s - kOdomCheckAvgS && it.t <= t - c_.check_s) then += it.c, ++n_then;
        }
        const bool judged = n_now > 0 && n_then > 0;
        disagree_ = judged ? (now / n_now - then / n_then).norm() : std::numeric_limits<double>::quiet_NaN();
        if (!in_ && bad == OdomWhy::kNone && judged && disagree_ > c_.check_mps) {
            bad = OdomWhy::kImu;
            val = disagree_;
        }
        if (bad != OdomWhy::kNone) bad_t_ = t;
        if (in_) {
            if (bad != OdomWhy::kNone) {
                GoOut(t, bad);
                v.went_out = true;
            }
        } else if (bad != OdomWhy::kNone) {
            why_ = bad;  // what keeps it out now
        } else if (bad == OdomWhy::kNone && judged && t - bad_t_ >= c_.readmit_s && t - out_t_ >= c_.readmit_s) {
            in_ = true;
            why_ = OdomWhy::kNone;
            rejects_ = 0;
            v.readmitted = true;
            val = t - out_t_;
        }
        v.use = in_;
        v.why = why_;
        v.value = val;
        return v;
    }

    // The gate's verdict on a sample used: true if it refused it. Returns true if this
    // took the odometry out (out_rejects in a row).
    bool Gated(bool refused) {
        if (!in_) return false;
        rejects_ = refused ? rejects_ + 1 : 0;
        if (rejects_ < c_.out_rejects) return false;
        bad_t_ = last_t_;
        GoOut(last_t_, OdomWhy::kRejects);
        return true;
    }

    // R3.6b: the cross-check's decision at t (after this sample's Sample()): in, or out for
    // why. Going out restarts the readmission clock, as any other reason does.
    void Set(double t, bool in, OdomWhy why) {
        if (in && !in_) {
            in_ = true;
            why_ = OdomWhy::kNone;
            rejects_ = 0;
        } else if (!in) {
            if (in_) GoOut(t, why);
            why_ = why;
            bad_t_ = t;
        }
    }

    bool in() const { return in_; }
    OdomWhy why() const { return why_; }
    double out_since() const { return out_t_; }  // when it last went out (its first sample, at the start)
    double info() const { return have_scan_ ? info_ : std::numeric_limits<double>::quiet_NaN(); }
    int slam() const { return have_vio_ ? slam_ : -1; }  // R3.5b: the last VIO status's SLAM features (-1: none yet)
    double disagree() const { return disagree_; }  // the last IMU agreement number, m/s (NaN: not judged)
    int restarts() const { return restarts_; }     // R3.3b: restarts asked for so far
    double restart_value() const { return restart_value_; }  // the last one's time out with good scans, s
    double steady_for() const { return steady_for_; }        // s
    double weak_since() const { return weak_t_; }            // the last weak or missing scan (the restart clock)

private:
    struct Item {
        double t;
        V3 c;
    };
    void GoOut(double t, OdomWhy why) {
        in_ = false;
        why_ = why;
        out_t_ = t;
        rejects_ = 0;
    }

    OdomHealthConfig c_;
    std::deque<Item> buf_;
    double scan_t_ = 0.0, info_ = 0.0, last_t_ = 0.0, out_t_ = 0.0, bad_t_ = 0.0;
    double vio_t_ = 0.0;  // R3.5b
    int slam_ = 0;
    double weak_t_ = 0.0, restart_t_ = 0.0, restart_value_ = 0.0, steady_for_ = 0.0;  // R3.3b
    int restarts_ = 0;
    double disagree_ = std::numeric_limits<double>::quiet_NaN();
    int rejects_ = 0;
    bool have_scan_ = false, have_vio_ = false, started_ = false, in_ = false;
    OdomWhy why_ = OdomWhy::kStart;
};

}  // namespace gdn
