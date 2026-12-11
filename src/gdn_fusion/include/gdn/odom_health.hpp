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
#include <Eigen/Dense>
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
};

enum class OdomWhy : std::uint8_t { kNone, kStart, kGeometry, kNoScans, kImu, kRejects };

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
    };

    explicit OdomHealth(const OdomHealthConfig& c) : c_(c) {}

    void Scan(double t, const ScanGeometry& g) {
        have_scan_ = true;
        scan_t_ = t;
        info_ = g.info[0];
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
        }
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

    bool in() const { return in_; }
    OdomWhy why() const { return why_; }
    double out_since() const { return out_t_; }  // when it last went out (its first sample, at the start)
    double info() const { return have_scan_ ? info_ : std::numeric_limits<double>::quiet_NaN(); }
    double disagree() const { return disagree_; }  // the last IMU agreement number, m/s (NaN: not judged)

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
    double disagree_ = std::numeric_limits<double>::quiet_NaN();
    int rejects_ = 0;
    bool have_scan_ = false, started_ = false, in_ = false;
    OdomWhy why_ = OdomWhy::kStart;
};

}  // namespace gdn
