#pragma once
// R3.6b: the cross-check between two odometries, a LIO and a VIO. ROS-free.
//
// TEST-062 flew FAST-LIO2 and OpenVINS live together over the five Swiss sites at 10 to 40
// m, GDN taking neither, and scored each second of each against the truth (good: under 0.5
// m/s off; bad: over 1 m/s):
//   - With both good their velocities were within 0.62 m/s of each other (p99), never over
//     1 m/s; with one bad, over 1 m/s every time. So limit_mps, 1 m/s.
//   - Each one's own signs (gdn/odom_health.hpp's: a weak scan or no scans for the LIO, no
//     SLAM features or no status for the VIO) are poor on their own: the weak scan caught
//     62% of FAST-LIO2's bad seconds (a diverged LIO sees fine scans and says thousands of
//     m/s), and only 32% of the seconds OpenVINS had no SLAM features were bad.
//   - Its own speed over what the airframe can fly (speed_mps, the vehicle profile's: 15
//     m/s on the x500, whose fastest second there was 10.9) caught 93% of FAST-LIO2's bad
//     seconds, never wrongly.
// So the rule (agreed after TEST-062, "ranked signs"), judged at each sample of either:
//   - both publishing (a sample of the other within fresh_s): this decides, not each one's
//     own health. Within limit_mps both are in. Past it, the one whose own sign is the
//     stronger is out and the other in: an impossible speed (2) outranks a weak scan or no
//     SLAM features (1), which outranks none (0); with equal signs both are out. Back in at
//     the first sample within limit_mps again.
//   - one alone: its own health decides, from where this left it (OdomHealth::Set).
// Played second by second over TEST-062's 20 flights: 481 bad seconds taken and 446 good
// held out, against 1090 and 1119 for OpenVINS alone with its own health.
//
// Measured over the last kOdomCrossWindowS, as TEST-062 did per second:
//   - the disagreement: the median, over the window, of the difference between a sample's
//     velocity and the other's latest within kOdomCrossPairS, both at the IMU (lever arms
//     taken out with the gyro) and in the navigation frame (each with GDN's attitude at
//     its time: an attitude error turns both alike, so it doesn't count);
//   - each one's sign: 2 if its speed (what it says, |v|) went over speed_mps in the
//     window, else 1 if its own health's sign was up at any sample in it, else 0.
// It doesn't use GDN's own velocity, which drifts while the odometry is out (OI-027), and
// two independent sensors agreeing within 1 m/s is what a steady offset of one doesn't
// pass (OI-026).
#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include <vector>

namespace gdn {

inline constexpr double kOdomCrossWindowS = 1.0;  // s: the disagreement and the signs over this
inline constexpr double kOdomCrossPairS = 0.1;    // s: a sample is paired with the other's latest this close

struct OdomCrossConfig {
    double limit_mps = 0.0;  // odom_cross_mps: their velocities may differ by this (0: no cross-check)
    double speed_mps = 0.0;  // odom_cross_speed_mps: its own speed over this is a sign (0: not checked)
    double fresh_s = 0.0;    // odom_scan_max_age_s: the other's last sample this recent: both publishing
};

class OdomCross {
public:
    using V3 = Eigen::Vector3d;
    enum Level : std::uint8_t { kNoSign = 0, kWeak = 1, kSpeed = 2 };
    struct Verdict {
        bool cross = false;   // both publishing: this decided (else its own health does)
        bool in = false;      // this sample's odometry is in
        bool judged = false;  // a disagreement could be measured (else it stays as it was)
        double disagree = std::numeric_limits<double>::quiet_NaN();  // m/s, over the window
        int level = kNoSign, other_level = kNoSign;                  // this one's sign, the other's
    };

    explicit OdomCross(const OdomCrossConfig& c) : c_(c) {}

    bool on() const { return c_.limit_mps > 0.0; }

    // A sample of odometry k (0 or 1) at t (its stamp, s): its velocity at the IMU in the
    // navigation frame (m/s), its own speed (m/s), whether its own health's sign is up, and
    // whether it's in now. Returns the decision for k.
    Verdict Sample(int k, double t, const V3& v_nav, double speed, bool sign, bool in_now) {
        const int o = 1 - k;
        Ch& me = ch_[k];
        const Ch& other = ch_[o];
        me.buf.push_back({t, v_nav, speed, sign});
        me.last_t = t;
        me.have = true;
        if (other.have && !other.buf.empty() && std::abs(t - other.last_t) <= kOdomCrossPairS) {
            const Item& ol = other.buf.back();
            pairs_.push_back({t, (v_nav - ol.v).norm()});
        }
        Prune(t);
        Verdict v;
        v.in = in_now;
        if (!other.have || t - other.last_t > c_.fresh_s) return v;  // alone: its own health decides
        v.cross = true;
        v.level = SignOf(me);
        v.other_level = SignOf(other);
        if (pairs_.empty()) return v;  // not judged: as it was
        std::vector<double> d;
        d.reserve(pairs_.size());
        for (const Pair& p : pairs_) d.push_back(p.d);
        const auto mid = d.begin() + static_cast<std::ptrdiff_t>(d.size() / 2);
        std::nth_element(d.begin(), mid, d.end());
        double med = *mid;  // with an even count, the mean of the two middle ones (as numpy's)
        if (d.size() % 2 == 0) med = 0.5 * (med + *std::max_element(d.begin(), mid));
        v.judged = true;
        v.disagree = med;
        disagree_ = med;
        v.in = med <= c_.limit_mps || v.level < v.other_level;
        return v;
    }

    double disagree() const { return disagree_; }  // the last disagreement judged, m/s (NaN: none yet)
    const OdomCrossConfig& config() const { return c_; }

private:
    struct Item {
        double t;
        V3 v;
        double speed;
        bool sign;
    };
    struct Ch {
        std::deque<Item> buf;
        double last_t = 0.0;
        bool have = false;
    };
    struct Pair {
        double t, d;
    };
    void Prune(double t) {
        const double from = t - kOdomCrossWindowS;
        for (Ch& c : ch_)
            while (!c.buf.empty() && c.buf.front().t <= from) c.buf.pop_front();
        while (!pairs_.empty() && pairs_.front().t <= from) pairs_.pop_front();
    }
    int SignOf(const Ch& c) const {
        bool sign = false;
        for (const Item& it : c.buf) {
            if (c_.speed_mps > 0.0 && it.speed > c_.speed_mps) return kSpeed;
            sign = sign || it.sign;
        }
        return sign ? kWeak : kNoSign;
    }

    OdomCrossConfig c_;
    Ch ch_[2];
    std::deque<Pair> pairs_;
    double disagree_ = std::numeric_limits<double>::quiet_NaN();
};

}  // namespace gdn
