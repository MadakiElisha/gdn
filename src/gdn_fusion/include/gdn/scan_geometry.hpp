#pragma once
// R3.3: how much a lidar scan's geometry pins down horizontal motion. ROS-free.
//
// LIO registers each scan to its map point to plane: every plane it matches constrains
// motion along that plane's normal and nothing across it. Over flat ground (a field, a
// lake) every normal points up, so horizontal motion is free, and FAST-LIO2 slides
// (TEST-049, TEST-051). Out of range there are no planes at all. Zhang, Kaess and Singh
// (ICRA 2016) measure this with the eigenvalues of the registration's information matrix;
// this is its translation part, from the scan alone:
//   - the scan's returns farther than kScanMinRangeM (nearer ones are the sensor's own
//     "no return" points and the airframe) go into kScanVoxelM cubes;
//   - a cube with at least kScanMinVoxelPoints points whose spread is flat (smallest
//     eigenvalue of its covariance under kScanPlaneThickM^2, the middle one over
//     kScanPlaneRatio times it and over kScanPlaneExtentM^2) is a plane, with the normal
//     the smallest eigenvalue's eigenvector;
//   - H = sum over planes of n n^T. Its eigenvalues (ascending) count how many planes'
//     worth of constraint the scan has in its weakest, middle and strongest direction.
// The weakest, info[0], is the health number: in the TEST-051 flights 0.25 to 0.37 over
// fields and water (about 210 planes, all facing up), 0 out of range, and over 1 where
// FAST-LIO2 held (the middle 50% of good seconds 1.8 to 8.4). It fell under 0.5 before
// FAST-LIO2's velocity error passed 1 m/s in all ten.
//
// It doesn't depend on the order of the points (cubes are sorted by key before summing),
// so the node and gdn_replay --lidar-bag get the same numbers from the same scan.
#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <utility>
#include <vector>

namespace gdn {

inline constexpr double kScanMinRangeM = 0.5;
inline constexpr double kScanVoxelM = 2.0;
inline constexpr int kScanMinVoxelPoints = 8;
inline constexpr double kScanPlaneThickM = 0.1;     // a plane's smallest spread under this (1 sigma)
inline constexpr double kScanPlaneRatio = 9.0;      // its middle spread at least 3x the smallest (in sigma)
inline constexpr double kScanPlaneExtentM = 0.316;  // and over this (1 sigma): not a line of points

struct ScanGeometry {
    std::uint32_t points = 0;      // returns past kScanMinRangeM
    std::uint32_t planes = 0;      // planar cubes
    std::array<double, 3> info{};  // eigenvalues of sum n n^T, ascending
};

// pts: the scan in the sensor's frame, m. Non-finite points are skipped.
inline ScanGeometry MeasureScan(const std::vector<Eigen::Vector3f>& pts) {
    ScanGeometry g;
    // Cube keys: 21 bits per axis (+-2 km at 2 m), packed; with the point's index.
    std::vector<std::pair<std::int64_t, std::uint32_t>> keyed;
    keyed.reserve(pts.size());
    constexpr std::int64_t kOff = 1 << 20, kMask = (1 << 21) - 1;
    for (std::uint32_t i = 0; i < pts.size(); ++i) {
        const Eigen::Vector3f& p = pts[i];
        if (!p.allFinite() || p.cast<double>().norm() <= kScanMinRangeM) continue;
        ++g.points;
        std::int64_t k = 0;
        for (int a = 0; a < 3; ++a) {
            const auto c = static_cast<std::int64_t>(std::floor(p[a] / kScanVoxelM)) + kOff;
            k = (k << 21) | (c & kMask);
        }
        keyed.emplace_back(k, i);
    }
    std::sort(keyed.begin(), keyed.end());
    Eigen::Matrix3d H = Eigen::Matrix3d::Zero();
    for (std::size_t a = 0; a < keyed.size();) {
        std::size_t b = a;
        while (b < keyed.size() && keyed[b].first == keyed[a].first) ++b;
        const auto n = static_cast<double>(b - a);
        if (b - a >= static_cast<std::size_t>(kScanMinVoxelPoints)) {
            Eigen::Vector3d s = Eigen::Vector3d::Zero();
            for (std::size_t j = a; j < b; ++j) s += pts[keyed[j].second].cast<double>();
            const Eigen::Vector3d mu = s / n;
            Eigen::Matrix3d C = Eigen::Matrix3d::Zero();
            for (std::size_t j = a; j < b; ++j) {
                const Eigen::Vector3d d = pts[keyed[j].second].cast<double>() - mu;
                C += d * d.transpose();
            }
            C /= n;
            const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(C);
            const Eigen::Vector3d& w = es.eigenvalues();
            if (w[0] < kScanPlaneThickM * kScanPlaneThickM && w[1] > kScanPlaneRatio * w[0] &&
                w[1] > kScanPlaneExtentM * kScanPlaneExtentM) {
                const Eigen::Vector3d nrm = es.eigenvectors().col(0);
                H += nrm * nrm.transpose();
                ++g.planes;
            }
        }
        a = b;
    }
    const Eigen::Vector3d l = Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d>(H, Eigen::EigenvaluesOnly).eigenvalues();
    for (int i = 0; i < 3; ++i) g.info[static_cast<std::size_t>(i)] = std::max(0.0, l[i]);
    return g;
}

}  // namespace gdn
