#!/usr/bin/env python3
"""OpenVINS's configuration for the simulated OAK-D Lite (roadmap R3.5a), written from the
simulation's own definitions so the two can't disagree.

    python3 tools/vio_config.py --write       # config/vio/ov_oakd_lite/*.yaml
    python3 tools/vio_config.py --check       # the files match what --write gives (CI)
    python3 tools/vio_config.py --selfcheck   # known answers (CI)

Three files, in OpenVINS's own layout (rpng/open_vins config/euroc_mav):
- kalibr_imucam_chain.yaml: each camera's pose in the IMU (T_imu_cam: R_CtoI, p_CinI),
  from the payload (sim/models/gdn_payload/model.sdf: the OAK-D Lite's IMU and its two
  Gazebo cameras, whose optical frame is z forward, x right, y down); the pinhole from
  config/sim/sensors.yaml (sim_sensors' PinholeFromHfov: square pixels, principal point
  at (w - 1) / 2), no distortion (the simulated images have none); the topics.
- kalibr_imu_chain.yaml: the BMI270's noise from its R1.6 fit (config/imu/oakd_lite.yaml,
  the worst axis), which the simulated IMU also uses; its topic and rate.
- estimator_config.yaml: OpenVINS's EuRoC settings, except as noted there (stereo at the
  cameras' 30 Hz, Gazebo's gravity, no online calibration: the simulation's is exact).
"""
import argparse
import math
import re
import sys
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import check_sim_sensors as cs     # noqa: E402  (payload_sensor, rpy_matrix)

OUT = ROOT / "config/vio/ov_oakd_lite"
PAYLOAD = ROOT / "sim/models/gdn_payload/model.sdf"
SENSORS = ROOT / "config/sim/sensors.yaml"
GRAVITY = 9.8                     # tools/make_sim_world.py: <gravity>0 0 -9.8</gravity>
FI_MAX_DIST = 500.0               # m: half the 1 km sim world (OpenVINS default 60, for rooms)
FI_MAX_BASELINE = 200.0           # a feature's distance over its clones' baseline (default 40)
TRACK_HZ = 10.0                   # OpenVINS's update rate: 11 clones over about 1 s (EuRoC 21)
# A Gazebo camera's frame (x forward, y left, z up) to its optical frame (z forward, x
# right, y down): the columns are the optical axes in the camera's frame.
R_LINK_OPT = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])


def sim_defs():
    sdf = re.sub(r"<!--.*?-->", "", PAYLOAD.read_text(), flags=re.S)
    sens = cs.load_config(SENSORS)
    st, imu = sens["oakd_stereo"], sens["oakd_imu"]
    model = yaml.safe_load((ROOT / imu["model"]).read_text())
    poses = {k: _find(sdf, k) for k in ("imu", "left", "right")}
    return st, imu, model, poses


def _find(sdf, which):
    """The pose of the payload's OAK-D Lite IMU or camera, by sensor name."""
    name = {"imu": "gdn_imu_oakd", "left": "gdn_oak_left", "right": "gdn_oak_right"}[which]
    m = re.search(rf'<sensor name="{name}" type="[a-z_]+">\s*<pose>([^<]+)</pose>', sdf)
    if not m:
        raise SystemExit(f"vio_config: no sensor {name} in {PAYLOAD.relative_to(ROOT)}")
    return np.array([float(x) for x in m.group(1).split()])


def T_imu_cam(imu_pose, cam_pose):
    """4x4: the camera's optical frame in the IMU's (R_CtoI, p_CinI), both poses in the payload."""
    Ri, Rc = cs.rpy_matrix(*imu_pose[3:]), cs.rpy_matrix(*cam_pose[3:])
    T = np.eye(4)
    T[:3, :3] = Ri.T @ Rc @ R_LINK_OPT
    T[:3, 3] = Ri.T @ (cam_pose[:3] - imu_pose[:3])
    T[np.abs(T) < 1e-12] = 0.0
    return T


def pinhole(st):
    """sim_sensors' PinholeFromHfov (src/gdn_fusion/include/gdn/sim_sensors.hpp)."""
    w, h = st["width"], st["height"]
    fx = 0.5 * w / math.tan(0.5 * math.radians(st["hfov_deg"]))
    return [fx, fx, 0.5 * (w - 1), 0.5 * (h - 1)]


def fmt_rows(T):
    return "\n".join(f"    - [{', '.join(f'{v:.9f}' for v in row)}]" for row in T)


HEAD = "%YAML:1.0\n# Written by tools/vio_config.py --write (roadmap R3.5a). Don't edit: change the tool or what it reads.\n"


def imucam_text(st, poses):
    k = pinhole(st)
    out = HEAD + ("# The OAK-D Lite's two cameras in its IMU's frame, from sim/models/gdn_payload/model.sdf;\n"
                  "# the pinhole from config/sim/sensors.yaml (oakd_stereo); no distortion in the simulation.\n\n")
    for i, (side, other) in enumerate((("left", 1), ("right", 0))):
        out += f"""cam{i}:
  T_imu_cam: # rotation from camera to IMU R_CtoI, position of camera in IMU p_CinI
{fmt_rows(T_imu_cam(poses['imu'], poses[side]))}
  cam_overlaps: [{other}]
  camera_model: pinhole
  distortion_coeffs: [0.0, 0.0, 0.0, 0.0]
  distortion_model: radtan
  intrinsics: [{', '.join(f'{v:.6f}' for v in k)}] # fu, fv, cu, cv
  resolution: [{st['width']}, {st['height']}]
  rostopic: {st[f'{side}_topic']}
"""
    return out


def imu_text(imu, model):
    rate = imu.get("rate_hz") or imu["tick_hz"] / (1.0 + imu["skip_prob"])   # a step is 1 + skip_prob ticks
    ident = "\n".join(f"    - [{', '.join('1.0' if i == j else '0.0' for j in range(3))}]" for i in range(3))
    zero = "\n".join("    - [0.0, 0.0, 0.0]" for _ in range(3))
    return HEAD + f"""# The OAK-D Lite's BMI270: its R1.6 fit ({imu['model']}, the worst axis), as the simulated IMU.

imu0:
  T_i_b:
    - [1.0, 0.0, 0.0, 0.0]
    - [0.0, 1.0, 0.0, 0.0]
    - [0.0, 0.0, 1.0, 0.0]
    - [0.0, 0.0, 0.0, 1.0]
  accelerometer_noise_density: {max(model['accel_noise_density']):.6e}  # [ m / s^2 / sqrt(Hz) ]
  accelerometer_random_walk: {model['accel_bias_rw']:.6e}    # [ m / s^3 / sqrt(Hz) ]
  gyroscope_noise_density: {max(model['gyro_noise_density']):.6e}     # [ rad / s / sqrt(Hz) ]
  gyroscope_random_walk: {model['gyro_bias_rw']:.6e}       # [ rad / s^2 / sqrt(Hz) ]
  rostopic: {imu['topic']}
  time_offset: 0.0
  update_rate: {rate:.1f}   # the tick and its skips (config/sim/sensors.yaml)
  model: "kalibr"
  Tw:
{ident}
  R_IMUtoGYRO:
{ident}
  Ta:
{ident}
  R_IMUtoACC:
{ident}
  Tg:
{zero}
"""


def estimator_text(st):
    return HEAD + f"""# OpenVINS's EuRoC settings (rpng/open_vins config/euroc_mav/estimator_config.yaml at the
# pinned commit, docker/open_vins/build.sh), except where a comment says "GDN".

verbosity: "INFO"
use_fej: true
integration: "rk4"
use_stereo: true
max_cameras: 2

# GDN: no online calibration. The simulation's cameras, mount and clocks are exact
# (tools/vio_config.py writes them from the payload); R6.4 turns these on for the real unit.
calib_cam_extrinsics: false
calib_cam_intrinsics: false
calib_cam_timeoffset: false
calib_imu_intrinsics: false
calib_imu_g_sensitivity: false

max_clones: 11
max_slam: 50
max_slam_in_update: 25
max_msckf_in_update: 40
dt_slam_delay: 1
gravity_mag: {GRAVITY}    # GDN: Gazebo's gravity

feat_rep_msckf: "GLOBAL_3D"
feat_rep_slam: "ANCHORED_MSCKF_INVERSE_DEPTH"
feat_rep_aruco: "ANCHORED_MSCKF_INVERSE_DEPTH"

# GDN: triangulation limits for flight, not a room. OpenVINS's defaults (FeatureInitializer
# Options: fi_max_dist 60 m, and fi_max_baseline 40, a feature's distance over the baseline
# of the clones that saw it) dropped every feature in the R3.5a hover-start test from 82 s,
# in a 3 m/s climb to 83 m above the pad: with the OAK-D 30 deg down, the nearest ground in
# view (the bottom edge, 59 deg down) was past 60 m. {FI_MAX_DIST:g} m is half the 1 km world;
# a ratio of {FI_MAX_BASELINE:g} keeps a feature {FI_MAX_DIST:g} m away from a 2.5 m baseline
# (under a second of cruise). fi_max_cond_number still drops the badly conditioned ones.
fi_max_dist: {FI_MAX_DIST:.1f}
fi_max_baseline: {FI_MAX_BASELINE:.1f}

# GDN: ZUPT on, so OpenVINS starts statically once it has been still (its init window),
# without waiting for a jerk (VioManagerHelper: wait_for_jerk = no ZUPT): in the hover
# the VIO scenarios hold at cruise height (R3.5a, agreed). On the pad the camera sees a
# featureless runway strip, and the start from motion (init_dyn_use) failed in the climb.
# ZUPT only at the beginning: its image test calls the vehicle still at a mean flow under
# zupt_max_disparity px a frame, which distant roofs in a slow climb also give; in flight
# that zeroed the velocity and skipped the feature updates until no features were left
# (the R3.5a hover-start test, 82 s into the route). Off for good once the vehicle moves.
try_zupt: true
zupt_chi2_multipler: 0
zupt_max_velocity: 0.1
zupt_noise_multiplier: 10
zupt_max_disparity: 0.5
zupt_only_at_beginning: true

init_window_time: 2.0
init_imu_thresh: 1.5
init_max_disparity: 10.0
init_max_features: 50
init_dyn_use: false
init_dyn_mle_opt_calib: false
init_dyn_mle_max_iter: 50
init_dyn_mle_max_time: 0.05
init_dyn_mle_max_threads: 6
init_dyn_num_pose: 6
init_dyn_min_deg: 10.0
init_dyn_inflation_ori: 10
init_dyn_inflation_vel: 100
init_dyn_inflation_bg: 10
init_dyn_inflation_ba: 100
init_dyn_min_rec_cond: 1e-12
init_dyn_bias_g: [0.0, 0.0, 0.0]
init_dyn_bias_a: [0.0, 0.0, 0.0]

record_timing_information: false
record_timing_filepath: "/tmp/traj_timing.txt"
save_total_state: false
filepath_est: "/tmp/ov_estimate.txt"
filepath_std: "/tmp/ov_estimate_std.txt"
filepath_gt: "/tmp/ov_groundtruth.txt"

use_klt: true
num_pts: 200
fast_threshold: 20
grid_x: 5
grid_y: 5
min_px_dist: 10
knn_ratio: 0.70
# GDN: {TRACK_HZ:g} Hz (EuRoC: 21), so the 11 clones span about a second: in the R3.5a
# hover-start test a slow vertical move (1.5 m/s) over roofs 100 m and more away gave the
# 11 clones at about 20 Hz too little parallax to triangulate anything; at {TRACK_HZ:g} Hz the
# first 140 s ended at 12 m instead of 26 m. The camera still runs at {st['rate_hz']:g} Hz.
track_frequency: {TRACK_HZ:.1f}
downsample_cameras: false
num_opencv_threads: 4
histogram_method: "HISTOGRAM"

use_aruco: false
num_aruco: 1024
downsize_aruco: true

up_msckf_sigma_px: 1
up_msckf_chi2_multipler: 1
up_slam_sigma_px: 1
up_slam_chi2_multipler: 1
up_aruco_sigma_px: 1
up_aruco_chi2_multipler: 1

use_mask: false

relative_config_imu: "kalibr_imu_chain.yaml"
relative_config_imucam: "kalibr_imucam_chain.yaml"
"""


def texts():
    st, imu, model, poses = sim_defs()
    return {"estimator_config.yaml": estimator_text(st), "kalibr_imu_chain.yaml": imu_text(imu, model),
            "kalibr_imucam_chain.yaml": imucam_text(st, poses)}


def selfcheck():
    ok = True

    def ck(c, what):
        nonlocal ok
        print(("PASS  " if c else "FAIL  ") + what)
        ok &= bool(c)
    st, imu, model, poses = sim_defs()
    Tl, Tr = T_imu_cam(poses["imu"], poses["left"]), T_imu_cam(poses["imu"], poses["right"])
    ck(np.allclose(Tl[:3, :3] @ Tl[:3, :3].T, np.eye(3)) and abs(np.linalg.det(Tl[:3, :3]) - 1) < 1e-9,
       "T_imu_cam's rotation is a rotation")
    # The OAK-D Lite's IMU and cameras point the same way, so each camera's optical axis is
    # the IMU's x, its image x the IMU's -y, its image y the IMU's -z.
    ck(np.allclose(Tl[:3, :3], R_LINK_OPT), "the cameras' optical frame in the IMU: z along x, x along -y, y along -z")
    base = Tl[:3, 3] - Tr[:3, 3]
    ck(abs(np.linalg.norm(base) - st["baseline_m"]) < 1e-9 and base[1] > 0,
       f"the left camera {np.linalg.norm(base) * 100:.2f} cm to the IMU's +y of the right (baseline {st['baseline_m']} m)")
    # A point 10 m ahead of the IMU along its x is at the image centre of both cameras,
    # with the stereo disparity f b / z.
    k = pinhole(st)
    us = []
    for T in (Tl, Tr):
        pc = T[:3, :3].T @ (np.array([10.0, 0.0, 0.0]) - T[:3, 3])
        us.append(k[0] * pc[0] / pc[2] + k[2])
    ck(abs((us[0] - us[1]) - k[0] * st["baseline_m"] / 10.0) < 1e-6 and abs(k[1] - k[0]) < 1e-12
       and abs(k[2] - 319.5) < 1e-9, f"10 m ahead: disparity {us[0] - us[1]:.3f} px = f b / z "
       f"(f {k[0]:.2f} px, the 73 degree HFOV)")
    ck(abs(k[0] - 432.46) < 0.01, "the focal length TEST-036 measured in camera_info (432.46)")
    t = texts()
    for name, s in t.items():
        ck(s.startswith("%YAML:1.0\n"), f"{name}: OpenCV's YAML header first")
    rate = float(re.search(r"update_rate: ([0-9.]+)", t["kalibr_imu_chain.yaml"]).group(1))
    ck(230 < rate < 245, f"IMU rate {rate} Hz (TEST-035 measured 239.2 to 239.3)")
    print("vio_config selfcheck: " + ("PASSED" if ok else "FAILED"))
    return 0 if ok else 1


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--write", action="store_true")
    ap.add_argument("--check", action="store_true")
    ap.add_argument("--selfcheck", action="store_true")
    a = ap.parse_args()
    if a.selfcheck:
        return selfcheck()
    t = texts()
    if a.write:
        OUT.mkdir(parents=True, exist_ok=True)
        for name, s in t.items():
            (OUT / name).write_text(s)
        print(f"vio_config: wrote {', '.join(t)} to {OUT.relative_to(ROOT)}")
    if a.check:
        bad = [n for n, s in t.items() if not (OUT / n).exists() or (OUT / n).read_text() != s]
        print("vio_config: " + (f"{OUT.relative_to(ROOT)} matches" if not bad else
                                f"{', '.join(bad)} differ: python3 tools/vio_config.py --write"))
        return 1 if bad else 0
    if not (a.write or a.check):
        ap.error("--write, --check or --selfcheck")
    return 0


if __name__ == "__main__":
    sys.exit(main())
