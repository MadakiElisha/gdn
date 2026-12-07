#!/bin/bash
# TEST-048's checks of FAST-LIO2's inputs and outputs, into checks/*.txt. In the dev image
# (rosbag2): tools/docker_dev.sh run -- docs/test_reports/test048_data/checks/run.sh ZURICH_RUN EMMENTAL_RUN
cd "$(dirname "$0")/../../../.."
C=docs/test_reports/test048_data/checks
z=$1; e=$2
for r in "$z" "$e"; do
  n=$(basename $(dirname $r))
  python3 tools/check_sim_sensors.py --run $r 2>&1 | grep -E "mid360s_(imu|lidar)|real-time factor" > $C/sensors_$n.txt
  python3 $C/imu_vs_truth.py $r 30 60 > $C/imu_$n.txt 2>&1
done
python3 $C/scan_consistency.py $z 27 50 > $C/scans_x500_zurich_c10.txt 2>&1
python3 $C/scan_consistency.py $e 30 60 > $C/scans_x500_emmental_follow15.txt 2>&1
python3 $C/attitude.py $e/lio > $C/attitude_x500_emmental_follow15.txt
python3 $C/steps.py $e/lio 100 110 > $C/steps_x500_emmental_follow15.txt
python3 $C/fit_rotation.py $e/lio 60 120 200 > $C/fit_x500_emmental_follow15.txt
