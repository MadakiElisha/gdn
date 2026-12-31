# R3.3b: GDN's odometry health (gdn/odom_health.hpp), published by eskf_node after each
# lidar scan (R3.5b: or VIO status) while its health is on. R3.6b: with two odometries the
# fields above are the first's (the LIO's), slam_features the second's (the VIO's). A LIO supervisor
# (tools/lio_supervisor.py) restarts the LIO when restart_requests goes up; a count, so a
# lost message loses nothing.
builtin_interfaces/Time stamp   # the scan's (or VIO status's) stamp
bool odom_in                    # GDN is using the odometry
string why                      # why it's out ("in" when in)
float64 info                    # the last scan's weakest direction (planes' worth)
float64 disagree_mps            # the last IMU agreement number, m/s (NaN: not judged)
uint32 restart_requests         # LIO restarts asked for so far
int32 slam_features             # R3.5b: the last VIO status's SLAM features (-1: no VIO)
bool second_in                  # R3.6b: with two odometries, the second's (the VIO beside the LIO) in
float64 cross_mps               # R3.6b: the LIO-VIO cross-check's last disagreement, m/s (NaN: none)
