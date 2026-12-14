# R3.3b: GDN's odometry health (gdn/odom_health.hpp), published by eskf_node after each
# lidar scan while its health is on. A LIO supervisor (tools/lio_supervisor.py) restarts
# the LIO when restart_requests goes up; a count, so a lost message loses nothing.
builtin_interfaces/Time stamp   # the scan's stamp
bool odom_in                    # GDN is using the odometry
string why                      # why it's out ("in" when in)
float64 info                    # the last scan's weakest direction (planes' worth)
float64 disagree_mps            # the last IMU agreement number, m/s (NaN: not judged)
uint32 restart_requests         # LIO restarts asked for so far
