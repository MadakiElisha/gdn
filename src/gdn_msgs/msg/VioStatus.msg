# R3.5b: one VIO update's status, from tools/vio_bridge.py (OpenVINS's SLAM and MSCKF
# features at that update), sent just before that update's pose on /gdn/odom_meas.
# eskf_node logs it as an input: what GDN's odometry health judges a VIO by
# (gdn/odom_health.hpp), and gdn_replay replays it.
builtin_interfaces/Time stamp   # the update's pose's stamp (the odometry's clock)
uint32 slam_features            # SLAM features in the VIO's state
uint32 msckf_features           # MSCKF features the update used
