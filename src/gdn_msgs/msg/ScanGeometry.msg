# R3.3: one lidar scan's geometry (gdn/scan_geometry.hpp), measured by eskf_node from the
# lidar its odometry comes from and logged as an input: what GDN's odometry health judges
# the geometry by. gdn_replay replays it (or measures it from a bag: --lidar-bag).
builtin_interfaces/Time stamp   # the scan's own stamp
uint32 points                   # returns farther than 0.5 m
uint32 planes                   # planar 2 m cubes
float64[3] info                 # eigenvalues of sum n n' over their normals, ascending (planes' worth)
