# ~status of lidarLocalization: how far map -> odom can be trusted. Consumers
# must treat a message older than about 1 s as LOST.

uint8 INITIALIZING=0  # no confirmed pose yet, map -> odom is only the initial guess
uint8 TRACKING=1      # scans match the map
uint8 DEGRADED=2      # poor match or too little structure, odometry carries the pose
uint8 LOST=3          # the pose must not be used for driving

Header header                 # stamp of the last evaluated scan, frame of the map
uint8 state
string state_name
string message                # reason for the state
bool usable                   # driving autonomously is acceptable
float32 inlier_ratio          # 0..1, scan points above the ground that lie on the map
float32 rms                   # m, distance of those points to the map surface
bool degenerate               # at least one direction could not be observed
float32 blind_distance        # m driven since the last accepted match
float32 compute_ms
geometry_msgs/Pose2D map_to_odom  # as broadcast on /tf
float32 map_to_odom_z
