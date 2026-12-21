# One object the tracker believes in (asv_world_model, D-011, C-006). Frame: odom (Q-013).
# v1 contract (T-008).
uint32 id
string label                  # most likely class (registry of classes: models/README.md)
float32 label_probability
string[] class_names          # full class belief, parallel arrays
float32[] class_probabilities
geometry_msgs/Point position  # odom [m]
float64[4] position_covariance  # 2x2 xy, row-major
geometry_msgs/Vector3 velocity  # odom [m/s] (IMM)
float32 existence             # P(exists), visibility-aware
string colour                 # light / indicator state: red | green | blue | off | unknown (F-16)
float32 colour_probability
uint32 observations
builtin_interfaces/Time last_seen
diagnostic_msgs/KeyValue[] attributes   # digit, height_m, sources ("camera,lidar")
