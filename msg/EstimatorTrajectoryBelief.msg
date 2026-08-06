# EKF belief used to initialize fixed-wing trajectory uncertainty propagation.
# The mean and covariance are sampled at the same delayed fusion horizon.

uint64 timestamp                 # publication time since system start [us]
uint64 timestamp_sample          # EKF fusion-horizon sample time [us]

float32[4] attitude_q            # body FRD to earth NED quaternion, wxyz
float32[3] velocity              # NED velocity at fusion horizon [m/s]
float32[3] position              # local NED position at fusion horizon [m]

# Upper triangle of the symmetric 9x9 EKF error-state covariance, row-major.
# State order: attitude error [3], NED velocity [3], NED position [3].
# Packed order: (0,0),(0,1),...,(0,8),(1,1),...,(8,8).
float32[45] covariance_upper_triangle

bool valid                       # all mean and covariance entries are finite
