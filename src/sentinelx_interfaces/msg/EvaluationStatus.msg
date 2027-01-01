# Simulator truth comparison, in metres. Negative means not measured. Never an input to autonomy.
string run_id
uint32 samples
float32 localization_rmse
float32 localization_max
float32 odometry_rmse
float32 odometry_final
int32 contacts
float32 realtime_factor
# One entry per touch: body, simulation time, robot speed just before it, and the command in force.
string touches_json
