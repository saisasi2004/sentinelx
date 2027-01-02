# How well wheels and gyro agree. From the robot's own sensors, not from simulator truth.
# False while the gyro is silent or switched off. The heading then comes from the wheels.
bool gyro
# Gyro offset in rad/s, learned while the robot stands.
float32 bias
# Turn within the last second or so that only one of the two saw, in rad.
float32 difference
# Heading that the wheels alone would show, minus the fused heading, in rad.
float32 wheel_offset
# How often the two clearly disagreed since the start: a slipping wheel, or a push.
uint32 disagreements
