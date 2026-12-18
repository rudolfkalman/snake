# Entries match snake_controller joint order. Angles are radians; wheel speeds are rad/s.
# steer_rad: steer_base, steer1, steer2, steer3, steer4
# lift_rad: lift_base, lift1, lift2, lift3, lift4
# wheel_rad_s: wheel_left_base, wheel_right_base, wheel_left1, wheel_right1,
#              wheel_left2, wheel_right2, wheel_left3, wheel_right3,
#              wheel_left4, wheel_right4, wheel_left_end, wheel_right_end
float64[5] steer_rad
float64[5] lift_rad
float64[12] wheel_rad_s
# True only while a Joy message with the required axes/buttons is fresh.
bool joy_fresh
