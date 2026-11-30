# /safety_state, 10 Hz: faults and rejected commands. Everything here comes from the robot's own sensors (module 11 estimate).
builtin_interfaces/Time stamp   # simulated time
bool ok                         # false while a fault is active or latched
string fault                    # '' when ok
float64 tilt_est_deg            # attitude estimate, degrees from upright
float64 height_est              # m, leg odometry base height
uint32 cmd_vel_rejected         # /cmd_vel messages refused because locomotion did not own the actuators
uint32 joint_commands_rejected  # /joint_commands refused (not manual, or malformed)
uint32 goals_rejected           # /execute_skill and drive_on_heading goals refused
bool cmd_vel_stale              # locomotion watchdog: no /cmd_vel for cmd_timeout, target is zero
bool joint_commands_stale       # manual watchdog: no /joint_commands for manual_timeout, joints held
