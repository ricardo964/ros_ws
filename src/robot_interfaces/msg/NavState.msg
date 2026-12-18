# Published by navigation_node at state_rate_hz and on every state transition.
uint8 STATE_WAIT=0
uint8 STATE_RUNNING=1
std_msgs/Header header       # stamp = when this state was computed (lets the mission match yaw to images)
uint8 state
float64 yaw_rad              # mission frame, (-pi, pi]
float64 yaw_rate             # rad/s, bias-corrected gyro z
float64 heading_error_rad    # wrap(target - yaw) of the active command (0 if none)
bool    turn_done            # MODE_TURN_IN_PLACE settled at its target
float64 front_range_m        # median front ultrasonic distance, NaN if there is no valid reading
bool    obstacle_stop        # true while the obstacle stop is active
bool    ready                # every WAIT -> RUNNING precondition holds (calibrated, sensors healthy, no obstacle, no e-stop)
string  wait_reason          # "IDLE" | "OBSTACLE" | "ESTOP" | "IMU_TIMEOUT" | "US_TIMEOUT" | "CMD_TIMEOUT" | "MOTOR_FAULT" | "MISSION_HALT"
