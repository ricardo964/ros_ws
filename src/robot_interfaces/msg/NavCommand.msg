# Set-point for navigation_node. It must be refreshed at least every cmd_timeout_ms (500 ms)
# while navigation is RUNNING, or navigation goes to WAIT (CMD_TIMEOUT).
uint8 MODE_STOP=0
uint8 MODE_HOLD_HEADING=1    # drive forward while holding target_yaw_rad
uint8 MODE_TURN_IN_PLACE=2   # rotate in place to target_yaw_rad
uint8 mode
float64 target_yaw_rad       # absolute, in the mission frame (0 = yaw when the mission started)
float64 forward_speed        # [-1, 1] normalized (only used by MODE_HOLD_HEADING)
