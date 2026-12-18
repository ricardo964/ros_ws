# Published by mission_node at its tick rate.
std_msgs/Header header
string  state                # IDLE | READY | STARTING | RUNNING | PAUSED | BLOCKED | DONE | FAULT | ESTOP
string  substate             # SEARCH | ALIGN | APPROACH | ARRIVED | TURN | WAIT | "" (when not running a move/turn/wait)
string  blocked_reason       # navigation wait_reason that blocked the mission, "" otherwise
int32   instruction_index    # program counter in the compiled (unrolled) program, -1 if none
int32   instruction_count
int32   source_line          # line of the instruction in the .aru file, 0 if none
string  instruction          # human-readable instruction, e.g. "move INICIO forward stop 0.60 then turn +90"
string  target_landmark
float64 camera_distance_m    # last camera distance to the target landmark, NaN if unknown
float64 ultrasonic_distance_m  # front_range_m from navigation, NaN if unknown
string  mission_file
string[] errors              # compile errors (with line:column) or the fault reason
