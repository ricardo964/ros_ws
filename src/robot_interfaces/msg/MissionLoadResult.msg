# mission_node's answer to a MissionSource (topic mission/load_result).
uint32   request_id        # the MissionSource.request_id it answers
string   name
bool     ok                # true: compiled and loaded, the mission is READY (send 'start')
int32    instruction_count # instructions after unrolling 'repeat', 0 if not ok
string[] errors            # compile errors (line:column: message) or why it was not loaded
