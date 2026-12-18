# A whole .aru mission sent to mission_node as text (topic mission/source).
# mission_node compiles it and answers on mission/load_result with the same request_id.
uint32 request_id   # chosen by the sender, echoed in MissionLoadResult
string name         # label for logs and MissionStatus.mission_file (e.g. the file name)
string source       # the .aru program text
