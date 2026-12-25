# Atomic acoustic observation, relative to the microphone/head frame.
std_msgs/Header header
bool connected
bool mute_known
bool muted
bool vad
bool valid
float32 raw_azimuth_deg
# REP-103: zero forward, positive left; NaN when invalid.
float32 azimuth_rad
