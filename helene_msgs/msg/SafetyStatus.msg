# Heartbeat and verdict of the force sensor monitor (F0: definition only, nothing publishes it yet).
# A consumer must treat a missing or old message exactly like state == STATE_TRIP.

uint8 STATE_OK=0
uint8 STATE_WARN=1
uint8 STATE_TRIP=2

# Detector bits (same positions as controller_helene/force_monitor.hpp, namespace detector)
uint32 D1_WATCHDOG=1
uint32 D2_FROZEN_VECTOR=2
uint32 D2_FROZEN_AXIS=4
uint32 D3_TARE_QUALITY=8
uint32 D3_FREE_AIR_BAND=16
uint32 D3_TARE_AGE=32
uint32 D4_NON_FINITE=64
uint32 D4_TORQUE=128
uint32 D4_FRAME=256
uint32 D4_SPIKE=512
uint32 D4_STAMP=1024
uint32 D5_RAW_WRENCH=2048
uint32 D5_SCALE_PARAM=4096
uint32 D6_PROGRESS=8192

# Time of publication by the monitor, from the monitor's own clock
builtin_interfaces/Time stamp
# Incremented on every message, wraps; a repeated value means the publisher is stuck
uint32 seq
uint8 state
# Detectors raised (trip and warning bits together)
uint32 detector_mask
# Cause of the first trip (or the latest warning), empty when OK
string reason
