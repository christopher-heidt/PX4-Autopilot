# Active fault set of the `fault_injection` module (and acknowledgement of the last command).
#
# Neutral values (no fault): effectiveness/capability = 1, time constants/dead time = 0,
# gyro bias = 0, gps_mode = GPS_MODE_OFF, battery_leak_resistance_ohm = 0.
# Hooks in the mixer, gyro driver, GPS selection and battery library read this topic.

uint64 timestamp                         # time since system start (microseconds)

bool enabled                             # SYS_FAILURE_EN

uint8 NUM_MOTORS = 8

# Motors (index 0 = Motor1)
float32[8] motor_loe                     # remaining thrust effectiveness [-]
float32[8] motor_speed_loss              # rotor-speed effectiveness [-]
float32[8] motor_speed_limit             # max rotor-speed capability [-]
float32[8] motor_lag_tau_up_s            # total response-lag time constant, rising [s] (0 = off)
float32[8] motor_lag_tau_down_s          # total response-lag time constant, falling [s] (0 = off)
float32[8] motor_dead_time_s             # pure dead time [s] (0 = off)
uint8 motor_active_mask                  # bit i set if any fault is active on motor i

# IMU
uint8 imu_instance                       # sensor_gyro instance with active bias, 255 = none
float32[3] gyro_bias                     # [rad/s], body frame FRD

# GPS
uint8 GPS_MODE_OFF = 0
uint8 GPS_MODE_STUCK = 1
uint8 GPS_MODE_SPOOFING = 2
uint8 gps_mode
uint8 gps_instance                       # sensor_gps instance, 255 = all
float32[3] gps_spoof_velocity_ned        # [m/s]

# Battery
uint8 battery_index                      # battery index (BATn), 255 = all
float32 battery_leak_resistance_ohm      # [Ohm], 0 = off

# Automatic clear time per unit (index = FaultInjectionCommand.UNIT_*), 0 = no timeout
uint64[5] clear_time

# Acknowledgement of the last received command
uint8 RESULT_ACCEPTED = 0
uint8 RESULT_REJECTED_DISABLED = 1       # SYS_FAILURE_EN = 0
uint8 RESULT_REJECTED_RANGE = 2          # value outside model validity or FI_* safety limits
uint8 RESULT_REJECTED_DISARMED = 3       # fault requires an armed vehicle (FI_ALLOW_DISARM = 0)
uint8 RESULT_UNSUPPORTED = 4             # unknown unit/type/instance combination
uint8 RESULT_REJECTED_LOCKED = 5         # safety concept: locked after a trigger until disarm (FI_SAF_LOCK)
uint16 last_sequence
uint8 last_result
uint32 command_count                     # number of processed commands

# Safety concept (FI_SAF_*, FI_ABT_*, see lib/fault_injection/SafetyMonitor.hpp)
uint8 SAFETY_PHASE_IDLE = 0              # no trigger since arming
uint8 SAFETY_PHASE_RECOVERING = 1        # faults cleared, waiting until the vehicle is calm
uint8 SAFETY_PHASE_CALM = 2              # vehicle calm, pilot has control
uint8 safety_phase
bool safety_locked                       # new faults rejected until disarm
uint16 safety_triggers                   # trigger bits of the last reaction (SafetyMonitor.hpp, TRIGGER_*)

uint8 ABORT_NONE = 0
                                         # 1 = former tilt kill (FI_ABT_TILT), removed
uint8 ABORT_EMERGENCY_STOP = 2           # placeholder
uint8 ABORT_GEOFENCE = 3                 # placeholder
uint8 safety_abort                       # last abort since arming
