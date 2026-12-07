# Fault injection command (flight-test fault emulation).
#
# Published by the `fault_injection` NSH command (and later by ROS 2 via uXRCE-DDS).
# Consumed and validated by the `fault_injection` module, which publishes the
# resulting active fault set as FaultInjectionState.
# The physical fault models follow the ADP Gazebo fault-injection plugins
# (adp_anomaly_integration).

uint64 timestamp                         # time since system start (microseconds)

uint8 UNIT_ALL = 0                       # only valid with TYPE_CLEAR
uint8 UNIT_MOTOR = 1
uint8 UNIT_IMU = 2
uint8 UNIT_GPS = 3
uint8 UNIT_BATTERY = 4
uint8 UNIT_COUNT = 5

uint8 TYPE_CLEAR = 0                     # clear all faults of `unit` (instance ignored)
uint8 TYPE_MOTOR_LOE = 1                 # value[0]: remaining thrust effectiveness e [-]
uint8 TYPE_MOTOR_ROTOR_SPEED_LOSS = 2    # value[0]: rotor-speed effectiveness s [-]
uint8 TYPE_MOTOR_ROTOR_SPEED_LIMIT = 3   # value[0]: max rotor-speed capability c (fraction of w_max) [-]
uint8 TYPE_MOTOR_DELAY = 4               # value[0]: total time constant tau_up [s] (0 = clear), value[1]: tau_down [s] (0 = tau_up)
uint8 TYPE_MOTOR_DEAD_TIME = 5           # value[0]: dead time [s] (0 = clear)
uint8 TYPE_IMU_GYRO_BIAS = 10            # value[0..2]: gyro bias x, y, z [rad/s], body frame FRD (all 0 = clear)
uint8 TYPE_GPS_STUCK = 20                # no values
uint8 TYPE_GPS_SPOOFING = 21             # value[0..2]: synthetic velocity north, east, down [m/s]
uint8 TYPE_BATTERY_LEAK = 30             # value[0]: leak resistance [Ohm]

uint8 INSTANCE_ALL = 255

uint8 unit                               # UNIT_*
uint8 type                               # TYPE_*
uint8 instance                           # motor index (0 = Motor1), IMU/GPS uORB instance, battery index; INSTANCE_ALL = all
float32[3] value                         # type-specific values, see TYPE_*
float32 duration_s                       # fault duration [s], 0 = until cleared (limited by FI_DUR_MAX)
uint16 sequence                          # echoed in FaultInjectionState.last_sequence

uint8 ORB_QUEUE_LENGTH = 4
