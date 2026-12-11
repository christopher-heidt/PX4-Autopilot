# Motor fault chain debug data (fault_injection, CONFIG_FAULT_INJECTION_MOTOR_DEBUG).
# One sample per actuator_motors update of the output driver, index = Motor1 ... Motor8.
# Published by every output driver with motor outputs (multi-instance).
#
# Signal path (each stage passes its input through unchanged if its fault is
# inactive or compiled out; NaN = motor stopped / unused):
#   thrust_cmd -> rotor_speed_cmd -> rotor_speed_loss -> rotor_speed_limit
#   -> rotor_speed_dead_time -> rotor_speed_lag -> thrust_faulted -> output
#   -> (ESC / motor) -> rotor_speed_measured
# Thrust is normalized [0, 1] (actuator_motors), rotor speed is w / w_max = sqrt(thrust).

uint64 timestamp                  # time since system start (microseconds)
uint64 timestamp_sample           # actuator_motors.timestamp the values belong to

uint8 NUM_MOTORS = 8

# compiled_faults: stages compiled into this firmware (bitmask)
uint8 FAULT_ROTOR_SPEED_LOSS = 1
uint8 FAULT_ROTOR_SPEED_LIMIT = 2
uint8 FAULT_DEAD_TIME = 4
uint8 FAULT_RESPONSE_LAG = 8
uint8 FAULT_LOE = 16
uint8 compiled_faults

uint8 active_mask                 # motors with an active fault in this sample (bit i = motor i)

float32[8] thrust_cmd             # controller / allocator output (actuator_motors.control)
float32[8] rotor_speed_cmd        # sqrt(thrust_cmd)
float32[8] rotor_speed_loss       # after rotor-speed loss
float32[8] rotor_speed_limit      # after rotor-speed limit
float32[8] rotor_speed_dead_time  # after dead time
float32[8] rotor_speed_lag        # after response lag = rotor speed applied by the chain
float32[8] thrust_faulted         # after LoE = thrust passed to the PX4 thrust curve
float32[8] output                 # after thrust curve (THR_MDL_FAC), [-1, 1], scaled to PWM / DShot by the driver

float32[8] rotor_speed_measured   # esc_status.esc[].esc_rpm of this motor (hardware: RPM, SITL gz: rad/s), NaN if unavailable
uint64 esc_timestamp              # esc_status.timestamp of the measured rotor speed (0 = none)
