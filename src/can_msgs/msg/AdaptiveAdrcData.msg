# Diagnostic data for the adaptive creep ADRC controller.
builtin_interfaces/Time stamp

float64 time
bool adaptive_enabled
bool target_hold

# Adaptive reference generator (angles in rad, position in m, speed in m/s).
float64 theta_fixed
float64 theta_raw
float64 theta_limited
float64 theta_command
float64 theta_command_dot
float64 theta_command_dot_dot
float64 position
float64 position_reference
float64 position_error
float64 speed_reference
float64 speed_measurement
float64 speed_error
float64 pi_integral
float64 theta_pi_offset

# ADRC signals (ESO states use rad-based values; control input is force in N).
float64 theta_measurement
float64 theta_error
float64 eso_z1
float64 eso_z2
float64 eso_z3
float64 control_input
float64 filtered_control_output
float64 tracking_error
