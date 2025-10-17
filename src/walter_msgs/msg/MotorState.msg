# MotorState
# Motor Name: (Should match Topic name for the motor)
string name

# State Data:
float64 position_estimate
float64 velocity_estimate
float64 torque_target
float64 torque_estimate
float64 current_setpoint
float64 current_measured

# ODrive State Info:
uint32 active_errors
uint8 axis_state
uint8 procedure_result
bool trajectory_done_flag