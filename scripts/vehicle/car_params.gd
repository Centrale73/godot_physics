class_name CarParameters
extends Resource

# Adapted from Dechode/Godot-Advanced-Vehicle (MIT License)

@export var max_steer: float = 0.36
@export var ackermann: float = 0.14
@export var front_brake_bias: float = 0.64
@export var steer_speed: float = 5.5
@export var max_brake_force: float = 32000.0
@export var max_handbrake_torque: float = 3400.0
@export var brake_effective_radius: float = 0.25

######### Stability & Keyboard Assists (toggle with T) #########
@export var assists_enabled: bool = true
@export var countersteer_assist: float = 0.58
@export var yaw_stability_damping: float = 0.28
@export var tc_slip_threshold: float = 0.24

@export var fuel_tank_size: float = 45.0
@export var fuel_percentage: float = 80.0

######### Engine variables #########
@export var max_torque: float = 255.0
@export var max_engine_rpm: float = 8000.0
@export var rpm_idle: float = 950.0
@export var torque_curve: Curve
@export var throttle_model: Curve
@export var engine_brake: float = 85.0
@export var engine_moment: float = 0.20
@export var engine_bsfc: float = 0.30
@export var engine_sound: AudioStream
@export var clutch_friction: float = 420.0

######### Drivetrain variables #########
@export var drivetrain_params: DriveTrainParameters

######### Aero #########
@export var cd: float = 0.32
@export var downforce_cl: float = 0.70
@export var air_density: float = 1.225
@export var frontal_area: float = 1.90

@export var wheel_params_fl: WheelSuspensionParameters
@export var wheel_params_fr: WheelSuspensionParameters
@export var wheel_params_bl: WheelSuspensionParameters
@export var wheel_params_br: WheelSuspensionParameters
