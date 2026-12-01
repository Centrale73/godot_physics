class_name CarParameters
extends Resource

# Adapted from Dechode/Godot-Advanced-Vehicle (MIT License)

@export var max_steer: float = 0.38
@export var ackermann: float = 0.15
@export var front_brake_bias: float = 0.62
@export var steer_speed: float = 4.8
@export var max_brake_force: float = 34000.0
@export var max_handbrake_torque: float = 3800.0
@export var brake_effective_radius: float = 0.25

@export var fuel_tank_size: float = 45.0
@export var fuel_percentage: float = 100.0

######### Engine variables #########
@export var max_torque: float = 285.0
@export var max_engine_rpm: float = 8000.0
@export var rpm_idle: float = 950.0
@export var torque_curve: Curve
@export var throttle_model: Curve
@export var engine_brake: float = 95.0
@export var engine_moment: float = 0.18
@export var engine_bsfc: float = 0.30
@export var engine_sound: AudioStream
@export var clutch_friction: float = 420.0

######### Drivetrain variables #########
@export var drivetrain_params: DriveTrainParameters

######### Aero #########
@export var cd: float = 0.32
@export var downforce_cl: float = 0.55
@export var air_density: float = 1.225
@export var frontal_area: float = 1.90

@export var wheel_params_fl: WheelSuspensionParameters
@export var wheel_params_fr: WheelSuspensionParameters
@export var wheel_params_bl: WheelSuspensionParameters
@export var wheel_params_br: WheelSuspensionParameters
