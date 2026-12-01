class_name BaseTireModel
extends Resource

# Adapted from Dechode/Godot-Advanced-Vehicle (MIT License)

const TIRE_WEAR_CURVE: Curve = preload("res://resources/curves/tire_wear_curve.tres")
const TIRE_TEMP_MU_TEMPLATE: Curve = preload("res://resources/curves/temp_mu.tres")

@export var tire_radius: float = 0.31
@export var tire_width: float = 0.22
@export var tire_rated_load: float = 5500.0
@export var load_sens0: float = 1.65
@export var load_sens1: float = 0.92
@export var max_tire_temp: float = 150.0
@export var opt_tire_temp: float = 90.0
@export var heating_multiplier: float = 0.0015
@export var cooling_multiplier: float = -0.25

var tire_wear: float = 0.0
var load_sensitivity: float = 1.0
var tire_temp: float = 65.0
var _temp_mu_curve: Curve


func _ensure_curves() -> void:
	if _temp_mu_curve == null:
		_temp_mu_curve = TIRE_TEMP_MU_TEMPLATE.duplicate() as Curve
		if _temp_mu_curve.point_count > 1 and max_tire_temp > 0.0:
			_temp_mu_curve.set_point_offset(1, clampf(opt_tire_temp / max_tire_temp, 0.05, 0.95))


func sample_temp_mu() -> float:
	_ensure_curves()
	return _temp_mu_curve.sample_baked(clampf(tire_temp / maxf(max_tire_temp, 1.0), 0.0, 1.0))


func sample_wear_mu() -> float:
	return TIRE_WEAR_CURVE.sample_baked(clampf(tire_wear, 0.0, 1.0))


func update_tire_forces(_slip: Vector2, _normal_load: float, _surface_mu: float = 1.0) -> Vector3:
	return Vector3.ZERO


func update_tire_wear(delta: float, slip: Vector2, normal_load: float, mu: float) -> float:
	tire_wear += slip.length() * mu * delta * normal_load / 7000000.0
	tire_wear = clampf(tire_wear, 0.0, 1.0)
	return tire_wear


func update_load_sensitivity(normal_load: float) -> float:
	var load_factor := normal_load / maxf(tire_rated_load, 1.0)
	load_sensitivity = clampf(lerpf(load_sens0, load_sens1, load_factor), 0.25, load_sens0)
	return load_sensitivity


func update_tire_temp(slip: Vector2, normal_load: float, speed: float, mu: float, ambient_temp: float, delta: float) -> float:
	var delta_temp := 0.0
	if absf(speed) > 1.0:
		delta_temp += slip.length() * normal_load * mu * heating_multiplier * delta
	var cooling := cooling_multiplier * (tire_temp / maxf(ambient_temp, 1.0))
	delta_temp += cooling * delta
	var max_delta_temp_per_frame := 0.1
	delta_temp = clampf(delta_temp, -max_delta_temp_per_frame, max_delta_temp_per_frame)
	tire_temp = clampf(tire_temp + delta_temp, ambient_temp, max_tire_temp)
	return tire_temp
