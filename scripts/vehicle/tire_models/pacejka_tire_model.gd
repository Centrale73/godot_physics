class_name PacejkaTireModel
extends BaseTireModel

# Adapted from Dechode/Godot-Advanced-Vehicle (MIT License)

@export var pacejka_b: float = 10.0
@export var pacejka_c_lat: float = 1.35
@export var pacejka_c_long: float = 1.65
@export var pacejka_d: float = 1.0
@export var pacejka_e: float = 0.0


func pacejka(slip: float, b_val: float, c_val: float, d_val: float, e_val: float, normal_load: float) -> float:
	return normal_load * d_val * sin(c_val * atan(b_val * slip - e_val * (b_val * slip - atan(b_val * slip))))


func update_tire_forces(slip: Vector2, normal_load: float, surface_mu: float = 1.0) -> Vector3:
	if normal_load <= 0.0:
		return Vector3.ZERO

	var temp_mu := sample_temp_mu()
	var wear_mu := sample_wear_mu()
	load_sensitivity = update_load_sensitivity(normal_load)
	var mu := surface_mu * load_sensitivity * wear_mu * temp_mu

	var peak_sa := maxf(pacejka_b / 20.0 * 0.5, 0.05)
	var peak_sr := maxf(peak_sa * 0.7, 0.04)

	var normalised_sr := slip.y / peak_sr
	var normalised_sa := slip.x / peak_sa
	var resultant_slip := sqrt(normalised_sr * normalised_sr + normalised_sa * normalised_sa)

	var sr_modified := resultant_slip * peak_sr
	var sa_modified := resultant_slip * peak_sa

	var force_vec := Vector3.ZERO
	force_vec.x = pacejka(absf(sa_modified), pacejka_b, pacejka_c_lat, pacejka_d, pacejka_e, normal_load) * signf(slip.x)
	force_vec.y = pacejka(absf(sr_modified), pacejka_b, pacejka_c_long, pacejka_d, pacejka_e, normal_load) * signf(slip.y)
	force_vec.z = pacejka(slip.x, pacejka_b, 2.0, 0.1 * pacejka_e, -20.0, normal_load)

	force_vec *= mu

	if resultant_slip > 0.00001:
		force_vec.x *= absf(normalised_sa / resultant_slip)
		force_vec.y *= absf(normalised_sr / resultant_slip)

	return force_vec
