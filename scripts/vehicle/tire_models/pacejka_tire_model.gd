class_name PacejkaTireModel
extends BaseTireModel

# Adapted from Dechode/Godot-Advanced-Vehicle (MIT License)
# Fixed high-slip Pacejka sign inversion (C <= 1.40, E <= -0.25) and capped longitudinal
# friction-circle lateral penalty so rear wheelspin never wipes out lateral stability.

@export var pacejka_b: float = 9.5
@export var pacejka_c_lat: float = 1.32
@export var pacejka_c_long: float = 1.36
@export var pacejka_d: float = 1.12
@export var pacejka_e: float = -0.35


func pacejka(slip: float, b_val: float, c_val: float, d_val: float, e_val: float, normal_load: float) -> float:
	var bx := b_val * slip
	var arg := bx - e_val * (bx - atan(bx))
	return normal_load * d_val * sin(c_val * atan(arg))


func update_tire_forces(slip: Vector2, normal_load: float, surface_mu: float = 1.0) -> Vector3:
	if normal_load <= 0.0:
		return Vector3.ZERO

	var temp_mu := sample_temp_mu()
	var wear_mu := sample_wear_mu()
	load_sensitivity = update_load_sensitivity(normal_load)
	var mu := surface_mu * load_sensitivity * wear_mu * temp_mu

	var peak_sa := maxf(pacejka_b / 20.0 * 0.5, 0.08)
	var peak_sr := maxf(peak_sa * 0.75, 0.06)

	var norm_sa := slip.x / peak_sa
	var norm_sr := slip.y / peak_sr

	# Pure lateral & pure longitudinal magic formula evaluations
	var f_lat_pure := pacejka(absf(slip.x), pacejka_b, pacejka_c_lat, pacejka_d, pacejka_e, normal_load) * signf(slip.x) * mu
	var f_long_pure := pacejka(absf(slip.y), pacejka_b, pacejka_c_long, pacejka_d, pacejka_e, normal_load) * signf(slip.y) * mu

	# Combined-slip friction ellipse with bounded longitudinal coupling so power oversteer is progressive, never snap-spin
	var sr_coupled := clampf(norm_sr, -0.85, 0.85)
	var sa_coupled := clampf(norm_sa, -1.20, 1.20)

	var lat_comb_denom := sqrt(1.0 + 0.42 * sr_coupled * sr_coupled)
	var long_comb_denom := sqrt(1.0 + 0.35 * sa_coupled * sa_coupled)

	var force_vec := Vector3.ZERO
	force_vec.x = f_lat_pure / lat_comb_denom
	force_vec.y = f_long_pure / long_comb_denom
	force_vec.z = pacejka(slip.x, pacejka_b, 2.0, 0.1 * absf(pacejka_e), -2.0, normal_load) * mu

	return force_vec
