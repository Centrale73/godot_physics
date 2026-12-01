class_name CurveTireModel
extends BaseTireModel

# Adapted from Dechode/Godot-Advanced-Vehicle (MIT License)

const BUILDUP_CURVE: Curve = preload("res://resources/curves/buildup_curve.tres")
const FALLOFF_CURVE: Curve = preload("res://resources/curves/falloff_curve.tres")

const MIN_PEAK_SA_START_DEG: float = 3.0
const MAX_PEAK_SA_START_DEG: float = 12.0
const MIN_DELTA_SA_DEG: float = 1.0
const MAX_DELTA_SA_DEG: float = 4.0

@export_range(0.0, 1.0) var tire_stiffness: float = 0.65


func update_tire_forces(slip: Vector2, normal_load: float, surface_mu: float = 1.0) -> Vector3:
	if normal_load <= 0.0:
		return Vector3.ZERO

	var wear_mu := sample_wear_mu()
	var temp_mu := sample_temp_mu()
	load_sensitivity = update_load_sensitivity(normal_load)
	var mu := surface_mu * wear_mu * temp_mu * load_sensitivity

	var load_factor := clampf(normal_load / maxf(tire_rated_load, 1.0), 0.0, 2.0)
	var peak_sa_deg := lerpf(MAX_PEAK_SA_START_DEG, MIN_PEAK_SA_START_DEG, tire_stiffness)
	var delta_sa_deg := lerpf(MAX_DELTA_SA_DEG, MIN_DELTA_SA_DEG, tire_stiffness)

	var sa0 := peak_sa_deg + 0.5 * delta_sa_deg
	var sa1 := peak_sa_deg - 0.5 * delta_sa_deg
	var peak_sa := maxf(deg_to_rad(lerpf(sa1, sa0, load_factor)), 0.03)

	var peak_sr_ratio := 0.65
	var peak_sr := peak_sa * peak_sr_ratio

	var normalised_sr := slip.y / peak_sr
	var normalised_sa := slip.x / peak_sa
	var resultant_slip := sqrt(normalised_sr * normalised_sr + normalised_sa * normalised_sa)

	var sr_modified := resultant_slip * peak_sr
	var sa_modified := resultant_slip * peak_sa

	var tire_forces := Vector3.ZERO
	if absf(slip.x) < peak_sa:
		tire_forces.x = BUILDUP_CURVE.sample_baked(clampf(resultant_slip, 0.0, 1.0)) * signf(slip.x)
	else:
		tire_forces.x = FALLOFF_CURVE.sample_baked(clampf(sa_modified - peak_sa, 0.0, 1.0)) * signf(slip.x)

	if absf(slip.y) < peak_sr:
		tire_forces.y = BUILDUP_CURVE.sample_baked(clampf(resultant_slip, 0.0, 1.0)) * signf(slip.y)
	else:
		tire_forces.y = FALLOFF_CURVE.sample_baked(clampf(sr_modified - peak_sr, 0.0, 1.0)) * signf(slip.y)

	tire_forces *= mu * normal_load

	if resultant_slip > 0.00001:
		tire_forces.x *= absf(normalised_sa / resultant_slip)
		tire_forces.y *= absf(normalised_sr / resultant_slip)

	return tire_forces
