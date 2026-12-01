class_name BrushTireModel
extends BaseTireModel

# Adapted from Dechode/Godot-Advanced-Vehicle (MIT License)
# Fixed longitudinal adhesion sign consistency with sliding region.

@export_range(0.0, 1.0) var tire_stiffness: float = 0.55
@export var contact_patch: float = 0.2


func update_tire_forces(slip: Vector2, normal_load: float, surface_mu: float = 1.0) -> Vector3:
	if normal_load <= 0.0:
		return Vector3.ZERO

	var stiffness := 1000000.0 + 8000000.0 * tire_stiffness
	var cornering_stiffness := 0.5 * stiffness * contact_patch * contact_patch

	var wear_mu := sample_wear_mu()
	var temp_mu := sample_temp_mu()
	load_sensitivity = update_load_sensitivity(normal_load)
	var mu := surface_mu * load_sensitivity * wear_mu * temp_mu
	var friction := mu * normal_load

	var tan_sx := tan(clampf(slip.x, -1.3, 1.3))
	var critical_length := contact_patch
	if absf(tan_sx) > 0.0001:
		critical_length = friction / (stiffness * contact_patch * absf(tan_sx))

	var force_vector := Vector3.ZERO
	if critical_length >= contact_patch:
		force_vector.z = cornering_stiffness * contact_patch * slip.x / 6.0
	elif absf(tan_sx) > 0.0001:
		var term := (mu * normal_load * normal_load) / (12.0 * contact_patch * stiffness * tan_sx)
		force_vector.z = term * (3.0 - ((2.0 * friction) / (contact_patch * contact_patch * stiffness * tan_sx)))

	var deflect := sqrt(pow(cornering_stiffness * slip.y, 2.0) + pow(cornering_stiffness * tan_sx, 2.0))
	if deflect <= 0.00001:
		return Vector3.ZERO

	var denom := maxf(1.0 - slip.y, 0.15)
	if deflect <= 0.5 * friction * denom:
		force_vector.y = cornering_stiffness * slip.y / denom
		force_vector.x = cornering_stiffness * tan_sx / denom
	else:
		var brushy := (1.0 - friction * denom / (4.0 * deflect)) / deflect
		force_vector.y = friction * cornering_stiffness * slip.y * brushy
		force_vector.x = friction * cornering_stiffness * tan_sx * brushy

	return force_vector
