class_name ShapeCastSuspension
extends Node3D

# Adapted from Dechode/Godot-Advanced-Vehicle (MIT License)
# Upgraded from RayCast3D to ShapeCast3D + sideways CylinderShape3D for Godot 4 + Jolt Physics:
#   1. Negative camber tilt (camber_deg) + hub-aligned force offset eliminate flat-cylinder edge wobble.
#   2. Fender-well origin headroom (cast_headroom) + chassis collision exception prevent embedded-origin tunneling.
#   3. Exact safe-fraction sweep kinematics + slope-tangent tire force projection on elevated roads.

var tire_model: BaseTireModel

############# Suspension state #############
var spring_length: float = 0.18
var spring_stiffness: float = 52.0
var bump: float = 5.2
var rebound: float = 6.8
var anti_roll: float = 18.0
var camber_deg: float = 1.5
var cast_headroom: float = 0.16

var spring_load_mm: float = 0.0
var prev_spring_load_mm: float = 0.0
var spring_speed_mm_per_seconds: float = 0.0
var spring_load_newton: float = 0.0
var spring_curr_length: float = 0.18
var safe_fraction: float = 1.0

############# Tire state #############
var wheel_mass: float = 18.0
var tire_radius: float = 0.31
var tire_width: float = 0.22
var ackermann: float = 0.15

var tire_wear: float = 0.0
var surface_name: String = "Air"
var surface_mu: float = 1.0
var y_force: float = 0.0

var wheel_inertia: float = 0.86
var spin: float = 0.0
var spin_angle: float = 0.0
var z_vel: float = 0.0
var local_vel: Vector3 = Vector3.ZERO

var rolling_resistance: float = 0.0
var rol_res_surface_mul: float = 0.012

var force_vec: Vector3 = Vector3.ZERO
var slip_vec: Vector2 = Vector2.ZERO
var _first_physics_tick: bool = true

@onready var car: RigidBody3D = get_parent() as RigidBody3D
@onready var shape_cast: ShapeCast3D = $WheelCast as ShapeCast3D
@onready var wheel_visual: Node3D = $WheelVisual as Node3D


func _ready() -> void:
	if tire_model == null:
		tire_model = PacejkaTireModel.new()
	_configure_shapecast()
	_build_debug_visualizer()


func set_params(params: WheelSuspensionParameters) -> void:
	tire_model = params.tire_model if params.tire_model != null else PacejkaTireModel.new()
	spring_length = params.spring_length
	spring_stiffness = params.spring_stiffness
	bump = params.bump
	rebound = params.rebound
	wheel_mass = params.wheel_mass
	tire_radius = tire_model.tire_radius
	tire_width = tire_model.tire_width
	ackermann = params.ackermann
	anti_roll = params.anti_roll
	camber_deg = params.camber_deg
	cast_headroom = params.cast_headroom
	spring_curr_length = spring_length
	_configure_shapecast()


func _configure_shapecast() -> void:
	wheel_inertia = maxf(0.5 * wheel_mass * tire_radius * tire_radius, 0.05)
	if shape_cast == null:
		return

	var cyl := shape_cast.shape as CylinderShape3D
	if cyl == null:
		cyl = CylinderShape3D.new()
	else:
		cyl = cyl.duplicate() as CylinderShape3D
	cyl.radius = tire_radius
	cyl.height = tire_width
	shape_cast.shape = cyl

	# Side sign: +1 on right (+X), -1 on left (-X).
	# Rotating +90 deg on Z lays CylinderShape3D sideways along X; adding side_sign * camber_deg
	# tilts the top of the cylinder inward toward X=0 (negative camber) to prevent rim-to-rim GJK jitter.
	var side_sign := 1.0 if position.x >= 0.0 else -1.0
	var z_tilt_rad := -side_sign * deg_to_rad(90.0 - camber_deg)
	shape_cast.position = Vector3(0.0, cast_headroom, 0.0)
	shape_cast.basis = Basis(Vector3.BACK, z_tilt_rad)

	# Sweep straight down along hub -Y regardless of static camber angle
	var total_sweep := cast_headroom + spring_length
	shape_cast.target_position = shape_cast.basis.inverse() * Vector3(0.0, -total_sweep, 0.0)
	shape_cast.max_results = 4
	shape_cast.collision_mask = 1

	if car != null:
		shape_cast.clear_exceptions()
		shape_cast.add_exception(car)


func _process(delta: float) -> void:
	if wheel_visual == null:
		return
	spin_angle = wrapf(spin_angle - spin * delta, 0.0, TAU)
	var side_sign := 1.0 if position.x >= 0.0 else -1.0
	var camber_rad := deg_to_rad(side_sign * camber_deg)
	wheel_visual.position = Vector3(0.0, -spring_curr_length, 0.0)
	wheel_visual.basis = Basis(Vector3.BACK, camber_rad) * Basis(Vector3.RIGHT, spin_angle)


func _physics_process(delta: float) -> void:
	if tire_model == null:
		return
	if absf(spin) > 10.0 or absf(z_vel) > 1.0:
		tire_wear = tire_model.update_tire_wear(delta, slip_vec, y_force, surface_mu)
	tire_model.update_tire_temp(slip_vec, y_force, local_vel.length(), surface_mu, 22.0, delta)


func is_grounded() -> bool:
	return shape_cast != null and shape_cast.is_colliding()


func apply_forces(opposite_comp: float, delta: float) -> float:
	force_vec = Vector3.ZERO
	if shape_cast == null or car == null:
		return 0.0

	shape_cast.force_shapecast_update()

	# Exact rigid-body point velocity at the wheel hub (zero finite-difference lag or spawn spike)
	var hub_world := global_position - global_transform.basis.y * spring_curr_length
	var world_vel := car.linear_velocity + car.angular_velocity.cross(hub_world - car.global_position)
	local_vel = global_transform.basis.inverse() * world_vel
	z_vel = -local_vel.z

	var colliding := shape_cast.is_colliding()
	if colliding:
		var collider := shape_cast.get_collider(0)
		surface_name = "Tarmac"
		surface_mu = 0.96
		rol_res_surface_mul = 0.012
		if collider != null and collider.get_groups().size() > 0:
			var grp: StringName = collider.get_groups()[0]
			surface_name = String(grp)
			if grp == &"Tarmac":
				surface_mu = 0.96
				rol_res_surface_mul = 0.012
			elif grp == &"Gravel":
				surface_mu = 0.65
				rol_res_surface_mul = 0.028
			elif grp == &"Grass":
				surface_mu = 0.58
				rol_res_surface_mul = 0.032
			elif grp == &"Snow":
				surface_mu = 0.42
				rol_res_surface_mul = 0.038

		safe_fraction = shape_cast.get_closest_collision_safe_fraction()
		var total_sweep := cast_headroom + spring_length
		var swept_dist := total_sweep * safe_fraction
		spring_curr_length = clampf(swept_dist - cast_headroom, -cast_headroom, spring_length)
	else:
		surface_name = "Air"
		safe_fraction = 1.0
		spring_curr_length = spring_length

	# Spring compression in mm; analytical damper velocity -dot(v_hub, normal) avoids GJK step differentiation noise
	spring_load_mm = (spring_length - spring_curr_length) * 1000.0
	if colliding:
		var nrm_vel := shape_cast.get_collision_normal(0)
		if nrm_vel.length_squared() < 0.5:
			nrm_vel = car.global_transform.basis.y
		spring_speed_mm_per_seconds = -world_vel.dot(nrm_vel) * 1000.0
	else:
		spring_speed_mm_per_seconds = 0.0
	prev_spring_load_mm = spring_load_mm

	spring_load_newton = spring_load_mm * spring_stiffness
	if spring_speed_mm_per_seconds >= 0.0:
		spring_load_newton += spring_speed_mm_per_seconds * bump
	else:
		spring_load_newton += spring_speed_mm_per_seconds * rebound

	y_force = maxf(0.0, spring_load_newton)

	# Regularized slip angle (X) and bounded ISO longitudinal slip ratio (Y)
	var planar_speed := Vector2(local_vel.x, z_vel).length()
	var lat_denom := maxf(planar_speed, 2.2)
	var low_speed_blend := clampf(planar_speed / 1.5, 0.0, 1.0)
	slip_vec.x = asin(clampf(-local_vel.x / lat_denom, -1.0, 1.0)) * low_speed_blend
	slip_vec.y = 0.0

	if colliding:
		var wheel_rim_speed := spin * tire_radius
		var long_denom := maxf(maxf(absf(z_vel), absf(wheel_rim_speed)), 2.5)
		slip_vec.y = clampf((z_vel - wheel_rim_speed) / long_denom, -1.2, 1.2)

		if spring_load_mm > 0.0:
			y_force = maxf(0.0, y_force + anti_roll * (spring_load_mm - opposite_comp))

		rolling_resistance = rol_res_surface_mul * y_force * tire_radius
		force_vec = tire_model.update_tire_forces(slip_vec, y_force, surface_mu)

		# Stabilized contact patch directly under wheel hub (eliminates lateral cylinder-rim moment arm oscillation)
		var contact_world := global_position - global_transform.basis.y * (spring_curr_length + tire_radius)
		var force_offset := contact_world - car.global_position

		var up_axis := car.global_transform.basis.y
		var normal := shape_cast.get_collision_normal(0)
		if normal.length_squared() < 0.5:
			normal = up_axis
		elif normal.dot(up_axis) < 0.55:
			# Smooth steep curb side-wall normals so the cylinder climbs curbs cleanly
			normal = (normal + up_axis * 1.8).normalized()

		# Project lateral (+X) and longitudinal (+Z) tire axes onto the road slope tangent plane
		var wheel_x := global_transform.basis.x
		var wheel_z := global_transform.basis.z
		var tangent_x := (wheel_x - normal * wheel_x.dot(normal)).normalized()
		var tangent_z := (wheel_z - normal * wheel_z.dot(normal)).normalized()

		car.apply_force(normal * y_force, force_offset)
		car.apply_force(tangent_x * force_vec.x, force_offset)
		car.apply_force(tangent_z * force_vec.y, force_offset)

		return spring_load_mm
	else:
		rolling_resistance = 0.0
		spin -= signf(spin) * delta * 2.0 / wheel_inertia
		return 0.0


func apply_torque(drive_torque: float, brake_torque: float, drive_inertia: float, delta: float) -> float:
	var prev_spin := spin
	var total_inertia := maxf(wheel_inertia + drive_inertia, 0.05)
	var free_rolling_spin := z_vel / maxf(tire_radius, 0.05)
	var tire_torque := force_vec.y * tire_radius

	# Step 1: Apply ground reaction + drive torque, preventing stiff tire relaxation from overshooting free_rolling_spin
	var spin_after_drive := spin + delta * (tire_torque + drive_torque) / total_inertia
	if is_colliding_cached():
		var err_before := spin - free_rolling_spin
		var err_after := spin_after_drive - free_rolling_spin
		if err_before * err_after < 0.0 and absf(drive_torque) <= absf(tire_torque):
			spin_after_drive = free_rolling_spin + delta * drive_torque / total_inertia

	# Step 2: Apply dissipative brake + rolling resistance torque without sign-flipping spin past zero
	var resist_torque := brake_torque + rolling_resistance
	var max_resist_delta := delta * resist_torque / total_inertia
	if absf(spin_after_drive) <= max_resist_delta and absf(drive_torque) < brake_torque:
		spin = 0.0
	else:
		spin = spin_after_drive - signf(spin_after_drive) * minf(absf(spin_after_drive), max_resist_delta)

	if is_zero_approx(drive_torque * delta):
		return 0.5
	return (spin - prev_spin) * total_inertia / (drive_torque * delta)


func is_colliding_cached() -> bool:
	return surface_name != "Air"


func set_spin(value: float) -> void:
	spin = value


func get_spin() -> float:
	return spin


func get_reaction_torque() -> float:
	return force_vec.y * tire_radius


func steer(input: float, max_steer: float) -> void:
	rotation.y = max_steer * (input + (1.0 - cos(input * 0.5 * PI)) * ackermann)


var _debug_mesh_instance: MeshInstance3D

func _build_debug_visualizer() -> void:
	var mat := StandardMaterial3D.new()
	mat.shading_mode = StandardMaterial3D.SHADING_MODE_UNSHADED
	mat.albedo_color = Color(0.0, 0.9, 1.0)
	mat.emission_enabled = true
	mat.emission = Color(0.0, 0.9, 1.0)
	mat.emission_energy_multiplier = 2.0
	mat.cull_mode = BaseMaterial3D.CULL_DISABLED
	_debug_mesh_instance = MeshInstance3D.new()
	_debug_mesh_instance.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	_debug_mesh_instance.material_override = mat
	_debug_mesh_instance.name = "DebugWheelCylinder"
	add_child(_debug_mesh_instance)
	_update_debug_cylinder()

func _update_debug_cylinder() -> void:
	if _debug_mesh_instance == null:
		return
	if _debug_mesh_instance.mesh == null:
		var im := ImmediateMesh.new()
		im.surface_begin(Mesh.PRIMITIVE_TRIANGLES)
		var segs := 16
		var r := tire_radius
		var h := tire_width * 0.5
		for i in range(segs):
			var a0 := float(i) / segs * TAU
			var a1 := float(i + 1) / segs * TAU
			var y0 := cos(a0) * r
			var z0 := sin(a0) * r
			var y1 := cos(a1) * r
			var z1 := sin(a1) * r
			im.surface_add_vertex(Vector3(-h, y0, z0))
			im.surface_add_vertex(Vector3(-h, y1, z1))
			im.surface_add_vertex(Vector3(h, y1, z1))
			im.surface_add_vertex(Vector3(-h, y0, z0))
			im.surface_add_vertex(Vector3(h, y1, z1))
			im.surface_add_vertex(Vector3(h, y0, z0))
		im.surface_end()
		_debug_mesh_instance.mesh = im
	# Position at current suspension travel
	_debug_mesh_instance.position = Vector3(0, -spring_curr_length - tire_radius * 0.5, 0)
	_debug_mesh_instance.rotation = Vector3(0, 0, deg_to_rad(1.0 if position.x < 0.0 else -1.0) * camber_deg)
