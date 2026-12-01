class_name BaseCar
extends RigidBody3D

# Adapted from Dechode/Godot-Advanced-Vehicle (MIT License)
# Uses ShapeCastSuspension (ShapeCast3D + CylinderShape3D) with Jolt Physics.

@export var car_params: CarParameters

######## CONSTANTS ########
const PETROL_KG_L: float = 0.7489
const NM_2_KW: float = 9549.0
const AV_2_RPM: float = 60.0 / TAU

var drivetrain := DriveTrain.new()
var clutch := Clutch.new()

######### Controller inputs #########
var throttle_input: float = 0.0
var steering_input: float = 0.0
var brake_input: float = 0.0
var handbrake_input: float = 0.0
var clutch_input: float = 0.0
var external_input_override: bool = false

######### Vehicle telemetry #########
var fuel: float = 0.0
var drag_torque: float = 0.0
var torque_out: float = 0.0
var net_drive: float = 0.0
var engine_net_torque: float = 0.0

var clutch_reaction_torque: float = 0.0
var drive_reaction_torque: float = 0.0

var rpm: float = 950.0
var engine_angular_vel: float = 0.0

var rear_brake_torque: float = 0.0
var front_brake_torque: float = 0.0
var steering_amount: float = 0.0
var sideslip_deg: float = 0.0
var tc_active: bool = false

var speedo: float = 0.0
var chassis_speed_kmh: float = 0.0
var susp_comp: Array[float] = [0.0, 0.0, 0.0, 0.0]

var avg_rear_spin: float = 0.0
var avg_front_spin: float = 0.0

var local_vel: Vector3 = Vector3.ZERO
var z_vel: float = 0.0
var x_vel: float = 0.0
var spawn_transform: Transform3D
var base_dry_mass: float = 950.0

@onready var wheel_fl: ShapeCastSuspension = $Wheel_fl as ShapeCastSuspension
@onready var wheel_fr: ShapeCastSuspension = $Wheel_fr as ShapeCastSuspension
@onready var wheel_bl: ShapeCastSuspension = $Wheel_bl as ShapeCastSuspension
@onready var wheel_br: ShapeCastSuspension = $Wheel_br as ShapeCastSuspension
@onready var audioplayer: AudioStreamPlayer = get_node_or_null("EngineSound") as AudioStreamPlayer


func _ready() -> void:
	can_sleep = false
	spawn_transform = global_transform
	base_dry_mass = mass

	if car_params == null:
		car_params = _build_default_params()

	clutch.friction = car_params.clutch_friction
	drivetrain.drivetrain_params = car_params.drivetrain_params
	drivetrain.set_input_inertia(car_params.engine_moment)
	drivetrain.set_selected_gear(1 if car_params.drivetrain_params.automatic else 0)

	var fl_p := car_params.wheel_params_fl.duplicate(true) as WheelSuspensionParameters
	var fr_p := car_params.wheel_params_fr.duplicate(true) as WheelSuspensionParameters
	var bl_p := car_params.wheel_params_bl.duplicate(true) as WheelSuspensionParameters
	var br_p := car_params.wheel_params_br.duplicate(true) as WheelSuspensionParameters

	fl_p.ackermann = car_params.ackermann
	fr_p.ackermann = -car_params.ackermann
	bl_p.ackermann = 0.0
	br_p.ackermann = 0.0

	wheel_fl.set_params(fl_p)
	wheel_fr.set_params(fr_p)
	wheel_bl.set_params(bl_p)
	wheel_br.set_params(br_p)

	fuel = car_params.fuel_tank_size * car_params.fuel_percentage * 0.01
	mass = base_dry_mass + fuel * PETROL_KG_L
	rpm = car_params.rpm_idle


func _build_default_params() -> CarParameters:
	var cp := CarParameters.new()
	var tc := Curve.new()
	tc.add_point(Vector2(0.0, 0.62))
	tc.add_point(Vector2(0.42, 0.94))
	tc.add_point(Vector2(0.72, 1.0))
	tc.add_point(Vector2(1.0, 0.76))
	cp.torque_curve = tc

	var tm := Curve.new()
	tm.add_point(Vector2(0.0, 0.0))
	tm.add_point(Vector2(1.0, 1.0))
	cp.throttle_model = tm

	var dp := DriveTrainParameters.new()
	dp.rear_diff = DiffParameters.new()
	dp.front_diff = DiffParameters.new()
	dp.center_diff = DiffParameters.new()
	cp.drivetrain_params = dp

	var wp := WheelSuspensionParameters.new()
	wp.tire_model = PacejkaTireModel.new()
	cp.wheel_params_fl = wp
	cp.wheel_params_fr = wp.duplicate(true)
	cp.wheel_params_bl = wp.duplicate(true)
	cp.wheel_params_br = wp.duplicate(true)
	return cp


func _unhandled_input(event: InputEvent) -> void:
	if event.is_action_pressed("ShiftUp"):
		shift_up()
	elif event.is_action_pressed("ShiftDown"):
		shift_down()
	elif event.is_action_pressed("ToggleTransmission"):
		car_params.drivetrain_params.automatic = not car_params.drivetrain_params.automatic
	elif event.is_action_pressed("ToggleAssists"):
		car_params.assists_enabled = not car_params.assists_enabled
	elif event.is_action_pressed("ResetCar"):
		reset_car()


func reset_car() -> void:
	linear_velocity = Vector3.ZERO
	angular_velocity = Vector3.ZERO
	global_transform = spawn_transform
	rpm = car_params.rpm_idle
	steering_amount = 0.0
	drivetrain.set_selected_gear(1 if car_params.drivetrain_params.automatic else 0)
	for w in [wheel_fl, wheel_fr, wheel_bl, wheel_br]:
		w.set_spin(0.0)


func _physics_process(delta: float) -> void:
	if not external_input_override:
		brake_input = Input.get_action_strength("Brake")
		steering_input = Input.get_action_strength("SteerLeft") - Input.get_action_strength("SteerRight")
		throttle_input = Input.get_action_strength("Throttle")
		handbrake_input = Input.get_action_strength("Handbrake")
		clutch_input = Input.get_action_strength("Clutch")

	local_vel = global_transform.basis.inverse() * linear_velocity
	z_vel = -local_vel.z
	x_vel = local_vel.x
	chassis_speed_kmh = absf(z_vel) * 3.6

	var beta_rad := atan2(x_vel, maxf(absf(z_vel), 1.5)) if z_vel >= -0.5 else 0.0
	sideslip_deg = rad_to_deg(beta_rad)

	# Auto-clutch assist below idle stall speed (kept in effective_clutch so raw clutch_input is never latched)
	var effective_clutch := clutch_input
	if absf(z_vel) < 3.5 and throttle_input < 0.08 and drivetrain.selected_gear != 0:
		effective_clutch = maxf(effective_clutch, 1.0)
	elif absf(z_vel) < 2.5 and throttle_input >= 0.08 and drivetrain.selected_gear != 0:
		var launch_slip := clampf(1.0 - (rpm - car_params.rpm_idle) / 1600.0, 0.0, 0.65)
		effective_clutch = maxf(effective_clutch, launch_slip)

	var brakes_torques := get_brake_torques(brake_input)
	front_brake_torque = brakes_torques.x
	rear_brake_torque = brakes_torques.y + handbrake_input * car_params.max_handbrake_torque

	##### Speed-sensitive steering + pneumatic-trail self-aligning countersteer #####
	var speed_steer_scale := 1.0 / (1.0 + pow(chassis_speed_kmh / 78.0, 1.30))
	speed_steer_scale = maxf(speed_steer_scale, 0.24)
	var raw_target := steering_input * speed_steer_scale

	if raw_target < steering_amount:
		steering_amount = maxf(steering_amount - car_params.steer_speed * delta, raw_target)
	elif raw_target > steering_amount:
		steering_amount = minf(steering_amount + car_params.steer_speed * delta, raw_target)

	var final_steer_norm := steering_amount
	if car_params.assists_enabled and z_vel > 4.0 and handbrake_input < 0.1:
		# Self-aligning countersteer proportional to chassis sideslip angle beta:
		# Note: sliding right (+x_vel -> +beta_rad) requires steering right (-steer in Godot +Y CCW)
		# Wait: let's verify sign!
		# SteerLeft is +1 -> rotation.y = +max_steer (turns nose LEFT, toward -X).
		# If rear steps out to the RIGHT (+X), car nose points LEFT, velocity vector is to the RIGHT (+x_vel > 0, beta_rad > 0).
		# To countersteer into a +X slide, front wheels must steer RIGHT (negative steer: -beta_rad)!
		var counter_norm := clampf((-beta_rad / maxf(car_params.max_steer, 0.1)) * car_params.countersteer_assist, -0.85, 0.85)
		final_steer_norm = clampf(steering_amount + counter_norm, -1.0, 1.0)

	wheel_fl.steer(final_steer_norm, car_params.max_steer)
	wheel_fr.steer(final_steer_norm, car_params.max_steer)

	##### Progressive Traction Control (trims excess rear wheelspin when Assists ON & Handbrake OFF) #####
	var effective_throttle := throttle_input
	tc_active = false
	if car_params.assists_enabled and handbrake_input < 0.1 and drivetrain.selected_gear > 0 and throttle_input > 0.1:
		var max_rear_slip := maxf(-wheel_bl.slip_vec.y, -wheel_br.slip_vec.y)
		if max_rear_slip > car_params.tc_slip_threshold:
			var excess := (max_rear_slip - car_params.tc_slip_threshold) / 0.35
			effective_throttle *= clampf(1.0 - excess * 0.78, 0.22, 1.0)
			tc_active = true

	##### Engine loop #####
	torque_out = get_engine_torque(rpm, effective_throttle)
	engine_net_torque = torque_out + clutch_reaction_torque

	rpm += AV_2_RPM * delta * engine_net_torque / maxf(car_params.engine_moment, 0.05)
	if rpm >= car_params.max_engine_rpm:
		torque_out = 0.0
		rpm = car_params.max_engine_rpm - 250.0
	rpm = maxf(rpm, car_params.rpm_idle)
	engine_angular_vel = rpm / AV_2_RPM

	var ground_wheel_spin := absf(z_vel) / maxf(wheel_fl.tire_radius, 0.1)
	var ground_matched_rpm := ground_wheel_spin * absf(drivetrain.get_gearing()) * AV_2_RPM
	var next_gear_rpm := 0.0
	if drivetrain.selected_gear > 0 and drivetrain.selected_gear < car_params.drivetrain_params.gear_ratios.size():
		next_gear_rpm = car_params.drivetrain_params.gear_ratios[drivetrain.selected_gear] * car_params.drivetrain_params.final_drive * ground_wheel_spin * AV_2_RPM

	var prev_gear_rpm := 0.0
	if drivetrain.selected_gear > 1:
		prev_gear_rpm = car_params.drivetrain_params.gear_ratios[drivetrain.selected_gear - 2] * car_params.drivetrain_params.final_drive * ground_wheel_spin * AV_2_RPM

	var next_gear_torque := get_engine_torque(next_gear_rpm, throttle_input)
	var prev_gear_torque := get_engine_torque(prev_gear_rpm, throttle_input)

	drivetrain.automatic_shifting(
		torque_out - drag_torque, prev_gear_torque, next_gear_torque,
		ground_matched_rpm, car_params.max_engine_rpm, brake_input, throttle_input, z_vel
	)

	if drivetrain.selected_gear == 0:
		freewheel(delta)
	else:
		engage(delta, effective_clutch)

	rpm = clampf(rpm, car_params.rpm_idle, car_params.max_engine_rpm)

	if fuel <= 0.0:
		torque_out = 0.0
		rpm = 0.0
		stop_engine_sound()
	else:
		play_engine_sound()
		burn_fuel(delta)

	##### Anti-roll bar (symmetric copy of previous tick compressions) & suspension/tire forces #####
	var prev_comp := susp_comp.duplicate()
	susp_comp[2] = wheel_bl.apply_forces(prev_comp[3], delta)
	susp_comp[3] = wheel_br.apply_forces(prev_comp[2], delta)
	susp_comp[0] = wheel_fr.apply_forces(prev_comp[1], delta)
	susp_comp[1] = wheel_fl.apply_forces(prev_comp[0], delta)

	apply_aero_and_stability_forces()


func get_engine_torque(p_rpm: float, p_throttle: float) -> float:
	var rpm_factor := clampf(p_rpm / maxf(car_params.max_engine_rpm, 1.0), 0.0, 1.0)
	var torque_factor := car_params.torque_curve.sample_baked(rpm_factor)
	var t0 := -car_params.engine_brake * rpm_factor
	var t1 := torque_factor * car_params.max_torque
	var thr := car_params.throttle_model.sample_baked(clampf(p_throttle, 0.0, 1.0))
	return lerpf(t0, t1, thr)


func get_brake_torques(p_brake_input: float) -> Vector2:
	var clamping_force := p_brake_input * car_params.max_brake_force * 0.5
	var brake_pad_mu := 0.42
	var braking_force := 2.0 * brake_pad_mu * clamping_force
	return Vector2(
		braking_force * car_params.brake_effective_radius * car_params.front_brake_bias,
		braking_force * car_params.brake_effective_radius * (1.0 - car_params.front_brake_bias)
	)


func freewheel(delta: float) -> void:
	clutch_reaction_torque = 0.0
	wheel_fl.apply_torque(0.0, front_brake_torque * 0.5, 0.0, delta)
	wheel_fr.apply_torque(0.0, front_brake_torque * 0.5, 0.0, delta)
	wheel_bl.apply_torque(0.0, rear_brake_torque * 0.5, 0.0, delta)
	wheel_br.apply_torque(0.0, rear_brake_torque * 0.5, 0.0, delta)
	avg_front_spin = (wheel_fl.spin + wheel_fr.spin) * 0.5
	avg_rear_spin = (wheel_bl.spin + wheel_br.spin) * 0.5
	speedo = absf(avg_front_spin * wheel_fl.tire_radius * 3.6)


func engage(delta: float, eff_clutch: float = 0.0) -> void:
	avg_rear_spin = (wheel_bl.spin + wheel_br.spin) * 0.5
	avg_front_spin = (wheel_fl.spin + wheel_fr.spin) * 0.5

	var gearbox_shaft_speed := 0.0
	match car_params.drivetrain_params.drivetype:
		DriveTrainParameters.DRIVE_TYPE.RWD:
			gearbox_shaft_speed = avg_rear_spin * drivetrain.get_gearing()
		DriveTrainParameters.DRIVE_TYPE.FWD:
			gearbox_shaft_speed = avg_front_spin * drivetrain.get_gearing()
		DriveTrainParameters.DRIVE_TYPE.AWD:
			gearbox_shaft_speed = (avg_front_spin + avg_rear_spin) * 0.5 * drivetrain.get_gearing()

	var speed_error := engine_angular_vel - gearbox_shaft_speed
	var clutch_kick := absf(speed_error) * 0.2
	var tr := drivetrain.reaction_torque
	var clutch_slip_torque := 0.8 * clutch.friction
	var reaction_torques := clutch.get_reaction_torques(
		engine_angular_vel, gearbox_shaft_speed, torque_out, tr, clutch_slip_torque, clutch_kick
	)

	if clutch.locked:
		reaction_torques.x = torque_out

	drive_reaction_torque = reaction_torques.x * (1.0 - eff_clutch)
	clutch_reaction_torque = reaction_torques.y * (1.0 - eff_clutch)

	net_drive = drive_reaction_torque
	drivetrain.drivetrain(
		net_drive, rear_brake_torque, front_brake_torque,
		[wheel_bl, wheel_br, wheel_fl, wheel_fr], eff_clutch, delta
	)
	speedo = absf(avg_front_spin * wheel_fl.tire_radius * 3.6)


func apply_aero_and_stability_forces() -> void:
	var spd := sqrt(x_vel * x_vel + z_vel * z_vel)
	var q_area := 0.5 * car_params.air_density * car_params.frontal_area
	var cdrag := q_area * car_params.cd

	# Forward is -Z in Godot, so positive z_vel generates drag along +basis.z
	var drag_z := clampf(cdrag * z_vel * spd, -100000.0, 100000.0)
	var drag_x := clampf(-cdrag * x_vel * spd, -100000.0, 100000.0)
	var downforce := clampf(q_area * car_params.downforce_cl * spd * spd, 0.0, 25000.0)

	apply_central_force(global_transform.basis.z * drag_z)
	apply_central_force(global_transform.basis.x * drag_x)
	# Apply aero downforce slightly behind CoG (+0.12m rear aero balance, like the rear GT wing)
	apply_force(-global_transform.basis.y * downforce, global_transform.basis * Vector3(0.0, 0.0, 0.12))

	# Natural yaw-rate damping when grounded (prevents undamped yaw oscillation on keyboard release)
	var grounded_count := int(wheel_fl.is_grounded()) + int(wheel_fr.is_grounded()) + int(wheel_bl.is_grounded()) + int(wheel_br.is_grounded())
	if grounded_count >= 2 and car_params.yaw_stability_damping > 0.0 and handbrake_input < 0.1:
		var local_ang := global_transform.basis.inverse() * angular_velocity
		var damp_gain := car_params.yaw_stability_damping if car_params.assists_enabled else (car_params.yaw_stability_damping * 0.35)
		var yaw_damp_torque := -local_ang.y * mass * damp_gain
		apply_torque(global_transform.basis.y * yaw_damp_torque)


func burn_fuel(delta: float) -> void:
	var fuel_burned := car_params.engine_bsfc * maxf(torque_out, 0.0) * rpm * delta / (3600.0 * PETROL_KG_L * NM_2_KW)
	fuel = maxf(0.0, fuel - fuel_burned)
	mass = base_dry_mass + fuel * PETROL_KG_L


func shift_up() -> void:
	drivetrain.shift_up()


func shift_down() -> void:
	drivetrain.shift_down()


func play_engine_sound() -> void:
	if audioplayer == null or car_params.engine_sound == null:
		return
	var pitch_scaler := rpm / 1000.0
	if rpm >= car_params.rpm_idle and rpm <= car_params.max_engine_rpm:
		if audioplayer.stream != car_params.engine_sound:
			audioplayer.stream = car_params.engine_sound
		if not audioplayer.playing:
			audioplayer.play()
	if pitch_scaler > 0.1:
		audioplayer.pitch_scale = pitch_scaler


func stop_engine_sound() -> void:
	if audioplayer != null:
		audioplayer.stop()
