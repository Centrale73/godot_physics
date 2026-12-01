class_name DriveTrain
extends RefCounted

# Adapted from Dechode/Godot-Advanced-Vehicle (MIT License)

const AV_2_RPM: float = 60.0 / TAU

enum DIFF_TYPE {
	LIMITED_SLIP,
	OPEN_DIFF,
	LOCKED,
}

enum DIFF_STATE {
	LOCKED,
	SLIPPING,
	OPEN,
}

enum DRIVE_TYPE {
	FWD,
	RWD,
	AWD,
}

var drivetrain_params: DriveTrainParameters

var selected_gear: int = 1
var _diff_clutch := Clutch.new()
var _engine_inertia: float = 0.0
var _diff_split: float = 0.5
var last_shift_time: int = -1000

var avg_rear_spin: float = 0.0
var avg_front_spin: float = 0.0

var drive_inertia: float = 10.0
var reaction_torque: float = 0.0


func automatic_shifting(cur_torque: float, lower_gear_torque: float, higher_gear_torque: float, rpm: float, max_rpm: float, brake_input: float, throttle_input: float, speed: float) -> void:
	if drivetrain_params == null or not drivetrain_params.automatic:
		return

	var now := Time.get_ticks_msec()
	var shift_cooldown_ms := 450
	if now - last_shift_time < shift_cooldown_ms:
		return

	# Auto launch from Neutral into 1st when pressing throttle
	if selected_gear == 0 and throttle_input > 0.1 and speed >= -0.5:
		shift_up()
		return

	# Reverse <-> 1st switching near standstill
	if selected_gear <= 1 and absf(speed) < 2.2:
		if selected_gear >= 0 and brake_input > 0.4 and throttle_input < 0.05:
			set_selected_gear(-1)
			last_shift_time = now
			return
		elif selected_gear == -1 and throttle_input > 0.2 and brake_input < 0.05:
			set_selected_gear(1)
			last_shift_time = now
			return

	if selected_gear > 0:
		if rpm > 0.88 * max_rpm or (higher_gear_torque > cur_torque and rpm > 0.82 * max_rpm):
			shift_up()
		elif selected_gear > 1 and (rpm < 0.46 * max_rpm or (rpm < 0.54 * max_rpm and lower_gear_torque > cur_torque)):
			shift_down()


func set_selected_gear(gear: int) -> void:
	if drivetrain_params == null:
		return
	selected_gear = clampi(gear, -1, drivetrain_params.gear_ratios.size())


func shift_up() -> void:
	if drivetrain_params == null:
		return
	if selected_gear < drivetrain_params.gear_ratios.size():
		selected_gear += 1
		last_shift_time = Time.get_ticks_msec()
		set_selected_gear(selected_gear)


func shift_down() -> void:
	if selected_gear > -1:
		selected_gear -= 1
		last_shift_time = Time.get_ticks_msec()
		set_selected_gear(selected_gear)


func get_gearing() -> float:
	if drivetrain_params == null:
		return 0.0
	if selected_gear > drivetrain_params.gear_ratios.size():
		return 0.0
	if selected_gear > 0:
		return drivetrain_params.gear_ratios[selected_gear - 1] * drivetrain_params.final_drive
	if selected_gear == -1:
		return -drivetrain_params.reverse_ratio * drivetrain_params.final_drive
	return 0.0


func set_input_inertia(value: float) -> void:
	_engine_inertia = value


func differential(torque: float, brake_torque: float, wheels: Array, diff: DiffParameters, delta: float) -> void:
	var diff_state := DIFF_STATE.LOCKED
	var tr1: float = absf(wheels[0].get_reaction_torque())
	var tr2: float = absf(wheels[1].get_reaction_torque())

	var bias := 1.0
	if tr1 >= tr2:
		bias = tr1 / maxf(tr2, 0.001)
	else:
		bias = tr2 / maxf(tr1, 0.001)

	var delta_torque := tr1 - tr2
	var t1 := torque * 0.5
	var t2 := torque * 0.5

	var eff_diff := diff if diff != null else DiffParameters.new()
	var ratio := eff_diff.power_ratio
	if torque * signf(get_gearing()) < 0.0:
		ratio = eff_diff.coast_ratio

	if eff_diff.diff_type == DiffParameters.DIFF_TYPE.OPEN_DIFF:
		diff_state = DIFF_STATE.OPEN
	elif eff_diff.diff_type == DiffParameters.DIFF_TYPE.LOCKED:
		diff_state = DIFF_STATE.LOCKED
	else:
		if absf(delta_torque) > eff_diff.diff_preload and bias >= ratio:
			diff_state = DIFF_STATE.SLIPPING

	match diff_state:
		DIFF_STATE.OPEN:
			var diff_sum := 0.0
			t2 *= _diff_split
			t1 *= (1.0 - _diff_split)
			diff_sum += wheels[0].apply_torque(t1, brake_torque * 0.5, drive_inertia, delta)
			diff_sum -= wheels[1].apply_torque(t2, brake_torque * 0.5, drive_inertia, delta)
			_diff_split = 0.5 * (clampf(diff_sum, -1.0, 1.0) + 1.0)

		DIFF_STATE.SLIPPING:
			_diff_clutch.friction = eff_diff.diff_preload
			var diff_torques := _diff_clutch.get_reaction_torques(
				wheels[0].get_spin(), wheels[1].get_spin(), tr1, tr2, eff_diff.diff_preload * ratio, 0.0
			)
			t1 += diff_torques.x
			t2 += diff_torques.y
			wheels[0].apply_torque(t1, brake_torque * 0.5, drive_inertia, delta)
			wheels[1].apply_torque(t2, brake_torque * 0.5, drive_inertia, delta)

		DIFF_STATE.LOCKED:
			var avg_spin: float = (wheels[0].get_spin() + wheels[1].get_spin()) * 0.5
			wheels[0].set_spin(avg_spin)
			wheels[1].set_spin(avg_spin)
			wheels[0].apply_torque(t1, brake_torque * 0.5, drive_inertia * 0.5, delta)
			wheels[1].apply_torque(t2, brake_torque * 0.5, drive_inertia * 0.5, delta)
			var locked_spin: float = (wheels[0].get_spin() + wheels[1].get_spin()) * 0.5
			wheels[0].set_spin(locked_spin)
			wheels[1].set_spin(locked_spin)


func drivetrain(torque: float, rear_brake_torque: float, front_brake_torque: float, wheels: Array, clutch_input: float, delta: float) -> void:
	var rear_wheels := [wheels[0], wheels[1]]
	var front_wheels := [wheels[2], wheels[3]]

	avg_rear_spin = (wheels[0].get_spin() + wheels[1].get_spin()) * 0.5
	avg_front_spin = (wheels[2].get_spin() + wheels[3].get_spin()) * 0.5

	var gearing := get_gearing()
	if is_zero_approx(gearing):
		return

	drive_inertia = (_engine_inertia + pow(absf(gearing), 2.0) * drivetrain_params.gear_inertia) * (1.0 - clutch_input)
	var drive_torque := torque * gearing

	if drivetrain_params.drivetype == DriveTrainParameters.DRIVE_TYPE.RWD:
		differential(drive_torque, rear_brake_torque, rear_wheels, drivetrain_params.rear_diff, delta)
		front_wheels[0].apply_torque(0.0, front_brake_torque * 0.5, 0.0, delta)
		front_wheels[1].apply_torque(0.0, front_brake_torque * 0.5, 0.0, delta)
		reaction_torque = ((rear_wheels[0].get_reaction_torque() + rear_wheels[1].get_reaction_torque()) * 0.5) / gearing

	elif drivetrain_params.drivetype == DriveTrainParameters.DRIVE_TYPE.FWD:
		differential(drive_torque, front_brake_torque, front_wheels, drivetrain_params.front_diff, delta)
		rear_wheels[0].apply_torque(0.0, rear_brake_torque * 0.5, 0.0, delta)
		rear_wheels[1].apply_torque(0.0, rear_brake_torque * 0.5, 0.0, delta)
		reaction_torque = ((front_wheels[0].get_reaction_torque() + front_wheels[1].get_reaction_torque()) * 0.5) / gearing

	elif drivetrain_params.drivetype == DriveTrainParameters.DRIVE_TYPE.AWD:
		reaction_torque = ((rear_wheels[0].get_reaction_torque() + rear_wheels[1].get_reaction_torque() + front_wheels[0].get_reaction_torque() + front_wheels[1].get_reaction_torque()) * 0.25) / gearing
		var cdiff := drivetrain_params.center_diff if drivetrain_params.center_diff != null else DiffParameters.new()
		match cdiff.diff_type:
			DiffParameters.DIFF_TYPE.LOCKED:
				var avg_spin := (avg_front_spin + avg_rear_spin) * 0.5
				var net_torque := drive_torque
				var combined_inertias := 0.0
				var rolling_res := 0.0
				for w in wheels:
					net_torque += w.get_reaction_torque()
					combined_inertias += w.wheel_inertia
					rolling_res += w.rolling_resistance
				var brake_torque := rear_brake_torque + front_brake_torque
				var spin := 0.0
				if absf(avg_spin) < 5.0 and brake_torque > absf(net_torque):
					spin = 0.0
				else:
					net_torque -= (brake_torque + absf(rolling_res)) * signf(avg_spin)
					spin = avg_spin + delta * net_torque / maxf(drive_inertia + combined_inertias, 0.05)
				for w in wheels:
					w.set_spin(spin)
			DiffParameters.DIFF_TYPE.LIMITED_SLIP:
				var rear_drive := drive_torque * (1.0 - drivetrain_params.center_split_fr)
				var front_drive := drive_torque * drivetrain_params.center_split_fr
				differential(rear_drive, rear_brake_torque, rear_wheels, drivetrain_params.rear_diff, delta)
				differential(front_drive, front_brake_torque, front_wheels, drivetrain_params.front_diff, delta)
			DiffParameters.DIFF_TYPE.OPEN_DIFF:
				differential(drive_torque * 0.5, rear_brake_torque, rear_wheels, drivetrain_params.rear_diff, delta)
				differential(drive_torque * 0.5, front_brake_torque, front_wheels, drivetrain_params.front_diff, delta)
