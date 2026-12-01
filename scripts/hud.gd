extends CanvasLayer

@onready var car: BaseCar = get_parent() as BaseCar
@onready var telemetry_label: Label = $PanelContainer/MarginContainer/TelemetryLabel as Label


func _process(_delta: float) -> void:
	if car == null or telemetry_label == null:
		return

	var gear_str := "N"
	var g := car.drivetrain.selected_gear
	if g == -1:
		gear_str = "R"
	elif g > 0:
		gear_str = str(g)

	var mode_str := "AUTO" if car.car_params.drivetrain_params.automatic else "MANUAL"
	var assist_str := ("ON [TC]" if car.tc_active else "ON") if car.car_params.assists_enabled else "OFF (RAW)"
	var fl := car.wheel_fl
	var fr := car.wheel_fr
	var bl := car.wheel_bl
	var br := car.wheel_br

	telemetry_label.text = (
		"SPEED: %3d km/h   |   GEAR: %s (%s)   |   RPM: %4d\n" % [int(round(car.chassis_speed_kmh)), gear_str, mode_str, int(round(car.rpm))]
		+ "ASSISTS: %-8s |   SIDESLIP: %+5.1f deg   |   ELEV: %+5.2f m\n" % [assist_str, car.sideslip_deg, car.global_position.y]
		+ "SHAPECAST SUSPENSION (Compression mm | Load N | Surface | Temp C)\n"
		+ "  FL: %5.1f mm | %5.0f N | %-6s | %4.1f C\n" % [fl.spring_load_mm, fl.y_force, fl.surface_name, fl.tire_model.tire_temp]
		+ "  FR: %5.1f mm | %5.0f N | %-6s | %4.1f C\n" % [fr.spring_load_mm, fr.y_force, fr.surface_name, fr.tire_model.tire_temp]
		+ "  BL: %5.1f mm | %5.0f N | %-6s | %4.1f C\n" % [bl.spring_load_mm, bl.y_force, bl.surface_name, bl.tire_model.tire_temp]
		+ "  BR: %5.1f mm | %5.0f N | %-6s | %4.1f C\n" % [br.spring_load_mm, br.y_force, br.surface_name, br.tire_model.tire_temp]
		+ "\n[W/S or Up/Down] Throttle/Brake  [A/D or Left/Right] Steer  [Space] Handbrake\n"
		+ "[T] Stability Assists  [M] Auto/Manual  [E/Q] Shift  [V] Camera  [R] Reset"
	)
