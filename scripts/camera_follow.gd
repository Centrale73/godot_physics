extends Camera3D

# Smooth racing chase camera with view modes (V key):
#   0 = Chase Cam, 1 = Close Action Cam, 2 = Front-Left Wheel Suspension Inspection Cam

@export var target_path: NodePath
@export var follow_distance: float = 5.4
@export var follow_height: float = 1.85
@export var lerp_speed: float = 12.0

var _target: Node3D
var _look_pos: Vector3
var _cam_mode: int = 0


func _ready() -> void:
	if not target_path.is_empty():
		_target = get_node_or_null(target_path) as Node3D
	if _target == null:
		_target = get_parent() as Node3D
	if _target != null:
		_look_pos = _target.global_position
	top_level = true


func _unhandled_input(event: InputEvent) -> void:
	if event.is_action_pressed("SwitchCamera"):
		_cam_mode = (_cam_mode + 1) % 3


func _physics_process(delta: float) -> void:
	if _target == null:
		return

	if _cam_mode == 2:
		# Side wheel-arch inspection camera to watch the ShapeCast3D cylinder over curbs/elevation
		var desired_side := _target.global_position + _target.global_transform.basis * Vector3(-2.15, 0.25, -0.55)
		var focus_wheel := _target.global_position + _target.global_transform.basis * Vector3(-0.78, -0.22, -1.32)
		global_position = global_position.lerp(desired_side, clampf(delta * 18.0, 0.0, 1.0))
		look_at(focus_wheel, Vector3.UP)
		return

	var dist := follow_distance if _cam_mode == 0 else 3.9
	var height := follow_height if _cam_mode == 0 else 1.35

	var flat_back := _target.global_transform.basis.z
	flat_back.y = 0.0
	if flat_back.length_squared() < 0.001:
		flat_back = Vector3.BACK
	else:
		flat_back = flat_back.normalized()

	var desired_pos := _target.global_position + flat_back * dist + Vector3(0.0, height, 0.0)
	global_position = global_position.lerp(desired_pos, clampf(delta * lerp_speed, 0.0, 1.0))

	var look_target := _target.global_position + Vector3(0.0, 0.45, 0.0) - flat_back * 1.8
	_look_pos = _look_pos.lerp(look_target, clampf(delta * (lerp_speed * 1.4), 0.0, 1.0))
	look_at(_look_pos, Vector3.UP)
