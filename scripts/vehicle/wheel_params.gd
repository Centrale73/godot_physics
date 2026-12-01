class_name WheelSuspensionParameters
extends Resource

# Adapted from Dechode/Godot-Advanced-Vehicle (MIT License)
# Extended with ShapeCast3D CylinderShape3D camber & fender-well headroom parameters.

@export var tire_model: BaseTireModel
@export var spring_length: float = 0.18
@export var spring_stiffness: float = 52.0
@export var bump: float = 5.2
@export var rebound: float = 6.8
@export var wheel_mass: float = 18.0
@export var anti_roll: float = 18.0

## Negative camber in degrees (tilts top of CylinderShape3D inward to prevent flat-cylinder edge wobble).
@export var camber_deg: float = 1.5

## Extra vertical sweep origin margin inside the fender well above bump-stop so hard landings never start embedded.
@export var cast_headroom: float = 0.16

var ackermann: float = 0.15
