class_name DiffParameters
extends Resource

# Adapted from Dechode/Godot-Advanced-Vehicle (MIT License)

enum DIFF_TYPE {
	LIMITED_SLIP,
	OPEN_DIFF,
	LOCKED,
}

@export var diff_preload: float = 65.0
@export var power_ratio: float = 2.2
@export var coast_ratio: float = 1.3
@export var diff_type: DIFF_TYPE = DIFF_TYPE.LIMITED_SLIP
