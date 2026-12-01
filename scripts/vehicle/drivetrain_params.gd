class_name DriveTrainParameters
extends Resource

# Adapted from Dechode/Godot-Advanced-Vehicle (MIT License)

enum DRIVE_TYPE {
	FWD,
	RWD,
	AWD,
}

@export var drivetype: DRIVE_TYPE = DRIVE_TYPE.RWD
@export var gear_ratios: Array[float] = [3.15, 2.28, 1.76, 1.39, 1.13, 0.94]
@export var final_drive: float = 3.75
@export var reverse_ratio: float = 3.6
@export var gear_inertia: float = 0.09
@export var automatic: bool = true

@export var rear_diff: DiffParameters
@export var front_diff: DiffParameters
@export var center_diff: DiffParameters

@export var center_split_fr: float = 0.38
