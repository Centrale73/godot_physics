# Godot 4 Jolt ShapeCast3D Racing Physics

Low-poly racing car controller and undulating road test circuit for **Godot 4.7 + Jolt Physics**, built on [Dechode/Godot-Advanced-Vehicle](https://github.com/Dechode/Godot-Advanced-Vehicle) and upgraded from `RayCast3D` to volumetric `ShapeCast3D` (`CylinderShape3D`) wheel sweeps.

## Controls

| Action | Keyboard | Gamepad |
| :--- | :--- | :--- |
| Throttle / Brake | `W` / `S` or `Up` / `Down` | `RT` / `LT` |
| Steer Left / Right | `A` / `D` or `Left` / `Right` | Left Stick |
| Handbrake | `Space` | `B` |
| Shift Up / Down | `E` / `Q` (or `X` / `Z`) | `RB` / `X` |
|Clutch | `Shift` or `C` | `LB` |
| Toggle Auto / Manual | `M` | `Y` |
| Switch Camera (Chase / Action / Wheel Arch) | `V` | `Select` |
| Reset Car to Start Grid | `R` | `Start` |

Tip: Enable **Debug -> Visible Collision Shapes** in the Godot Editor before pressing `F5` to watch the cyan `ShapeCast3D` `CylinderShape3D` wheel sweeps compress over curbs and elevation changes in real time (press `V` twice for the close-up wheel-arch inspection camera).

## ShapeCast3D + CylinderShape3D Physics Upgrades

1. **Symmetric Negative Camber (`camber_deg`) + Hub-Aligned Force Offset**: Each wheel's `CylinderShape3D` is tilted top-inward (`~1.5 deg`) while its `target_position` is inverse-transformed to sweep purely along the vertical strut axis (`-Y`), and normal/tire forces act at the hub-projected contact patch to eliminate flat-cylinder rim-to-rim GJK oscillation.
2. **Fender-Well Sweep Headroom (`cast_headroom`) + Chassis Exception**: `WheelCast` starts `0.16 m` above full bump-stop inside the wheel well (higher than the chassis belly collider) and registers `add_exception(car)`, preventing embedded-origin tunneling on hard landings.
3. **Analytical Damper Velocity & Semi-Implicit Wheel Spin**: Suspension damping velocity is computed analytically via `-world_vel.dot(normal)` to avoid differentiating quantized Jolt `safe_fraction` steps, and wheel spin integration clamps stiff tire relaxation overshoot at 120 Hz.
4. **Slope-Tangent Tire Force Projection**: Longitudinal and lateral Pacejka/Curve/Brush forces are projected onto the local road contact plane so uphill climbs and cambered corners transfer traction cleanly.

## Project Layout

- `assets/models/` — Custom low-poly `.glb` meshes (`low_poly_chassis.glb`, `low_poly_wheel.glb`, `low_poly_track.glb`).
- `scenes/world.tscn` — Main runnable circuit scene with lighting, sky, road/grass trimesh colliders, and car on the grid.
- `scenes/vehicle/race_car.tscn` — `RigidBody3D` vehicle with 4 `ShapeCastSuspension` wheel assemblies and telemetry HUD.
- `scripts/vehicle/` — `base_car.gd`, `shapecast_suspension.gd`, `drivetrain.gd`, `clutch.gd`, and `tire_models/`.
- `resources/` — Tunable `.tres` vehicle setup (`low_poly_racer_setup.tres`) and tire curves.
