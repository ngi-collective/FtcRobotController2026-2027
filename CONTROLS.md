# CONTROLS 
The settled controls for the driver controller and the assistant driver controller.

## Gamepad 1 (Main Driver)
Left Joystick X: Strafing
Left Joystick Y: Forward/Backward

Right Joystick X: Yaw

Right Trigger: Shoot Pollen
Left Trigger: Slow movement

Right Bumper: Intake inward
Left Bumper: Intake reverse

X: Aim assist on/off
B: Staging backwards, away from the flywheel (hold)

## Gamepad 2 (Assistant Driver)
Left Joystick X: Strafing
Left Joystick Y: Forward/Backward

Right Joystick X: Yaw

Touchpad (Home Button): IMU/Heading Reset

D-Pad Up: Set driver position North (relative to front)
D-Pad Down: Set driver position South (relative to front)
D-Pad Left: Set driver position West (relative to front)
D-Pad Right: Set driver position East (relative to front)

Start (Options): Zero heading only (the way the robot faces becomes North)

## Before START (Gamepad 1)
X: Blue alliance
B: Red alliance

## Notes
- When person on gamepad 2 starts movement through joysticks, all input on gamepad 1 should cease for 1000ms.
- When gamepad 1 presses right trigger to shoot pollen, the software break should automatically engage while shooting. (should not be a seperate functionality/button.)
- Player should still be able to move the bot using joysticks while software break is engaged.
- Shooting pollen includes staging; it should move staging forward when right trigger is pressed.
- Staging should move backwards with Intake reverse (Left Bumper)