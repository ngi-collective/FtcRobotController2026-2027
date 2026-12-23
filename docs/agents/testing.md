# Testing

The suite is deliberately small. Every test costs CI time and upkeep, so a new one has to earn
its place. Running `mise run test` is always required; writing a test is a decision.

## When a change gets a new test

Make the change and run the existing suite. Write a new test only when one of these holds:

- the issue, spec or ticket's Testing Decisions name the seam, or the user asks for one;
- a bug fix has a correct seam that reproduces the bug, and the map below shows no test owning
  that behaviour.

Otherwise the existing suite is the check.

## Where a test goes

1. Find the owning class in the map below and **extend it**: add an assertion to an existing test
   where one already sets up the situation, or a method beside its siblings.
2. Only when nothing in the map owns the behaviour, create a class, and add its line to the map in
   the same commit.

Test through the class's public interface or the unmodified OpMode. Constants, wiring already
exercised by a headless OpMode test, and private helpers are covered by the tests above them.

## Keeping the run fast

`mise run test` should finish in under 30 seconds.

- **Step an OpMode with `simulated/Lockstep`**, not `Thread.sleep`: it runs one OpMode loop per
  simulated tick. It needs an OpMode that calls `telemetry.update()` once in every loop.
- **A class that opens a camera gets its own JVM**, about five seconds to start. Name it
  `simulated/*AcceptanceTest`, or add it to `visionTests` in `TeamCode/build.gradle`. Every other
  class shares one JVM, so it must not leave static state behind.
- **Detach the camera when the test does not look through it**, as `IamYouHeadlessTest` does.
  Drawing frames and searching them for tags is most of a simulated run's cost.

## When behaviour changes

Update or delete the tests that described the old behaviour. Removing an obsolete or duplicate
test is a good result. In your summary, list each test you added or removed with a one-line
reason.

## Map

Source sets under `TeamCode/src/`: `test/` is plain JVM logic, `testSimulated/` runs OpModes
against the simulator (`simulated/` subpackage: real SDK vision), `androidTestSimulated/` needs an
emulator. Package `org.firstinspires.ftc.teamcode` throughout.

### `test/`: logic classes

| Class | Owns |
|---|---|
| `IamYouTest` | `iamyou` drive math: field-centric mecanum, slow mode, stop assist, heading tracking |
| `IamYouLogicTest` | `IamYouLogic`: snap-to-cardinal, driver orientation, acceleration limit, deadzone |
| `MecanumMovementTest` | `MecanumMovement`: joystick → wheel powers for each basic direction |
| `PushBackTest` | `PushBack`: the software brake's push-back, start to hand-back |
| `TractionControlLogicTest` | `TractionControlLogic`: slip detection, power cuts, recovery, odometry trust |
| `IntakeLogicTest` | `IntakeLogic`: trigger ramp, eject, stall unjam |
| `PickupLogicTest` | Pickup target policy: own NECTAR, then POLLEN, never the opponent's NECTAR |
| `PollenTrackerTest` | `PollenTracker`: turning onto POLLEN groups, timeouts, twist limit |
| `BallDetectorTest` | Ball detector: colour classification and range against rendered ground truth |
| `CellAimerTest` | `CellAimer`'s turn command: sign, floor, ceiling, bearing |
| `RaisedCellWatchTest` | `RaisedCellWatch`: facing / looking / behind / no camera from frame timing |
| `LensMountTest` | `LensMount`: undoing the camera's tilt, yaw and roll |
| `ShotSolverTest` | `ShotSolver`: solved shots land in the CELL, range limits, muzzle offset |
| `ScenarioFilesTest` | Committed `TeamCode/scenarios/` files load and stage what they claim |

### `testSimulated/`: OpModes and robot config in the simulator

| Class | Owns |
|---|---|
| `IamYouHeadlessTest` | The `iamyou` TeleOp end to end: init, driving, alliance turn, brake, telemetry |
| `MecanumDrivePoseTest` | Pose under robot-relative `FieldRelativeMecanumTeleOp`: speeds, walls |
| `AllianceHeadingTest` | Which way heading zero faces per alliance |
| `BallCaptureTest` | The pickup robot's mouth collects a ball it drives over |
| `ConfigReloadTest` | Editing `robot-config` takes effect at the next INIT; bad files are survived |
| `PickupConfigTest` | The committed pickup robot config parses and builds |
| `LauncherWiringTest` | `verity.json`'s launcher reaches the simulated flywheel and mouth |
| `LaunchGeometryTest` | `LaunchGeometry`'s copied numbers still match `verity.json` |
| `SimulatedCameraWiringTest` | The configured camera sees tags and balls, and moves with the robot |
| `simulated/SyntheticCameraAcceptanceTest` | An unmodified sample OpMode detects tags through the real SDK |
| `simulated/AimedLauncherAcceptanceTest` | `AimedLauncherTeleOp`: detect, range, shoot, tip the HIVE |
| `simulated/CellAimerAcceptanceTest` | `CellAimer` turns the robot onto the raised CELL by pose |
| `simulated/OpenCvClasspathOrderTest` | openpnp's OpenCV comes before the SDK's on the classpath |

### `androidTestSimulated/`: emulator only (`mise run test-acceptance`)

| Class | Owns |
|---|---|
| `simulated/RealEventLoopAcceptanceTest` | The SDK's own robot start and event loop run a vision OpMode |
