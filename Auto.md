# BioBuzz Auto Strategy

Every OpMode comes in a red and a blue version. Blue runs red's route rotated half a turn about
the centre of the field. Directions below are red's: our GARDEN is the Southwest corner for red
and the Northeast corner for blue.

Where the robot starts:

- **Left**: back against the audience wall, facing the raised CELL. This is already a shooting
  position.
- **Right**: back against the rear wall, facing the lowered CELL. This is not a shooting position.

All OpModes end in PARK, in the LOADING ZONE.

## Rules for every OpMode

### The clock

Every OpMode times itself from START against the 30 second AUTO. Before starting a trip, it
checks that the trip, its shot and parking still fit in the time left. If they don't, it skips the
trip and parks. Parking always comes first.

### Collecting

The intake only reaches the inner side of the robot. The garden pollen sits in a line against the
wall, so sweep at an angle toward the wall: the line then passes through the intake, not under
the outer edge of the chassis.  

### FLOWER

After the garden, go to the FLOWER on our alliance wall only if there is time. If there is no
time, skip the FLOWER and park. After a garden trip there is usually not enough time, so expect
the FLOWER to be skipped most of the time.

### PARK

- Take up about half of the LOADING ZONE: the half closer to where this OpMode starts (the
  audience end for Left, the rear end for Right).
- Finish with the front of the robot, where the intake is, facing away from the start position.

### Every shot

- Settle on the shooting spot, pressed against the wall, before shooting. The robot cannot shoot
  while moving.
- Spin the flywheel up before feeding.

## OpMode 1) If we're in shooting position first (`RedLeft`, `BlueLeft`)

1) Shoot preloaded pollen (balls)
2) Go to Southwest corner (team garden)
3) Engage Intake to ingest pollen
4) Return to starting position
5) Shoot loaded pollen
6) If there is time: go to the FLOWER, intake, return, shoot
7) Park when done or when we are approaching 30 seconds

## OpMode 2) If we're not in shooting position first (`RedRight`, `BlueRight`)

1) Drive off the rear wall and around the HIVE to the Left shooting position
2) Shoot preloaded pollen
3) Go to Southwest corner (team garden)
4) Engage Intake to ingest pollen
5) Return to the Left shooting position
6) Shoot loaded pollen
7) If there is time: go to the FLOWER, intake, return, shoot
8) Park when done or when we are approaching 30 seconds

## OpMode 3) Preload only (`… Preload`)

Use this when our partner needs the field.

1) Left only: shoot preloaded pollen from where we start, right away
2) Right only: wait until 15 seconds, then shoot preloaded pollen from where we start (at the
   lowered CELL)
3) Park

## OpMode 4) Tip-aware (`… Tip-Aware`, Left and Right)

The same as OpModes 1 and 2, but it shoots at whichever CELL is raised, which changes if the
HIVE tips. OpModes 1 and 2 don't react to a tip; that is what this OpMode is for.

There is a separate OpMode for every side, so the selected OpMode tells it both where it starts
and which side the raised CELL faces. It doesn't use the camera for that during INIT.

1) Start where the selected OpMode says
2) At START, drive around the HIVE if needed so that we are on the raised CELL's side
3) Before every shot, look again. If the CELL has turned away, drive around to the other side,
   but only once per shot and only with at least 18 seconds left. Otherwise skip the shot and park
4) Shoot preloaded pollen
5) Collect only from the Left (audience) side, and only if there is time:
   1) Team garden: go there, intake, come back, shoot
   2) FLOWER on our alliance wall: go there, intake, come back, shoot. Skip it if there is no
      time
6) Park

If the camera sees nothing before a shot, keep to the side the selected OpMode gave.

## OpMode 5) Tip-aware preload (`RedRightTipAwarePreload`, `BlueRightTipAwarePreload`)

Right starts only. A Left start doesn't need this, because the raised CELL already faces it,
so use OpMode 3 there.

1) Start where the selected OpMode says. As in OpMode 4, the selection also gives the raised
   CELL's side
2) At START, drive around to the raised CELL's side if needed
3) Wait until 15 seconds
4) Shoot preloaded pollen
5) Park

## Not part of this strategy

- `SweepAndShootAuto` is a demo for the sim.

## How the code does it

This section is for whoever changes the AUTO code.

### The Pedro AUTOs

- **All 14 are two classes.** `pedroPathing/AllianceAuto` runs OpModes 1–3 (`Routine.FULL`,
  `Routine.PRELOAD_AND_PARK`) and `pedroPathing/TipAwareAuto` runs OpModes 4 and 5. Each OpMode is
  a one-line subclass naming its alliance, start and routine. `Routine.PARK` (drive straight to
  the LOADING ZONE, fire nothing) exists but no OpMode uses it.
- **One route, written in red's numbers.** Blue turns it half a turn about field centre. Pedro
  inches are the field frame plus 72, so red is `x < 72` and the walls are at 1.5 and 142.5 (the
  field is 141 in). Every path keeps the whole chassis, turns included, clear of the rear-wall
  FLOWER and the HIVE frame's foot bar, and no path crosses to the other half.
- **The intake, the flywheel and the camera are all on the front.** A robot shooting faces the
  HIVE with its back to the wall, and a robot collecting drives intake first.
- **Every shot is taken against the wall.** Paths back to a shot end an inch off it (`SHOOT`).
  The shot then settles on `FRONT_WALL_SHOT` or `REAR_WALL_SHOT`, 0.4 in inside the wall, so the
  follower holds the chassis flat against it: within 0.75 in for 0.25 s, giving up after 1.5 s.
  `shootCommand` then spins the flywheel up for at least 0.5 s before staging feeds for 3 s.
- **Each path gives up after 5 s**, so a robot held short by a wall still reaches the end. The
  OpMode ends itself when the routine does.
- **The clock:** a trip starts only if `GARDEN_TRIP_MS` or `FLOWER_TRIP_MS` plus `PARK_MS`
  still fits in what is left of 30 s.
- **The GARDEN sweep** drives from `GARDEN_ENTRY` to `GARDEN_END` with the intake angled 20°
  toward the audience wall, ending in the corner, then backs out to `GARDEN_CLEAR` before turning.
- **PARK:** `PARK_LEFT` (10, 104), facing the rear wall, for a Left start; `PARK_RIGHT`
  (10, 112), facing the audience, for a Right start. A path that has to turn finishes the turn
  halfway, before the stretch beside the red wall where there is no room to turn.
- **Measured in the sim:** Left `FULL` does the GARDEN and finishes in about 23 s; the FLOWER
  never fits. Right `FULL` has 16 s left after its first shot, which is not enough for the GARDEN,
  so it parks and finishes in about 18 s. Preload Left takes 11 s, Preload Right 25 s.

### Tip-aware

- **A camera can only confirm that a HIVE faces it**, so `RaisedCellWatch` reads "tipped away" as
  frames arriving with no raised cluster in them. A camera sending no frames is never read as a
  TIP; anything blocking the view is.
- The camera is not read during INIT: at START the raised CELL is taken to face the front, the
  match-start arrangement. The camera is opened but only detects during the look before a shot,
  and is closed before PARK.
- Before every shot it looks again. Turned away with 18 s left, it drives round (7–8 s); with
  less, it parks without shooting. Trips are timed against `GARDEN_TRIP_MS`, `FLOWER_TRIP_MS` and
  `PARK_MS`. In practice the FLOWER trip never fits after the GARDEN one.

### Watching one in the dashboard

`mise run dashboard`, load `match-setup` (or `tipped-match-setup`), pick the AUTO, drag the robot
to the `dashboard` line of its INIT telemetry (metres), and press START. The dashboard keeps the
robot where the last run left it, so drag it back before every run. The OpMode ends itself, and
the dashboard resets the balls when it does.

### `SweepAndShootAuto`, the sim demo

Run `mise run dashboard --scenario auto-sweep`, pick **Auto: sweep and shoot**, drag the robot onto
the start square the INIT telemetry names (`x -0.55, y -1.43, heading 90`), and press START. Nine
seconds later the score reads `RED 20 (1 TIP)`. Five timed steps, no vision, no odometry.

- **It aims off the field drawing, not off a camera.** It starts on a known square facing a known
  direction, so the range is arithmetic before the robot moves. Same `ShotSolver`, different
  source of range. Set it down half a metre out and every ball lands on the tiles.
- **It slides sideways rather than driving at the balls**: forward motion ruins a shot. Two rows,
  because the mouth reaches 24 cm and the bumper is at 20, so the band a ball can sit in without
  being shoved along is one ball wide.
- **It never ends.** A dashboard session rebuilds the field when an OpMode stops, so its last step
  is `while (opModeIsActive())` holding still, as a real AUTO waits for the buzzer.
- It keeps the hub's default flywheel gains: with `shootCommand.VELOCITY_PIDF` its timed sweep
  stops tipping the HIVE.
