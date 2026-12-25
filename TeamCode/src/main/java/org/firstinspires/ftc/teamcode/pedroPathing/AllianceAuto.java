package org.firstinspires.ftc.teamcode.pedroPathing;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static org.firstinspires.ftc.teamcode.IntakeCommands.startIntake;
import static org.firstinspires.ftc.teamcode.IntakeCommands.stopIntake;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.iamyou;
import org.firstinspires.ftc.teamcode.shootCommand;

/**
 * OpModes 1&ndash;3 of {@code Auto.md}. {@link Routine#FULL}: shoot the pre-loads, then the GARDEN
 * and the alliance-wall FLOWER one at a time, each followed by a shot and each only if it, a shot
 * and the PARK still fit in the 30 s ({@link #fits}); then PARK.
 * {@link Routine#PRELOAD_AND_PARK}: shoot the pre-loads from where the robot was set down and
 * PARK; a Right start waits 15 s first. {@link Routine#PARK}: PARK at once, without shooting.
 * Every routine PARKs in the half of the LOADING ZONE nearer its start, intake facing away from
 * it. The OpMode ends when the routine does.
 *
 * <h2>Frame</h2>
 *
 * <p>Pedro inches, which is the FTC field frame moved so its corner is the origin:
 * {@code pedro = field + 72}, heading unchanged. Red is the {@code x < 72} half, the audience is
 * {@code y = 0}. The interior is 141&nbsp;in, not 144 ({@code robot-config/field.json}), so the
 * walls are at 1.5 and 142.5. Every pose below is written for red; blue is the same route turned
 * half a turn about the field's centre, which is the field's own symmetry.</p>
 *
 * <p>The intake, the flywheel and the camera are all on the front, so a robot shooting faces the
 * HIVE with its back to the wall, and a robot collecting drives intake first.</p>
 *
 * <h2>Where things are, for red (manual figure 9-2)</h2>
 *
 * <ul>
 *   <li>The raised CELL opens toward the audience; the lowered one, toward the rear wall.</li>
 *   <li>GARDEN: the audience-wall corner, x 1.5&ndash;24. Its four POLLEN start in a line against
 *       the audience wall from the corner, centres 2.9&nbsp;in off it.</li>
 *   <li>LOADING ZONE: on the red wall, y 96&ndash;120, 11&nbsp;in deep.</li>
 *   <li>FLOWERs: (4, 48.6) on the red wall, retrieval opening facing +x, and (48.6, 140) on the
 *       rear wall. Only the red-wall one is collected from; nothing else is driven near.</li>
 *   <li>HIVE frame: its foot bar runs along x&nbsp;=&nbsp;48 from y&nbsp;52 to 92. Every path keeps
 *       the whole chassis, turning included, out of x&nbsp;47&ndash;97 over that span.</li>
 * </ul>
 *
 * <p>No path puts any corner of the chassis past x&nbsp;=&nbsp;72.</p>
 */
public abstract class AllianceAuto extends LinearOpMode {

    /** Where this OpMode is set down, which decides whether it must first drive to its shot. */
    public enum Start {
        /** Against the audience wall, facing the raised CELL: the first shot is from here. */
        FACING_RAISED_CELL,
        /** Against the rear wall, facing the lowered CELL: it drives round the HIVE to shoot. */
        BEHIND_LOWERED_CELL
    }

    /** What the OpMode does once it is moving. */
    public enum Routine {
        /** Shoot, sweep the GARDEN, shoot again, PARK. */
        FULL,
        /**
         * Shoot the pre-loads and PARK, nothing else, shooting from where the robot was set down.
         * A Right start first waits {@link #PRELOAD_RIGHT_DELAY_MS}, leaving the field to its
         * partner.
         */
        PRELOAD_AND_PARK,
        /** Drive straight to the LOADING ZONE and PARK, firing nothing, from either start. */
        PARK
    }

    /** Blue's starts and paths are red's turned half a turn about the field's centre. */
    protected static final PoseFactory RED = PoseFactory.degrees();
    protected static final PoseFactory BLUE = PoseFactory.degrees().mirrorAroundPoint(72.0, 72.0);

    // Red poses. A chassis is 15.75 in long and 15 in wide, so its centre is 7.9 in off a wall it
    // backs onto and 7.5 in off one it is side-on to; turning in place needs 10.9 in of room.

    /**
     * Against the audience wall, back to it and facing the raised CELL: RedLeft's start and its
     * first shot.
     */
    static final double[] FRONT_START = {56.0, 9.5, 90.0};

    /**
     * Where a drive back to the audience-side shot ends: an inch off the wall, so a path can
     * finish without driving into it. The shot itself is taken from {@link #FRONT_WALL_SHOT}.
     */
    static final double[] SHOOT = {56.0, 10.5, 90.0};

    /**
     * Every audience-side shot is taken here: 0.4 in inside the wall, so the follower holds the
     * chassis pressed against it rather than balancing an inch off it. The wall, not the
     * controller, then fixes the range and the heading for the shot.
     */
    static final double[] FRONT_WALL_SHOT = {56.0, 9.0, 90.0};

    /** The same against the rear wall, behind {@link #REAR_START}. */
    static final double[] REAR_WALL_SHOT = {62.0, 135.0, 270.0};

    /**
     * Against the rear wall, back to it and facing the lowered CELL, clear of the rear-wall
     * FLOWER at x 48.6.
     */
    static final double[] REAR_START = {62.0, 134.5, 270.0};

    /** Far enough off the rear wall and the FLOWER to turn, and left of the HIVE frame. */
    static final double[] REAR_CLEAR = {40.0, 116.0, 270.0};

    /**
     * Where the GARDEN sweep starts: up off the audience wall, intake angled 20 degrees toward it.
     *
     * <p>The POLLEN sit in a line against the audience wall from the corner (centres y 2.9, x
     * 2.9&ndash;11.3) and the intake does not reach the chassis's outer edge, so driving
     * straight along the wall would pass the line under the bumper. Angled toward the wall, the
     * line runs into the intake instead (Auto.md, Collecting).</p>
     */
    static final double[] GARDEN_ENTRY = {30.0, 18.0, 200.0};

    /**
     * Where the sweep ends, still angled: the nearest bumper corner 0.3 in off the audience wall
     * and the nose 0.5 in off the red wall.
     */
    static final double[] GARDEN_END = {12.0, 11.5, 200.0};

    /** Backed off the GARDEN far enough to turn round toward {@link #SHOOT}. */
    static final double[] GARDEN_CLEAR = {30.0, 24.0, 200.0};

    /**
     * Facing the red-wall FLOWER, bumper half an inch off its rings.
     *
     * <p>The intake reaches 0.4&ndash;2.7&nbsp;in past the bumper, which puts it across the
     * retrieval opening at the bottom where the FLOWER's POLLEN rest.</p>
     */
    static final double[] AT_FLOWER = {15.3, 48.6, 180.0};

    /** How long the intake runs at the FLOWER, in milliseconds, to empty its retrieval opening. */
    static final double FLOWER_DWELL_MS = 1500.0;

    /**
     * PARK for a Left start: the audience half of the LOADING ZONE (y 96&ndash;120), side an inch
     * off the red wall, intake facing away from the start, toward the rear wall (Auto.md, PARK).
     */
    static final double[] PARK_LEFT = {10.0, 104.0, 90.0};

    /** PARK for a Right start: the rear half, intake facing away from it, toward the audience. */
    static final double[] PARK_RIGHT = {10.0, 112.0, 270.0};

    /** Longest the final heading correction at PARK may take, in milliseconds. */
    static final long TURN_MAX_MS = 2000;

    /** Holds a pose until the heading is within 5 degrees of it, or {@link #TURN_MAX_MS}. */
    static Command turnTo(Follower follower, Pose target) {
        long[] started = {0};
        return Command.build()
                .setStart(() -> {
                    follower.hold(target);
                    started[0] = System.currentTimeMillis();
                })
                .setDone(() -> Math.abs(Math.IEEEremainder(
                        follower.pose().heading() - target.heading(), 2 * Math.PI))
                        < Math.toRadians(5)
                        || System.currentTimeMillis() - started[0] >= TURN_MAX_MS);
    }

    /**
     * Longest any one path may take, in milliseconds: about twice what each takes in the sim.
     *
     * <p>A path ends when the follower reaches the end of it, and a robot set down a few inches
     * off its start square can be held short of that end by a wall forever. Each path gives up
     * after this long so the routine always runs to its end.</p>
     */
    static final double PATH_TIMEOUT_MS = 5000.0;

    /**
     * Longest the GARDEN sweep may take, in milliseconds. It drives 18 in in about 1.3 s, but the
     * line of POLLEN jams between the bumper and the alliance wall and holds the robot about
     * 1.5 in short of the end: under {@link #PATH_TIMEOUT_MS} it then sat pushing for 5 s, which
     * was most of a Right start's margin on 30 s.
     */
    static final double SWEEP_TIMEOUT_MS = 2000.0;

    /**
     * Longest the long leg round the HIVE may take, in milliseconds: it takes about 5 s on its
     * own, and cut short at {@link #PATH_TIMEOUT_MS} it left the robot shooting from wherever it
     * had got to.
     */
    static final double AROUND_HIVE_TIMEOUT_MS = 8000.0;

    /**
     * Longest the drive to the LOADING ZONE may take, in milliseconds. It is the longest path,
     * about 4 s, and a park cut short scores nothing; the end of the AUTO is the real limit.
     */
    static final double PARK_TIMEOUT_MS = 8000.0;

    /** An AUTO is 30 s; every trip is timed against this from START. */
    static final long AUTO_MS = 30_000;

    /** From {@link #SHOOT} to the GARDEN, the sweep, and back, in ms: 5.3 s in the sim. */
    static final long GARDEN_TO_FRONT_MS = 7_000;

    /**
     * To the FLOWER, {@link #FLOWER_DWELL_MS} of intake, and back, in milliseconds. Estimated from
     * the legs' sim times (about 3.5 s each way): after a GARDEN trip there is never this much
     * left, so no run has reached it.
     */
    static final long FLOWER_TRIP_MS = 8_500;

    /** Settling, a look and the flywheel's spin-up before a ball is fed, in milliseconds. */
    static final long BEFORE_FEEDING_MS = 1_500;

    /** Least feeding worth a trip, in milliseconds: about half the balls. */
    static final long MIN_FEED_MS = 3_000;

    /** From either shooting spot to the LOADING ZONE, in milliseconds: up to 3.4 s in the sim. */
    static final long PARK_MS = 5_000;

    /** Whether a trip of that length, a shot worth taking and the PARK fit in what is left. */
    static boolean fits(long tripMs, long remainingMs) {
        return remainingMs >= tripMs + BEFORE_FEEDING_MS + MIN_FEED_MS + PARK_MS;
    }

    /** Close enough to a shooting spot to shoot from, in inches. */
    static final double SETTLED_INCHES = 0.75;

    /** How long it must stay that close, in milliseconds, to count as settled. */
    static final long SETTLED_FOR_MS = 250;

    /** Longest it waits to settle on a shooting spot, in milliseconds. */
    static final long SETTLE_MAX_MS = 1500;

    /**
     * How long a Right start waits before it moves on {@link Routine#PRELOAD_AND_PARK}.
     *
     * <p>15 s, 8 s of shot from the start and 3 s to PARK: 26 s of a 30 s AUTO.</p>
     */
    static final double PRELOAD_RIGHT_DELAY_MS = 15000.0;

    static final double METRES_PER_INCH = 0.0254;

    private final PoseFactory alliance;
    private final Start startSpot;
    private final Routine routine;
    private final Pose start;

    private Follower follower;
    private DcMotorEx flywheel;
    private DcMotorEx intake;
    private CRServo staging;
    private CRServo intakeServoLeft;
    private CRServo intakeServoRight;
    private ElapsedTime sinceStart;

    private String step = "waiting for START";

    /**
     * @param alliance {@link #RED} or {@link #BLUE}
     * @param startSpot where the robot is set down
     * @param routine what it does
     */
    protected AllianceAuto(PoseFactory alliance, Start startSpot, Routine routine) {
        this.alliance = alliance;
        this.startSpot = startSpot;
        this.routine = routine;
        start = pose(alliance, startSpot == Start.FACING_RAISED_CELL ? FRONT_START : REAR_START);
    }

    static Pose pose(PoseFactory alliance, double[] red) {
        return alliance.of(red[0], red[1], red[2]);
    }

    private void runRoutine() {
        boolean left = startSpot == Start.FACING_RAISED_CELL;
        if (routine == Routine.PRELOAD_AND_PARK && !left) {
            mark("waiting 15 s");
            run(waitMs(PRELOAD_RIGHT_DELAY_MS));
        }
        if (routine == Routine.FULL && !left) {
            mark("driving round the HIVE");
            Pose rearClear = pose(alliance, REAR_CLEAR);
            Pose shoot = pose(alliance, SHOOT);
            // Straight off the rear wall first, so the turn happens away from it and the FLOWER,
            // then down the red wall side at x 26, well left of the frame, turning to face the HIVE.
            drive(Paths.curve(start, alliance.of(62, 124, 0), rearClear).constant(start));
            drive(Paths.curve(rearClear, alliance.of(26, 100, 0), alliance.of(26, 30, 0), shoot)
                    .linear(rearClear, shoot), AROUND_HIVE_TIMEOUT_MS);
        }
        // A pre-load or park-only routine shoots and parks from where it was set down.
        boolean front = left || routine == Routine.FULL;
        boolean empty = false;
        if (routine != Routine.PARK) {
            mark("shooting the pre-loads");
            empty = shoot(front);
        }
        if (routine == Routine.FULL) {
            // One collection per shot, each only if it, a shot and the PARK still fit, and never
            // on top of balls that were not shot: a robot may hold four (G407).
            if (empty && fits(GARDEN_TO_FRONT_MS, remainingMs())) {
                collectFromGarden();
                mark("shooting the GARDEN's POLLEN");
                empty = shoot(true);
            }
            if (empty && fits(FLOWER_TRIP_MS, remainingMs())) {
                collectFromFlower();
                mark("shooting the FLOWER's POLLEN");
                shoot(true);
            }
        }
        mark("parking in the LOADING ZONE");
        Pose here = front ? pose(alliance, SHOOT) : start;
        drive(toPark(alliance, here, front, left), PARK_TIMEOUT_MS);
        run(turnTo(follower, parkSpot(alliance, left)));
        step = "done";
    }

    /** From {@link #SHOOT}: the GARDEN's line of POLLEN, angled toward the wall, and back. */
    private void collectFromGarden() {
        mark("sweeping the GARDEN");
        drive(toGarden(alliance, pose(alliance, SHOOT)));
        run(startIntake(intake, intakeServoLeft, intakeServoRight));
        drive(sweepGarden(alliance), SWEEP_TIMEOUT_MS);
        run(stopIntake(intake, intakeServoLeft, intakeServoRight));
        mark("returning to shoot");
        drive(gardenToClear(alliance));
        drive(clearToShot(alliance));
    }

    /** From {@link #SHOOT}: the alliance-wall FLOWER's retrieval opening, and back. */
    private void collectFromFlower() {
        mark("collecting from the FLOWER");
        drive(toFlower(alliance, pose(alliance, SHOOT)));
        run(startIntake(intake, intakeServoLeft, intakeServoRight));
        run(waitMs(FLOWER_DWELL_MS));
        run(stopIntake(intake, intakeServoLeft, intakeServoRight));
        mark("returning to shoot");
        drive(flowerToShot(alliance));
    }

    private long remainingMs() {
        return AUTO_MS - (long) sinceStart.milliseconds();
    }

    // The legs both AUTO classes drive, in red's numbers through the alliance's PoseFactory.

    /** Up off the wall to turn round, then back down toward the GARDEN, angled at the wall. */
    static Path toGarden(PoseFactory alliance, Pose from) {
        Pose entry = pose(alliance, GARDEN_ENTRY);
        return Paths.curve(from, alliance.of(56, 30, 0), alliance.of(36, 28, 0), entry)
                .linear(from, entry);
    }

    static Path sweepGarden(PoseFactory alliance) {
        Pose entry = pose(alliance, GARDEN_ENTRY);
        return Paths.line(entry, pose(alliance, GARDEN_END)).constant(entry);
    }

    /** Straight back off both walls before turning: the sweep ends in the corner. */
    static Path gardenToClear(PoseFactory alliance) {
        Pose end = pose(alliance, GARDEN_END);
        return Paths.line(end, pose(alliance, GARDEN_CLEAR)).constant(end);
    }

    static Path clearToShot(PoseFactory alliance) {
        Pose clear = pose(alliance, GARDEN_CLEAR);
        Pose shoot = pose(alliance, SHOOT);
        return Paths.curve(clear, alliance.of(50, 28, 0), shoot).linear(clear, shoot);
    }

    static Path toFlower(PoseFactory alliance, Pose from) {
        Pose atFlower = pose(alliance, AT_FLOWER);
        return Paths.curve(from, alliance.of(44, 26, 0), alliance.of(30, 44, 0), atFlower)
                .linear(from, atFlower);
    }

    static Path flowerToShot(PoseFactory alliance) {
        Pose atFlower = pose(alliance, AT_FLOWER);
        Pose shoot = pose(alliance, SHOOT);
        return Paths.curve(atFlower, alliance.of(30, 44, 0), alliance.of(44, 26, 0), shoot)
                .linear(atFlower, shoot);
    }

    /** {@link #PARK_LEFT} or {@link #PARK_RIGHT}: the half of the zone nearer the start. */
    static Pose parkSpot(PoseFactory alliance, boolean leftStart) {
        return pose(alliance, leftStart ? PARK_LEFT : PARK_RIGHT);
    }

    /**
     * To the PARK spot from a shot on either side. From the audience side: out to x 30 before
     * climbing past the FLOWER and the HIVE frame. From the rear wall: straight off it, then
     * across behind the frame. Any turn is finished by 80% of the way, before the last stretch
     * beside the red wall where there is no room to turn.
     */
    static Path toPark(PoseFactory alliance, Pose from, boolean fromFront, boolean leftStart) {
        Pose park = parkSpot(alliance, leftStart);
        Path path = fromFront
                ? Paths.curve(from, alliance.of(30, 30, 0), alliance.of(20, 90, 0), park)
                : Paths.curve(from, alliance.of(62, 120, 0), alliance.of(30, 112, 0), park);
        return Math.abs(Math.IEEEremainder(from.heading() - park.heading(), 2 * Math.PI)) < 1e-6
                ? path.constant(park) : path.linear(from, park, 0.5);
    }
    /**
     * Holds a spot until the robot has stayed within {@link #SETTLED_INCHES} of it for
     * {@link #SETTLED_FOR_MS}, or for {@link #SETTLE_MAX_MS}. A path can end, or time out, a few
     * inches short of its end, and this robot cannot shoot on the move. Staying inside, not just
     * passing through: a robot arriving at speed crosses the spot and overshoots.
     */
    static Command settleAt(Follower follower, Pose spot) {
        long[] started = {0};
        long[] insideSince = {-1};
        return Command.build()
                .setStart(() -> {
                    follower.hold(spot);
                    started[0] = System.currentTimeMillis();
                    insideSince[0] = -1;
                })
                .setDone(() -> {
                    long now = System.currentTimeMillis();
                    boolean inside = Math.hypot(follower.pose().x() - spot.x(),
                            follower.pose().y() - spot.y()) < SETTLED_INCHES;
                    if (!inside) {
                        insideSince[0] = -1;
                    } else if (insideSince[0] < 0) {
                        insideSince[0] = now;
                    }
                    return (inside && now - insideSince[0] >= SETTLED_FOR_MS)
                            || now - started[0] >= SETTLE_MAX_MS;
                });
    }

    /**
     * Settles pressed against the wall on that side, then shoots, for as long as leaves
     * {@link #PARK_MS} to park.
     *
     * @return false if staging ran for less than {@link shootCommand#EMPTY_MS}, so balls may still
     *     be aboard
     */
    private boolean shoot(boolean front) {
        run(settleAt(follower, pose(alliance, front ? FRONT_WALL_SHOT : REAR_WALL_SHOT)));
        shootCommand shot = new shootCommand(flywheel, staging);
        run(race(shot, waitMs(Math.max(0, remainingMs() - PARK_MS))));
        return shot.fedMs() >= shootCommand.EMPTY_MS;
    }

    /** Follows a path to its end, or for {@link #PATH_TIMEOUT_MS} if something holds it short. */
    private void drive(Path path) {
        drive(path, PATH_TIMEOUT_MS);
    }

    private void drive(Path path, double timeoutMs) {
        run(race(follow(follower, path), waitMs(timeoutMs)));
    }

    /** Runs one command to its end, keeping the follower and the scheduler turning. */
    private void run(Command command) {
        boolean[] done = {false};
        schedule(sequential(command, instant(() -> done[0] = true)));
        while (opModeIsActive() && !done[0]) {
            follower.update();
            Scheduler.execute();
            report();
            idle();
        }
    }

    private void mark(String label) {
        step = label;
        report();
    }

    private void report() {
        telemetry.addData("step", step);
        telemetry.addData("time", "%.1f s", sinceStart.seconds());
        telemetry.addData("x", follower.pose().x());
        telemetry.addData("y", follower.pose().y());
        telemetry.addData("heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Staging", "%.2f", staging.getPower());
        telemetry.addData("Flywheel", "%.0f ticks/s", flywheel.getVelocity());
        telemetry.update();
    }

    static DcMotorSimple.Direction direction(boolean reversed) {
        return reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD;
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        // hardwareMap is only set once the OpMode has been constructed, so these cannot be
        // field initialisers.
        follower = Constants.createFollower(hardwareMap);
        flywheel = hardwareMap.get(DcMotorEx.class, iamyou.OUTTAKE_NAME);
        staging = hardwareMap.get(CRServo.class, iamyou.STAGING_NAME);
        intake = hardwareMap.get(DcMotorEx.class, iamyou.INTAKE_NAME);
        intakeServoLeft = hardwareMap.get(CRServo.class, iamyou.INTAKE_SERVO_LEFT_NAME);
        intakeServoRight = hardwareMap.get(CRServo.class, iamyou.INTAKE_SERVO_RIGHT_NAME);
        // The same wiring the TeleOp drives, so +1 means the same thing in both: staging feeds the
        // flywheel, the flywheel launches, the intake pulls in. Left at FORWARD, staging ran away
        // from the flywheel through every shot.
        flywheel.setDirection(direction(iamyou.OUTTAKE_REVERSED));
        shootCommand.configure(flywheel);
        staging.setDirection(direction(iamyou.STAGING_REVERSED));
        intake.setDirection(direction(iamyou.INTAKE_REVERSED));
        follower.setPose(start);
        follower.update();

        telemetry.addData("start on", "x %.1f  y %.1f  heading %.0f (Pedro inches)",
                start.x(), start.y(), Math.toDegrees(start.heading()));
        telemetry.addData("dashboard", "x %.3f  y %.3f  heading %.0f (metres)",
                (start.x() - 72.0) * METRES_PER_INCH, (start.y() - 72.0) * METRES_PER_INCH,
                Math.toDegrees(start.heading()));
        telemetry.update();

        waitForStart();
        if (!opModeIsActive()) {
            return;
        }
        sinceStart = new ElapsedTime();
        runRoutine();

        // The routine is over: stop the drive rather than leave the last command on the motors.
        follower.manual(0.0, 0.0, 0.0);
        follower.update();
        report();
    }
}
