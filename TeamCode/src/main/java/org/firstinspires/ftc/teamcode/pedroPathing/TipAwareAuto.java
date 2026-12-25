package org.firstinspires.ftc.teamcode.pedroPathing;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static org.firstinspires.ftc.teamcode.IntakeCommands.startIntake;
import static org.firstinspires.ftc.teamcode.IntakeCommands.stopIntake;
import static org.firstinspires.ftc.teamcode.pedroPathing.AllianceAuto.AUTO_MS;
import static org.firstinspires.ftc.teamcode.pedroPathing.AllianceAuto.FLOWER_DWELL_MS;
import static org.firstinspires.ftc.teamcode.pedroPathing.AllianceAuto.FLOWER_TRIP_MS;
import static org.firstinspires.ftc.teamcode.pedroPathing.AllianceAuto.FRONT_START;
import static org.firstinspires.ftc.teamcode.pedroPathing.AllianceAuto.FRONT_WALL_SHOT;
import static org.firstinspires.ftc.teamcode.pedroPathing.AllianceAuto.GARDEN_TO_FRONT_MS;
import static org.firstinspires.ftc.teamcode.pedroPathing.AllianceAuto.METRES_PER_INCH;
import static org.firstinspires.ftc.teamcode.pedroPathing.AllianceAuto.PARK_MS;
import static org.firstinspires.ftc.teamcode.pedroPathing.AllianceAuto.PATH_TIMEOUT_MS;
import static org.firstinspires.ftc.teamcode.pedroPathing.AllianceAuto.PRELOAD_RIGHT_DELAY_MS;
import static org.firstinspires.ftc.teamcode.pedroPathing.AllianceAuto.REAR_CLEAR;
import static org.firstinspires.ftc.teamcode.pedroPathing.AllianceAuto.REAR_START;
import static org.firstinspires.ftc.teamcode.pedroPathing.AllianceAuto.REAR_WALL_SHOT;
import static org.firstinspires.ftc.teamcode.pedroPathing.AllianceAuto.SHOOT;
import static org.firstinspires.ftc.teamcode.pedroPathing.AllianceAuto.direction;
import static org.firstinspires.ftc.teamcode.pedroPathing.AllianceAuto.pose;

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
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.CellAimer;
import org.firstinspires.ftc.teamcode.LaunchGeometry;
import org.firstinspires.ftc.teamcode.LensMount;
import org.firstinspires.ftc.teamcode.RaisedCellWatch;
import org.firstinspires.ftc.teamcode.iamyou;
import org.firstinspires.ftc.teamcode.shootCommand;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;

/**
 * {@link AllianceAuto}'s full routine, shooting at whichever CELL of the alliance's HIVE is
 * raised rather than assuming the one the match starts with.
 *
 * <p>Two shooting spots, one each side of the HIVE: {@link AllianceAuto#SHOOT} on the audience
 * side (for red; blue's are turned half a turn, so "front" is the side its default raised CELL
 * faces) and {@link AllianceAuto#REAR_START}, against the rear wall, behind it. At START the
 * raised CELL faces the front, the match-start arrangement, and the selected OpMode says where the
 * robot starts, so the camera is not read during INIT. It looks before every shot, during it, and
 * while it waits ({@link RaisedCellWatch}), and if the CELL has turned away &mdash; a TIP,
 * ours or anyone's &mdash; it drives round to the other side when at least
 * {@link #SWITCH_SIDES_MIN_REMAINING_MS} of the AUTO is left, and otherwise parks without
 * shooting at a CELL that scores nothing. A dead camera never turns the robot round: with no
 * frames it keeps to the match-start arrangement, or to whatever it last saw.</p>
 *
 * <p>{@link Routine#FULL} collects from the GARDEN and the alliance-wall FLOWER one at a time,
 * shooting after each, and only when it is at the front: both are on that side, and a trip
 * from the rear does not fit in an AUTO. Our own pre-loads can TIP the HIVE, and the GARDEN's
 * POLLEN then go straight round to the rear. Each trip starts only if it, a shot of at least
 * {@link AllianceAuto#MIN_FEED_MS} and the park still fit.
 * {@link Routine#PRELOAD_AND_PARK} shoots the pre-loads and parks; a Right start drives round
 * first if it must, then holds its first shot until 15 s after START.</p>
 *
 * <p>Every shot is taken pressed against the wall behind the shooting spot.</p>
 */
public abstract class TipAwareAuto extends LinearOpMode {

    /** Where the robot is set down. */
    public enum Start {
        /** {@link AllianceAuto#FRONT_START}: the side the HIVE's raised CELL faces at the start. */
        FRONT,
        /** {@link AllianceAuto#REAR_START}: behind the HIVE. */
        REAR
    }

    /** What it does once it knows which side to shoot from. */
    public enum Routine {
        /** Shoot, then a GARDEN and a FLOWER trip if they fit, each followed by a shot; PARK. */
        FULL,
        /** Shoot the pre-loads and PARK. A Right start shoots no earlier than 15 s in. */
        PRELOAD_AND_PARK
    }

    /**
     * Driving round the HIVE takes 5.5&ndash;7 s in the sim. With this much left there is still
     * time to feed a couple of balls and PARK; the shot is cut to whatever is left.
     */
    static final long SWITCH_SIDES_MIN_REMAINING_MS = 13_500;

    /**
     * To the GARDEN, the sweep, and on round the HIVE to the rear wall, for when the raised CELL
     * faces that way, in milliseconds: 7.5 s in the sim.
     */
    static final long GARDEN_TO_REAR_MS = 9_000;

    /**
     * A TIP seen before the shot has fed this long, in milliseconds, stops it: the balls still
     * aboard are worth taking round. Later than this the shot runs on and empties the robot, so
     * that it neither drives round with nothing nor collects four more on top of what it holds
     * (G407).
     */
    static final long ABANDON_SHOT_BEFORE_MS = 2_500;

    /**
     * How long the raised CELL must stay out of view during a shot, in milliseconds, on top of
     * {@link RaisedCellWatch#LOOK_MS}, to count as a TIP: balls leave in front of the camera and
     * can hide it for a moment.
     */
    static final long SHOT_TURNED_AWAY_MS = 500;

    /**
     * Longest the drive round the HIVE, one leg of it, may take, in milliseconds.
     *
     * <p>Longer than {@link AllianceAuto#PATH_TIMEOUT_MS}: its long leg takes about 5 s on its
     * own, and a leg cut short leaves the robot shooting from wherever it got to.</p>
     */
    static final double AROUND_HIVE_TIMEOUT_MS = 8000.0;

    /** How long the look before a shot may take, milliseconds, if the camera says nothing. */
    private static final long RECHECK_TIMEOUT_MS = 2 * RaisedCellWatch.LOOK_MS;

    private final PoseFactory alliance;
    private final boolean red;
    private final Start startSpot;
    private final Routine routine;

    private Follower follower;
    private DcMotorEx flywheel;
    private DcMotorEx intake;
    private CRServo staging;
    private CRServo intakeServoLeft;
    private CRServo intakeServoRight;
    private AprilTagProcessor tags;
    private final LensMount mount = LaunchGeometry.camera();
    private VisionPortal camera;
    private RaisedCellWatch watch;
    private final ElapsedTime clock = new ElapsedTime();
    private ElapsedTime sinceStart;

    /** Which side the raised CELL is believed to face; true is the front. */
    private boolean raisedFront = true;
    /** Which side the robot is on: true is the front. */
    private boolean atFront;
    /** Where the robot is standing between moves. */
    private Pose here;

    private String step = "INIT";
    private String decision = "";

    /**
     * @param alliance {@link AllianceAuto#RED} or {@link AllianceAuto#BLUE}
     * @param startSpot where the robot is set down
     * @param routine what it does
     */
    protected TipAwareAuto(PoseFactory alliance, Start startSpot, Routine routine) {
        this.alliance = alliance;
        this.red = alliance == AllianceAuto.RED;
        this.startSpot = startSpot;
        this.routine = routine;
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.createFollower(hardwareMap);
        flywheel = hardwareMap.get(DcMotorEx.class, iamyou.OUTTAKE_NAME);
        staging = hardwareMap.get(CRServo.class, iamyou.STAGING_NAME);
        intake = hardwareMap.get(DcMotorEx.class, iamyou.INTAKE_NAME);
        intakeServoLeft = hardwareMap.get(CRServo.class, iamyou.INTAKE_SERVO_LEFT_NAME);
        intakeServoRight = hardwareMap.get(CRServo.class, iamyou.INTAKE_SERVO_RIGHT_NAME);
        flywheel.setDirection(direction(iamyou.OUTTAKE_REVERSED));
        shootCommand.configure(flywheel);
        staging.setDirection(direction(iamyou.STAGING_REVERSED));
        intake.setDirection(direction(iamyou.INTAKE_REVERSED));

        atFront = startSpot == Start.FRONT;
        here = atFront ? pose(alliance, FRONT_START) : pose(alliance, REAR_START);
        follower.setPose(here);
        follower.update();

        // The camera is only for the looks before and during shots: which side the raised CELL
        // faces at START is the match-start arrangement, and the selected OpMode says where we start.
        // Detection is heavy work for the Control Hub and slows every loop the follower runs.
        camera = openCamera();
        detect(false);
        watch = new RaisedCellWatch(now());

        telemetry.addData("start on", "x %.1f  y %.1f  heading %.0f (Pedro inches)",
                here.x(), here.y(), Math.toDegrees(here.heading()));
        telemetry.addData("dashboard", "x %.3f  y %.3f  heading %.0f (metres)",
                (here.x() - 72.0) * METRES_PER_INCH, (here.y() - 72.0) * METRES_PER_INCH,
                Math.toDegrees(here.heading()));
        telemetry.addData("plan", "shoot from the %s", sideName(raisedFront));
        telemetry.update();
        waitForStart();
        if (!opModeIsActive()) {
            closeCamera();
            return;
        }
        sinceStart = new ElapsedTime();
        decision = "match-start arrangement";

        runRoutine();

        follower.manual(0.0, 0.0, 0.0);
        follower.update();
        closeCamera();
        step = "done";
        report();
    }

    private void runRoutine() {
        if (raisedFront != atFront) {
            mark("driving round to the " + sideName(raisedFront));
            driveToOtherSide();
        }
        if (routine == Routine.PRELOAD_AND_PARK) {
            if (startSpot == Start.REAR) {
                waitFacingTheRaisedCell();
            }
            lookAndShoot("shooting the pre-loads");
            park();
            return;
        }
        if (!lookAndShoot("shooting the pre-loads")) {
            park();
            return;
        }
        // One collection per shot, GARDEN first, each only if it, its shot and the park still fit.
        // Only from the front: both are on that side, and a trip from the rear does not fit.
        if (canCollect(raisedFront ? GARDEN_TO_FRONT_MS : GARDEN_TO_REAR_MS)) {
            collectFromGarden();
            if (!lookAndShoot("shooting the GARDEN's POLLEN")) {
                park();
                return;
            }
        }
        if (raisedFront && canCollect(FLOWER_TRIP_MS)) {
            collectFromFlower();
            lookAndShoot("shooting the FLOWER's POLLEN");
        }
        park();
    }

    /**
     * Holds the shooting spot until 15 s after START, following the raised CELL round if it turns
     * away. Left until the wait was over, a TIP in it would leave too little time to respond.
     */
    private void waitFacingTheRaisedCell() {
        // One drive round per sighting: if it is not there from this side either, something is in
        // the way, and lookAndShoot has the last word.
        boolean mayFollow = true;
        // Pressed against the wall: held at the end of the drive round, it wobbled against the
        // wall for the whole wait.
        run(AllianceAuto.settleAt(follower, wallShot()));
        while (opModeIsActive() && AUTO_MS - remainingMs() < PRELOAD_RIGHT_DELAY_MS) {
            RaisedCellWatch.Reading reading = recheck("waiting until 15 s");
            decision = describe(reading) + " from the " + sideName(atFront);
            if (reading == RaisedCellWatch.Reading.FACING) {
                raisedFront = atFront;
                mayFollow = true;
            } else if (reading == RaisedCellWatch.Reading.BEHIND && mayFollow
                    // Look twice: a partner crossing in front of the camera is not a TIP.
                    && recheck("waiting until 15 s") == RaisedCellWatch.Reading.BEHIND) {
                raisedFront = !atFront;
                mayFollow = false;
                mark("the raised CELL turned to the " + sideName(raisedFront) + "; driving round");
                driveToOtherSide();
                run(AllianceAuto.settleAt(follower, wallShot()));
            }
        }
    }

    /**
     * Looks again, then shoots, drives round and shoots, or gives up. A CELL that turns away early
     * in the shot sends the rest of the balls round to it.
     *
     * @return false if it gave up on this shot, or staging ran for less than
     *     {@link shootCommand#EMPTY_MS}: balls may still be aboard, so the caller should park and
     *     not collect more (G407)
     */
    private boolean lookAndShoot(String label) {
        long fedMs = 0;
        for (int switched = 0; ; switched++) {
            // A drive can end a few inches short of its spot, and this robot cannot shoot on the
            // move: settle on it first.
            run(AllianceAuto.settleAt(follower, wallShot()));
            RaisedCellWatch.Reading reading = recheck("looking for the raised CELL");
            boolean facing = reading == RaisedCellWatch.Reading.FACING
                    || reading == RaisedCellWatch.Reading.NO_CAMERA;
            if (!facing) {
                raisedFront = !atFront;
            }
            decision = describe(reading) + " from the " + sideName(atFront);
            if (facing) {
                raisedFront = atFront;
                mark(label);
                long fed = shootWatching(shootCommand.FEED_MS - fedMs);
                fedMs += fed;
                if (raisedFront == atFront || fed >= ABANDON_SHOT_BEFORE_MS) {
                    return fedMs >= shootCommand.EMPTY_MS;
                }
            }
            // One drive round per shot: a CELL that is not there from either side is behind
            // something, and another lap would only use up the AUTO.
            if (switched > 0 || remainingMs() < SWITCH_SIDES_MIN_REMAINING_MS) {
                mark("the raised CELL faces the " + sideName(raisedFront)
                        + " and there is no time to get there");
                return false;
            }
            mark("the raised CELL turned to the " + sideName(raisedFront) + "; driving round");
            driveToOtherSide();
        }
    }

    /**
     * Shoots for up to {@code feedMs}, less if the park needs the time, watching the raised CELL.
     * Sets {@link #raisedFront} if it turns away, and stops at once if that is before
     * {@link #ABANDON_SHOT_BEFORE_MS} and there is still time to drive round.
     *
     * @return how long staging ran, in milliseconds
     */
    private long shootWatching(long feedMs) {
        long room = remainingMs() - PARK_MS;
        if (room <= shootCommand.SPIN_UP_MIN_MS) {
            return 0;
        }
        shootCommand shot = new shootCommand(flywheel, staging, feedMs);
        long[] fed = {0};
        long[] awaySince = {-1};
        boolean[] turnedAway = {false};
        // The robot is standing still, so the slower loops detection costs do no harm here.
        detect(true);
        watch.restart(now());
        run(race(shot, waitMs(room), Command.build().setDone(() -> {
            look();
            fed[0] = shot.fedMs();
            if (watch.reading(now()) != RaisedCellWatch.Reading.BEHIND) {
                awaySince[0] = -1;
            } else if (awaySince[0] < 0) {
                awaySince[0] = now();
            }
            turnedAway[0] = awaySince[0] >= 0 && now() - awaySince[0] >= SHOT_TURNED_AWAY_MS;
            return turnedAway[0] && fed[0] < ABANDON_SHOT_BEFORE_MS
                    && remainingMs() >= SWITCH_SIDES_MIN_REMAINING_MS;
        })));
        detect(false);
        if (turnedAway[0]) {
            raisedFront = !atFront;
            decision = describe(RaisedCellWatch.Reading.BEHIND) + " from the " + sideName(atFront);
        }
        return fed[0];
    }

    /** Up to {@link #RECHECK_TIMEOUT_MS} of looking from where the robot stands. */
    private RaisedCellWatch.Reading recheck(String label) {
        mark(label);
        detect(true);
        long started = now();
        watch.restart(started);
        while (opModeIsActive() && !watch.decided(now())
                && now() - started < RECHECK_TIMEOUT_MS) {
            look();
            follower.update();
            report();
            idle();
        }
        detect(false);
        return watch.reading(now());
    }

    private void detect(boolean on) {
        if (camera != null) {
            camera.setProcessorEnabled(tags, on);
            // The last frame of the previous look may still be waiting to be read: drop it.
            tags.getFreshDetections();
        }
    }

    private boolean canCollect(long tripMs) {
        return atFront && AllianceAuto.fits(tripMs, remainingMs());
    }

    /** From the front shooting spot: the GARDEN's POLLEN, and on to the raised CELL's side. */
    private void collectFromGarden() {
        mark("sweeping the GARDEN");
        drive(AllianceAuto.toGarden(alliance, here));
        run(startIntake(intake, intakeServoLeft, intakeServoRight));
        drive(AllianceAuto.sweepGarden(alliance), AllianceAuto.SWEEP_TIMEOUT_MS);
        run(stopIntake(intake, intakeServoLeft, intakeServoRight));

        mark("returning to shoot");
        drive(AllianceAuto.gardenToClear(alliance));
        if (!raisedFront) {
            driveUpToRearWall(pose(alliance, AllianceAuto.GARDEN_CLEAR));
            return;
        }
        drive(AllianceAuto.clearToShot(alliance));
        arrive(true, pose(alliance, SHOOT));
    }

    /** From the front shooting spot: the alliance-wall FLOWER's retrieval opening, and back. */
    private void collectFromFlower() {
        mark("collecting from the FLOWER");
        drive(AllianceAuto.toFlower(alliance, here));
        run(startIntake(intake, intakeServoLeft, intakeServoRight));
        run(waitMs(FLOWER_DWELL_MS));
        run(stopIntake(intake, intakeServoLeft, intakeServoRight));

        mark("returning to shoot");
        drive(AllianceAuto.flowerToShot(alliance));
        arrive(true, pose(alliance, SHOOT));
    }

    /** From whichever shooting spot the robot is at, round the HIVE to the other one. */
    private void driveToOtherSide() {
        Pose rearClear = pose(alliance, REAR_CLEAR);
        if (atFront) {
            Pose turned = alliance.of(26, 44, 180);
            // Up off the wall and over to the alliance-wall side, turning to face it.
            drive(Paths.curve(here, alliance.of(56, 28, 0), alliance.of(34, 34, 0), turned)
                    .linear(here, turned));
            driveUpToRearWall(turned);
        } else {
            Pose shoot = pose(alliance, SHOOT);
            drive(leaveRearWall(rearClear));
            drive(Paths.curve(rearClear, alliance.of(26, 100, 0), alliance.of(26, 30, 0), shoot)
                    .linear(rearClear, shoot), AROUND_HIVE_TIMEOUT_MS);
            arrive(true, shoot);
        }
    }

    /**
     * From the alliance-wall side of the HIVE, facing that wall: up that side at x 26, turning to
     * face the HIVE, and straight back onto the rear wall.
     */
    private void driveUpToRearWall(Pose from) {
        Pose rearClear = pose(alliance, REAR_CLEAR);
        Pose rearSpot = pose(alliance, REAR_START);
        drive(Paths.curve(from, alliance.of(26, 100, 0), rearClear)
                .linear(from, rearClear), AROUND_HIVE_TIMEOUT_MS);
        drive(ontoRearWall(rearClear, rearSpot));
        arrive(false, rearSpot);
    }

    /** The half of the LOADING ZONE nearer where this OpMode started, from either side. */
    private void park() {
        // Nothing is looked at after this, and a streaming camera slows every follower loop.
        closeCamera();
        mark("parking in the LOADING ZONE");
        boolean left = startSpot == Start.FRONT;
        drive(AllianceAuto.toPark(alliance, here, atFront, left), AllianceAuto.PARK_TIMEOUT_MS);
        run(AllianceAuto.turnTo(follower, AllianceAuto.parkSpot(alliance, left)));
    }

    /** Straight off the rear wall first, so the turn happens away from it and the FLOWER. */
    private Path leaveRearWall(Pose rearClear) {
        return Paths.curve(here, alliance.of(62, 124, 0), rearClear).constant(here);
    }

    private Path ontoRearWall(Pose rearClear, Pose rearSpot) {
        return Paths.curve(rearClear, alliance.of(62, 124, 0), rearSpot).constant(rearSpot);
    }

    private void arrive(boolean front, Pose spot) {
        atFront = front;
        here = spot;
    }

    /** Pressed against the wall behind the side the robot is on. */
    private Pose wallShot() {
        return pose(alliance, atFront ? FRONT_WALL_SHOT : REAR_WALL_SHOT);
    }

    /** Follows a path to its end, or for {@link AllianceAuto#PATH_TIMEOUT_MS}. */
    private void drive(Path path) {
        drive(path, PATH_TIMEOUT_MS);
    }

    /** Follows a path to its end, or for that many milliseconds if something holds it short. */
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

    /** Hands the newest camera frame, if there is one, to the watch. */
    private void look() {
        if (tags == null) {
            return;
        }
        List<AprilTagDetection> fresh = tags.getFreshDetections();
        if (fresh != null) {
            watch.frame(now(), CellAimer.raisedCell(fresh, red, mount) != null);
        }
    }

    private VisionPortal openCamera() {
        WebcamName webcam = hardwareMap.tryGet(WebcamName.class, iamyou.WEBCAM_NAME);
        if (webcam == null) {
            return null;
        }
        tags = new AprilTagProcessor.Builder()
                .setOutputUnits(DistanceUnit.METER, AngleUnit.DEGREES)
                .build();
        return new VisionPortal.Builder()
                .setCamera(webcam)
                .addProcessor(tags)
                .enableLiveView(false)
                .build();
    }

    private void closeCamera() {
        if (camera != null) {
            camera.close();
            camera = null;
        }
    }

    private String describe(RaisedCellWatch.Reading reading) {
        String hive = red ? "RED" : "BLUE";
        switch (reading) {
            case FACING:
                return hive + " raised CELL in view (" + watch.framesWithCell() + " frames)";
            case BEHIND:
                return "no " + hive + " raised CELL in view: it faces the other way";
            case LOOKING:
                return "looking";
            default:
                return "no camera frames: assuming the match-start arrangement";
        }
    }

    private String sideName(boolean front) {
        if (front) {
            return red ? "audience side" : "rear side";
        }
        return red ? "rear side" : "audience side";
    }

    private long remainingMs() {
        return AUTO_MS - (long) sinceStart.milliseconds();
    }

    private long now() {
        return (long) clock.milliseconds();
    }

    private void mark(String label) {
        step = label;
        report();
    }

    private void report() {
        telemetry.addData("step", step);
        telemetry.addData("camera", decision);
        telemetry.addData("raised CELL", "faces the %s", sideName(raisedFront));
        if (sinceStart != null) {
            telemetry.addData("time", "%.1f s", sinceStart.seconds());
        }
        Pose pose = follower.pose();
        telemetry.addData("pose", "(%.1f, %.1f) %.0f", pose.x(), pose.y(),
                Math.toDegrees(pose.heading()));
        telemetry.update();
    }
}
