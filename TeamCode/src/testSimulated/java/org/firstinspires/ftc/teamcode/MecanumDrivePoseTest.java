package org.firstinspires.ftc.teamcode;

import static org.junit.jupiter.api.Assertions.assertTrue;

import org.firstinspires.ftc.teamcode.simulated.VerityRobot;
import org.junit.jupiter.api.Test;
import org.ngicollective.ftcsim.hardware.FakeHardwareMap;
import org.ngicollective.ftcsim.harness.LinearOpModeHarness;
import org.ngicollective.ftcsim.harness.OpModeHarness;
import org.ngicollective.ftcsim.sim.Pose2d;

/**
 * Where the robot actually ends up for a given stick input, driven through the real
 * {@link FieldRelativeMecanumTeleOp}, in its robot-relative mode (left bumper held), against the
 * simulated drivetrain. Robot-relative is plain mecanum mixing with no smoothing or speed cap, so
 * a full stick is full power and the bounds below are the drivetrain's own.
 *
 * <p>These assert displacement rather than wheel powers on purpose. A test that pins
 * {@code fl == +1 && fr == -1} passes happily when two motors are swapped or a mounting sign is
 * wrong; only the pose says whether the robot went where the driver asked. The first version of
 * the drive model passed every wheel-power test in this module and still turned a full-forward
 * stick into 106 degrees of rotation, because it read the physical shaft frame without accounting
 * for one side's mirrored mounting.</p>
 */
class MecanumDrivePoseTest {

    private static final double TICK = 0.02;

    /** Free wheel speed: 312 RPM on a 48 mm wheel. */
    private static final double TOP_SPEED = 312.0 / 60.0 * 2 * Math.PI * 0.048;

    /**
     * How much of the free-speed distance a standing start covers, at least and at most.
     *
     * <p>Neither end is arbitrary. The chassis is a rigid body accelerated by what its four
     * contact patches can grip, so it cannot leave the line at free speed: the upper bound is what
     * grip forbids, and a robot that beat it would mean the traction limit had stopped being
     * applied. The lower bound is what a robot that got going at all must manage; below it
     * something is fighting the wheels. The gap between them is the ramp, which for Verity is
     * about three tenths of a second, and pinning a number inside it would be pinning the solver's
     * tuning rather than the robot's behaviour.</p>
     */
    private static final double SLOWEST_STANDING_START = 0.6;
    private static final double FASTEST_STANDING_START = 0.85;

    private FakeHardwareMap hardware;
    private LinearOpModeHarness harness;

    private void stick(double leftX, double leftY, double rightX) {
        hardware = new VerityRobot().create();
        harness = OpModeHarness.forLinear(new FieldRelativeMecanumTeleOp(), hardware);
        harness.launch();
        harness.pressStart();
        harness.gamepad1().left_bumper = true;
        harness.gamepad1().left_stick_x = (float) leftX;
        harness.gamepad1().left_stick_y = (float) leftY;
        harness.gamepad1().right_stick_x = (float) rightX;

        awaitAllWheelsCommanded();

        // Measure from a standstill at the origin. The wait above deliberately does not advance
        // the simulation: a tick landing mid-command integrates a partial mecanum solution (some
        // wheels set, some still at their previous power), which turns up as phantom drift in the
        // pose and made these tests fail roughly one run in eight.
        hardware.drive().setPose(Pose2d.ORIGIN);
    }

    /**
     * Blocks until the OpMode thread has applied a power to every wheel.
     *
     * <p>Commanded power, not measured velocity: {@code setPower} takes effect immediately, while
     * velocity only ramps once the simulation advances &mdash; and advancing is the very thing
     * that must not happen while a command is half-applied.</p>
     */
    private void awaitAllWheelsCommanded() {
        for (int attempt = 0; attempt < 500; attempt++) {
            harness.eventLoopIteration();
            if (allWheelsCommanded()) {
                return;
            }
            try {
                Thread.sleep(1);
            } catch (InterruptedException interrupted) {
                Thread.currentThread().interrupt();
                throw new AssertionError("interrupted waiting for the OpMode to drive", interrupted);
            }
        }
        throw new AssertionError("the OpMode never commanded all four wheels");
    }

    private boolean allWheelsCommanded() {
        for (String wheel : new String[] {"FL", "FR", "BL", "BR"}) {
            if (hardware.motor(wheel).getPower() == 0.0) {
                return false;
            }
        }
        return true;
    }

    /** Drives for {@code seconds}, stops the OpMode, and says where the robot ended up. */
    private Pose2d after(double seconds) {
        for (int tick = 0; tick < Math.round(seconds / TICK); tick++) {
            harness.advance(TICK);
            harness.eventLoopIteration();
        }
        harness.pressStop();
        return hardware.drive().pose();
    }

    @Test
    void forwardStickDrivesAlongPlusX() {
        stick(0.0, -1.0, 0.0);              // stick Y is negative pushed away from the driver
        Pose2d pose = after(0.5);
        double freeSpeedDistance = TOP_SPEED * 0.5;
        assertTrue(pose.x() > SLOWEST_STANDING_START * freeSpeedDistance,
                "expected the robot to get going along +X, got " + pose.x());
        assertTrue(pose.x() < FASTEST_STANDING_START * freeSpeedDistance,
                "expected grip to limit the launch, got " + pose.x());
        assertTrue(Math.abs(pose.y()) < 0.005, "expected no lateral drift, got " + pose.y());
        assertTrue(Math.abs(pose.headingDegrees()) < 0.5, "expected no rotation");
    }

    @Test
    void strafeRightTravelsTowardMinusY() {
        stick(1.0, 0.0, 0.0);
        Pose2d pose = after(0.5);
        // 0.8 strafe efficiency: the rollers scrub, so sideways is slower than driving.
        double freeStrafeDistance = 0.8 * TOP_SPEED * 0.5;
        assertTrue(pose.y() < -SLOWEST_STANDING_START * freeStrafeDistance,
                "expected the robot to get going toward -Y, got " + pose.y());
        assertTrue(pose.y() > -FASTEST_STANDING_START * freeStrafeDistance,
                "expected grip to limit the launch, got " + pose.y());
        assertTrue(Math.abs(pose.x()) < 0.005, "expected no forward drift, got " + pose.x());
    }

    @Test
    void twistRotatesClockwiseInPlace() {
        stick(0.0, 0.0, 1.0);
        Pose2d pose = after(0.5);
        assertTrue(pose.headingDegrees() < -30.0, "expected clockwise rotation");
        assertTrue(Math.hypot(pose.x(), pose.y()) < 0.005, "expected rotation in place");
    }

}
