package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * The only way to run {@link Staging}: it will not feed the flywheel unless the flywheel reads
 * {@value #MIN_READY_FRACTION}&ndash;{@value #MAX_READY_FRACTION} of the speed it was last told to
 * hold.
 *
 * <p>A ball fed to a slow wheel falls short and one fed to a fast wheel flies long, so the gate is
 * checked on every {@link #setPower}, not once: a dip out of the window part-way through a shot
 * stops staging until the wheel recovers. Backing staging away from the flywheel (negative power)
 * launches nothing, so it always runs.</p>
 *
 * <p>The target starts at 0, which keeps the gate shut: whoever commands the flywheel must also
 * call {@link #setFlywheelTarget} with the same speed.</p>
 */
public final class StagingGate {

    /** Least fraction of its target the flywheel may read while staging feeds it. */
    public static final double MIN_READY_FRACTION = 0.96;

    /**
     * Greatest fraction of its target the flywheel may read while staging feeds it. Above 1
     * because a hub holding its target reads a few ticks either side of it.
     */
    public static final double MAX_READY_FRACTION = 1.02;

    private final Staging staging;
    private final DcMotorEx flywheel;
    private double flywheelTarget;

    /** @param flywheel with its direction already set, so positive velocity launches */
    public StagingGate(HardwareMap hardwareMap, String motorName, boolean motorReversed,
                       DcMotorEx flywheel) {
        staging = new Staging(hardwareMap, motorName, motorReversed);
        this.flywheel = flywheel;
    }

    /**
     * Whether a flywheel reading {@code ticksPerSecond} may be fed. A flywheel with no target is
     * never ready.
     */
    static boolean flywheelReady(double ticksPerSecond, double targetTicksPerSecond) {
        return targetTicksPerSecond > 0.0
                && ticksPerSecond >= MIN_READY_FRACTION * targetTicksPerSecond
                && ticksPerSecond <= MAX_READY_FRACTION * targetTicksPerSecond;
    }

    /** The speed the flywheel is now commanded to, ticks per second; 0 shuts the gate. */
    public void setFlywheelTarget(double ticksPerSecond) {
        flywheelTarget = ticksPerSecond;
    }

    /**
     * Runs staging at {@code power}, except that feeding while the flywheel is not ready stops it.
     *
     * @return false if the gate refused to feed
     */
    public boolean setPower(double power) {
        boolean allowed = power <= 0.0 || flywheelReady(flywheel.getVelocity(), flywheelTarget);
        staging.setPower(allowed ? power : 0.0);
        return allowed;
    }

    /** The power staging is running at, after the gate. */
    public double getPower() {
        return staging.getPower();
    }
}
