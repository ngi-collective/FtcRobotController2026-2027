package org.firstinspires.ftc.teamcode.simulated;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.ngicollective.ftcsim.app.PlainJvmVision;
import org.ngicollective.ftcsim.harness.LinearOpModeHarness;
import org.robolectric.shadows.ShadowSystemClock;

import java.lang.reflect.InvocationTargetException;
import java.lang.reflect.Proxy;
import java.time.Duration;

/**
 * Runs a linear OpMode one loop per tick, instead of letting it race the test.
 *
 * <p>The OpMode is held as its {@code telemetry.update()} returns. The test moves the world on,
 * then lets exactly one more loop through. Nothing sleeps, and nothing depends on how loaded the
 * machine is.</p>
 *
 * <p>Only for an OpMode that calls {@code telemetry.update()} once in every loop. If it times
 * itself with {@code ElapsedTime}, the test class also needs
 * {@code @Config(instrumentedPackages = Lockstep.ELAPSED_TIME)}, which has Robolectric answer
 * {@code ElapsedTime} from the clock {@link #tick} advances. Otherwise the OpMode would measure the
 * microseconds its loop really took.</p>
 */
public final class Lockstep {

    /** For {@code @Config(instrumentedPackages)}, which matches class names by prefix. */
    public static final String ELAPSED_TIME = "com.qualcomm.robotcore.util.ElapsedTime";

    /** Real time an OpMode may take over one loop. Generous: opening a camera falls inside one. */
    private static final long STUCK_NANOS = 20_000_000_000L;

    private final LinearOpModeHarness harness;

    private boolean held;
    private boolean released;

    /** Create before the harness is launched, and launch through {@link #launch}. */
    public Lockstep(LinearOpModeHarness harness) {
        this.harness = harness;
        Telemetry real = harness.opMode().telemetry;
        // Every interface the SDK's own telemetry has: the harness reaches it by the internal one.
        harness.opMode().telemetry = (Telemetry) Proxy.newProxyInstance(
                Telemetry.class.getClassLoader(), real.getClass().getInterfaces(),
                (proxy, method, arguments) -> {
                    try {
                        return method.invoke(real, arguments);
                    } catch (InvocationTargetException e) {
                        throw e.getCause();
                    } finally {
                        if (method.getName().equals("update")) {
                            hold();
                        }
                    }
                });
    }

    /** Launches the OpMode and returns once it has finished its first loop. */
    public void launch() {
        harness.launch();
        awaitHeld();
    }

    /** Advances the OpMode's clock, but not the world, and lets it run one loop. */
    public void tick(double seconds) {
        ShadowSystemClock.advanceBy(Duration.ofNanos(Math.round(seconds * 1e9)));
        synchronized (this) {
            held = false;
            notifyAll();
        }
        awaitHeld();
    }

    /** Presses STOP, lets the OpMode run freely to its end, and rethrows anything it threw. */
    public void stop() {
        harness.pressStop();
        synchronized (this) {
            released = true;
            notifyAll();
        }
        harness.awaitCompletion(5000);
    }

    private synchronized void hold() {
        held = true;
        notifyAll();
        while (held && !released) {
            try {
                wait();
            } catch (InterruptedException e) {
                // STOP interrupts the OpMode's thread, and it is the OpMode that has to see that.
                Thread.currentThread().interrupt();
                return;
            }
        }
    }

    private void awaitHeld() {
        long deadline = System.nanoTime() + STUCK_NANOS;
        while (!heldWithin(5)) {
            if (harness.failure() != null) {
                throw new AssertionError("the OpMode thread died", harness.failure());
            }
            if (harness.isFinished()) {
                throw new AssertionError("the OpMode ended by itself; last telemetry was "
                        + harness.lastTelemetry());
            }
            if (System.nanoTime() > deadline) {
                throw new AssertionError("the OpMode never finished a loop; last telemetry was "
                        + harness.lastTelemetry());
            }
            // The test's thread is Android's main thread. An OpMode building a camera preview waits
            // for work it posted there, which nothing else would run.
            PlainJvmVision.pump();
        }
    }

    /** Timed, so that an OpMode which dies without notifying is noticed. */
    private synchronized boolean heldWithin(long millis) {
        if (!held) {
            try {
                wait(millis);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
                throw new AssertionError("interrupted while waiting for the OpMode", e);
            }
        }
        return held;
    }
}
