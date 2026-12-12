package org.firstinspires.ftc.teamcode;

import java.util.concurrent.atomic.AtomicLong;

/**
 * Test-only replacement for the wall-clock calls in OpModes and Pedro Pathing.
 *
 * <p>The test-time Java agent redirects those calls here. Tests advance this clock by the same
 * amount as {@code FakeHardwareMap}; when it is not running, every method retains normal wall-clock
 * behaviour.</p>
 */
public final class TestClock {
    private static final AtomicLong NANOS = new AtomicLong();
    private static final AtomicLong MILLIS = new AtomicLong();
    private static volatile boolean simulated;

    private TestClock() {
    }

    public static void start() {
        // OpModes construct their telemetry timer before the test can start the clock.
        NANOS.set(System.nanoTime());
        MILLIS.set(System.currentTimeMillis());
        simulated = true;
    }

    public static void stop() {
        simulated = false;
    }

    public static void advance(double seconds) {
        if (!simulated) {
            throw new IllegalStateException("TestClock.start() must be called before advancing it");
        }
        long nanos = Math.round(seconds * 1_000_000_000.0);
        NANOS.addAndGet(nanos);
        MILLIS.addAndGet(nanos / 1_000_000L);
    }

    public static long nanoTime() {
        // A real clock never returns the same nanosecond twice. Pedro's PID divides by its delta.
        return simulated ? NANOS.getAndIncrement() : System.nanoTime();
    }

    public static long currentTimeMillis() {
        return simulated ? MILLIS.get() : System.currentTimeMillis();
    }

    /** LinearOpMode.sleep(), redirected here, waits for the test to advance the simulated clock. */
    public static void sleep(long millis) throws InterruptedException {
        if (!simulated) {
            Thread.sleep(millis);
            return;
        }
        long deadline = NANOS.get() + millis * 1_000_000L;
        while (simulated && NANOS.get() < deadline) {
            if (Thread.interrupted()) {
                throw new InterruptedException();
            }
            Thread.yield();
        }
    }
}
