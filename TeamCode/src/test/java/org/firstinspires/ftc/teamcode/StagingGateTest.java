package org.firstinspires.ftc.teamcode;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/** That staging may only feed a flywheel at 96&ndash;102% of its target. */
class StagingGateTest {

    private static final double TARGET = 1350.0;

    @Test
    void opensAcrossTheWindowInclusive() {
        assertTrue(StagingGate.flywheelReady(0.96 * TARGET, TARGET));
        assertTrue(StagingGate.flywheelReady(0.98 * TARGET, TARGET));
        assertTrue(StagingGate.flywheelReady(TARGET, TARGET));
        assertTrue(StagingGate.flywheelReady(1.02 * TARGET, TARGET));
    }

    @Test
    void staysShutBelowTheWindow() {
        assertFalse(StagingGate.flywheelReady(0.959 * TARGET, TARGET));
        assertFalse(StagingGate.flywheelReady(0.0, TARGET));
    }

    @Test
    void staysShutAboveTheWindow() {
        assertFalse(StagingGate.flywheelReady(1.021 * TARGET, TARGET));
    }

    @Test
    void staysShutWithNoTargetOrTheWheelSpinningBackwards() {
        assertFalse(StagingGate.flywheelReady(0.0, 0.0));
        assertFalse(StagingGate.flywheelReady(TARGET, 0.0));
        assertFalse(StagingGate.flywheelReady(-TARGET, TARGET));
        assertFalse(StagingGate.flywheelReady(-TARGET, -TARGET));
    }
}
