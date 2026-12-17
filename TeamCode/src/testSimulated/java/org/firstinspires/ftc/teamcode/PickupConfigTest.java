package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.teamcode.simulated.VerityRobot;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;
import org.ngicollective.ftcsim.camera.SimulatedScene;
import org.ngicollective.ftcsim.hardware.FakeHardwareMap;
import org.ngicollective.ftcsim.physics.FieldPhysics;
import org.ngicollective.ftcsim.season.BioBuzzElements;
import org.ngicollective.ftcsim.sim.FieldConfig;
import org.ngicollective.ftcsim.sim.Pose2d;
import org.ngicollective.ftcsim.sim.RobotConfig;
import org.ngicollective.ftcsim.sim.SimConfigFiles;

import java.util.Collections;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;

/**
 * That the committed pickup configuration describes the second robot the sim can drive.
 *
 * <p>Configurations are data, and data that nothing parses until someone runs the dashboard rots
 * silently. These load the real file, so a typo in the mouth or a motor name fails here in
 * milliseconds rather than on a device four minutes later.</p>
 */
class PickupConfigTest {

    private static final String PROPERTY = "sim.robot";

    @AfterEach
    void clearProperty() {
        System.clearProperty(PROPERTY);
    }

    @Test
    void thePickupRobotBuildsAWheeledCameraRobot() {
        RobotConfig config = SimConfigFiles.robot("pickup");
        FakeHardwareMap hardware = new VerityRobot(config, FieldConfig.standard()).create();
        for (String wheel : new String[]{"FL", "FR", "BL", "BR"}) {
            assertNotNull(hardware.motor(wheel), "missing wheel " + wheel);
        }
        assertNotNull(hardware.webcam("Webcam 1"), "missing the ball camera");
    }

    @Test
    void thePickupRobotCollectsABallAtItsMouth() {
        RobotConfig config = SimConfigFiles.robot("pickup");
        SimulatedScene scene = SimulatedScene.of()
                .withElements(Collections.singletonList(BioBuzzElements.pollen(0.24, 0.0)));
        FakeHardwareMap hardware = new VerityRobot(config, FieldConfig.standard(), scene).create();
        FieldPhysics world = FieldPhysics.of(scene.elements(), scene.structures(),
                FieldConfig.standard(), config);
        hardware.setPhysics(world);
        hardware.drive().setPose(Pose2d.ORIGIN);

        hardware.advance(0.02);

        assertEquals(0, world.elements().size(), "the ball should have left the field");
    }

    @Test
    void theConfigNamePropertySelectsWhichRobotDrives() {
        System.setProperty(PROPERTY, "pickup");
        assertEquals("Pickup", new VerityRobot().name());
    }
}
