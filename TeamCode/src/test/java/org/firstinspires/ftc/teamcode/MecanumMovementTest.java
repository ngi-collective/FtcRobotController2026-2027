package org.firstinspires.ftc.teamcode;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;

class MecanumMovementTest {

    /** Wheel powers, {FL, FR, BL, BR}, for the left stick at (x, y) and the right stick at (twist, 0). */
    private static double[] wheels(double x, double y, double twist) {
        JoystickInput left = new JoystickInput();
        JoystickInput right = new JoystickInput();
        left.update(x, y);
        right.update(twist, 0.0);
        ChassisMotors motors = new MecanumMovement().calculate(left, right);
        return new double[]{motors.getFL(), motors.getFR(), motors.getBL(), motors.getBR()};
    }

    @Test
    void eachStickAxisDrivesItsOwnWheelPattern() {
        assertArrayEquals(new double[]{1, 1, 1, 1}, wheels(0.0, 1.0, 0.0), 1e-6, "forward");
        assertArrayEquals(new double[]{1, -1, -1, 1}, wheels(1.0, 0.0, 0.0), 1e-6, "strafe right");
        assertArrayEquals(new double[]{1, -1, 1, -1}, wheels(0.0, 0.0, 1.0), 1e-6, "turn right");
    }
}
