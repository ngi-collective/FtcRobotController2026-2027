package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * The staging motor and its three continuous rotation servos (left, right and top), always run together.
 * Positive power feeds the flywheel; negative backs balls away from it.
 * OpModes run it through {@link StagingGate}, which holds balls back until the flywheel is ready.
 */
class Staging {

    public static final String SERVO_LEFT_NAME = "StagingSL";
    public static final String SERVO_RIGHT_NAME = "StagingSR";
    public static final String SERVO_TOP_NAME = "StagingST";

    /** Flip any one if that servo moves balls away from the flywheel while the motor feeds. */
    public static final boolean SERVO_LEFT_REVERSED = false;
    public static final boolean SERVO_RIGHT_REVERSED = true;
    public static final boolean SERVO_TOP_REVERSED = false;

    private final DcMotorEx motor;
    private final CRServo left;
    private final CRServo right;
    private final CRServo top;

    Staging(HardwareMap hardwareMap, String motorName, boolean motorReversed) {
        motor = hardwareMap.get(DcMotorEx.class, motorName);
        motor.setDirection(direction(motorReversed));
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        // Brake, so feeding stops as soon as the flywheel leaves its ready window.
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        left = hardwareMap.get(CRServo.class, SERVO_LEFT_NAME);
        left.setDirection(direction(SERVO_LEFT_REVERSED));
        right = hardwareMap.get(CRServo.class, SERVO_RIGHT_NAME);
        right.setDirection(direction(SERVO_RIGHT_REVERSED));
        top = hardwareMap.get(CRServo.class, SERVO_TOP_NAME);
        top.setDirection(direction(SERVO_TOP_REVERSED));
    }

    void setPower(double power) {
        motor.setPower(power);
        left.setPower(power);
        right.setPower(power);
        top.setPower(power);
    }

    /** The motor's power; the servos are always given the same. */
    double getPower() {
        return motor.getPower();
    }

    private static DcMotorSimple.Direction direction(boolean reversed) {
        return reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD;
    }
}
