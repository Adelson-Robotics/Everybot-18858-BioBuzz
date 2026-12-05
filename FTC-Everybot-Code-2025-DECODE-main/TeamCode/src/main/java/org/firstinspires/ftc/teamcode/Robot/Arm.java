package org.firstinspires.ftc.teamcode.Robot;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;


// "arm" is the flower thing
public class Arm {
    private final Servo left;
    private final Servo right;

    public Arm(HardwareMap hardwareMap) {
        left = hardwareMap.get(Servo.class, Constants.LEFT_ARM_NAME);
        right = hardwareMap.get(Servo.class, Constants.RIGHT_ARM_NAME);
        left.setDirection(Servo.Direction.FORWARD);
        right.setDirection(Servo.Direction.FORWARD);
    }

    public void up()   { setPositions(Constants.LEFT_ARM_UP_POS, Constants.RIGHT_ARM_UP_POS); }
    public void down() { setPositions(Constants.LEFT_ARM_DOWN_POS, Constants.RIGHT_ARM_DOWN_POS); }

    // Same value on both servos (used by ARM CALIBRATION)
    public void setPosition(double position) { setPositions(position, position); }

    public void setPositions(double leftPos, double rightPos) {
        left.setPosition(leftPos);
        right.setPosition(rightPos);
    }

    public double getLeftPosition()  { return left.getPosition(); }
    public double getRightPosition() { return right.getPosition(); }
}
