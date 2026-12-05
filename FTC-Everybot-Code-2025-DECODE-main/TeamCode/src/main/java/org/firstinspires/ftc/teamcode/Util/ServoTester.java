package org.firstinspires.ftc.teamcode.Util;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Robot.Constants;

// Finds the arm UP position. Starts at the DOWN positions (left 0.56, right 0.45).
// The servos are mirrored, so each press moves one +0.01 and the other -0.01.
// Positions are stored as whole hundredths so they never drift.
@TeleOp(name = "SERVO TESTER", group = "Util")
public class ServoTester extends OpMode {

    private static final int MAX = 100;

    private Servo left, right;
    private int leftPos;
    private int rightPos;

    private boolean wasUp, wasDown, wasLeft, wasRight;

    @Override
    public void init() {
        left = hardwareMap.get(Servo.class, Constants.LEFT_ARM_NAME);
        right = hardwareMap.get(Servo.class, Constants.RIGHT_ARM_NAME);
        left.setDirection(Servo.Direction.FORWARD);
        right.setDirection(Servo.Direction.FORWARD);
        leftPos = (int) Math.round(Constants.LEFT_ARM_DOWN_POS * 100);
        rightPos = (int) Math.round(Constants.RIGHT_ARM_DOWN_POS * 100);
    }

    @Override
    public void start() {
        left.setPosition(leftPos / 100.0);
        right.setPosition(rightPos / 100.0);
    }

    @Override
    public void loop() {
        // dpad up / right = left +0.01, right -0.01
        if (gamepad1.dpad_up && !wasUp) { leftPos++; rightPos--; }
        if (gamepad1.dpad_right && !wasRight) { leftPos++; rightPos--; }
        // dpad down / left = left -0.01, right +0.01
        if (gamepad1.dpad_down && !wasDown) { leftPos--; rightPos++; }
        if (gamepad1.dpad_left && !wasLeft) { leftPos--; rightPos++; }

        wasUp = gamepad1.dpad_up;
        wasDown = gamepad1.dpad_down;
        wasLeft = gamepad1.dpad_left;
        wasRight = gamepad1.dpad_right;

        leftPos = Math.max(0, Math.min(MAX, leftPos));
        rightPos = Math.max(0, Math.min(MAX, rightPos));

        left.setPosition(leftPos / 100.0);
        right.setPosition(rightPos / 100.0);

        telemetry.addData("Left servo (" + Constants.LEFT_ARM_NAME + ")", "%.2f", leftPos / 100.0);
        telemetry.addData("Right servo (" + Constants.RIGHT_ARM_NAME + ")", "%.2f", rightPos / 100.0);
        telemetry.addLine("DPAD UP/RIGHT: left +0.01, right -0.01");
        telemetry.addLine("DPAD DOWN/LEFT: left -0.01, right +0.01");
        telemetry.update();
    }
}
