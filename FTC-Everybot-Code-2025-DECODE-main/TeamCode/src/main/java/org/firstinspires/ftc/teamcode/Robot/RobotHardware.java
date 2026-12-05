package org.firstinspires.ftc.teamcode.Robot;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.pedropathing.math.Vector;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

// i just realized i should also have the motor configs here

public class RobotHardware {
    public final Follower follower;
    public final Intake intake;
    public final Catapult catapult;
    public final Arm arm;
    public final Limelight3A limelight;

    public RobotHardware(HardwareMap hardwareMap, boolean isAuto) {
        follower = org.firstinspires.ftc.teamcode.pedroPathing.Constants.createFollower(hardwareMap);
        intake = new Intake(hardwareMap);
        catapult = new Catapult(hardwareMap, isAuto);
        arm = new Arm(hardwareMap);
        limelight = hardwareMap.tryGet(Limelight3A.class, Constants.LIMELIGHT_NAME); // null if not configured
    }

    // ---- outtake around a shot (autos) ----
    // A stray ball can fall into the catapult while it is up and jam it.
    // Call startShotOuttake() when the robot reaches the shoot pose: the intake spins out
    // until the catapult has fired and come back down, then goes back to what it was doing.
    private boolean shotOuttakeActive = false;
    private boolean shotOuttakeSawLaunch = false;
    private double intakePowerBeforeShot = 0;

    public void startShotOuttake() {
        if (!shotOuttakeActive) intakePowerBeforeShot = intake.getPower();
        shotOuttakeActive = true;
        shotOuttakeSawLaunch = false;
        intake.out();
    }

    private void updateShotOuttake() {
        if (!shotOuttakeActive) return;
        if (catapult.isBusy()) {
            shotOuttakeSawLaunch = true;
        } else if (shotOuttakeSawLaunch) {
            shotOuttakeActive = false;
            // only restore if the auto hasn't already changed the intake itself
            if (intake.getPower() == Constants.INTAKE_OUT_POWER) intake.setPower(intakePowerBeforeShot);
        }
    }

    public void update() {
        follower.update();
        catapult.update();
        updateShotOuttake();
    }

    // Gentler stop for long drives (robot gets tippy braking hard from full speed).
    // Call every loop while the path runs: max power drops from 1 down to AUTO_DECEL_MIN_POWER
    // over the last AUTO_DECEL_DISTANCE inches, so the robot eases into the target.
    // (pedro's setBrakingStrength does nothing with predictive braking, so we scale power instead)
    // The next followPath(...) resets max power back to full.
    public void easeInto(Pose target) {
        Pose pose = follower.getPose();
        double distance = Math.hypot(target.getX() - pose.getX(), target.getY() - pose.getY());
        double fraction = Math.min(1, distance / Constants.AUTO_DECEL_DISTANCE);
        follower.setMaxPowerScaling(
                Constants.AUTO_DECEL_MIN_POWER + (1 - Constants.AUTO_DECEL_MIN_POWER) * fraction);
    }

    public double getLinearSpeed() {
        Vector v = follower.getVelocity();
        return Math.hypot(v.getXComponent(), v.getYComponent());
    }

    public double getAngularSpeed() {
        return Math.abs(follower.getAngularVelocity());
    }

    public boolean isShotFiredAndSettled() {
        return catapult.isBusy()
                && getLinearSpeed() < Constants.AUTO_READY_MAX_LINEAR_SPEED
                && getAngularSpeed() < Constants.AUTO_READY_MAX_ANGULAR_SPEED;
    }

    public void stop() {
        intake.off();
        catapult.stop();
    }
}
