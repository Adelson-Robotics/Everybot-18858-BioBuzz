package org.firstinspires.ftc.teamcode.Robot;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.geometry.Pose;

@Configurable
public class Constants {

    // MOTOR NAMES, I WONDER WHAT THE CHANCES ARE IF ANYONE EVER SEES THIS. 
    public static String LEFT_CATAPULT_NAME  = "left_catapult";
    public static String RIGHT_CATAPULT_NAME = "right_catapult";
    public static String INTAKE_NAME         = "intake";
    public static String LEFT_ARM_NAME       = "left_flower";
    public static String RIGHT_ARM_NAME      = "right_flower";
    public static String LIMELIGHT_NAME      = "limelight";

    // INTAKE
    public static double INTAKE_IN_POWER  = 1.0;
    public static double INTAKE_OUT_POWER = -1.0;
    public static double INTAKE_OFF_POWER = 0.0;

    // CATAPULT
    public static double CATAPULT_UP_POWER   = -1.0;
    public static double CATAPULT_DOWN_POWER = 1.0;
    public static double CATAPULT_HOLD_POWER = 0.0;

    // ARM (placeholders, tune with ARM CALIBRATION)
    // Left/right servos are mirrored, so each has its own position.
    // Both DOWN and UP are measured with SERVO TESTER.
    public static double LEFT_ARM_DOWN_POS  = 0.55;
    public static double RIGHT_ARM_DOWN_POS = 0.46;
    public static double LEFT_ARM_UP_POS    = 0.29;
    public static double RIGHT_ARM_UP_POS   = 0.72;

    // ALL TELEOPS
    public static double LAUNCH_UP_DURATION       = 0.2;
    public static double LAUNCH_DOWN_DURATION     = 0.4;
    public static double STARTUP_DOWN_DURATION    = 0.25;
    public static double SETPOINT_TOLERANCE       = 2;
    public static double LAUNCH_HEADING_TOLERANCE = Math.toRadians(5);
    public static double LAUNCH_MAX_LINEAR_SPEED  = 4.0;
    public static double LAUNCH_MAX_ANGULAR_SPEED = 0.7;
    public static double DRIVER_DEADZONE          = 0.1;
    public static double TRIGGER_THRESHOLD        = 0.2;

    // LIMELIGHT (pose only corrected while the robot is nearly still)
    public static double LIMELIGHT_MAX_LINEAR_SPEED  = 1.8;
    public static double LIMELIGHT_MAX_ANGULAR_SPEED = 1.8;

    // TELEOP SHOTS (same setpoint, different catapult power)
    public static double SHOT_4_BALL_POWER = -1.0;  // Y
    public static double SHOT_3_BALL_POWER = -0.96; // X
    public static double SHOT_2_BALL_POWER = -0.89; // B
    public static double SHOT_1_BALL_POWER = -0.85; // A

    // RED + BLUE TELEOP start here if no pose was saved from auto
    public static Pose TELEOP_DEFAULT_START_POSE = new Pose(9, 9, 0);

    // SHOOTING POSES, used by ALL autos and ALL teleops (from Red_2_Tip_Audience)
    // Written as RED poses. BLUE uses the same poses rotated 180 degrees (see alliancePose).
    // Teleop Y/X/B/A drives to whichever one is closer.
    public static Pose RED_AUDIENCE_SHOOT_POSE =
            new Pose(57, 12, Math.toRadians(90));
    public static Pose RED_SCORING_SHOOT_POSE =
            new Pose(61.80, 129.74, Math.toRadians(270));

    // ALL AUTOS
    public static double AUTO_CATAPULT_HOLD_POWER     = 0;
    public static double AUTO_LAUNCH_UP_DURATION      = 0.25;
    public static double AUTO_LAUNCH_DOWN_DURATION    = 0.4;
    public static double AUTO_READY_MAX_LINEAR_SPEED  = 3;
    public static double AUTO_READY_MAX_ANGULAR_SPEED = 3;
    public static double AUTO_SLOW_DRIVE_POWER        = 0.5;
    // gentle stop at the end of the cross-field drive (IntakeAndDriveStart -> IntakeAndDriveEnd)
    // bigger distance / lower min power = slower deceleration
    public static double AUTO_DECEL_DISTANCE          = 20.0; // inches before the target to start slowing
    public static double AUTO_DECEL_MIN_POWER         = 0.4;  // max power right at the target
    public static double AUTO_GARDEN_TIMEOUT          = 3.0;
    public static double AUTO_SHOT_WAIT               = 0.25;
    // time at the shoot pose with the intake spinning out before the catapult fires
    public static double AUTO_PRE_SHOT_OUTTAKE_TIME   = 0.25;
    public static double AUTO_FLOWER_WAIT             = 0.5;
    public static double AUTO_START_WAIT              = 10.0;

    public static final double fieldSize = 144.0;

    // autos are written with red poses, blue rotates them 180 degrees around the field center
    // (x, y, heading) -> (144 - x, 144 - y, heading + 180), heading kept in [0, 360)
    public static Pose alliancePose(Pose redPose, boolean isBlue) {
        if (!isBlue) return redPose;
        double heading = (redPose.getHeading() + Math.PI) % (2 * Math.PI);
        if (heading < 0) heading += 2 * Math.PI;
        return new Pose(fieldSize - redPose.getX(), fieldSize - redPose.getY(), heading);
    }
}
