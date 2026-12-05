package org.firstinspires.ftc.teamcode.Robot;

import com.pedropathing.geometry.Pose;

public enum Alliance {
    RED,
    BLUE;

    // same two shooting poses the autos use, blue is red rotated 180 degrees
    public Pose[] targetSetpoints() {
        boolean isBlue = this == BLUE;
        return new Pose[] {
                Constants.alliancePose(Constants.RED_AUDIENCE_SHOOT_POSE, isBlue),
                Constants.alliancePose(Constants.RED_SCORING_SHOOT_POSE, isBlue)
        };
    }

    // flips drive direction
    public double driveSign() {
        return this == RED ? -1 : 1;
    }

    // heading the BACK button resets to, matches the old RED/BLUE teleops
    public double resetHeading() {
        return this == RED ? 0 : Math.toRadians(180);
    }
}
