package org.firstinspires.ftc.teamcode.Auto;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.pedropathing.util.Timer;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.Robot.Alliance;
import org.firstinspires.ftc.teamcode.Robot.Constants;
import org.firstinspires.ftc.teamcode.Robot.MatchData;
import org.firstinspires.ftc.teamcode.Robot.RobotHardware;

@Autonomous (name = "Red_1Tip_Scoring", group = "what does this even do?")
public class Red_1_Tip_Scoring extends OpMode {

    private RobotHardware robot;
    private Follower follower;

    private Timer pathTimer, opmodeTimer;
    private TelemetryManager telemetryM;

    private int pathState;
    private final Pose startPose = new Pose(58.43, 133.41, Math.toRadians(270));
    // wait, then drive to ScoringShootPose and shoot the preload

    private final Pose FlowerLineup = new Pose(46.43, 110.57, Math.toRadians(90));
// flower arm down
    // intake on

    private final Pose flowerIntake = new Pose(46.43, 130, Math.toRadians(90));

    private final Pose prepareShoot2 = new Pose(61.80, 117, Math.toRadians(270));

    private final Pose ScoringShootPose = Constants.RED_SCORING_SHOOT_POSE;
//shoot, raise flower arm
    private final Pose AboutToPark = new Pose(54.069, 111, Math.toRadians(270));

    private final Pose endPose = new Pose(11.658,100, Math.toRadians(270));
    //stop intake



    private PathChain startToScoringShoot, scoringShootToFlowerLineup, flowerLineupToFlowerIntake;
    private PathChain flowerIntakeToPrepareShoot2, prepareShoot2ToScoringShoot;
    private PathChain scoringShootToAboutToPark, aboutToParkToEnd;

    private PathChain buildLine(Pose from, Pose to) {
        return follower.pathBuilder()
                .addPath(new BezierLine(from, to))
                .setLinearHeadingInterpolation(from.getHeading(), to.getHeading())
                .build();
    }

    public void buildPaths() {
        startToScoringShoot = buildLine(startPose, ScoringShootPose);
        scoringShootToFlowerLineup = buildLine(ScoringShootPose, FlowerLineup);
        flowerLineupToFlowerIntake = buildLine(FlowerLineup, flowerIntake);
        flowerIntakeToPrepareShoot2 = buildLine(flowerIntake, prepareShoot2);
        prepareShoot2ToScoringShoot = buildLine(prepareShoot2, ScoringShootPose);
        scoringShootToAboutToPark = buildLine(ScoringShootPose, AboutToPark);
        aboutToParkToEnd = buildLine(AboutToPark, endPose);
    }

    public void autonomousPathUpdate() {

        switch (pathState) {
            case 0:
                // wait at the start, then drive to the scoring shoot pose
                if (pathTimer.getElapsedTimeSeconds() > Constants.AUTO_START_WAIT) {
                    follower.followPath(startToScoringShoot, true);
                    setPathState(1);
                }
                break;

            case 1:
                if (!follower.isBusy()) {
                    // outtake so a stray ball can't fall into the catapult
                    robot.startShotOuttake();
                    setPathState(2);
                }
                break;

            case 2:
                // wait before shooting the preload
                if (pathTimer.getElapsedTimeSeconds() > Constants.AUTO_PRE_SHOT_OUTTAKE_TIME) {
                    robot.catapult.launch();
                    setPathState(3);
                }
                break;

            case 3:
                if (robot.isShotFiredAndSettled()) {
                    setPathState(4);
                }
                break;

            case 4:
                // wait after the shot, then turn around and go to the flower
                if (pathTimer.getElapsedTimeSeconds() > Constants.AUTO_SHOT_WAIT) {
                    follower.followPath(scoringShootToFlowerLineup, true);
                    setPathState(5);
                }
                break;

            case 5:
                if (!follower.isBusy()) {
                    // flower arm down, intake on
                    robot.arm.down();
                    robot.intake.in();
                    follower.followPath(flowerLineupToFlowerIntake, true);
                    setPathState(6);
                }
                break;

            case 6:
                if (!follower.isBusy()) {
                    setPathState(7);
                }
                break;

            case 7:
                // wait at flower intake
                if (pathTimer.getElapsedTimeSeconds() > Constants.AUTO_FLOWER_WAIT) {
                    follower.followPath(flowerIntakeToPrepareShoot2, true);
                    setPathState(8);
                }
                break;

            case 8:
                if (!follower.isBusy()) {
                    // go to scoring shoot pose
                    follower.followPath(prepareShoot2ToScoringShoot, true);
                    setPathState(9);
                }
                break;

            case 9:
                if (!follower.isBusy()) {
                    // outtake so a stray ball can't fall into the catapult
                    robot.startShotOuttake();
                    setPathState(10);
                }
                break;

            case 10:
                // wait before the shot
                if (pathTimer.getElapsedTimeSeconds() > Constants.AUTO_PRE_SHOT_OUTTAKE_TIME) {
                    // shoot catapult
                    robot.catapult.launch();
                    setPathState(11);
                }
                break;

            case 11:
                if (robot.isShotFiredAndSettled()) {
                    setPathState(12);
                }
                break;

            case 12:
                // wait after the shot
                if (pathTimer.getElapsedTimeSeconds() > Constants.AUTO_SHOT_WAIT) {
                    // raise flower arm
                    robot.arm.up();
                    follower.followPath(scoringShootToAboutToPark, true);
                    setPathState(13);
                }
                break;

            case 13:
                if (!follower.isBusy()) {
                    follower.followPath(aboutToParkToEnd, true);
                    setPathState(14);
                }
                break;

            case 14:
                if (!follower.isBusy()) {
                    // stop intake
                    robot.intake.off();
                    setPathState(-1);
                }
                break;
        }
    }

    public void setPathState(int pState) {
        pathState = pState;
        pathTimer.resetTimer();
    }

    @Override
    public void loop() {
        robot.update();
        autonomousPathUpdate();
        telemetryM.update();

        telemetry.addData("path state", pathState);
        telemetry.addData("catapult mode", robot.catapult.getMode());
        telemetry.addData("x", follower.getPose().getX());
        telemetry.addData("y", follower.getPose().getY());
        telemetry.addData("heading", follower.getPose().getHeading());
        telemetry.addData("Intake Power", robot.intake.getPower());
        telemetry.update();

        telemetryM.debug("position", follower.getPose());
        telemetryM.debug("velocity", follower.getVelocity());
        telemetryM.debug("path state", pathState);
        telemetryM.debug("catapult mode", robot.catapult.getMode());
    }

    @Override
    public void init() {
        pathTimer = new Timer();
        opmodeTimer = new Timer();
        opmodeTimer.resetTimer();

        robot = new RobotHardware(hardwareMap, true);
        follower = robot.follower;
        telemetryM = PanelsTelemetry.INSTANCE.getTelemetry();

        buildPaths();
        follower.setStartingPose(startPose);

        telemetry.addData("Status", "Initialized");
        telemetry.update();
    }

    @Override
    public void init_loop() {
        MatchData.saveFromAuto(Alliance.RED, follower.getPose());
    }

    @Override
    public void start() {
        opmodeTimer.resetTimer();
        setPathState(0);
    }

    @Override
    public void stop() {
        robot.stop();
        MatchData.saveFromAuto(Alliance.RED, follower.getPose());
    }
}
