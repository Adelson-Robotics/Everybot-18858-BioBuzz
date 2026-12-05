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

@Autonomous (name = "Blue_2Tip_Scoring", group = "what does this even do?")
public class Blue_2_Tip_Scoring extends OpMode {

    private RobotHardware robot;
    private Follower follower;

    private Timer pathTimer, opmodeTimer;
    private TelemetryManager telemetryM;

    private int pathState;
    private static final boolean isBlue = true;

    // every pose below is the RED pose from Red_2_Tip_Audience, rotated 180 degrees for blue
    private final Pose startPose = Constants.alliancePose(new Pose(55, 9, Math.toRadians(90)), isBlue);
    private final Pose AudienceShootPose = Constants.alliancePose(Constants.RED_AUDIENCE_SHOOT_POSE, isBlue);
    // launches
    private final Pose RotationPose = Constants.alliancePose(new Pose(14.11, 31.75, Math.toRadians(270)), isBlue);

    private final Pose GardenLineupPose = Constants.alliancePose(new Pose(7.75, 30.96, Math.toRadians(270)), isBlue);
    // drop flower arm
    // run intake
    private final Pose GardenPickupPose = Constants.alliancePose(new Pose(7.75, 14.35, Math.toRadians(270)), isBlue);
    // drive to this pose slower
    private final Pose FlowerAvoidance = Constants.alliancePose(new Pose(18.95, 50.7, Math.toRadians(270)), isBlue);

    private final Pose IntakeAndDriveStart = Constants.alliancePose(new Pose(28, 70, Math.toRadians(90)), isBlue);

    private final Pose IntakeAndDriveEnd = Constants.alliancePose(new Pose(28, 110, Math.toRadians(90)), isBlue);
// Stop intaking
    // lift arm
    private final Pose PrepareToShoot = Constants.alliancePose(new Pose(61.80, 105, Math.toRadians(270)), isBlue);


    private final Pose ScoringShootPose = Constants.alliancePose(Constants.RED_SCORING_SHOOT_POSE, isBlue);
//shoot
    private final Pose FlowerLineup = Constants.alliancePose(new Pose(46.43, 110.57, Math.toRadians(90)), isBlue);
// flower arm down
    // intake on

    private final Pose flowerIntake = Constants.alliancePose(new Pose(46.43, 130, Math.toRadians(90)), isBlue);

    private final Pose prepareShoot2 = Constants.alliancePose(new Pose(61.80, 117, Math.toRadians(270)), isBlue);
//go to scoringshootpose and shoot catapult
//raise flower arm
    // ---- after the last shot: AboutToPark -> THIRD FLOWER -> endPose ----
    // TODO: PLACEHOLDER coordinates, replace with the real ones (write them as RED poses)
    // flower arm down, intake on
    private final Pose NewFlowerLineup = Constants.alliancePose(new Pose(22,48.6, Math.toRadians(180)), isBlue);
    // BLUE ONLY: +2 in x and -2 in y after mirroring, to line up with the flower on blue
    private final Pose NewFlowerPickup = Constants.alliancePose(new Pose(14.45, 48.42, Math.toRadians(180)), isBlue)
            .plus(new Pose(2, -2, 0));
    // back away from the flower (between pickup and lineup), then raise the arm
    // TODO: PLACEHOLDER coordinates, replace with the real ones (RED pose)
    private final Pose NewFlowerBackup = Constants.alliancePose(new Pose(18, 48.42, Math.toRadians(180)), isBlue);
    // then drive straight to endPose
    private final Pose AboutToPark = Constants.alliancePose(new Pose(27,102, Math.toRadians(180)), isBlue);

    private final Pose endPose = Constants.alliancePose(new Pose(14.5,100, Math.toRadians(180)), isBlue);
    //stop intake



    private PathChain startToAudienceShoot, audienceShootToRotation, rotationToGardenLineup;
    private PathChain gardenLineupToGardenPickup, gardenPickupToFlowerAvoidance;
    private PathChain flowerAvoidanceToIntakeAndDriveStart, intakeAndDriveStartToEnd;
    private PathChain intakeAndDriveEndToPrepareToShoot, prepareToShootToScoringShoot;
    private PathChain scoringShootToFlowerLineup, flowerLineupToFlowerIntake;
    private PathChain flowerIntakeToPrepareShoot2, prepareShoot2ToScoringShoot;
    private PathChain scoringShootToAboutToPark, aboutToParkToNewFlowerLineup;
    private PathChain newFlowerLineupToNewFlowerPickup, newFlowerPickupToNewFlowerBackup;
    private PathChain newFlowerBackupToEnd;

    private PathChain buildLine(Pose from, Pose to) {
        return follower.pathBuilder()
                .addPath(new BezierLine(from, to))
                .setLinearHeadingInterpolation(from.getHeading(), to.getHeading())
                .build();
    }

    public void buildPaths() {
        startToAudienceShoot = buildLine(startPose, AudienceShootPose);
        audienceShootToRotation = buildLine(AudienceShootPose, RotationPose);
        rotationToGardenLineup = buildLine(RotationPose, GardenLineupPose);
        gardenLineupToGardenPickup = buildLine(GardenLineupPose, GardenPickupPose);
        gardenPickupToFlowerAvoidance = buildLine(GardenPickupPose, FlowerAvoidance);
        flowerAvoidanceToIntakeAndDriveStart = buildLine(FlowerAvoidance, IntakeAndDriveStart);
        intakeAndDriveStartToEnd = buildLine(IntakeAndDriveStart, IntakeAndDriveEnd);
        intakeAndDriveEndToPrepareToShoot = buildLine(IntakeAndDriveEnd, PrepareToShoot);
        prepareToShootToScoringShoot = buildLine(PrepareToShoot, ScoringShootPose);
        scoringShootToFlowerLineup = buildLine(ScoringShootPose, FlowerLineup);
        flowerLineupToFlowerIntake = buildLine(FlowerLineup, flowerIntake);
        flowerIntakeToPrepareShoot2 = buildLine(flowerIntake, prepareShoot2);
        prepareShoot2ToScoringShoot = buildLine(prepareShoot2, ScoringShootPose);
        scoringShootToAboutToPark = buildLine(ScoringShootPose, AboutToPark);
        aboutToParkToNewFlowerLineup = buildLine(AboutToPark, NewFlowerLineup);
        newFlowerLineupToNewFlowerPickup = buildLine(NewFlowerLineup, NewFlowerPickup);
        newFlowerPickupToNewFlowerBackup = buildLine(NewFlowerPickup, NewFlowerBackup);
        newFlowerBackupToEnd = buildLine(NewFlowerBackup, endPose);
    }

    public void autonomousPathUpdate() {

        switch (pathState) {
            case 0:
                follower.followPath(startToAudienceShoot, true);
                setPathState(1);
                break;

            case 1:
                if (!follower.isBusy()) {
                    // outtake so a stray ball can't fall into the catapult
                    robot.startShotOuttake();
                    setPathState(2);
                }
                break;

            case 2:
                // wait before the shot
                if (pathTimer.getElapsedTimeSeconds() > Constants.AUTO_PRE_SHOT_OUTTAKE_TIME) {
                    // launches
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
                // wait after the shot
                if (pathTimer.getElapsedTimeSeconds() > Constants.AUTO_SHOT_WAIT) {
                    follower.followPath(audienceShootToRotation, true);
                    setPathState(5);
                }
                break;

            case 5:
                if (!follower.isBusy()) {
                    follower.followPath(rotationToGardenLineup, true);
                    robot.arm.down();
                    setPathState(6);
                }
                break;

            case 6:
                // timeout in case it can't reach garden lineup
                if (!follower.isBusy() || pathTimer.getElapsedTimeSeconds() > Constants.AUTO_GARDEN_TIMEOUT) {
                    // drop flower arm, run intake, drive to garden pickup slower
                    robot.intake.in();
                    follower.followPath(gardenLineupToGardenPickup, Constants.AUTO_SLOW_DRIVE_POWER, true);
                    setPathState(7);
                }
                break;

            case 7:
                // timeout in case it can't reach garden pickup
                if (!follower.isBusy() || pathTimer.getElapsedTimeSeconds() > Constants.AUTO_GARDEN_TIMEOUT) {
                    follower.followPath(gardenPickupToFlowerAvoidance, true);
                    setPathState(8);
                }
                break;

            case 8:
                if (!follower.isBusy()) {
                    follower.followPath(flowerAvoidanceToIntakeAndDriveStart, true);
                    setPathState(9);
                }
                break;

            case 9:
                if (!follower.isBusy()) {
                    follower.followPath(intakeAndDriveStartToEnd, true);
                    setPathState(10);
                }
                break;

            case 10:
                // slow down gradually into IntakeAndDriveEnd so the robot doesn't tip
                robot.easeInto(IntakeAndDriveEnd);
                if (!follower.isBusy()) {
                    // lift arm, keep the intake running while driving to PrepareToShoot
                    robot.arm.up();
                    follower.followPath(intakeAndDriveEndToPrepareToShoot, true);
                    setPathState(11);
                }
                break;

            case 11:
                if (!follower.isBusy()) {
                    // reached PrepareToShoot, stop intaking
                    robot.intake.off();
                    follower.followPath(prepareToShootToScoringShoot, true);
                    setPathState(12);
                }
                break;

            case 12:
                if (!follower.isBusy()) {
                    // outtake so a stray ball can't fall into the catapult
                    robot.startShotOuttake();
                    setPathState(13);
                }
                break;

            case 13:
                // wait before the shot
                if (pathTimer.getElapsedTimeSeconds() > Constants.AUTO_PRE_SHOT_OUTTAKE_TIME) {
                    // shoot
                    robot.catapult.launch();
                    setPathState(14);
                }
                break;

            case 14:
                if (robot.isShotFiredAndSettled()) {
                    setPathState(15);
                }
                break;

            case 15:
                // wait after the shot
                if (pathTimer.getElapsedTimeSeconds() > Constants.AUTO_SHOT_WAIT) {
                    follower.followPath(scoringShootToFlowerLineup, true);
                    setPathState(16);
                }
                break;

            case 16:
                if (!follower.isBusy()) {
                    // flower arm down, intake on
                    robot.arm.down();
                    robot.intake.in();
                    follower.followPath(flowerLineupToFlowerIntake, true);
                    setPathState(17);
                }
                break;

            case 17:
                if (!follower.isBusy()) {
                    setPathState(18);
                }
                break;

            case 18:
                // wait at flower intake
                if (pathTimer.getElapsedTimeSeconds() > Constants.AUTO_FLOWER_WAIT) {
                    follower.followPath(flowerIntakeToPrepareShoot2, true);
                    setPathState(19);
                }
                break;

            case 19:
                if (!follower.isBusy()) {
                    // go to scoring shoot pose
                    follower.followPath(prepareShoot2ToScoringShoot, true);
                    setPathState(20);
                }
                break;

            case 20:
                if (!follower.isBusy()) {
                    // outtake so a stray ball can't fall into the catapult
                    robot.startShotOuttake();
                    setPathState(21);
                }
                break;

            case 21:
                // wait before the shot
                if (pathTimer.getElapsedTimeSeconds() > Constants.AUTO_PRE_SHOT_OUTTAKE_TIME) {
                    // shoot catapult
                    robot.catapult.launch();
                    setPathState(22);
                }
                break;

            case 22:
                if (robot.isShotFiredAndSettled()) {
                    setPathState(23);
                }
                break;

            case 23:
                // wait after the shot
                if (pathTimer.getElapsedTimeSeconds() > Constants.AUTO_SHOT_WAIT) {
                    // arm is still down and intake still on
                    follower.followPath(scoringShootToAboutToPark, true);
                    setPathState(24);
                }
                break;

            case 24:
                if (!follower.isBusy()) {
                    follower.followPath(aboutToParkToNewFlowerLineup, true);
                    setPathState(25);
                }
                break;

            case 25:
                if (!follower.isBusy()) {
                    // flower arm down, intake on
                    robot.arm.down();
                    robot.intake.in();
                    follower.followPath(newFlowerLineupToNewFlowerPickup, true);
                    setPathState(26);
                }
                break;

            case 26:
                if (!follower.isBusy()) {
                    setPathState(27);
                }
                break;

            case 27:
                // wait at the third flower
                if (pathTimer.getElapsedTimeSeconds() > Constants.AUTO_FLOWER_WAIT) {
                    // back away from the flower with the arm still down
                    follower.followPath(newFlowerPickupToNewFlowerBackup, true);
                    setPathState(28);
                }
                break;

            case 28:
                if (!follower.isBusy()) {
                    // clear of the flower, raise the arm and drive straight to the end pose
                    robot.arm.up();
                    follower.followPath(newFlowerBackupToEnd, true);
                    setPathState(29);
                }
                break;

            case 29:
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
        MatchData.saveFromAuto(Alliance.BLUE, follower.getPose());
    }

    @Override
    public void start() {
        opmodeTimer.resetTimer();
        robot.arm.up();
        setPathState(0);
    }

    @Override
    public void stop() {
        robot.stop();
        MatchData.saveFromAuto(Alliance.BLUE, follower.getPose());
    }
}
