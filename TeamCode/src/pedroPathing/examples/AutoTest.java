package pedroPathing.examples;


import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Pose;
import com.pedropathing.pathgen.BezierCurve;
import com.pedropathing.pathgen.BezierLine;
import com.pedropathing.pathgen.PathChain;
import com.pedropathing.pathgen.Point;
import com.pedropathing.util.Timer;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import pedroPathing.constants.FConstants;
import pedroPathing.constants.LConstants;

@Autonomous(name = "TestAuto", group = "Examples")
public class AutoTest extends OpMode {

    private Follower follower;
    private Timer pathTimer, actionTimer, opmodeTimer;
    private int pathState;

    private final Pose startPose = new Pose(9, 72, Math.toRadians(0));

    private final Pose firstSpec = new Pose(35, 72, Math.toRadians(0));

    private final Pose firstPushSet = new Pose(62, 24, Math.toRadians(360));

    private final Pose firstPush = new Pose(18, 24, Math.toRadians(360));

    private final Pose secondPushSet = new Pose(62, 16, Math.toRadians(180));

    private final Pose secondPush = new Pose(18, 16, Math.toRadians(180));

    private final Pose thirdPushSet = new Pose(62, 13, Math.toRadians(180));

    private final Pose thirdPush = new Pose(18, 13, Math.toRadians(180));

    private final Pose takeSpec = new Pose(12, 67, Math.toRadians(180));

    private PathChain specOne, goingPush, pushFirst, goingBackOne, goingPushSecond, pushSecond, goingBackTwo, goingPushThird, pushThird, specLoad, scoreSpec;

    public void buildPaths() {

        specOne = follower.pathBuilder()
                .addPath(new BezierLine(new Point(startPose), new Point(firstSpec)))
                .setTangentHeadingInterpolation()
                .build();

        goingPush = follower.pathBuilder()
                .addPath(new BezierCurve(new Point(firstSpec), new Point(35, 48), new Point(firstPushSet)))
                .setTangentHeadingInterpolation()
                .build();

        pushFirst = follower.pathBuilder()
                .addPath(new BezierLine(new Point(firstPushSet), new Point(firstPush)))
                .setTangentHeadingInterpolation()
                .build();

        goingBackOne = follower.pathBuilder()
                .addPath(new BezierLine(new Point(firstPush), new Point(firstPushSet)))
                .setReversed(true)
                .build();

        goingPushSecond = follower.pathBuilder()
                .addPath(new BezierLine(new Point(firstPushSet), new Point(secondPushSet)))
                .setConstantHeadingInterpolation(Math.toRadians(180))
                .build();

        pushSecond = follower.pathBuilder()
                .addPath(new BezierLine(new Point(secondPushSet), new Point(secondPush)))
                .setTangentHeadingInterpolation()
                .build();

        goingBackTwo = follower.pathBuilder()
                .addPath(new BezierLine(new Point(secondPush), new Point(secondPushSet)))
                .setReversed(true)
                .build();

        goingPushThird = follower.pathBuilder()
                .addPath(new BezierLine(new Point(secondPushSet), new Point(thirdPushSet)))
                .setConstantHeadingInterpolation(Math.toRadians(180))
                .build();

        pushThird = follower.pathBuilder()
                .addPath(new BezierLine(new Point(thirdPushSet), new Point(thirdPush)))
                .setTangentHeadingInterpolation()
                .build();

        specLoad = follower.pathBuilder()
                .addPath(new BezierCurve(new Point(thirdPush), new Point(11, 10), new Point(takeSpec)))
                .setTangentHeadingInterpolation()
                .build();
        
        scoreSpec = follower.pathBuilder()
                .addPath(new BezierLine(new Point(takeSpec), new Point(firstSpec)))
                .setLinearHeadingInterpolation(Math.toRadians(90), Math.toRadians(270))
                .build();
    }

    public void autonomousPathUpdate() {
        switch (pathState) {
            case 0 :
                follower.followPath(specOne);
                setPathState(1);
                break;

            case 1:
                if (!follower.isBusy()) {
                    follower.followPath(goingPush);
                    setPathState(2);
                }
                break;

            case 2:
                if (!follower.isBusy()) {
                    follower.followPath(pushFirst);
                    setPathState(3);
                }
                break;

            case 3:
                if (!follower.isBusy()) {
                    follower.followPath(goingBackOne);
                    setPathState(4);
                }
                break;

            case 4:
                if (!follower.isBusy()) {
                    follower.followPath(goingPushSecond);
                    setPathState(5);
                }
                break;

            case 5:
                if (!follower.isBusy()) {
                    follower.followPath(pushSecond);
                    setPathState(6);
                }
                break;

            case 6:
                if (!follower.isBusy()) {
                    follower.followPath(goingBackTwo);
                    setPathState(7);
                }
                break;

            case 7:
                if (!follower.isBusy()) {
                    follower.followPath(goingPushThird);
                    setPathState(8);
                }
                break;

            case 8:
                if (!follower.isBusy()) {
                    follower.followPath(pushThird);
                    setPathState(9);
                }
                break;

            case 9:
                if (!follower.isBusy()) {
                    follower.followPath(specLoad);
                    setPathState(10);
                }
                break;

            case 10:
                if (!follower.isBusy()) {
                    follower.followPath(scoreSpec);
                    setPathState(11);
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
        follower.update();
        autonomousPathUpdate();

        telemetry.addData("path state", pathState);
        telemetry.addData("x", follower.getPose().getX());
        telemetry.addData("y", follower.getPose().getY());
        telemetry.addData("heading", follower.getPose().getHeading());
        telemetry.update();
    }
    @Override
    public void init() {
        pathTimer = new Timer();
        opmodeTimer = new Timer();
        opmodeTimer.resetTimer();

        follower = new Follower(hardwareMap, FConstants.class, LConstants.class);
        follower.setStartingPose(startPose);
        buildPaths();
    }

    @Override
    public void init_loop() {}

    @Override
    public void start() {
        opmodeTimer.resetTimer();
        setPathState(0);
    }

    @Override
    public void stop() {
    }
}