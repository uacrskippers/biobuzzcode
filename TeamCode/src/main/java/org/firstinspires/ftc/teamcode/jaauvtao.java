package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.hardware.camera.BuiltinCameraDirection;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.List;

@Autonomous(name="Robot: Autonomous", group="Robot")
public class jaauvtao extends LinearOpMode {
    private DcMotor LeftFrontMotor;
    private DcMotor LeftBackMotor;
    private DcMotor RightFrontMotor;
    private DcMotor RightBackMotor;
    private DcMotor intake;
    private CRServo index;
    private DcMotor shooter;

    private double shooterPower = 0;

    private static double pprShooter = 537.7;
    private double lastTime = 0;
    private double time;
    private double ticksShooter;
    private double lastTicksShooter = 0;
    private double rpmLastShooter = 0;

    private IMU imu         = null;

    private boolean move = false;

    private static final boolean USE_WEBCAM = true;  // true for webcam, false for phone camera

    /**
     * The variable to store our instance of the AprilTag processor.
     */
    private AprilTagProcessor aprilTag;

    /**
     * The variable to store our instance of the vision portal.
     */
    private VisionPortal visionPortal;

    @Override
    public void runOpMode() {

        telemetry.addData("Status", "Initialized");
        telemetry.update();
        LeftFrontMotor=hardwareMap.get(DcMotor.class, "LeftFrontMotor");
        LeftBackMotor=hardwareMap.get(DcMotor.class, "LeftBackMotor");
        RightFrontMotor=hardwareMap.get(DcMotor.class, "RightFrontMotor");
        RightBackMotor=hardwareMap.get(DcMotor.class, "RightBackMotor");
        intake=hardwareMap.get(DcMotor.class, "intake");
        index=hardwareMap.get(CRServo.class, "indexer");
        shooter=hardwareMap.get(DcMotor.class, "launcher");

        LeftFrontMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        LeftBackMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        RightFrontMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        RightBackMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        RevHubOrientationOnRobot.LogoFacingDirection logoDirection = RevHubOrientationOnRobot.LogoFacingDirection.RIGHT;
        RevHubOrientationOnRobot.UsbFacingDirection  usbDirection  = RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;
        RevHubOrientationOnRobot orientationOnRobot = new RevHubOrientationOnRobot(logoDirection, usbDirection);

        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(orientationOnRobot));

        waitForStart();

        moveForward(50, 1);
        TurnLeft(90);
        runshooter();
        runindexer();
        try {
            Thread.sleep(5000);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
        TurnLeft(90);
        moveForward(50, 1);
        TurnRight(90);
        moveForward(20, 1);
        TurnLeft(90);
        moveForward(10, 1);
    }

    private void moveForward(double distance, double speed) {
        double degreesToTurn = 360 * (distance / (4 * Math.PI));
        double timeToTurn = 60000 * degreesToTurn / (speed * 312 * 360);
        long time = (long) timeToTurn;

        moveMotorsEx(312 * speed, -312 * speed, -312 * speed, 312 * speed);
        try {
            Thread.sleep(time);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
        moveMotors(0.0, 0.0, 0.0, 0.0);
    }
    private void TurnLeft(double degrees) {
        imu.resetYaw();
        double StartingOrientation = getHeading();
        telemetry.addData("Heading: ", getHeading());
        moveMotorsEx(-150, 150, -150, 150);
        while (StartingOrientation - degrees <= getHeading()){
            telemetry.addData("Wanted Heading: ", StartingOrientation - degrees);
            telemetry.addData("Heading: ", getHeading());
            telemetry.update();
        }
        moveMotors(0.0, 0.0, 0.0, 0.0);
    }
    private void TurnRight(double degrees) {
        imu.resetYaw();
        double StartingOrientation = getHeading();
        telemetry.addData("Heading: ", getHeading());
        moveMotorsEx(150, -150, 150, -150);
        while (StartingOrientation + degrees >= getHeading()){
            telemetry.addData("Wanted Heading: ", StartingOrientation + degrees);
            telemetry.addData("Heading: ", getHeading());
            telemetry.update();
        }
        moveMotors(0.0, 0.0, 0.0, 0.0);
    }

    private void moveMotors(double LBM, double LFM, double RBM, double RFM) {
        LeftBackMotor.setPower(LBM);
        LeftFrontMotor.setPower(LFM);
        RightBackMotor.setPower(RBM);
        RightFrontMotor.setPower(RFM);
    }

    private void moveMotorsEx(double LBM, double LFM, double RBM, double RFM) {
        DcMotorEx lFMotorEx = (DcMotorEx) LeftFrontMotor;
        DcMotorEx lBMotorEx = (DcMotorEx) LeftBackMotor;
        DcMotorEx rFMotorEx = (DcMotorEx) RightFrontMotor;
        DcMotorEx rBMotorEx = (DcMotorEx) RightBackMotor;

        lFMotorEx.setVelocity(LFM * pprShooter);
        lBMotorEx.setPower(LBM * pprShooter);
        rFMotorEx.setPower(RFM * pprShooter);
        rBMotorEx.setPower(RBM * pprShooter);
    }
    public double getHeading() {
        YawPitchRollAngles orientation = imu.getRobotYawPitchRollAngles();
        return orientation.getYaw(AngleUnit.DEGREES);
    }
    private void runindexer() {
        index.setPower(1.0);
        intake.setPower(1.0);
    }

    private void runshooter() {
        DcMotorEx shooterex = (DcMotorEx) shooter;
        shooterex.setVelocity(555);
        telemetry.addData("Shooter Target Velocity: ", shooterPower);
        telemetry.addData("Shooter Velocity: ", (shooterex.getVelocity()/pprShooter)*60);

    }
}