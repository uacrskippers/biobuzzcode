package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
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

@TeleOp
public class autonomous1 extends LinearOpMode {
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
        LeftFrontMotor=hardwareMap.get(DcMotor.class, "LeftFrontmotor");
        LeftBackMotor=hardwareMap.get(DcMotor.class, "LeftBackMotor");
        RightFrontMotor=hardwareMap.get(DcMotor.class, "RightFrontMotor");
        RightBackMotor=hardwareMap.get(DcMotor.class, "RightBackMotor");
        intake=hardwareMap.get(DcMotor.class, "intake");
        index=hardwareMap.get(CRServo.class, "indexer");
        shooter=hardwareMap.get(DcMotor.class, "launcher");

        RevHubOrientationOnRobot.LogoFacingDirection logoDirection = RevHubOrientationOnRobot.LogoFacingDirection.RIGHT;
        RevHubOrientationOnRobot.UsbFacingDirection  usbDirection  = RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;
        RevHubOrientationOnRobot orientationOnRobot = new RevHubOrientationOnRobot(logoDirection, usbDirection);

        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(orientationOnRobot));

        initAprilTag();

        waitForStart();

        moveForward(10000);
        TurnLeft(90);
        runindexer();
        runshooter();
        try {
            Thread.sleep(5000);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
        TurnLeft(90);
        moveForward(5000);
        TurnRight(90);
        moveForward(20000);
        TurnLeft(90);
        moveForward(1000);
//        while (opModeIsActive()) {
//            moverobottank();
//            runindexer();
//            runintake();
//            runshooter();
//
//            if(this.gamepad1.circle) {
//                positionForShooting();
//            }
//
//            telemetry.update();
//        }
    }

    private void moveForward(long time) {
        moveMotors(-1.0, -1.0, 1.0, 1.0);

        try {
            Thread.sleep(time);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
        moveMotors(0.0, 0.0, 0.0, 0.0);
    }
    private void TurnRight(double degrees) {
        double StartingOrientation = getHeading();
        moveMotors(1.0, 1.0, 1.0, 1.0);
        while (StartingOrientation + degrees <= getHeading()){
            //do nothing
        }

          moveMotors(0.0, 0.0, 0.0, 0.0);
    }
    private void TurnLeft(double degrees) {
        double StartingOrientation = getHeading();
        moveMotors(-1.0, -1.0, -1.0, -1.0);
        while (StartingOrientation - degrees >= getHeading()){
            //do nothing
        }
        moveMotors(0.0, 0.0, 0.0, 0.0);
    }

    private void moveMotors(double LBM, double LFM, double RBM, double RFM) {
        LeftBackMotor.setPower(LBM);
        LeftFrontMotor.setPower(LFM);
        RightBackMotor.setPower(RBM);
        RightFrontMotor.setPower(RFM);
    }
    public double getHeading() {
        YawPitchRollAngles orientation = imu.getRobotYawPitchRollAngles();
        return orientation.getYaw(AngleUnit.DEGREES);
    }
    private void moverobottank() {
        if (this.gamepad1.dpadLeftWasReleased()) {move = !move;}
        if (move) {
            if (-this.gamepad1.left_stick_y < -0.75) {
                moveMotors(-1.0, 1.0, 0.0, 0.0);
            } else if (Math.abs(this.gamepad1.left_stick_y) < 0.1) {
                moveMotors(0.0, 0.0, 0.0, 0.0);
            } else if (-this.gamepad1.left_stick_y > 0.75) {
                moveMotors(1.0, -1.0, 0.0, 0.0);
            } else if (Math.abs(this.gamepad1.left_stick_y) < 0.1) {
                moveMotors(0.0, 0.0, 0.0, 0.0);
            } else {
                LeftFrontMotor.setPower(this.gamepad1.left_stick_y);
                LeftBackMotor.setPower(-this.gamepad1.left_stick_y);
            }
            if (this.gamepad1.right_stick_y < -0.75) {
                moveMotors(0.0, 0.0, -1.0, 1.0);
            } else if (Math.abs(this.gamepad1.right_stick_y) < 0.1) {
                moveMotors(0.0, 0.0, 0.0, 0.0);
            } else if (this.gamepad1.right_stick_y > 0.75) {
                moveMotors(0.0, 0.0, 1.0, -1.0);
            }    else if (Math.abs(this.gamepad1.right_stick_y) < 0.1) {
                moveMotors(0.0, 0.0, 0.0, 0.0);
            } else {
                RightFrontMotor.setPower(-this.gamepad1.right_stick_y);
                RightBackMotor.setPower(this.gamepad1.right_stick_y);
            }
        }
    }

    private void runintake() {
        if(this.gamepad1.right_trigger > 0.75) {
            intake.setPower(1.0);
        }
        else if(this.gamepad1.right_trigger > 0.1) {
            intake.setPower(this.gamepad1.right_trigger);
        }
        else if(this.gamepad1.right_bumper) {
            intake.setPower(-1.0);
        }
        else {
            intake.setPower(0.0);
        }
    }

    private void runindexer() {
        if(this.gamepad1.left_trigger > 0.75) {
            index.setPower(1.0);
            intake.setPower(1.0);
        }
        else if(this.gamepad1.left_trigger > 0.1) {
            index.setPower(this.gamepad1.left_trigger);
            intake.setPower(this.gamepad1.left_trigger);
        }
        else if(this.gamepad1.left_bumper) {
            index.setPower(-1.0);
        }
        else {
            index.setPower(0.0);
        }
    }

    private void runshooter() {
        DcMotorEx shooterex = (DcMotorEx) shooter;
        if(this.gamepad1.triangleWasReleased()) {
            shooterPower+=5;
            if(shooterPower>200) {
                shooterPower=200;
            }
        }
        if(this.gamepad1.squareWasReleased()) {
            shooterPower-=1;
            if(shooterPower<150) {
                shooterPower=150;
            }
        }
        shooterex.setVelocity((shooterPower/60)*pprShooter);
        telemetry.addData("Shooter Target Velocity: ", shooterPower);
        telemetry.addData("Shooter Velocity: ", (shooterex.getVelocity()/pprShooter)*60);

    }

    private void initAprilTag() {

        // Create the AprilTag processor the easy way.
        aprilTag = AprilTagProcessor.easyCreateWithDefaults();

        // Create the vision portal the easy way.
        if (USE_WEBCAM) {
            visionPortal = VisionPortal.easyCreateWithDefaults(
                    hardwareMap.get(WebcamName.class, "Webcam 1"), aprilTag);
        } else {
            visionPortal = VisionPortal.easyCreateWithDefaults(
                    BuiltinCameraDirection.BACK, aprilTag);
        }

    }
}