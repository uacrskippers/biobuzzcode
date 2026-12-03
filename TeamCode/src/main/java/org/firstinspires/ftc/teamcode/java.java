package org.firstinspires.ftc.teamcode;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.BuiltinCameraDirection;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.List;

@TeleOp
public class java extends LinearOpMode {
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

        initAprilTag();

        waitForStart();

        while (opModeIsActive()) {
            moverobottank();
            runindexer();
            runintake();
            runshooter();

            if(this.gamepad1.circle) {
                positionForShooting();
            }

            telemetry.update();
        }
    }

    private void moveMotors(double LBM, double LFM, double RBM, double RFM) {
        LeftBackMotor.setPower(LBM);
        LeftFrontMotor.setPower(LFM);
        RightBackMotor.setPower(RBM);
        RightFrontMotor.setPower(RFM);
    }
    private void moverobottank() {
        if (this.gamepad1.dpadLeftWasReleased()) {move = !move;}
        if (move) {
            // left motor movement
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
            // right motor movement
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
            // left movement
            if (this.gamepad1.right_stick_x < -0.75  ) {
                moveMotors(0.0, 0.0, 1.0, 1.0);
            }
            if (this.gamepad1.left_stick_x < -0.75) {
                moveMotors(1.0, 1.0, 0.0,0.0);
            }
                // right movement
            if( this.gamepad1.left_stick_x > 0.75) {
                moveMotors(-1.0, -1.0, 0.0, 0.0);
            }
            if(this.gamepad1.right_stick_x >  0.75){
                moveMotors(0.0,0.0,-1.0,-1.0);
            }
        }
    }


    //    private void mechanummovement() {
//        try {
//            DcMotorEx LeftFrontMotorEx = (DcMotorEx) LeftFrontMotor;
//            DcMotorEx RightFrontMotorEx = (DcMotorEx) RightFrontMotor;
//            DcMotorEx LeftBackMotorEx = (DcMotorEx) LeftBackMotor;
//            DcMotorEx RightBackMotorEx = (DcMotorEx) RightBackMotor;
//            double leftFrontVelocity = this.gamepad1.left_stick_y + this.gamepad1.left_stick_x + this.gamepad1.right_stick_x;
//            double rightFrontVelocity = this.gamepad1.left_stick_y - this.gamepad1.left_stick_x - this.gamepad1.right_stick_x;
//            double leftBackVelocity = this.gamepad1.left_stick_y - this.gamepad1.left_stick_x + this.gamepad1.right_stick_x;
//            double rightBackVelocity = this.gamepad1.left_stick_y + this.gamepad1.left_stick_x - this.gamepad1.left_stick_x;
//
//            double maxPower = Math.max(Math.max(Math.abs(leftFrontVelocity), Math.abs(rightFrontVelocity)), Math.max(Math.abs(leftBackVelocity), Math.abs(rightBackVelocity)));
//            if (maxPower > 1.0) {
//                leftFrontVelocity /= maxPower;
//                rightFrontVelocity /= maxPower;
//                leftBackVelocity /= maxPower;
//                rightBackVelocity /= maxPower;
//            }
//
//            LeftFrontMotorEx.setVelocity(((312*leftFrontVelocity)/60)*pprShooter);
//            RightFrontMotorEx.setVelocity(((312*rightFrontVelocity)/60)*pprShooter);
//            LeftBackMotorEx.setVelocity(((312*leftBackVelocity)/60)*pprShooter);
//            RightBackMotorEx.setVelocity(((312*rightBackVelocity)/60)*pprShooter);
//        }catch(Throwable e){telemetry.addData("Mechanum Drive Error: ", e.getMessage());}
//    }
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

    private void positionForShooting() {
        telemetry.addData("Detecting tags ", 0);
        List<AprilTagDetection> currentDetections = aprilTag.getDetections();

        for (AprilTagDetection detection : currentDetections) {
            if (detection instanceof AprilTagSingleDetection) {
                AprilTagSingleDetection singleDet = (AprilTagSingleDetection) detection;

                telemetry.addData("Detected: ", singleDet.id);
                telemetry.addData("Distance: ", singleDet.ftcPose.range);
                telemetry.addData("Bearing: ", singleDet.ftcPose.bearing);
            }
            else {
                AprilTagClusterDetection clusterDet = (AprilTagClusterDetection) detection;

                telemetry.addData("Detected: ", clusterDet.metadata.name);
                telemetry.addData("Percent: ", clusterDet.percentClusterFound);
                telemetry.addData("Distance: ", clusterDet.ftcPose.range);
                telemetry.addData("Bearing: ", clusterDet.ftcPose.bearing);
                telemetry.addData("Pitch: ", clusterDet.ftcPose.pitch);
                telemetry.addData("Elevation: ", clusterDet.ftcPose.elevation);

                if (Math.abs(clusterDet.ftcPose.pitch) > 0.1) {
                    double velocity = Math.abs(clusterDet.ftcPose.pitch) / 100 > 1 ? (clusterDet.ftcPose.pitch > 0 ? 1 : -1) : clusterDet.ftcPose.pitch / 100;
//                    left.setPower(velocity);
//                    right.setPower(-velocity);
                } else {
//                    left.setPower(0);
//                    right.setPower(0);
                }
                if (Math.abs(clusterDet.ftcPose.range - 55) > 0.5) {
                    double velocity = Math.abs(clusterDet.ftcPose.range - 55) / 20 > 1 ? (clusterDet.ftcPose.range - 55 > 0 ? 1 : -1) : (clusterDet.ftcPose.range - 55) / 20;
//                    left.setPower(velocity);
//                    right.setPower(velocity);
                } else {
//                    left.setPower(0);
//                    right.setPower(0);
                }
            }
        }
    }
}