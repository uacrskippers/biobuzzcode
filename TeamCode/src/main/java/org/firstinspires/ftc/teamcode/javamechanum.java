package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.robotcore.external.hardware.camera.BuiltinCameraDirection;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.List;

@TeleOp
public class javamechanum extends LinearOpMode {
    private DcMotor LeftFrontMotor;
    private DcMotor LeftBackMotor;
    private DcMotor RightFrontMotor;
    private DcMotor RightBackMotor;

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

        waitForStart();

        while (opModeIsActive()) {
            mechanummovement();

            telemetry.update();
        }
    }

    private void mechanummovement() {
        try {
            DcMotorEx LeftFrontMotorEx = (DcMotorEx) LeftFrontMotor;
            DcMotorEx RightFrontMotorEx = (DcMotorEx) RightFrontMotor;
            DcMotorEx LeftBackMotorEx = (DcMotorEx) LeftBackMotor;
            DcMotorEx RightBackMotorEx = (DcMotorEx) RightBackMotor;

            double leftFrontVelocity = this.gamepad1.right_stick_x - this.gamepad1.left_stick_x + this.gamepad1.left_stick_y;
            double rightFrontVelocity = this.gamepad1.right_stick_x + this.gamepad1.left_stick_x - this.gamepad1.left_stick_y;
            double leftBackVelocity = this.gamepad1.right_stick_x + this.gamepad1.left_stick_x + this.gamepad1.left_stick_y;
            double rightBackVelocity = this.gamepad1.right_stick_x - this.gamepad1.left_stick_x - this.gamepad1.left_stick_y;

            double maxPower = Math.max(Math.max(Math.abs(leftFrontVelocity), Math.abs(rightFrontVelocity)), Math.max(Math.abs(leftBackVelocity), Math.abs(rightBackVelocity)));
            if (maxPower > 0.0) {
                leftFrontVelocity /= maxPower;
                rightFrontVelocity /= maxPower;
                leftBackVelocity /= maxPower;
                rightBackVelocity /= maxPower;
            }

            LeftFrontMotorEx.setVelocity(((117*leftFrontVelocity)/60)*1425.1);
            RightFrontMotorEx.setVelocity(((117*rightFrontVelocity)/60)*pprShooter);
            LeftBackMotorEx.setVelocity(((117*leftBackVelocity)/60)*pprShooter);
            RightBackMotorEx.setVelocity(((117*rightBackVelocity)/60)*pprShooter);

            /*LeftFrontMotorEx.setPower(leftFrontVelocity);
            RightFrontMotorEx.setPower(rightFrontVelocity * 117.0/312.0);
            LeftBackMotor.setPower(leftBackVelocity * 117.0/312.0);
            RightBackMotor.setPower(rightBackVelocity * 117.0/312.0);

             */

        }catch(Throwable e){telemetry.addData("Mechanum Drive Error: ", e.getMessage());}
    }
}