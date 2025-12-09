package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import org.firstinspires.ftc.robotcore.external.State;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
// We import the OFFICIAL driver here:
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit; // Added this import
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

@TeleOp(name = "newCode", group = "Competition")
public class newCode extends LinearOpMode {

    GoBildaPinpointDriver odo; 

    @Override
    public void runOpMode() throws InterruptedException {
        // --- HARDWARE MAPPING ---
        DcMotor frontLeftMotor = hardwareMap.dcMotor.get("frontLeft");
        DcMotor backLeftMotor = hardwareMap.dcMotor.get("backLeft");
        DcMotor frontRightMotor = hardwareMap.dcMotor.get("frontRight");
        DcMotor backRightMotor = hardwareMap.dcMotor.get("backRight");
          DcMotor leftLauncher = hardwareMap.get(DcMotor.class, "leftLauncher");
      DcMotor rightLauncher = hardwareMap.get(DcMotor.class, "rightLauncher");
     Servo frontPusher = hardwareMap.get(Servo.class, "frontPusher");
      Servo rearPusher = hardwareMap.get(Servo.class, "rearPusher");
      DcMotor belt = hardwareMap.get(DcMotor.class, "belt");
      DcMotor roller = hardwareMap.get(DcMotor.class, "roller");
      Servo release = hardwareMap.get(Servo.class, "release");
    
      // --- SET ZERO POWER BEHAVIOR ---
// BRAKE helps the robot stop instantly. 
// FLOAT (default) lets it coast.
frontLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
backLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
frontRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
backRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

    double slowSpeed;
    int fastSpeed;
    boolean launchMode;
    float openState;
    float closedState;

        // --- MOTOR DIRECTIONS ---
        // Verify these match your specific robot!
        frontLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeftMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        frontRightMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        backRightMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        leftLauncher.setDirection(DcMotor.Direction.REVERSE);

        // --- PINPOINT INITIALIZATION ---
        // Map the hardware. Ensure Config name is "Pinpoint"
        odo = hardwareMap.get(GoBildaPinpointDriver.class, "Pinpoint");

        // --- FIXED LINE BELOW ---
        // We added DistanceUnit.MM so the robot knows these are millimeters
        odo.setOffsets(-84.0, -168.0, DistanceUnit.MM); 

        // Tell the driver which way the encoders are facing
        odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        odo.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD, GoBildaPinpointDriver.EncoderDirection.FORWARD);

        odo.resetPosAndIMU();

        telemetry.addData("Status", "Initialized. DO NOT MOVE ROBOT yet.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // 1. UPDATE PINPOINT DATA (Critical Step!)
            odo.update();

            // --- GAMEPAD INPUTS ---
            double y = gamepad1.right_stick_y; // Forward/Back
            double x = -gamepad1.right_stick_x;  // Strafe
            double rx = -gamepad1.left_stick_x;  // Turn

            // --- RESET HEADING ---
            if (gamepad1.start) {
                odo.resetPosAndIMU(); 
            }

            // --- GET HEADING FROM PINPOINT ---
            Pose2D pos = odo.getPosition();
            double botHeading = pos.getHeading(AngleUnit.RADIANS);

            // --- FIELD-CENTRIC MATH ---
            double rotX = x * Math.cos(-botHeading) - y * Math.sin(-botHeading);
            double rotY = x * Math.sin(-botHeading) + y * Math.cos(-botHeading);

            rotX = rotX * 1.1; // Counteract imperfect strafing

            // --- MECANUM DRIVE CALCULATION ---
            double denominator = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx), 1);
            double frontLeftPower = (rotY + rotX + rx) / denominator;
            double backLeftPower = (rotY - rotX + rx) / denominator;
            double frontRightPower = (rotY - rotX - rx) / denominator;
            double backRightPower = (rotY + rotX - rx) / denominator;

            // --- SET MOTOR POWER ---
            frontLeftMotor.setPower(frontLeftPower);
            backLeftMotor.setPower(backLeftPower);
            frontRightMotor.setPower(frontRightPower);
            backRightMotor.setPower(backRightPower);
            
            // Launcher
      slowSpeed = 0.8;
      fastSpeed = 1;
      launchMode = false;
      
      //This is the strength to set the releaser:
      
      
      
      
      
      if (gamepad2.right_bumper == true) {
          if(launchMode == true) {
              launchMode = false;
          }
          if(launchMode == false) {
              launchMode = true;
          }
  
      }
      
      if (gamepad2.y == true) {
          roller.setPower(0.2);
          //when launchMode is set to false, it spins intake and spins belt
          if (launchMode == false) {
              //This runs during intake
              roller.setPower(0.2);
              rightLauncher.setPower(0.2);
              leftLauncher.setPower(0.2);
          } else {
              //When luanchMode is true, it spins launchers and belt
              //This runs during shooting
              roller.setPower(0);
              rightLauncher.setPower(0.2);
              leftLauncher.setPower(0.2);
          } 
          
          
      } else {
        roller.setPower(0);
        rightLauncher.setPower(0);
        leftLauncher.setPower(0);
      }
      

      
      
            // --- TELEMETRY ---
            telemetry.addData("Heading (Deg)", Math.toDegrees(botHeading));
            telemetry.addData("X (mm)", pos.getX(DistanceUnit.MM));
            telemetry.addData("Y (mm)", pos.getY(DistanceUnit.MM));
            telemetry.update();
        }
    }
}