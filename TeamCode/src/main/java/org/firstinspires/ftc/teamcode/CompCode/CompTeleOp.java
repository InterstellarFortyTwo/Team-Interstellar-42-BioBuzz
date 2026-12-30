package org.firstinspires.ftc.teamcode.CompCode;

import static java.lang.Math.cos;
import static java.lang.Math.sin;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.ImuOrientationOnRobot;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.HardwareCode.PIDConfig;
import org.firstinspires.ftc.teamcode.HardwareCode.FieldToggle;
import org.firstinspires.ftc.teamcode.HardwareCode.testingFlywheelVelocity;
import org.firstinspires.ftc.teamcode.HardwareCode.SwerveRateLimiterSettings;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

@TeleOp(name = "CompTeleOp", group = "CompCode")
public class CompTeleOp extends LinearOpMode {
    ElapsedTime runtime = new ElapsedTime(ElapsedTime.Resolution.SECONDS);
    ElapsedTime shootTimer = new ElapsedTime(ElapsedTime.Resolution.MILLISECONDS);
    ElapsedTime loopTimer = new ElapsedTime();

    boolean isShooting = false;
    double targetFlywheelVel = 1160;
    boolean lastB = false;
    boolean lastC = false;
    boolean lastE = false;
    boolean lastF = false;
    boolean isShooting2 = false;
    boolean angleSnapping = false;
    boolean lastD = false;
    boolean intakeIsOn = false;
    boolean flowerServo = false;
    boolean fieldToggle = true;
    double testingVel = 1160;
    double windowSize = 200;
    double maxAccel = 10;
    double maxDecel = 10;
    double maxRotAccel = 10;
    double maxRotDecel = 10;
    double oldflywheelDist = 0;
    double oldtime = 0;

    double r_integralSum;
    public static double f_kD = 0.007, f_kI = 0, f_kP = 0.016, f_kF = 14.07510;
    PIDConfig PID = new PIDConfig(f_kP, f_kI, f_kD, f_kF);
    FieldToggle Move = new FieldToggle(fieldToggle);
    testingFlywheelVelocity Velocity = new testingFlywheelVelocity(testingVel, windowSize);
    SwerveRateLimiterSettings SwerveDrive = new SwerveRateLimiterSettings(maxAccel, maxDecel, maxRotAccel, maxRotDecel);

    double[] stepSizes = {10, 1, 0.1, 0.01, 0.001, 0.0001};
    //Index to select the current step size from the array
    int stepIndex = 1;
    boolean hasRumbled = false;

    double yaw;
    double axial;
    double lateral;
    boolean lastA;

    @Override
    public void runOpMode() throws InterruptedException {

        DcMotor frontleft = hardwareMap.get(DcMotor.class, "frontleft");
        DcMotor frontright = hardwareMap.get(DcMotor.class, "frontright");
        DcMotor backleft = hardwareMap.get(DcMotor.class, "backleft");
        DcMotor backright = hardwareMap.get(DcMotor.class, "backright");
        DcMotorEx flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        DcMotorEx intake = hardwareMap.get(DcMotorEx.class, "intake");
        intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(f_kP, f_kI, f_kD, f_kF);
        flywheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        DcMotor subtransfer = hardwareMap.get(DcMotor.class, "gatekeeper");
        DcMotor transferMotor = hardwareMap.get(DcMotor.class, "transferMotor");
        Servo leftServo = hardwareMap.get(Servo.class, "leftServo");

        frontleft.setDirection(DcMotorSimple.Direction.FORWARD);
        frontright.setDirection(DcMotorSimple.Direction.REVERSE);
        backleft.setDirection(DcMotorSimple.Direction.FORWARD);
        backright.setDirection(DcMotorSimple.Direction.REVERSE);
        intake.setDirection(DcMotorSimple.Direction.FORWARD);
        flywheel.setDirection(DcMotorSimple.Direction.REVERSE);
        subtransfer.setDirection(CRServo.Direction.FORWARD);
        transferMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        subtransfer.setDirection(DcMotorSimple.Direction.FORWARD);

        frontright.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontleft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backleft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backright.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        subtransfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);


        IMU imu = hardwareMap.get(IMU.class, "imu");

        ImuOrientationOnRobot orientation = new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.BACKWARD,
                RevHubOrientationOnRobot.UsbFacingDirection.LEFT);

        IMU.Parameters parameters = new IMU.Parameters(orientation);
        imu.initialize(parameters);

        imu.resetYaw();
        waitForStart();
        runtime.reset();
        loopTimer.reset();
        targetFlywheelVel = Velocity.getTestingFlywheelVelocity();
        while (opModeIsActive()) {

            //-----------------------------------initialization------------------------------------------

            double dt = loopTimer.seconds();
            loopTimer.reset();
            YawPitchRollAngles angle = imu.getRobotYawPitchRollAngles();
            double heading = angle.getYaw(AngleUnit.RADIANS);
            double Degrees = angle.getYaw(AngleUnit.DEGREES);
            double flywheelVel = -flywheel.getVelocity();
            double y = gamepad1.left_stick_y;
            double x = gamepad1.left_stick_x;
            double turn = gamepad1.right_stick_x;
            double rotCheck = gamepad1.right_stick_x;

            if (!hasRumbled && runtime.seconds() >= 110) {
                gamepad1.rumbleBlips(5);
                hasRumbled = true;
            }

            //----------------------------------Testing & Preferences---------------------------------------------

            if(gamepad2.leftBumperWasPressed()) {
                Velocity.setTestingFlywheelVelocity(Velocity.getTestingFlywheelVelocity() - 10);
            }
            if(gamepad2.rightBumperWasPressed()) {
                Velocity.setTestingFlywheelVelocity(Velocity.getTestingFlywheelVelocity() + 10);
            }
            testingVel = Velocity.getTestingFlywheelVelocity();

            if(gamepad2.aWasPressed()) {
                Velocity.setWindowSize(Velocity.getWindowSize() + 10);
            }
            if(Velocity.getWindowSize() > 200) {
                Velocity.setWindowSize(0);
            }
            windowSize = Velocity.getWindowSize();


            if (gamepad2.yWasPressed()) {
                stepIndex = (stepIndex +1) % stepSizes.length; //Modulo wraps the index back to 0
            }
            if (gamepad2.dpadLeftWasPressed()) {
                PID.setkP(PID.getkP() - stepSizes[stepIndex]);
                f_kP = PID.getkP();
                pidfCoefficients.p = f_kP;
                flywheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);
            }
            if (gamepad2.dpadRightWasPressed()) {
                PID.setkP(PID.getkP() + stepSizes[stepIndex]);
                f_kP = PID.getkP();
                pidfCoefficients.p = f_kP;
                flywheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);
            }
            if (gamepad2.dpadUpWasPressed()) {
                PID.setkF(PID.getkF() + stepSizes[stepIndex]);
                f_kF = PID.getkF();
                pidfCoefficients.f = f_kF;
                flywheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);
            }
            if (gamepad2.dpadDownWasPressed()) {
                PID.setkF(PID.getkF() - stepSizes[stepIndex]);
                f_kF = PID.getkF();
                pidfCoefficients.f = f_kF;
                flywheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);
            }



            if (gamepad2.left_trigger_pressed && !lastF) {
                isShooting2 = !isShooting2;
            }
            lastF = gamepad2.left_trigger_pressed;

            if(isShooting2) {

                shootTimer.reset();

                flywheel.setVelocity(testingVel);

                if (targetFlywheelVel - flywheelVel >= -windowSize/2 && targetFlywheelVel - flywheelVel <= windowSize/2) {
                    subtransfer.setPower(1);
                    transferMotor.setPower(0.5);
                }
                else {
                    subtransfer.setPower(0);
                    transferMotor.setPower(0);
                }
            }
            else {
                flywheel.setPower(0);
                subtransfer.setPower(0);
                transferMotor.setPower(0);
            }


            if(gamepad2.bWasPressed()) {
                SwerveDrive.setAcceleration(SwerveDrive.getAcceleration() + stepSizes[stepIndex]);
                SwerveDrive.setDeceleration(SwerveDrive.getDeceleration() + stepSizes[stepIndex]);
                SwerveDrive.setRotAcceleration(SwerveDrive.getRotAcceleration() + stepSizes[stepIndex]);
                SwerveDrive.setRotDeceleration(SwerveDrive.getRotDeceleration() + stepSizes[stepIndex]);
            }
            if(gamepad2.xWasPressed()) {
                SwerveDrive.setAcceleration(SwerveDrive.getAcceleration() - stepSizes[stepIndex]);
                SwerveDrive.setDeceleration(SwerveDrive.getDeceleration() - stepSizes[stepIndex]);
                SwerveDrive.setRotAcceleration(SwerveDrive.getRotAcceleration() - stepSizes[stepIndex]);
                SwerveDrive.setRotDeceleration(SwerveDrive.getRotDeceleration() - stepSizes[stepIndex]);
            }
            if(SwerveDrive.getAcceleration() <= 0) {
                SwerveDrive.setAcceleration(Math.max(SwerveDrive.getAcceleration(), stepSizes[stepIndex]));
            }
            if(SwerveDrive.getDeceleration() <= 0) {
                SwerveDrive.setDeceleration(Math.max(SwerveDrive.getDeceleration(), stepSizes[stepIndex]));
            }
            if(SwerveDrive.getRotAcceleration() <= 0) {
                SwerveDrive.setRotAcceleration(Math.max(SwerveDrive.getRotAcceleration(), stepSizes[stepIndex]));
            }
            if(SwerveDrive.getRotDeceleration() <= 0) {
                SwerveDrive.setRotDeceleration(Math.max(SwerveDrive.getRotDeceleration(), stepSizes[stepIndex]));
            }
            maxAccel = SwerveDrive.getAcceleration();
            maxDecel = SwerveDrive.getDeceleration();
            maxRotAccel = SwerveDrive.getRotAcceleration();
            maxRotDecel = SwerveDrive.getRotDeceleration();


            if (gamepad2.right_trigger_pressed && !lastA) {
                Move.setFieldToggle(!Move.getFieldToggle());
            }
            lastA = gamepad2.right_trigger_pressed;
            fieldToggle = Move.getFieldToggle();

            if (fieldToggle) {
                axial = slewLimit(y * cos(-heading) - x * sin(-heading), axial, maxAccel, maxDecel, dt);
                lateral = slewLimit(y * sin(-heading) + x * cos(-heading), lateral, maxAccel, maxDecel,dt);
                telemetry.addLine("Field Centric Toggled: On");
            } else {
                axial = slewLimit(y, axial, maxAccel, maxDecel, dt);
                lateral = slewLimit(x, lateral, maxAccel, maxDecel, dt);
                telemetry.addLine("Field Centric Toggled: Off");
            }


            //------------------------------------Movement----------------------------------------


            if (gamepad1.dpad_left) {
                imu.resetYaw();
            }

            if (gamepad1.dpad_right && !lastC) {
                angleSnapping = !angleSnapping;
            }
            lastC = gamepad1.dpad_right;

            if (angleSnapping) {
                if (Math.abs(AngleUnit.normalizeDegrees(0 - Degrees)) <= 10
                        && Math.abs(rotCheck) < 0.05 && Math.abs(AngleUnit.normalizeDegrees(0 - Degrees)) >= 1.5) {
                    yaw = AngleUnit.normalizeDegrees(0 - Degrees) * 0.1;
                }
                else if (Math.abs(AngleUnit.normalizeDegrees(90 - Degrees)) <= 10
                        && Math.abs(rotCheck) < 0.05 && Math.abs(AngleUnit.normalizeDegrees(90 - Degrees)) >= 1.5) {
                    yaw = AngleUnit.normalizeDegrees(90 - Degrees) * 0.1;
                }
                else if (Math.abs(AngleUnit.normalizeDegrees(-90 - Degrees)) <= 10
                        && Math.abs(rotCheck) < 0.05 && Math.abs(AngleUnit.normalizeDegrees(-90 - Degrees)) >= 1.5) {
                    yaw = AngleUnit.normalizeDegrees(-90 - Degrees) * 0.1;
                }
                else if (Math.abs(AngleUnit.normalizeDegrees(180 - Degrees)) <= 10
                        && Math.abs(rotCheck) < 0.05 && Math.abs(AngleUnit.normalizeDegrees(180 - Degrees)) >= 1.5) {
                    yaw = AngleUnit.normalizeDegrees(180 - Degrees) * 0.1;
                }
                else {
                    yaw = slewLimit(turn, yaw, maxRotAccel, maxRotDecel, dt);
                }
                telemetry.addLine("Angle snapping: On");
            }
            else {
                telemetry.addLine("Angle snapping: Off");
                yaw = gamepad1.right_stick_x;
            }

            double frontRightPower = axial + lateral + yaw;
            double frontLeftPower = axial - lateral - yaw;
            double backRightPower = axial - lateral + yaw;
            double backLeftPower = axial + lateral - yaw;

            double max;
            max = Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower));
            max = Math.max(max, Math.abs(backLeftPower));
            max = Math.max(max, Math.abs(backRightPower));

            if (max > 1.0) {
                frontLeftPower /= max;
                frontRightPower /= max;
                backLeftPower /= max;
                backRightPower /= max;
            }

            frontleft.setPower(frontLeftPower);
            frontright.setPower(frontRightPower);
            backleft.setPower(backLeftPower);
            backright.setPower(backRightPower);



            //-----------------------------------Shooting---------------------------------------


            if (gamepad1.rightBumperWasPressed()) {
                targetFlywheelVel += 10;
            }
            if (gamepad1.leftBumperWasPressed()) {
                targetFlywheelVel -= 10;
            }

            boolean flywheelIsReversed = gamepad1.left_trigger_pressed;

            if (gamepad1.a && !lastB) {
                isShooting = !isShooting;
            }
            lastB = gamepad1.a;

            if(isShooting && !flywheelIsReversed) {

                shootTimer.reset();

                flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
                flywheel.setPower(pid(f_kP, f_kI, f_kD, oldflywheelDist, oldtime, targetFlywheelVel - flywheelVel, runtime.milliseconds()));
                transferMotor.setPower(1);

                if (targetFlywheelVel - flywheelVel >= -windowSize/2 && targetFlywheelVel - flywheelVel <= windowSize/2) {
                    subtransfer.setPower(1);
                }
                else {
                    subtransfer.setPower(0);
                }

                oldtime = runtime.milliseconds();
                oldflywheelDist = targetFlywheelVel - flywheelVel;

            }
            else if (flywheelIsReversed){
                flywheel.setPower(-1);
                subtransfer.setPower(-1);
                transferMotor.setPower(0);
            }
            else {
                flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
                flywheel.setPower(0);
                subtransfer.setPower(0);
                transferMotor.setPower(0);
            }


            //-------------------------------intake--------------------------------


            if (gamepad1.b && !lastD) {
                intakeIsOn = !intakeIsOn;
            }
            lastD = gamepad1.b;

            boolean intakeIsReverse = gamepad1.right_trigger_pressed;

            if (intakeIsOn && !intakeIsReverse) {
                intake.setPower(1);
                transferMotor.setPower(0.5);
            }
            else if (intakeIsReverse) {
                intake.setPower(-1);
                transferMotor.setPower(-0.5);
            }
            else {
                intake.setPower(0);
                transferMotor.setPower(0);
            }

            if(gamepad1.y && !lastE) {
                flowerServo = !flowerServo;
            }
            lastE = gamepad1.y;

            if (flowerServo) {
                leftServo.setPosition(0.02);
            }
            else {
                leftServo.setPosition(0.7);
            }


            //---------------------telemetry--------------------
            telemetry.addData("Shooting Settings","Testing Velocity: %.2f, Shooting Window Size: %.1f", testingVel, windowSize);
            telemetry.addData("PID Values","Proportion: %.5f, Feed-Forward: %.5f", PID.getkP(), PID.getkF());
            telemetry.addData("Swerve Drive Settings", "Max Acceleration: %.3f, Max Deceleration: %.3f", SwerveDrive.getAcceleration(), SwerveDrive.getDeceleration());
            telemetry.addData("Swerve Rotation Settings", "Max Rotation Acceleration: %.3f, Max Rotation Deceleration %.3f", SwerveDrive.getRotAcceleration(), SwerveDrive.getRotDeceleration());
            telemetry.addData("step size: ", stepSizes[stepIndex]);
            telemetry.addLine("---------------------");
            telemetry.addData("Current rotation: ", Degrees);
            telemetry.addData("Target flywheel velocity: ", targetFlywheelVel);
            telemetry.addData("Current flywheel velocity: ", flywheelVel);
            telemetry.addData("Run time", runtime);
            telemetry.update();
        }
    }
    public double pid(double proportion, double integral, double dampening, double distOld, double tOld, double distNew, double tNew){

        double p = distNew * proportion;

        double i = 0;

        r_integralSum += (tNew-tOld)*((distOld+distNew)/2);
        i = r_integralSum * integral;

        double vel = (distNew - distOld)/(tNew - tOld);
        double d = -vel * dampening;

        return p + i + d;
    }
    public double slewLimit(double target, double current, double maxAccelRate, double maxDecelRate, double dt) {
        double error = target - current;
        double rate = (Math.abs(target) < Math.abs(current)) ? maxDecelRate : maxAccelRate;
        double maxChange = rate * dt;

        if (Math.abs(error) <= maxChange) {
            return target;
        }
        return current + Math.signum(error) * maxChange;
    }
}

