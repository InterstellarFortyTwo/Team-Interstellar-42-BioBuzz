package org.firstinspires.ftc.teamcode.PersonalOpmodes;

import com.qualcomm.hardware.digitalchickenlabs.OctoQuad;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.ImuOrientationOnRobot;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

public class TurretMovement extends LinearOpMode {
    ElapsedTime runtime = new ElapsedTime(ElapsedTime.Resolution.SECONDS);
    double xPos;
    double yPos;
    double targetX;
    double targetY;
    double llRot;
    double oldturretdistOne = 0;
    double oldturretdistTwo = 0;
    double oldtime = 0;
    double offset;
    private int         posLeft;
    private int         posRight;
    private int         posPerp;
    private int         velLeft;
    private int         velRight;
    private int         velPerp;
    static final double turretFromCenter = 15;
    private final int ODO_LEFT  = 0; // Facing forward direction on left side of robot
    private final int ODO_RIGHT = 1; // Facing forward direction on right side or robot
    private final int ODO_PERP  = 2; // Facing perpendicular direction at the center of the robot
    static final int DEADWHEEL_PORT_X = 0;  // encoder port on OctoQuad
    static final int DEADWHEEL_PORT_Y = 1;  // encoder port on OctoQuad
    static final OctoQuad.EncoderDirection DEADWHEEL_X_DIR = OctoQuad.EncoderDirection.FORWARD;
    static final OctoQuad.EncoderDirection DEADWHEEL_Y_DIR = OctoQuad.EncoderDirection.REVERSE;
    static final float X_TICKS_PER_MM  =  12.34f;  // eg.  19.89f for a goBILDA 4-Bar Odometry Pod
    static final float Y_TICKS_PER_MM  =  12.34f;  // eg.  19.89f for a goBILDA 4-Bar Odometry Pod
    static final float TCP_OFFSET_X_MM =  123.4f;  // eg. 147.0f from QuickStart Guide diagram
    static final float TCP_OFFSET_Y_MM =  123.4f;  // eg.-158.0f from QuickStart Guide diagram
    static final float IMU_SCALAR      =    1.0f;  // Rotational scale factor.
    // #####################################################################################

    // Conversion factor for radians --> degrees
    static final double RAD2DEG = 180/Math.PI;

    // For tracking the number of CRC mismatches
    int badPackets = 0;
    int totalPackets = 0;
    boolean warn = false;
    OctoQuad octo;

    // Data structure which will store the localizer data read from the OctoQuad
    OctoQuad.LocalizerDataBlock localizer = new OctoQuad.LocalizerDataBlock();

    @Override
    public void runOpMode() throws InterruptedException {

        // Begin by retrieving a handle to the device from the hardware map.
        octo = hardwareMap.get(OctoQuad.class, "octo");
        Limelight3A lime = hardwareMap.get(Limelight3A.class, "lime");
        DcMotorEx flywheelOne = hardwareMap.get(DcMotorEx.class, "flywheelOne");
        DcMotorEx flywheelTwo = hardwareMap.get(DcMotorEx.class, "flywheelTwo");
        CRServo turretOne = hardwareMap.get(CRServo.class, "turretOne");
        CRServo turretTwo = hardwareMap.get(CRServo.class, "turretTwo");
        AnalogInput turretOneFeedBack = hardwareMap.get(AnalogInput.class, "turretOneFeedback");
        AnalogInput turretTwoFeedBack = hardwareMap.get(AnalogInput.class, "turretTwoFeedback");
        IMU imu = hardwareMap.get(IMU.class, "imu");

        octo.setSingleEncoderDirection(ODO_LEFT,  OctoQuad.EncoderDirection.REVERSE);
        octo.setSingleEncoderDirection(ODO_RIGHT, OctoQuad.EncoderDirection.FORWARD);
        octo.setSingleEncoderDirection(ODO_PERP,  OctoQuad.EncoderDirection.FORWARD);
        octo.setAllVelocitySampleIntervals(50);

        //set up limelight
        lime.setPollRateHz(90); // gets data from limelight 90 times per second
        lime.start(); //start detection
        lime.pipelineSwitch(0);

        ImuOrientationOnRobot orientation = new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.BACKWARD,
                RevHubOrientationOnRobot.UsbFacingDirection.LEFT);

        IMU.Parameters parameters = new IMU.Parameters(orientation);
        imu.initialize(parameters);

        // Configure a range of parameters for the absolute localizer
        // --> Read the quick start guide for an explanation of these!!
        // IMPORTANT: these parameter changes will not take effect until the localizer is reset!
        octo.setSingleEncoderDirection(DEADWHEEL_PORT_X, DEADWHEEL_X_DIR);
        octo.setSingleEncoderDirection(DEADWHEEL_PORT_Y, DEADWHEEL_Y_DIR);
        octo.setLocalizerPortX(DEADWHEEL_PORT_X);
        octo.setLocalizerPortY(DEADWHEEL_PORT_Y);
        octo.setLocalizerCountsPerMM_X(X_TICKS_PER_MM);
        octo.setLocalizerCountsPerMM_Y(Y_TICKS_PER_MM);
        octo.setLocalizerTcpOffsetMM_X(TCP_OFFSET_X_MM);
        octo.setLocalizerTcpOffsetMM_Y(TCP_OFFSET_Y_MM);
        octo.setLocalizerImuHeadingScalar(IMU_SCALAR);
        octo.setLocalizerVelocityIntervalMS(25);
        octo.setI2cRecoveryMode(OctoQuad.I2cRecoveryMode.MODE_1_PERIPH_RST_ON_FRAME_ERR);

        // Resetting the localizer will apply the parameters configured above.
        // This function will NOT block until calibration of the IMU is complete -
        // for that you need to look at the status returned by getLocalizerStatus()
        octo.resetLocalizerAndCalibrateIMU();

        //During init
        while (opModeInInit())
        {
            telemetry.addData("OQ Firmware Version", octo.getFirmwareVersionString());
            telemetry.addData("Localizer Status", octo.getLocalizerStatus());
            telemetry.addData("Heading Axis Detection", octo.getLocalizerHeadingAxisChoice());
            telemetry.addLine(" ");

            warnIfNotTuned();

            sleep(100);
        }
        //Make sure the octo quad is calibrated correctly
        while (!isStopRequested() && (octo.getLocalizerStatus() != OctoQuad.LocalizerStatus.RUNNING))
        {
            telemetry.addLine("Waiting for IMU Calibration to complete\n");
            telemetry.addData("Localizer Status", octo.getLocalizerStatus());
            telemetry.update();
            sleep(100);
        }

        // Establish a starting position for the robot. This will be 0,0,0 by default so this line
        // is rather redundant, but you could change it to be anything you want
        octo.setLocalizerPose(0, 0, 0);

        // Not required for localizer, but left in here since raw counts are displayed
        // on telemetry for debugging
        octo.resetAllPositions();
        imu.resetYaw();

        while(opModeIsActive()) {

            double heading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
            readOdometryPods();
            double voltageOne = turretOneFeedBack.getVoltage();
            double AngleOne = (voltageOne / 3.3) * 360.0;
            double voltageTwo = turretTwoFeedBack.getVoltage();
            double AngleTwo = (voltageTwo / 3.3) * 360.0;

            lime.updateRobotOrientation(heading+90);

            /*
            We need to upload a map of the field for the limelight or the turret won't work. I also need
            to use the new cluster scanning thing the limelight has so our code won't break.
             */

            LLResult result = lime.getLatestResult();
            if (result != null && result.isValid() && gamepad1.dpadLeftWasPressed()) {


                xPos = result.getBotpose_MT2().getPosition().x * 1000;
                yPos = result.getBotpose_MT2().getPosition().y * 1000;
                llRot = result.getBotpose_MT2().getOrientation().getYaw();
                octo.setLocalizerPose((int) xPos, (int) yPos, (float) (Math.PI * heading / 180));

                telemetry.addData("Limelight", "Targeting");
            } else {
                telemetry.addData("Limelight", "No Targets");
            }

            if (gamepad1.dpadRightWasPressed()) {
                imu.resetYaw();
            }
            octo.readLocalizerData(localizer);

            if(localizer.crcOk) {
            //enter actual distances of hives. millimeters
            if(localizer.posY_mm > 0) {
                targetX = -70;
                targetY = 70;
                offset = -heading;
            }
            else if (localizer.posY_mm < 0) {
                targetX = 70;
                targetY = -70;
                offset = -heading-180;
            }
            //All variables are in millimeters
            double xDistToTargetOne = Math.abs(targetX-(localizer.posX_mm+Math.sin(heading)*turretFromCenter));
            double yDistToTargetOne = Math.abs(targetY-(localizer.posY_mm+Math.cos(heading)*turretFromCenter));
            double angleFromFlatToTargetOne = Math.toDegrees(Math.atan2(xDistToTargetOne, yDistToTargetOne));
            double xDistToTargetTwo = Math.abs(targetX-(localizer.posX_mm-Math.sin(heading)*turretFromCenter));
            double yDistToTargetTwo = Math.abs(targetY-(localizer.posY_mm-Math.cos(heading)*turretFromCenter));
            double angleFromFlatToTargetTwo = Math.toDegrees(Math.atan2(xDistToTargetTwo, yDistToTargetTwo));
            double targetAngleOne = offset + angleFromFlatToTargetOne;
            double targetAngleTwo = offset + angleFromFlatToTargetTwo;

            turretOne.setPower(pid(0.016,0,0.007,oldturretdistOne,oldtime,targetAngleOne-AngleOne,runtime.milliseconds()));
            turretTwo.setPower(pid(0.016,0,0.007,oldturretdistTwo,oldtime,targetAngleTwo-AngleTwo,runtime.milliseconds()));

            oldtime = runtime.milliseconds();
            oldturretdistOne = targetAngleOne-AngleOne;
            oldturretdistTwo = targetAngleTwo-AngleTwo;
            }
            else
            {
                badPackets++;
                telemetry.addLine("Data CRC not valid");
            }
            totalPackets++;

            // Print some statistics about CRC validation
            telemetry.addLine(String.format("%d CRC error(s) in %d packets", badPackets, totalPackets));

            // Send updated telemetry to the Driver Station
            telemetry.update();
        }
    }
    public double pid(double proportion, double integral, double dampening, double distOld, double tOld, double distNew, double tNew){

        double p = distNew * proportion;

        double i = 0;

        double vel = (distNew - distOld)/(tNew - tOld);
        double d = -vel * dampening;

        return p + i + d;
    }

    long lastWarnFlashTimeMs = 0;
    boolean warnFlash = false;

    void warnIfNotTuned()
    {
        String warnString = "";
        if (IMU_SCALAR == 1.0f)
        {
            warnString += "WARNING: IMU_SCALAR not tuned.<br>";
            warn = true;
        }
        if (X_TICKS_PER_MM == 12.34f  ||  Y_TICKS_PER_MM == 12.34f)
        {
            warnString += "WARNING: TICKS_PER_MM not tuned.<br>";
            warn = true;
        }
        if (TCP_OFFSET_X_MM == 123.4f || TCP_OFFSET_Y_MM == 123.4f)
        {
            warnString += "WARNING: TCP_OFFSET not tuned.<br>";
            warn = true;
        }
        if (warn)
        {
            warnString +="<BR>&nbsp;-&nbsp;Read the code COMMENTS for tuning help.<BR>";

            if (System.currentTimeMillis() - lastWarnFlashTimeMs > 1000)
            {
                lastWarnFlashTimeMs = System.currentTimeMillis();
                warnFlash = !warnFlash;
            }

            telemetry.addLine(String.format("<b><font color='%s' >%s</font></b>",
                    warnFlash ? "red" : "white", warnString));
        }
    }
    private void readOdometryPods() {
        // For best performance, we should only perform ONE transaction with the OctoQuad each cycle.
        //  This can be achieved in one of two ways:
        //   1) by doing a block data read once per control cycle
        //  or
        //   2) by doing individual caching reads, but only reading each encoder value ONCE per cycle.
        //
        // Since method 2 is simplest, we will use it here.
        posLeft  = octo.readSinglePosition_Caching(ODO_LEFT);
        posRight = octo.readSinglePosition_Caching(ODO_RIGHT);
        posPerp  = octo.readSinglePosition_Caching(ODO_PERP);
        velLeft  = octo.readSingleVelocity_Caching(ODO_LEFT)  * 20;  // scale up to cps
        velRight = octo.readSingleVelocity_Caching(ODO_RIGHT) * 20;  // scale up to cps
        velPerp  = octo.readSingleVelocity_Caching(ODO_PERP)  * 20;  // scale up to cps
    }
}

