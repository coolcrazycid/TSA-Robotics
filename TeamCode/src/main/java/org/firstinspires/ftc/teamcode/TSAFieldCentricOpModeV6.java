package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@Config
@TeleOp
public class TSAFieldCentricOpModeV6 extends LinearOpMode {

    // ===== ARM TUNING =====
    public static double ARM_MAX_POWER        = 0.65;
    public static double JOINT_MAX_POWER      = -0.4;
    public static double SECOND_ARM_MAX_POWER = 0.4;

    // ===== ARM PIDF (position hold, units: power per encoder tick) =====
    // F is a constant holding power added to the output (e.g. to fight gravity)
    public static PIDFCoefficients ARM_PIDF        = new PIDFCoefficients(0.005, 0, 0.0002, 0);
    public static PIDFCoefficients JOINT_PIDF      = new PIDFCoefficients(0.005, 0, 0.0002, 0);
    public static PIDFCoefficients SECOND_ARM_PIDF = new PIDFCoefficients(0.005, 0, 0.0002, 0);

    // Stick/trigger input below this is treated as "released" -> PIDF holds position
    public static double ARM_DEADBAND = 0.05;

    // ===== DRIVE TUNING =====
    public static double DRIVE_SPEED = 0.5;

    // ===== CLAW TUNING =====
    public static double CLAW_OPEN  = 0.52;
    public static double CLAW_CLOSE = 0.64;

    // ===== RING CLAW TUNING =====
    public static double RING_CLAW_OPEN  = 0.52;
    public static double RING_CLAW_CLOSE = 0.58;

    @Override
    public void runOpMode() throws InterruptedException {

        // Send telemetry to both the Driver Station and FTC Dashboard
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        // ===== DRIVETRAIN =====
        DcMotor frontLeftMotor  = hardwareMap.dcMotor.get("frontLeftMotor");
        DcMotor backLeftMotor   = hardwareMap.dcMotor.get("backLeftMotor");
        DcMotor frontRightMotor = hardwareMap.dcMotor.get("frontRightMotor");
        DcMotor backRightMotor  = hardwareMap.dcMotor.get("backRightMotor");

        // ===== ARM =====
        DcMotor uArmMotor = hardwareMap.dcMotor.get("uArmMotor");

        // ===== ARM JOINT =====
        DcMotor uArmJoint = hardwareMap.dcMotor.get("uArmJoint");

        // ===== SECOND ARM =====
        DcMotor secondArm = hardwareMap.dcMotor.get("secondArm");

        // ===== CLAWS =====
        Servo clawServo = hardwareMap.servo.get("clawServo");
        Servo ringClaw  = hardwareMap.servo.get("ringClaw");

        // Drivetrain directions
        frontLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        // Drivetrain brake mode
        frontLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Arm setup (encoders reset to 0 at init; RUN_WITHOUT_ENCODER still reads
        // the encoder but skips the hub's built-in PID so our PIDF is in control)
        uArmMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        uArmMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        uArmMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        uArmMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // Joint setup
        uArmJoint.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        uArmJoint.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        uArmJoint.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // Second arm setup
        secondArm.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        secondArm.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        secondArm.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // PIDF controllers (read coefficients live, so dashboard edits apply immediately)
        PIDFController armController       = new PIDFController(ARM_PIDF);
        PIDFController jointController     = new PIDFController(JOINT_PIDF);
        PIDFController secondArmController = new PIDFController(SECOND_ARM_PIDF);

        // IMU init
        IMU imu = hardwareMap.get(IMU.class, "imu");
        IMU.Parameters parameters = new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                        RevHubOrientationOnRobot.UsbFacingDirection.UP
                )
        );
        imu.initialize(parameters);

        // State/boolean set up
        boolean clawOpen     = false;
        boolean ringClawOpen = false;
        boolean lastA_gp2    = false;
        boolean lastB        = false;
        boolean lastA_gp1    = false;

        int armTarget       = 0;
        int jointTarget     = 0;
        int secondArmTarget = 0;

        clawServo.setPosition(CLAW_CLOSE);
        ringClaw.setPosition(RING_CLAW_CLOSE);

        waitForStart();
        if (isStopRequested()) return;

        while (opModeIsActive()) {

            //FIELD-CENTRIC DRIVE
            double y  = -gamepad1.left_stick_y;
            double x  =  gamepad1.left_stick_x;
            double rx =  gamepad1.right_stick_x;

            if (gamepad1.back) imu.resetYaw();

            double heading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);

            double rotX = x * Math.cos(-heading) - y * Math.sin(-heading);
            double rotY = x * Math.sin(-heading) + y * Math.cos(-heading);
            rotX *= 1.1;

            double denom = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx), 1);
            frontLeftMotor.setPower(DRIVE_SPEED  * (rotY + rotX + rx) / denom);
            backLeftMotor.setPower(DRIVE_SPEED   * (rotY - rotX + rx) / denom);
            frontRightMotor.setPower(DRIVE_SPEED * (rotY - rotX - rx) / denom);
            backRightMotor.setPower(DRIVE_SPEED  * (rotY + rotX - rx) / denom);

            //ARM (triggers) — manual while held, PIDF holds position when released
            int armPos      = uArmMotor.getCurrentPosition();
            double rawArm   = gamepad2.right_trigger - gamepad2.left_trigger;
            double armPower;
            if (Math.abs(rawArm) > ARM_DEADBAND) {
                armPower  = rawArm * ARM_MAX_POWER;
                armTarget = armPos;
                armController.reset();
            } else {
                armPower = armController.update(armTarget, armPos, Math.abs(ARM_MAX_POWER));
            }
            uArmMotor.setPower(armPower);

            //JOINT (left stick Y)
            int jointPos      = uArmJoint.getCurrentPosition();
            double rawJoint   = -gamepad2.left_stick_y;
            double jointPower;
            if (Math.abs(rawJoint) > ARM_DEADBAND) {
                jointPower  = rawJoint * JOINT_MAX_POWER;
                jointTarget = jointPos;
                jointController.reset();
            } else {
                jointPower = jointController.update(jointTarget, jointPos, Math.abs(JOINT_MAX_POWER));
            }
            uArmJoint.setPower(jointPower);

            //SECOND ARM (gamepad2 right stick Y, or gamepad1 bumpers)
            int secondArmPos       = secondArm.getCurrentPosition();
            double rawSecondArm    = -gamepad2.right_stick_y;
            double secondArmManual = Math.abs(rawSecondArm) > ARM_DEADBAND ? rawSecondArm * SECOND_ARM_MAX_POWER : 0.0;

            if (secondArmManual == 0.0) {
                if (gamepad1.left_bumper) {
                    secondArmManual = SECOND_ARM_MAX_POWER;
                } else if (gamepad1.right_bumper) {
                    secondArmManual = -SECOND_ARM_MAX_POWER;
                }
            }

            double secondArmPower;
            if (secondArmManual != 0.0) {
                secondArmPower  = secondArmManual;
                secondArmTarget = secondArmPos;
                secondArmController.reset();
            } else {
                secondArmPower = secondArmController.update(secondArmTarget, secondArmPos, Math.abs(SECOND_ARM_MAX_POWER));
            }
            secondArm.setPower(secondArmPower);

            //CLAW TOGGLE (gamepad2 A)
            boolean a_gp2 = gamepad2.a;
            if (a_gp2 && !lastA_gp2) {
                clawOpen = !clawOpen;
                clawServo.setPosition(clawOpen ? CLAW_OPEN : CLAW_CLOSE);
            }
            lastA_gp2 = a_gp2;

            //RING CLAW TOGGLE
            boolean b     = gamepad2.b;
            boolean a_gp1 = gamepad1.a;

            if ((b && !lastB) || (a_gp1 && !lastA_gp1)) {
                ringClawOpen = !ringClawOpen;
                ringClaw.setPosition(ringClawOpen ? RING_CLAW_OPEN : RING_CLAW_CLOSE);
            }
            lastB     = b;
            lastA_gp1 = a_gp1;

            //TELEMETRY
            telemetry.addLine("NAVIGATION");
            telemetry.addData("Field heading", "%.1f deg", Math.toDegrees(heading));
            telemetry.addData("Drive power",   "%.2f", Math.hypot(rotX, rotY) * DRIVE_SPEED);

            telemetry.addLine("ARM");
            telemetry.addData("Main arm",   armPower  > 0.05 ? "RAISING" : armPower < -0.05 ? "LOWERING" : "HOLDING");
            telemetry.addData("Joint",      jointPower > 0.05 ? "EXTENDING" : jointPower < -0.05 ? "RETRACTING" : "HOLDING");
            telemetry.addData("Second arm", secondArmPower > 0.05 ? "EXTENDING" : secondArmPower < -0.05 ? "RETRACTING" : "HOLDING");

            // Graphable on FTC Dashboard for PIDF tuning
            telemetry.addData("armPos",          armPos);
            telemetry.addData("armTarget",       armTarget);
            telemetry.addData("jointPos",        jointPos);
            telemetry.addData("jointTarget",     jointTarget);
            telemetry.addData("secondArmPos",    secondArmPos);
            telemetry.addData("secondArmTarget", secondArmTarget);

            telemetry.addLine("PAYLOAD");
            telemetry.addData("Claw (payload)",  clawOpen     ? "OPEN — ready to grab" : "CLOSED — holding");
            telemetry.addData("Ring claw",       ringClawOpen ? "OPEN — ready to grab" : "CLOSED — holding");

            telemetry.update();
        }
    }

    // Simple PIDF position controller. Holds a reference to the coefficients object,
    // so changes made on FTC Dashboard take effect on the next loop.
    private static class PIDFController {
        private final PIDFCoefficients coeffs;
        private final ElapsedTime timer = new ElapsedTime();
        private double integral  = 0;
        private double lastError = 0;
        private boolean first    = true;

        PIDFController(PIDFCoefficients coeffs) {
            this.coeffs = coeffs;
        }

        void reset() {
            integral  = 0;
            lastError = 0;
            first     = true;
        }

        double update(int target, int current, double maxPower) {
            double error = target - current;
            double dt    = timer.seconds();
            timer.reset();

            double derivative = 0;
            if (first) {
                first = false;
            } else if (dt > 0) {
                integral  += error * dt;
                derivative = (error - lastError) / dt;
            }
            lastError = error;

            // Anti-windup: keep the I term alone from exceeding max power
            if (coeffs.i != 0) {
                double maxIntegral = maxPower / Math.abs(coeffs.i);
                integral = Range.clip(integral, -maxIntegral, maxIntegral);
            }

            double output = coeffs.p * error + coeffs.i * integral + coeffs.d * derivative + coeffs.f;
            return Range.clip(output, -maxPower, maxPower);
        }
    }
}
