package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Robot.AutoAim;
import org.firstinspires.ftc.teamcode.Robot.MecanumDrivetrain;
import org.firstinspires.ftc.teamcode.Robot.motor.Intake;
import org.firstinspires.ftc.teamcode.Robot.motor.Outtake;
import org.firstinspires.ftc.teamcode.Robot.servo.PollenServo;

@TeleOp(name = "Main", group = "Linear Opmode")
public class Main extends LinearOpMode {

    //BIOBUZZ tag clusters
    static final int[] BLUE_TAGS = {38, 39, 40, 41, 42, 43, 44, 45}; //BLUE AUDIENCE 38-41 and BLUE SCORING 42-45
    static final int[] RED_TAGS  = {30, 31, 32, 33, 34, 35, 36, 37}; //RED SCORING 30-33 and RED AUDIENCE 34-37

    //If the outtake never reports "at speed", start feeding anyway after this long
    static final double FEED_FALLBACK_SEC = 1.5;

    private final MecanumDrivetrain drive = new MecanumDrivetrain();
    private final Intake intake = new Intake();
    private final Outtake outtake = new Outtake();
    private final PollenServo pollenServo = new PollenServo();
    private final AutoAim autoAim = new AutoAim();

    @Override
    public void runOpMode() throws InterruptedException {
        drive.init(hardwareMap);
        intake.init(hardwareMap);
        outtake.init(hardwareMap);
        pollenServo.init(hardwareMap);
        autoAim.init(hardwareMap, BLUE_TAGS);

        //Pick alliance during INIT:X = blue,B = red (blue and red buttons on controllers)
        boolean red = false;
        while (opModeInInit()) {
            if (gamepad1.x) red = false;
            if (gamepad1.b) red = true;
            telemetry.addLine(">>> DRIVERS: CHOOSE YOUR ALLIANCE <<<");
            telemetry.addLine("GAMEPAD 1: Press X = BLUE, B = RED");
            telemetry.addData("Alliance", red ? "RED" : "BLUE");
            telemetry.addLine();
            showControls();
            telemetry.update();
        }
        autoAim.setTargetTags(red ? RED_TAGS : BLUE_TAGS);

        ElapsedTime shootTimer = new ElapsedTime();
        boolean wasShooting = false;
        boolean feeding = false;

        while (opModeIsActive()) {
            //Drivetrain
            //left stick=drive/strafe,right stick=turn
            double axial   = gamepad1.left_stick_y;
            double lateral = -gamepad1.left_stick_x;
            double yaw     = gamepad1.right_stick_x;

            //Auto aim
            //Gamepad 2 holds right bumper to turn toward the alliance tag (driver keeps drive/strafe)
            boolean aiming = gamepad2.right_bumper;
            if (aiming && autoAim.hasTarget()) {
                yaw = autoAim.getTurnPower();
            } else {
                //clear the PID memory so the next aim starts fresh
                autoAim.resetAim();
            }

            drive.drive(axial, lateral, yaw);

            //Shooting: gamepad 2 holds Y. That one button does everything:
            //  1) spins up the outtake
            //  2) once it's up to speed (or after FEED_FALLBACK_SEC), lifts the latch
            //     and runs the second rollers to feed balls in
            //Let go of Y and it all stops and the latch drops.
            boolean shooting = gamepad2.y;
            if (shooting && !wasShooting) shootTimer.reset();
            wasShooting = shooting;

            //once feeding starts it stays on until Y is released (no latch flapping when RPM dips per shot)
            if (!shooting) {
                feeding = false;
            } else if (outtake.isAtSpeed() || shootTimer.seconds() > FEED_FALLBACK_SEC) {
                feeding = true;
            }

            if (shooting) {
                outtake.run();
            } else {
                outtake.stop();
            }

            if (feeding) {
                pollenServo.open();
            } else {
                pollenServo.block();
            }

            //Intake (either gamepad): A = rollers in, LEFT BUMPER = reverse
            //Reverse always wins so a jam can be cleared even while shooting.
            String intakeState;
            if (gamepad1.left_bumper || gamepad2.left_bumper) {
                intake.goBackward();
                intakeState = "REVERSE";
            } else if (gamepad1.a || gamepad2.a) {
                intake.goForward();
                intakeState = "IN";
            } else if (feeding) {
                intake.runSecondOnly();
                intakeState = "FEEDING OUTTAKE";
            } else {
                intake.stop();
                intakeState = "OFF";
            }

            String shooterState = !shooting ? "OFF" : (feeding ? "FIRING" : "SPINNING UP");

            telemetry.addData("Alliance", red ? "RED" : "BLUE");
            telemetry.addData("Intake", intakeState);

            telemetry.addData("Shooter", shooterState);
            telemetry.addData("Outtake RPM", "%.0f", outtake.getRpm());
            telemetry.addData("Tag seen", autoAim.hasTarget());
            telemetry.addData("Locked", autoAim.isAimed());
            telemetry.addLine();
            showControls();
            telemetry.update();
        }

        drive.drive(0, 0, 0);
        intake.stop();
        outtake.stop();
        pollenServo.block();
        autoAim.stop();
    }

    //control list shown on telemetry during both init and the match
    private void showControls() {
        telemetry.addLine("GAMEPAD 1: Left stick = drive/strafe, right stick = turn");
        telemetry.addLine("GAMEPAD 2: Hold Y = SHOOT (spins up, then latch lifts + feeds)");
        telemetry.addLine("GAMEPAD 2: Hold RIGHT BUMPER = auto aim");
        telemetry.addLine("EITHER: Hold A = intake in, hold LEFT BUMPER = reverse");
    }
}
