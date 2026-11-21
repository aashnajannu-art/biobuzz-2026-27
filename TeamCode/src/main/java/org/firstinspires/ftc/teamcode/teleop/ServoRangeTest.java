package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.Range;

/**
 * Finds the part of a goBILDA 300-degree servo's range where it doesn't move.
 *
 * Setup: in the Driver Station robot config, put a "Servo" on Expansion Hub
 * servo port 0 and name it "testServo" (or change SERVO_NAME below).
 *
 * Controls:
 *   dpad up / down     = +/- 0.01  (about 3 deg)
 *   right / left bumper = +/- 0.05  (about 15 deg)
 *   Y = go to 1.0   A = go to 0.0   B = go to 0.5
 *   X = start/stop slow auto-sweep 0 -> 1 -> 0
 *
 * Watch the servo horn. Write down the position where it stops moving
 * (on either end). Everything past that number is the dead part.
 */
@TeleOp(name = "Servo Range Test", group = "Test")
public class ServoRangeTest extends LinearOpMode {

    private static final String SERVO_NAME = "testServo";
    private static final double DEGREES_PER_FULL_RANGE = 300.0;
    private static final double SWEEP_STEP = 0.005;   // per loop tick
    private static final long SWEEP_DELAY_MS = 60;    // slow enough to watch

    @Override
    public void runOpMode() {
        ServoImplEx servo = hardwareMap.get(ServoImplEx.class, SERVO_NAME);
        // goBILDA servos accept 500-2500 us; the SDK default is 600-2400.
        servo.setPwmRange(new PwmControl.PwmRange(500, 2500));

        double position = 0.5;
        boolean sweeping = false;
        double sweepDir = 1;

        boolean prevUp = false, prevDown = false, prevRB = false, prevLB = false, prevX = false;

        telemetry.addLine("Ready. Press START.");
        telemetry.update();
        waitForStart();

        servo.setPosition(position);

        while (opModeIsActive()) {
            boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down;
            boolean rb = gamepad1.right_bumper, lb = gamepad1.left_bumper;
            boolean x = gamepad1.x;

            if (x && !prevX) sweeping = !sweeping;

            if (sweeping) {
                position += SWEEP_STEP * sweepDir;
                if (position >= 1.0) { position = 1.0; sweepDir = -1; }
                if (position <= 0.0) { position = 0.0; sweepDir = 1; }
                sleep(SWEEP_DELAY_MS);
            } else {
                if (up && !prevUp) position += 0.01;
                if (down && !prevDown) position -= 0.01;
                if (rb && !prevRB) position += 0.05;
                if (lb && !prevLB) position -= 0.05;
                if (gamepad1.y) position = 1.0;
                if (gamepad1.a) position = 0.0;
                if (gamepad1.b) position = 0.5;
            }

            position = Range.clip(position, 0.0, 1.0);
            servo.setPosition(position);

            prevUp = up; prevDown = down; prevRB = rb; prevLB = lb; prevX = x;

            telemetry.addData("Mode", sweeping ? "AUTO SWEEP (X to stop)" : "MANUAL");
            telemetry.addData("Position", "%.3f", position);
            telemetry.addData("Commanded angle", "%.1f deg", position * DEGREES_PER_FULL_RANGE);
            telemetry.addLine();
            telemetry.addLine("Note the position where the horn STOPS moving.");
            telemetry.addLine("dpad +/-0.01 | bumpers +/-0.05 | A=0 B=0.5 Y=1 | X=sweep");
            telemetry.update();
        }
    }
}
