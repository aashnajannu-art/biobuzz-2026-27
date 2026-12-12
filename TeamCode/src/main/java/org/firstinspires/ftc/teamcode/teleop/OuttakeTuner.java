package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Robot.motor.Outtake;

import java.util.ArrayList;
import java.util.List;

//Measures the flywheel and calculates the outtake PID numbers, so they aren't guesses.
//
//1. NO BALLS in the robot, wheel free to spin, battery above 12.3 V.
//2. Run this OpMode and press START. It steps the wheel through several power levels (~15 s).
//3. It shows kV, kS, kP and kI.
//   - Press A to use them right away (teleop/auto will use them until the robot app restarts).
//   - To keep them, copy the numbers into Outtake.java.
//
//How: at each power level it waits for the wheel to settle and records the steady RPM. A straight line
//through (RPM, power) gives kV (slope) and kS (power at 0 RPM): the feedforward. It also times how fast the
//wheel reacts to each power step (time constant), and picks kP so the PID corrects ~4x faster than the wheel
//would on its own, and kI to match.
@TeleOp(name = "Outtake Tuner (no balls!)", group = "Tuning")
public class OuttakeTuner extends LinearOpMode {
    //power levels to test, in "power on a NOMINAL_VOLTAGE battery" (capped at Outtake.maxOutput())
    private static final double[] LEVELS = {0.35, 0.45, 0.55, 0.65, 0.75, 0.85};
    private static final double STEP_SEC = 2.0;      //time at each level
    private static final double AVERAGE_SEC = 0.6;   //average the RPM over the last part of each step
    //how much faster than the bare wheel the PID should correct
    private static final double SPEEDUP = 4.0;

    @Override
    public void runOpMode() {
        Outtake outtake = new Outtake();
        outtake.init(hardwareMap);

        telemetry.addLine("OUTTAKE TUNER");
        telemetry.addLine("Take ALL balls out. Wheel must spin freely.");
        telemetry.addData("Battery", "%.2f V (want 12.3+)", outtake.getBatteryVoltage());
        telemetry.addLine("Press START to measure (~15 s).");
        telemetry.update();
        waitForStart();

        List<Double> outputs = new ArrayList<>();
        List<Double> rpms = new ArrayList<>();
        List<Double> timeConstants = new ArrayList<>();
        double prevRpm = 0;

        for (int step = 0; step < LEVELS.length && opModeIsActive(); step++) {
            double output = Math.min(LEVELS[step], Outtake.maxOutput());
            List<double[]> samples = new ArrayList<>(); //{time, rpm}
            ElapsedTime t = new ElapsedTime();
            double sum = 0;
            int n = 0;
            while (opModeIsActive() && t.seconds() < STEP_SEC) {
                outtake.runOpenLoop(output);
                double rpm = outtake.getRpm();
                samples.add(new double[]{t.seconds(), rpm});
                if (t.seconds() > STEP_SEC - AVERAGE_SEC) {
                    sum += rpm;
                    n++;
                }
                telemetry.addData("Measuring", "step %d/%d  output %.2f", step + 1, LEVELS.length, output);
                telemetry.addData("RPM", "%.0f", rpm);
                telemetry.addData("Battery", "%.2f V", outtake.getBatteryVoltage());
                telemetry.update();
            }
            if (n == 0) break;
            double steady = sum / n;
            outputs.add(output);
            rpms.add(steady);

            //time constant: time to cover 63% of the change from the previous level
            //(skip the first step: it starts from a standstill, where friction makes it unreliable)
            if (step > 0 && steady - prevRpm > 100) {
                double mark = prevRpm + 0.632 * (steady - prevRpm);
                for (double[] smp : samples) {
                    if (smp[1] >= mark) {
                        timeConstants.add(smp[0]);
                        break;
                    }
                }
            }
            prevRpm = steady;
        }
        outtake.stop();

        if (rpms.size() < 3) {
            telemetry.addLine("Not enough data (stopped early?). Run it again.");
            telemetry.update();
            while (opModeIsActive()) idle();
            return;
        }

        //least squares: output = kS + kV * rpm
        int m = rpms.size();
        double mx = 0, my = 0;
        for (int i = 0; i < m; i++) { mx += rpms.get(i); my += outputs.get(i); }
        mx /= m; my /= m;
        double sxy = 0, sxx = 0, syy = 0;
        for (int i = 0; i < m; i++) {
            double dx = rpms.get(i) - mx, dy = outputs.get(i) - my;
            sxy += dx * dy; sxx += dx * dx; syy += dy * dy;
        }
        double kV = sxy / sxx;
        double kS = Math.max(0, my - kV * mx);
        double r2 = (sxy * sxy) / (sxx * syy);

        //time constant (median, so one bad step doesn't throw it off)
        double tau = 0.5;
        if (!timeConstants.isEmpty()) {
            List<Double> sorted = new ArrayList<>(timeConstants);
            java.util.Collections.sort(sorted);
            tau = sorted.get(sorted.size() / 2);
        }
        //plant: RPM responds to output with gain 1/kV and time constant tau.
        //P-only closed loop time constant = tau / (1 + kP / kV)  ->  kP = (SPEEDUP - 1) * kV
        double kP = Range.clip((SPEEDUP - 1) * kV, 0.0002, 0.005);
        //PI with the zero on the wheel's pole: kI = kP / tau
        double kI = Range.clip(kP / tau, 0.0001, 0.01);

        double maxRpm = (Outtake.maxOutput() - kS) / kV;

        boolean applied = false;
        while (opModeIsActive()) {
            if (gamepad1.a || gamepad2.a) {
                Outtake.kV = kV;
                Outtake.kS = kS;
                Outtake.kP = kP;
                Outtake.kI = kI;
                applied = true;
            }
            telemetry.addLine("RESULTS (copy into Outtake.java):");
            telemetry.addData("kV", "%.7f", kV);
            telemetry.addData("kS", "%.4f", kS);
            telemetry.addData("kP", "%.5f", kP);
            telemetry.addData("kI", "%.5f", kI);
            telemetry.addLine();
            telemetry.addData("Fit quality (want > 0.99)", "%.4f", r2);
            telemetry.addData("Wheel time constant", "%.2f s", tau);
            telemetry.addData("Top RPM the PID can hold", "%.0f", maxRpm);
            if (Outtake.TARGET_RPM + 150 > maxRpm) {
                telemetry.addLine("!! TARGET_RPM is too close to the top RPM - no room to recover after a ball !!");
            }
            if (r2 < 0.98) {
                telemetry.addLine("!! Poor fit - check for rubbing / a ball in the wheel and run again !!");
            }
            telemetry.addLine();
            telemetry.addLine(applied ? "APPLIED - teleop/auto use these until the app restarts"
                                      : "Press A to use these now");
            for (int i = 0; i < m; i++) {
                telemetry.addData("  output " + String.format("%.2f", outputs.get(i)), "%.0f RPM", rpms.get(i));
            }
            telemetry.update();
            idle();
        }
    }
}
