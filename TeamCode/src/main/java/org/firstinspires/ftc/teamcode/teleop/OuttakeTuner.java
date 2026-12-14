package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Robot.motor.Outtake;

import java.util.ArrayList;
import java.util.List;

//Measures the flywheels (outtake_top and outtake2, at the same time) and calculates the outtake PID numbers,
//so they aren't guesses. Each motor gets its own feedforward (kV/kS and kV2/kS2); kP and kI are shared.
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
        int wheels = outtake.getWheelCount();   //2 once "outtake2" is in the robot config

        telemetry.addLine("OUTTAKE TUNER");
        telemetry.addLine("Take ALL balls out. Wheels must spin freely.");
        telemetry.addData("Motors found", wheels == 2 ? "outtake_top + outtake2 (both measured)"
                                                      : "only outtake_top (outtake2 not in the robot config)");
        telemetry.addData("Battery", "%.2f V (want 12.3+)", outtake.getBatteryVoltage());
        telemetry.addLine("Press START to measure (~15 s).");
        telemetry.update();
        waitForStart();

        //per wheel: steady RPM at each level, and time constants
        List<Double> outputs = new ArrayList<>();
        List<List<Double>> rpms = new ArrayList<>();
        List<Double> timeConstants = new ArrayList<>();
        for (int w = 0; w < wheels; w++) rpms.add(new ArrayList<Double>());
        double[] prevRpm = new double[wheels];

        for (int step = 0; step < LEVELS.length && opModeIsActive(); step++) {
            double output = Math.min(LEVELS[step], Outtake.maxOutput());
            List<List<double[]>> samples = new ArrayList<>(); //per wheel {time, rpm}
            for (int w = 0; w < wheels; w++) samples.add(new ArrayList<double[]>());
            ElapsedTime t = new ElapsedTime();
            double[] sum = new double[wheels];
            int n = 0;
            while (opModeIsActive() && t.seconds() < STEP_SEC) {
                outtake.runOpenLoop(output);
                boolean averaging = t.seconds() > STEP_SEC - AVERAGE_SEC;
                for (int w = 0; w < wheels; w++) {
                    double rpm = outtake.getRpm(w);
                    samples.get(w).add(new double[]{t.seconds(), rpm});
                    if (averaging) sum[w] += rpm;
                }
                if (averaging) n++;
                telemetry.addData("Measuring", "step %d/%d  output %.2f", step + 1, LEVELS.length, output);
                for (int w = 0; w < wheels; w++) {
                    telemetry.addData("RPM " + outtake.getWheelName(w), "%.0f", outtake.getRpm(w));
                }
                telemetry.addData("Battery", "%.2f V", outtake.getBatteryVoltage());
                telemetry.update();
            }
            if (n == 0) break;
            outputs.add(output);
            for (int w = 0; w < wheels; w++) {
                double steady = sum[w] / n;
                rpms.get(w).add(steady);
                //time constant: time to cover 63% of the change from the previous level
                //(skip the first step: it starts from a standstill, where friction makes it unreliable)
                if (step > 0 && steady - prevRpm[w] > 100) {
                    double mark = prevRpm[w] + 0.632 * (steady - prevRpm[w]);
                    for (double[] smp : samples.get(w)) {
                        if (smp[1] >= mark) {
                            timeConstants.add(smp[0]);
                            break;
                        }
                    }
                }
                prevRpm[w] = steady;
            }
        }
        outtake.stop();

        int m = outputs.size();
        if (m < 3) {
            telemetry.addLine("Not enough data (stopped early?). Run it again.");
            telemetry.update();
            while (opModeIsActive()) idle();
            return;
        }

        //least squares per wheel: output = kS + kV * rpm
        double[] kV = new double[wheels];
        double[] kS = new double[wheels];
        double[] r2 = new double[wheels];
        for (int w = 0; w < wheels; w++) {
            List<Double> r = rpms.get(w);
            double mx = 0, my = 0;
            for (int i = 0; i < m; i++) { mx += r.get(i); my += outputs.get(i); }
            mx /= m; my /= m;
            double sxy = 0, sxx = 0, syy = 0;
            for (int i = 0; i < m; i++) {
                double dx = r.get(i) - mx, dy = outputs.get(i) - my;
                sxy += dx * dy; sxx += dx * dx; syy += dy * dy;
            }
            kV[w] = sxy / sxx;
            kS[w] = Math.max(0, my - kV[w] * mx);
            r2[w] = (sxy * sxy) / (sxx * syy);
        }

        //time constant (median of both wheels, so one bad step doesn't throw it off)
        double tau = 0.5;
        if (!timeConstants.isEmpty()) {
            List<Double> sorted = new ArrayList<>(timeConstants);
            java.util.Collections.sort(sorted);
            tau = sorted.get(sorted.size() / 2);
        }
        //plant: RPM responds to output with gain 1/kV and time constant tau.
        //P-only closed loop time constant = tau / (1 + kP / kV)  ->  kP = (SPEEDUP - 1) * kV
        //(kP and kI are shared by both wheels: use the average kV)
        double kVavg = 0;
        for (int w = 0; w < wheels; w++) kVavg += kV[w] / wheels;
        double kP = Range.clip((SPEEDUP - 1) * kVavg, 0.0002, 0.005);
        //PI with the zero on the wheel's pole: kI = kP / tau
        double kI = Range.clip(kP / tau, 0.0001, 0.01);

        boolean applied = false;
        while (opModeIsActive()) {
            if (gamepad1.a || gamepad2.a) {
                Outtake.kV = kV[0];
                Outtake.kS = kS[0];
                if (wheels > 1) {
                    Outtake.kV2 = kV[1];
                    Outtake.kS2 = kS[1];
                }
                Outtake.kP = kP;
                Outtake.kI = kI;
                applied = true;
            }
            telemetry.addLine("RESULTS (copy into Outtake.java):");
            telemetry.addData("kV  (outtake_top)", "%.7f", kV[0]);
            telemetry.addData("kS  (outtake_top)", "%.4f", kS[0]);
            if (wheels > 1) {
                telemetry.addData("kV2 (outtake2)", "%.7f", kV[1]);
                telemetry.addData("kS2 (outtake2)", "%.4f", kS[1]);
            }
            telemetry.addData("kP", "%.5f", kP);
            telemetry.addData("kI", "%.5f", kI);
            telemetry.addLine();
            telemetry.addData("Wheel time constant", "%.2f s", tau);
            for (int w = 0; w < wheels; w++) {
                String name = outtake.getWheelName(w);
                double maxRpm = (Outtake.maxOutput() - kS[w]) / kV[w];
                telemetry.addData("Fit quality " + name + " (want > 0.99)", "%.4f", r2[w]);
                telemetry.addData("Top RPM the PID can hold, " + name, "%.0f", maxRpm);
                if (Outtake.TARGET_RPM + 150 > maxRpm) {
                    telemetry.addLine("!! TARGET_RPM is too close to " + name + "'s top RPM - no room to recover after a ball !!");
                }
                if (r2[w] < 0.98) {
                    telemetry.addLine("!! Poor fit on " + name + " - check for rubbing / a ball in the wheel and run again !!");
                }
            }
            telemetry.addLine();
            telemetry.addLine(applied ? "APPLIED - teleop/auto use these until the app restarts"
                                      : "Press A to use these now");
            for (int i = 0; i < m; i++) {
                StringBuilder line = new StringBuilder();
                for (int w = 0; w < wheels; w++) {
                    line.append(w > 0 ? " / " : "").append(String.format("%.0f", rpms.get(w).get(i)));
                }
                telemetry.addData("  output " + String.format("%.2f", outputs.get(i)), "%s RPM", line);
            }
            telemetry.update();
            idle();
        }
    }
}
