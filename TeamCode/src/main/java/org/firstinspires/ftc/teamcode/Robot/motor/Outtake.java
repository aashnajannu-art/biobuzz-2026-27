package org.firstinspires.ftc.teamcode.Robot.motor;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

//No encoder on the outtake, so it runs on plain power and "at speed" is just a spin-up timer.
//
//Two things keep every ball the same speed:
//1. Per-ball power (SHOT_POWERS): an idle wheel spins faster than one that just fired a ball,
//   so ball 1 gets less power and later balls get a bit more to make up for the wheel slowing down.
//2. Battery compensation: power is scaled so the wheel spins the same on a fresh or a drained battery.
public class Outtake {
    public static double POWER = 0.9;       //outtake motor power (used when no ball number is given, e.g. autos)
    public static double SPINUP_SEC = 1.5;  //seconds after starting before the wheel counts as up to speed

    //power for ball 1, 2, 3, 4... (balls past the end use the last value). Tune these:
    //ball overshoots -> lower its number, ball falls short -> raise it
    public static double[] SHOT_POWERS = {0.68, 0.80, 0.80, 0.84};

    //powers above are tuned at about a full battery (~13 V on the "Battery" telemetry line).
    //As the battery drains during a match, power is scaled up so shots stay the same.
    //13 V (a bit under a fresh battery) leaves room: the biggest power (0.84) still has headroom down to ~11 V
    public static double NOMINAL_VOLTAGE = 13.0;

    //voltage dips for a moment when a ball hits the wheel; smoothing keeps the power from jumping around
    private static final double VOLTAGE_SMOOTHING = 0.1; //0-1, lower = smoother
    private double smoothedVolts = 0;

    private DcMotor outtake;
    private VoltageSensor battery = null;
    private boolean running = false;
    private final ElapsedTime spinUpTimer = new ElapsedTime();

    public void init(HardwareMap hardwareMap) {
        outtake = hardwareMap.get(DcMotor.class, "outtake_top");
        outtake.setDirection(DcMotorSimple.Direction.REVERSE);
        outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        outtake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            battery = sensor;
            break;
        }

        stop();
    }

    public void run() {
        run(POWER);
    }

    public void run(double power) {
        if (!running) {
            running = true;
            spinUpTimer.reset();
        }
        outtake.setPower(compensate(power));
    }

    //power for a ball, 0 = first ball
    public static double shotPower(int ballIndex) {
        int i = Math.max(0, Math.min(ballIndex, SHOT_POWERS.length - 1));
        return SHOT_POWERS[i];
    }

    public void stop() {
        running = false;
        outtake.setPower(0);
    }

    //True once the outtake has been running for SPINUP_SEC
    public boolean isAtSpeed() {
        return running && spinUpTimer.seconds() >= SPINUP_SEC;
    }

    public double getSpinUpSeconds() {
        return running ? spinUpTimer.seconds() : 0;
    }

    public double getBatteryVoltage() {
        if (battery == null) {
            return 0;
        }
        try {
            return battery.getVoltage();
        } catch (RuntimeException e) {
            return 0;
        }
    }

    //scale power so the wheel speed doesn't change with battery level (skipped if the reading looks wrong)
    private double compensate(double power) {
        double volts = getBatteryVoltage();
        if (volts >= 9 && volts <= 15) {
            smoothedVolts = smoothedVolts == 0 ? volts : smoothedVolts + VOLTAGE_SMOOTHING * (volts - smoothedVolts);
        }
        if (smoothedVolts == 0) {
            return power; //no good reading yet
        }
        return Math.max(-1, Math.min(1, power * NOMINAL_VOLTAGE / smoothedVolts));
    }
}
