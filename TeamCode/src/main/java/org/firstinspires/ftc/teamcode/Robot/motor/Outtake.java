package org.firstinspires.ftc.teamcode.Robot.motor;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

//Outtake holds a target RPM with a velocity PIDF loop so every ball leaves at the same speed,
//even when several are fed back to back or the battery is lower.
//
//TWO MOTORS: each side (ramp) of the outtake has its own motor: "outtake_top" and "outtake2". Each one runs
//its OWN copy of the PID below and holds TARGET_RPM by itself, so two balls going out at once (one per side)
//each get a full motor instead of sharing one. The feeder only pushes balls in when BOTH wheels are at speed.
//If "outtake2" isn't in the robot config yet, only outtake_top runs (telemetry says so).
//
//output = feedforward + kP * error + kI * integral
// - Feedforward: kV * targetRpm + kS. This alone gets the wheel close to the target.
// - P: when a ball drags the wheel down, the error jumps and P pushes extra power to recover fast.
// - I: slowly trims out the small steady error the feedforward leaves, so the wheel sits right on TARGET_RPM.
//   It is frozen (not reset) while a ball pulls the wheel far off target, so it keeps what it learned.
//
//BATTERY COMPENSATION: every gain above is "power on a NOMINAL_VOLTAGE battery". The output is then
//converted to real motor power with NOMINAL_VOLTAGE / battery voltage, and capped at MAX_MOTOR_VOLTS.
//So the motor always gets the same VOLTAGE no matter the charge: same spin-up, same push while a ball is
//on the wheel, same recovery. A full battery doesn't hit harder, it just runs at lower power.
//This works as long as the battery stays above MAX_MOTOR_VOLTS (+ the sag during shots); below
//LOW_BATTERY_VOLTS telemetry warns that shots may come up short.
//
//run() must be called every loop while shooting (it is what updates the PID).
//
//HOW TO TUNE (teleop, gamepad 2: hold LEFT TRIGGER to spin, DPAD UP/DOWN changes TARGET_RPM by 300)
// 1. Spin the wheel with no balls. "Outtake RPM" should settle on the target within ~1 s.
//    If it settles a bit low/high before the I term catches up, adjust kV.
// 2. Shoot. If balls fall short -> raise TARGET_RPM, overshoot -> lower it. Copy the final number in here.
// 3. If the wheel takes long to recover after a ball, raise kP. If the RPM swings up and down, lower kP.
public class Outtake {
    //goBILDA 6000 RPM (1:1) motor encoder: 28 ticks per revolution
    private static final double TICKS_PER_REV = 28.0;

    //TUNING
    //RPM to hold while shooting. Balls fall short -> raise it, overshoot -> lower it
    public static double TARGET_RPM = 2975;     //12/11: single balls consistent at 2975 (was 3275 on 12/5)

    //BATTERY TUNING: TARGET_RPM is right at BATTERY_REF_VOLTS. On other batteries the target is moved by
    //RPM_PER_VOLT for each volt of difference (resting voltage, read just before the wheel spins up).
    //To tune: find the target that scores on a low battery (A RPM at VA volts) and a full one (B at VB), then
    //RPM_PER_VOLT = (B - A) / (VB - VA). Usually negative (full battery needs a slightly LOWER target).
    //0 = same target on every battery.
    public static double BATTERY_REF_VOLTS = 11.8;
    public static double RPM_PER_VOLT = 0;
    //Extra RPM for ball 1, 2, 3, 4... on top of TARGET_RPM (balls past the end use the last value).
    //The first two balls usually fall short, so they get a boost. Ball still short -> raise its number,
    //long -> lower it. Check the "Shots" telemetry line to see the RPM each ball actually left at.
    //Teleop: gamepad 2 DPAD LEFT/RIGHT changes the first two balls' offset by FIRST_SHOTS_STEP
    public static double[] SHOT_RPM_OFFSETS = {0, 0, 0, 0}; //off: one target for every ball keeps tuning simple
    public static final double FIRST_SHOTS_STEP = 25;
    public static final double RPM_STEP = 300;  //teleop DPAD UP/DOWN step
    public static final double FINE_RPM_STEP = 25; //teleop Y/X step
    public static final double MIN_RPM = 1500;
    public static final double MAX_RPM = 5500;

    //Feedforward, at NOMINAL_VOLTAGE: power = kS + kV * rpm.
    //Free speed of a 6000 RPM motor is ~6000 RPM at 1.0 power; the flywheel's drag brings it lower,
    //so ~1/5000 power per RPM. The I term fixes whatever is left over.
    public static double kV = 0.0001721;         //measured with OuttakeTuner
    public static double kS = 0.3037;            //power just to overcome friction (measured)
    public static double NOMINAL_VOLTAGE = 12.5;
    //Most voltage the motor is ever given (even with a full battery). Must be below the lowest the battery
    //sags to while shooting, so every charge can deliver it. Lower = more consistent, but slower recovery
    public static double MAX_MOTOR_VOLTS = 12.0;
    //Telemetry warns below this resting voltage (compensation can't fully keep up any more)
    public static double LOW_BATTERY_VOLTS = 12.4;

    //Extra power per RPM of error. A ball that drops the wheel by 400 RPM -> +0.4 power.
    //Recovers too slowly between balls -> raise. Wheel oscillates/hunts -> lower
    public static double kP = 0.00052;           //measured with OuttakeTuner
    //Extra power per (RPM * second) of error. Only builds up when close to target (see I_ZONE_RPM)
    //Too low -> RPM sits a few RPM under the target for a long time. Too high -> RPM slowly swings around the target
    public static double kI = 0.00071;           //measured with OuttakeTuner
    //only integrate when within this many RPM of target. Kept small so the I term doesn't build up while the
    //wheel recovers from a ball (that build-up is what makes the wheel overshoot the target afterwards)
    public static double I_ZONE_RPM = 60;
    //cap on how much power the I term can add/remove. If telemetry "I term" sits at this value,
    //the I term is maxed out and the RPM will stay a bit low -> raise kV instead
    public static double MAX_I_POWER = 0.35;

    //Counts as "at speed" when within this many RPM of TARGET_RPM
    public static double AT_SPEED_TOLERANCE_RPM = 50;
    //The feeder only pushes the next ball in when the wheel is within this many RPM of TARGET_RPM
    //(above OR below), so every ball leaves at the same speed.
    //Shots still vary ball to ball -> lower it. Feeding pauses too long -> raise it
    public static double FEED_GATE_RPM = 25;
    //...and it must STAY inside that window this long before the next volley feeds, so it has fully recovered
    //(not just passing through on the way up). 2nd volley still short -> raise it (0.2)
    public static double FEED_SETTLE_SEC = 0.10;
    //Never wait longer than this for the next volley (so the intake can't get stuck waiting forever)
    public static double MAX_FEED_WAIT_SEC = 1.0;
    public static double FIRST_FEED_MAX_WAIT_SEC = 2.5;   //same, for the first volley (includes spin-up)

    //SHOT DETECTION: a ball going through drags the wheel down. A drop of more than SHOT_DROP_RPM below the
    //target counts as 3one shot. After each shot, feeding waits at least MIN_SHOT_GAP_SEC (and until the wheel
    //is back within FEED_GATE_RPM) so the next ball can't follow right behind it.
    //Balls still go out 2-3 at once -> raise MIN_SHOT_GAP_SEC. Shot count on telemetry too high -> raise SHOT_DROP_RPM
    public static double SHOT_DROP_RPM = 120;
    public static double MIN_SHOT_GAP_SEC = 0.35;
    //Right after each shot, the rollers run BACKWARD this long to pull the next ball off the wheel, so it can't
    //get dragged in while the wheel is still slow (that's what makes the 2nd ball of a ramp fall short).
    //2nd ball still short -> raise it (0.15). Next ball gets pushed out of the robot / feeding too slow -> lower it.
    //0 turns it off.
    public static double BACKOFF_SEC = 0.10;
    //FEEDING IN SHORT PUSHES (teleop): the balls sit touching each other. If the rollers push nonstop, the 2nd ball
    //follows the 1st into the wheel before the RPM drop even shows up, and leaves slow (falls short).
    //So the rollers push for FEED_PULSE_SEC, pause for FEED_PAUSE_SEC, push again... (only while the wheel
    //is at speed). After a ball is grabbed, the next one can only creep forward for the rest of one push,
    //and the pause gives the RPM drop time to show up so feeding stops before the next push.
    //2nd ball still short -> shorten FEED_PULSE_SEC (0.06). Balls take too long to reach the wheel -> lengthen it
    //(0.15) or shorten FEED_PAUSE_SEC. FEED_PULSE_SEC = 0 turns pulsing off (push nonstop).
    public static double FEED_PULSE_SEC = 0.10;
    public static double FEED_PAUSE_SEC = 0.10;
    //Stop pushing the instant the RAW RPM drops this far under the target (a ball just hit the wheel),
    //without waiting for the smoothed reading or SHOT_DROP_RPM. Keep it above the ~20 RPM reading noise.
    public static double FEED_STOP_DROP_RPM = 60;
    //if the wheel can't get within FEED_GATE_RPM for this long, feed anyway instead of never shooting
    public static double STUCK_FEED_SEC = 1.5;
    //"wheel too slow" only counts when it's more than this many RPM UNDER the target (a little off is fine)
    public static double TOO_SLOW_RPM = 75;

    //MOTORS (names in the robot config). outtake2 sits on the other side, mirrored, so it spins the other way.
    //If outtake2's side throws balls backwards / pulls them in, flip MOTOR_2_DIRECTION to REVERSE.
    public static final String MOTOR_1_NAME = "outtake_top";
    public static final String MOTOR_2_NAME = "outtake2";
    public static DcMotorSimple.Direction MOTOR_1_DIRECTION = DcMotorSimple.Direction.REVERSE;
    public static DcMotorSimple.Direction MOTOR_2_DIRECTION = DcMotorSimple.Direction.FORWARD;
    //outtake2's own feedforward (the OuttakeTuner measures both motors). Same as outtake_top until measured;
    //its I term trims out any small difference either way.
    public static double kV2 = 0.0001721;
    public static double kS2 = 0.3037;

    //Encoder safety: if we've been pushing real power for this long and the encoder still reads ~0,
    //the encoder cable is probably unplugged. Then the PID is turned off and only the feedforward runs
    //(instead of the P term flooring the motor at full power forever).
    private static final double ENCODER_FAULT_SEC = 0.75;
    private static final double ENCODER_FAULT_RPM = 100;

    private final java.util.List<Wheel> wheels = new java.util.ArrayList<>();
    private VoltageSensor battery = null;
    private boolean running = false;

    //shared by both wheels
    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime voltageTimer = new ElapsedTime();
    private final ElapsedTime runTimer = new ElapsedTime();
    private final ElapsedTime shotTimer = new ElapsedTime();       //time since the last shot on EITHER side
    private final ElapsedTime waitTimer = new ElapsedTime();       //time since the last volley (or since spin-up)
    private final ElapsedTime feedCycleTimer = new ElapsedTime();  //pulse timing while ready to feed
    private double cachedVoltage = 0;
    private double restingVolts = 0;      //battery voltage just before the last spin-up

    //plateau = the wheel's RPM has stayed within PLATEAU_RPM for a while (it's as fast as it will get)
    private static final double PLATEAU_RPM = 15;
    private static final double PLATEAU_SEC = 0.25;
    //smoothed RPM for the "ready" checks (the raw reading jumps around ~20 RPM loop to loop)
    private static final double SMOOTHING = 0.3;   //0-1, lower = smoother

    //One flywheel motor with its own PID. Both wheels use the same tuning numbers (except kV2/kS2) and each
    //holds the target on its own, exactly like the single-motor outtake did.
    private class Wheel {
        final String name;
        final DcMotorEx motor;
        final boolean second;

        double integral = 0;
        double lastPower = 0;     //real power sent to the motor
        double lastOutput = 0;    //PID output before battery compensation
        double lastRpm = 0;
        boolean encoderFault = false;
        double currentTarget = 0; //target this wheel is holding right now (base + per-ball offset)
        double smoothRpm = 0;
        double plateauRpm = 0;
        boolean armed = false;    //wheel was at speed, so the next big drop is a shot
        boolean trimming = false; //sat at a steady speed off target: I term pulls it in (see update())
        double preShotRpm = 0;
        //shot log: wheel RPM just before each ball went through (for telemetry)
        final java.util.List<Double> shotRpms = new java.util.ArrayList<>();
        final ElapsedTime encoderLowTimer = new ElapsedTime();
        final ElapsedTime outOfGateTimer = new ElapsedTime();
        final ElapsedTime inGateTimer = new ElapsedTime();
        final ElapsedTime plateauTimer = new ElapsedTime();
        final ElapsedTime sinceAtSpeed = new ElapsedTime();   //time since this wheel was last in the feed window

        Wheel(String name, DcMotorEx motor, DcMotorSimple.Direction direction, boolean second) {
            this.name = name;
            this.motor = motor;
            this.second = second;
            motor.setDirection(direction);
            //FLOAT so the flywheel coasts down instead of slamming to a stop
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            //reset once, then our own PID sets the power; the encoder still counts so getVelocity() works
            motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        double feedforward(double rpm) {
            return second ? kS2 + kV2 * rpm : kS + kV * rpm;
        }

        void reset() {
            integral = 0;
            trimming = false;
            shotRpms.clear();
            armed = false;
            encoderLowTimer.reset();
            outOfGateTimer.reset();
            inGateTimer.reset();
            plateauRpm = 0;
            plateauTimer.reset();
            smoothRpm = 0;
            sinceAtSpeed.reset();
        }

        double readRpm() {
            lastRpm = Math.abs(motor.getVelocity()) / TICKS_PER_REV * 60.0;
            return lastRpm;
        }

        //one PID step for this wheel
        void update(double baseRpm, double dt, double voltage) {
            double targetRpm = withShotOffset(baseRpm, shotRpms.size());
            currentTarget = targetRpm;
            double rpm = readRpm();
            double error = targetRpm - rpm;
            smoothRpm = smoothRpm <= 0 ? rpm : smoothRpm + SMOOTHING * (rpm - smoothRpm);
            double smoothError = targetRpm - smoothRpm;

            //plateau tracking: has the wheel stopped speeding up? (used when it can't reach the target)
            if (smoothRpm > plateauRpm + PLATEAU_RPM || smoothRpm < plateauRpm - PLATEAU_RPM) {
                plateauRpm = smoothRpm;
                plateauTimer.reset();
            }

            //unplugged / dead encoder check: the encoder has to read ~0 for ENCODER_FAULT_SEC straight while
            //we're pushing real power (one glitchy reading isn't enough), and it clears as soon as it reads again
            if (rpm >= ENCODER_FAULT_RPM || lastPower < 0.3 || runTimer.seconds() < ENCODER_FAULT_SEC) {
                encoderLowTimer.reset();
                encoderFault = false;
            } else if (encoderLowTimer.seconds() > ENCODER_FAULT_SEC) {
                encoderFault = true;
            }

            //how long the wheel has been out of the feed window (for the "can't reach target" fallback)
            if (smoothError <= TOO_SLOW_RPM) {
                outOfGateTimer.reset();   //not too slow (close to the target, or above it)
            }
            if (Math.abs(smoothError) > FEED_GATE_RPM) {
                inGateTimer.reset();
            } else {
                sinceAtSpeed.reset();
            }

            //shot detection: once this wheel is ready to shoot (at target, or at its best when it can't reach it),
            //remember its speed; a drop of more than SHOT_DROP_RPM from there = a ball went through this side
            if (steadyAtTarget() || waitedTooLong()) {
                if (!armed) preShotRpm = rpm;
                armed = true;
                preShotRpm = Math.max(preShotRpm, rpm);
            }
            if (armed && rpm < preShotRpm - SHOT_DROP_RPM) {
                armed = false;
                trimming = false;
                shotRpms.add(preShotRpm);
                shotTimer.reset();
                waitTimer.reset();
            }

            //everything below is in "power on a NOMINAL_VOLTAGE battery"; converted to real power at the end
            double maxOutput = MAX_MOTOR_VOLTS / NOMINAL_VOLTAGE;
            double ff = feedforward(targetRpm);

            double output;
            if (encoderFault) {
                output = ff;
            } else {
                //integrate only near the target; far away (spin-up, a ball just went through) just hold it
                //also skip it while the output is already maxed out (it can't help then, it would only wind up)
                boolean saturated = lastOutput >= maxOutput - 1e-6 && error > 0;
                //...or once the wheel has sat at one steady speed OFF target (its kV/kS are off, e.g. a new motor
                //before the OuttakeTuner is run): then keep integrating until it's back inside I_ZONE_RPM.
                //A steady speed never happens during spin-up or a ball's dip, so this can't wind up there.
                //(smoothed error here: the raw reading's noise would keep switching it on and off)
                if (Math.abs(smoothError) < I_ZONE_RPM / 2) {
                    trimming = false;
                } else if (Math.abs(smoothError) >= I_ZONE_RPM / 2 && plateauTimer.seconds() >= PLATEAU_SEC) {
                    trimming = true;
                }
                if (kI > 0 && (Math.abs(error) < I_ZONE_RPM || trimming) && !saturated) {
                    integral += error * dt;
                    double maxIntegral = MAX_I_POWER / kI;
                    integral = Range.clip(integral, -maxIntegral, maxIntegral);
                }
                output = ff + kP * error + kI * integral;
            }
            //never drive backwards to brake the flywheel, just let it coast down if it's too fast
            lastOutput = Range.clip(output, 0, maxOutput);
            sendOutput(voltage);
        }

        //battery compensation: same motor voltage on any charge
        void sendOutput(double voltage) {
            double scale = voltage > 6 ? NOMINAL_VOLTAGE / voltage : 1.0;
            lastPower = Range.clip(lastOutput * scale, 0, 1);
            motor.setPower(lastPower);
        }

        //settled at the target, or (if it can't reach the target) no longer speeding up
        boolean steadyAtTarget() {
            if (encoderFault) return runTimer.seconds() > 1.5; //no RPM to check, fall back to a spin-up timer
            boolean settledAtTarget = Math.abs(currentTarget - smoothRpm) <= FEED_GATE_RPM
                    && inGateTimer.seconds() >= FEED_SETTLE_SEC;
            boolean stuckButSteady = isStuck() && plateauTimer.seconds() >= PLATEAU_SEC;
            return settledAtTarget || stuckButSteady;
        }

        //a ball just hit this wheel: the raw RPM suddenly fell well under the target right after being at speed
        boolean ballOnWheel() {
            return lastRpm < currentTarget - FEED_STOP_DROP_RPM && sinceAtSpeed.seconds() < 0.25;
        }

        //more than TOO_SLOW_RPM under the target for STUCK_FEED_SEC
        boolean isStuck() {
            return outOfGateTimer.seconds() > STUCK_FEED_SEC;
        }

        void stop() {
            integral = 0;
            lastPower = 0;
            lastOutput = 0;
            motor.setPower(0);
        }
    }

    public void init(HardwareMap hardwareMap) {
        wheels.clear();
        wheels.add(new Wheel(MOTOR_1_NAME, hardwareMap.get(DcMotorEx.class, MOTOR_1_NAME), MOTOR_1_DIRECTION, false));
        DcMotorEx second = hardwareMap.tryGet(DcMotorEx.class, MOTOR_2_NAME);
        if (second != null) {
            wheels.add(new Wheel(MOTOR_2_NAME, second, MOTOR_2_DIRECTION, true));
        }

        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            battery = sensor;
            break;
        }

        stop();
    }

    //Hold TARGET_RPM (adjusted for the battery, plus the per-ball offset). Call every loop while shooting.
    public void run() {
        if (!running) {
            //read the battery before the wheel loads it down
            restingVolts = getBatteryVoltage();
        }
        run(TARGET_RPM + getBatteryRpmOffset());
    }

    //RPM added to TARGET_RPM for this battery (see BATTERY TUNING)
    public double getBatteryRpmOffset() {
        double v = restingVolts > 6 ? restingVolts : getBatteryVoltage();
        if (v <= 6) return 0;
        v = Range.clip(v, 11.0, 13.8);
        return RPM_PER_VOLT * (v - BATTERY_REF_VOLTS);
    }

    //target for a side's next ball = base target + that ball's SHOT_RPM_OFFSETS entry
    private static double withShotOffset(double baseRpm, int shotsSoFar) {
        if (SHOT_RPM_OFFSETS.length == 0) return baseRpm;
        int i = Math.min(shotsSoFar, SHOT_RPM_OFFSETS.length - 1);
        return baseRpm + SHOT_RPM_OFFSETS[i];
    }

    //Hold the given RPM on both wheels. Call every loop while shooting.
    public void run(double baseRpm) {
        if (!running) {
            //fresh start: reset the PID state
            running = true;
            loopTimer.reset();
            runTimer.reset();
            shotTimer.reset();
            waitTimer.reset();
            feedCycleTimer.reset();
            for (Wheel w : wheels) w.reset();
        }
        //dt capped so a long pause between calls can't dump a big chunk into the integral
        double dt = Math.min(loopTimer.seconds(), 0.1);
        loopTimer.reset();

        double voltage = getCachedVoltage();
        for (Wheel w : wheels) w.update(baseRpm, dt, voltage);
    }

    //Open loop (no PID): send this output (in "power on a NOMINAL_VOLTAGE battery") to both motors with battery
    //compensation and the MAX_MOTOR_VOLTS cap. Used by the OuttakeTuner to measure the wheels.
    public void runOpenLoop(double output) {
        running = false;
        double voltage = getCachedVoltage();
        for (Wheel w : wheels) {
            w.readRpm();
            w.lastOutput = Range.clip(output, 0, MAX_MOTOR_VOLTS / NOMINAL_VOLTAGE);
            w.sendOutput(voltage);
        }
    }

    //the biggest output runOpenLoop/run will actually send
    public static double maxOutput() {
        return MAX_MOTOR_VOLTS / NOMINAL_VOLTAGE;
    }

    public void stop() {
        running = false;
        for (Wheel w : wheels) w.stop();
    }

    //teleop tuning: nudge TARGET_RPM up/down
    public void changeTargetRpm(double delta) {
        TARGET_RPM = Range.clip(TARGET_RPM + delta, MIN_RPM, MAX_RPM);
    }

    //teleop tuning: nudge the extra RPM for balls 1 and 2 up/down
    public void changeFirstShotsOffset(double delta) {
        for (int i = 0; i < Math.min(2, SHOT_RPM_OFFSETS.length); i++) {
            SHOT_RPM_OFFSETS[i] = Range.clip(SHOT_RPM_OFFSETS[i] + delta, -500, 500);
        }
    }

    public double getFirstShotsOffset() {
        return SHOT_RPM_OFFSETS.length > 0 ? SHOT_RPM_OFFSETS[0] : 0;
    }

    //True when EVERY wheel is within AT_SPEED_TOLERANCE_RPM of its target
    public boolean isAtSpeed() {
        if (!running) return false;
        for (Wheel w : wheels) {
            boolean ok = w.encoderFault ? runTimer.seconds() > 1.5
                                        : Math.abs(w.currentTarget - w.lastRpm) <= AT_SPEED_TOLERANCE_RPM;
            if (!ok) return false;
        }
        return true;
    }

    //True when BOTH wheels have recovered enough to shoot the next balls at the same speed (steady, for telemetry)
    public boolean isWheelReady() {
        if (!running) return false;
        boolean gapOk = totalShots() == 0 || shotTimer.seconds() >= MIN_SHOT_GAP_SEC;
        boolean allSteady = true;
        boolean ballOnAWheel = false;
        for (Wheel w : wheels) {
            allSteady &= w.steadyAtTarget();
            ballOnAWheel |= w.ballOnWheel();
        }
        //fallback: if a wheel can't get into the window at all (target too high for the motor), don't
        //block feeding forever (waitedTooLong / stuckButSteady; telemetry shows a warning)
        return gapOk && (allSteady || waitedTooLong()) && !ballOnAWheel;
    }

    //True while the rollers should push right now: both wheels ready AND it's the "push" part of a pulse.
    //Teleop feeding: feed() when this is true, stop() otherwise (backOff() first if shouldBackOff()).
    //Autos use isWheelReady() instead (no pulses, so their timing doesn't change).
    public boolean isReadyToFeed() {
        if (!isWheelReady()) {
            feedCycleTimer.reset();   //next push starts fresh once the wheels are ready again
            return false;
        }
        if (FEED_PULSE_SEC <= 0 || allEncodersFaulted()) return true;
        double cycle = FEED_PULSE_SEC + Math.max(0, FEED_PAUSE_SEC);
        return feedCycleTimer.seconds() % cycle < FEED_PULSE_SEC;
    }

    //never wait longer than MAX_FEED_WAIT_SEC between volleys (FIRST_FEED_MAX_WAIT_SEC for the first, incl. spin-up)
    private boolean waitedTooLong() {
        double maxWait = totalShots() == 0 ? FIRST_FEED_MAX_WAIT_SEC : MAX_FEED_WAIT_SEC;
        return waitTimer.seconds() >= maxWait;
    }

    //true right after a shot on either side: the feeder should pull the next balls back off the wheels
    public boolean shouldBackOff() {
        return running && totalShots() > 0 && shotTimer.seconds() < BACKOFF_SEC;
    }

    //true while the PID is spinning the wheels (run() is being called)
    public boolean isRunning() {
        return running;
    }

    //true when a wheel has been more than TOO_SLOW_RPM under the target for STUCK_FEED_SEC
    public boolean isStuckOffTarget() {
        if (!running) return false;
        for (Wheel w : wheels) {
            if (w.isStuck()) return true;
        }
        return false;
    }

    //speed of the SLOWER wheel in RPM (the one feeding waits for)
    public double getRpm() {
        double min = Double.MAX_VALUE;
        for (Wheel w : wheels) min = Math.min(min, running ? w.lastRpm : w.readRpm());
        return wheels.isEmpty() ? 0 : min;
    }

    //speed of one wheel (0 = outtake_top, 1 = outtake2)
    public double getRpm(int wheel) {
        if (wheel < 0 || wheel >= wheels.size()) return 0;
        Wheel w = wheels.get(wheel);
        return running ? w.lastRpm : w.readRpm();
    }

    //how many outtake motors were found (2 once "outtake2" is in the robot config)
    public int getWheelCount() {
        return wheels.size();
    }

    public String getWheelName(int wheel) {
        return wheel >= 0 && wheel < wheels.size() ? wheels.get(wheel).name : "";
    }

    public boolean isSecondMotorFound() {
        return wheels.size() >= 2;
    }

    private int totalShots() {
        int n = 0;
        for (Wheel w : wheels) n += w.shotRpms.size();
        return n;
    }

    //how many balls have gone through (both sides) since the wheels started
    public int getShotCount() {
        return totalShots();
    }

    //"3502 3498" = RPM each ball left at; with two motors one list per side:
    //"top 2975 2980 | outtake2 2970 2978". All close together = consistent shots
    public String getShotLog() {
        if (totalShots() == 0) return "-";
        StringBuilder sb = new StringBuilder();
        for (Wheel w : wheels) {
            if (wheels.size() > 1) {
                if (sb.length() > 0) sb.append(" | ");
                sb.append(w.second ? "outtake2" : "top");
                if (w.shotRpms.isEmpty()) sb.append(" -");
            }
            for (double r : w.shotRpms) sb.append(String.format(" %.0f", r));
        }
        return sb.toString().trim();
    }

    public double getTargetRpm() {
        return running && !wheels.isEmpty() ? wheels.get(0).currentTarget : 0;
    }

    //highest power the PID last sent to a motor (for telemetry)
    public double getPower() {
        double max = 0;
        for (Wheel w : wheels) max = Math.max(max, w.lastPower);
        return max;
    }

    //power last sent to one motor (0 = outtake_top, 1 = outtake2)
    public double getPower(int wheel) {
        return wheel >= 0 && wheel < wheels.size() ? wheels.get(wheel).lastPower : 0;
    }

    //I term's share of the power, biggest of the wheels (for telemetry: if this sits near +/-MAX_I_POWER, fix kV)
    public double getIntegralPower() {
        double best = 0;
        for (Wheel w : wheels) {
            if (Math.abs(kI * w.integral) > Math.abs(best)) best = kI * w.integral;
        }
        return best;
    }

    //true if any wheel's encoder looks unplugged (that wheel runs on feedforward only)
    public boolean hasEncoderFault() {
        for (Wheel w : wheels) {
            if (w.encoderFault) return true;
        }
        return false;
    }

    //names of the motors whose encoder looks unplugged, e.g. "outtake2"
    public String getEncoderFaultNames() {
        StringBuilder sb = new StringBuilder();
        for (Wheel w : wheels) {
            if (w.encoderFault) sb.append(sb.length() > 0 ? ", " : "").append(w.name);
        }
        return sb.toString();
    }

    private boolean allEncodersFaulted() {
        for (Wheel w : wheels) {
            if (!w.encoderFault) return false;
        }
        return !wheels.isEmpty();
    }

    //true when the battery is low enough that shots may start coming up short
    public boolean isBatteryLow() {
        double v = getCachedVoltage();
        return v > 6 && v < LOW_BATTERY_VOLTS && !running;
    }

    //battery voltage, re-read at most every 0.05 s. Fast enough to follow the dip while a ball is
    //on the wheel (so compensation reacts to it), without reading it every single loop
    private double getCachedVoltage() {
        if (cachedVoltage <= 0 || voltageTimer.seconds() > 0.05) {
            cachedVoltage = getBatteryVoltage();
            voltageTimer.reset();
        }
        return cachedVoltage;
    }

    //battery voltage, shown on telemetry (0 if it can't be read)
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
}
