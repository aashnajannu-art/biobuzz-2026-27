package org.firstinspires.ftc.teamcode.Robot;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

public class MecanumDrivetrain {
    public DcMotor lfMotor = null;
    public DcMotor lbMotor = null;
    public DcMotor rfMotor = null;
    public DcMotor rbMotor = null;

    public GoBildaPinpointDriver pinpoint = null;

    public static double DISTANCE_TOLERANCE_IN = 0.5;
    public static double TURN_TOLERANCE_DEG = 1.5;

    public static double SLOW_DOWN_IN = 8.0;
    public static double SLOW_DOWN_DEG = 25.0;

    public static double MIN_POWER = 0.15;

    public static double MOVE_TIMEOUT_SEC = 5.0;

    public static double RAMP_UP_SEC = 0.3;

    public static final double TELEOP_MAX_POWER = 0.7;

    //HEADING HOLD: while the driver isn't turning, the robot locks its angle and the IMU corrects any
    //rotation (e.g. drifting to the right while strafing).
    //Still drifts -> raise HEADING_KP. Wobbles side to side -> lower it.
    //If it turns AWAY faster instead of correcting, the sign is backwards: make HEADING_KP negative.
    public static boolean HEADING_HOLD = true;
    public static double HEADING_KP = 0.02;          //turn power per degree of error
    public static double HEADING_MAX_CORRECTION = 0.3;
    public static double STICK_DEADBAND = 0.05;
    //after the driver lets go of turning, wait this long (robot still coasting) before locking the angle
    public static double HEADING_LOCK_DELAY_SEC = 0.25;

    private double heldHeading = 0;
    private boolean holdingHeading = false;
    private final ElapsedTime lockTimer = new ElapsedTime();

    public void init(HardwareMap hardwareMap) {
        lfMotor = hardwareMap.get(DcMotor.class, "lf");
        lbMotor = hardwareMap.get(DcMotor.class, "lr");
        rfMotor = hardwareMap.get(DcMotor.class, "rf");
        rbMotor = hardwareMap.get(DcMotor.class, "rr");

        lfMotor.setDirection(DcMotor.Direction.REVERSE);
        lbMotor.setDirection(DcMotor.Direction.REVERSE);
        rfMotor.setDirection(DcMotor.Direction.FORWARD);
        rbMotor.setDirection(DcMotor.Direction.FORWARD);

        lfMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        lbMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rfMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rbMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        lfMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        lbMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rfMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rbMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, Constants.localizerConfig.name.get());
        pinpoint.setEncoderResolution(Constants.localizerConfig.podType.get());
        pinpoint.setOffsets(
                Constants.localizerConfig.xPodOffset.get(),
                Constants.localizerConfig.yPodOffset.get(),
                DistanceUnit.INCH);
        pinpoint.setEncoderDirections(
                Constants.localizerConfig.xPodDirection.get(),
                Constants.localizerConfig.yPodDirection.get());
        //robot must stay still while the IMU calibrates
        pinpoint.resetPosAndIMU();

        stopMotors();
    }

    private double cachedHeading = 0;
    private boolean headingFresh = false;

    //reads the Pinpoint once and returns the heading (degrees, + = counterclockwise).
    //Call at the top of the loop; drive() then reuses this reading instead of reading it again.
    public double updateHeading() {
        pinpoint.update();
        cachedHeading = getHeadingDegrees();
        headingFresh = true;
        return cachedHeading;
    }

    private double headingForDrive() {
        if (!headingFresh) {
            updateHeading();
        }
        headingFresh = false;
        return cachedHeading;
    }

    public void drive(double axial, double lateral, double yaw) {
        drive(axial, lateral, yaw, true);
    }

    //allowHeadingHold = false while something else controls the turning (auto aim), so heading hold
    //can't fight it. It starts fresh from the current angle when it is allowed again.
    public void drive(double axial, double lateral, double yaw, boolean allowHeadingHold) {
        if (HEADING_HOLD && allowHeadingHold) {
            yaw = holdHeading(axial, lateral, yaw);
        } else if (HEADING_HOLD) {
            heldHeading = headingForDrive();
            holdingHeading = false;
            lockTimer.reset();
        }
        axial   *= 1.1;
        lateral *= 1.1;
        yaw     *= 1.1;

        double rightFrontPower = -axial + lateral - yaw;
        double leftFrontPower  = -axial - lateral + yaw;
        double rightBackPower  = -axial - lateral - yaw;
        double leftBackPower   = -axial + lateral + yaw;

        double max = Math.max(Math.abs(leftFrontPower), Math.abs(rightFrontPower));
        max = Math.max(max, Math.abs(leftBackPower));
        max = Math.max(max, Math.abs(rightBackPower));

        if (max > TELEOP_MAX_POWER) {
            leftFrontPower  /= max;
            rightFrontPower /= max;
            leftBackPower   /= max;
            rightBackPower  /= max;
        }

        lfMotor.setPower(leftFrontPower);
        rfMotor.setPower(rightFrontPower);
        lbMotor.setPower(leftBackPower);
        rbMotor.setPower(rightBackPower);
    }

    //returns the yaw to use: the driver's own turn, or a correction that keeps the locked angle
    private double holdHeading(double axial, double lateral, double yaw) {
        double heading = headingForDrive();
        boolean turning = Math.abs(yaw) > STICK_DEADBAND;
        boolean moving = Math.abs(axial) > STICK_DEADBAND || Math.abs(lateral) > STICK_DEADBAND;

        if (turning || !moving) {
            //driver is turning (or the robot is stopped): don't fight them, just follow
            holdingHeading = false;
            lockTimer.reset();
            heldHeading = heading;
            return yaw;
        }
        if (!holdingHeading) {
            //just stopped turning: keep following while the robot settles, then lock
            heldHeading = heading;
            if (lockTimer.seconds() >= HEADING_LOCK_DELAY_SEC) {
                holdingHeading = true;
            }
            return yaw;
        }
        //drive() yaw: + = turn right (clockwise). Heading: + = counterclockwise
        double error = AngleUnit.normalizeDegrees(heldHeading - heading);
        double correction = -HEADING_KP * error;
        return Math.max(-HEADING_MAX_CORRECTION, Math.min(HEADING_MAX_CORRECTION, correction));
    }

    public double getX() {
        return pinpoint.getPosX(DistanceUnit.INCH);
    }

    public double getY() {
        return pinpoint.getPosY(DistanceUnit.INCH);
    }

    public double getHeadingDegrees() {
        return pinpoint.getHeading(AngleUnit.DEGREES);
    }

    //+forward = forward, +strafe = right, +turn = left
    private void setPowers(double forward, double strafe, double turn) {
        double lf = forward + strafe - turn;
        double rf = forward - strafe + turn;
        double lb = forward - strafe - turn;
        double rb = forward + strafe + turn;

        double max = Math.max(1.0, Math.max(Math.max(Math.abs(lf), Math.abs(rf)), Math.max(Math.abs(lb), Math.abs(rb))));

        lfMotor.setPower(lf / max);
        rfMotor.setPower(rf / max);
        lbMotor.setPower(lb / max);
        rbMotor.setPower(rb / max);
    }

    private void stopMotors() {
        lfMotor.setPower(0);
        lbMotor.setPower(0);
        rfMotor.setPower(0);
        rbMotor.setPower(0);
    }

    private static double rampedPower(double power, double remaining, double slowDownZone) {
        double scale = Math.min(1.0, Math.abs(remaining) / slowDownZone);
        return Math.max(MIN_POWER, Math.abs(power) * scale);
    }

    //+ = forward, - = backward
    public void driveInches(double inches, double power, LinearOpMode opMode) {
        moveInches(inches, 0, power, opMode);
    }

    //+ = right, - = left
    public void strafeInches(double inches, double power, LinearOpMode opMode) {
        moveInches(0, inches, power, opMode);
    }

    private void moveInches(double forwardInches, double rightInches, double power, LinearOpMode opMode) {
        pinpoint.update();
        double startX = getX();
        double startY = getY();
        double startHeading = Math.toRadians(getHeadingDegrees());

        double target = Math.abs(forwardInches) + Math.abs(rightInches);
        double forwardSign = Math.signum(forwardInches);
        double rightSign = Math.signum(rightInches);

        ElapsedTime timer = new ElapsedTime();

        while (opMode.opModeIsActive() && timer.seconds() < MOVE_TIMEOUT_SEC) {
            pinpoint.update();
            double dx = getX() - startX;
            double dy = getY() - startY;

            double movedForward = dx * Math.cos(startHeading) + dy * Math.sin(startHeading);
            double movedRight = dx * Math.sin(startHeading) - dy * Math.cos(startHeading);
            double moved = forwardSign * movedForward + rightSign * movedRight;

            double remaining = target - moved;
            if (remaining <= DISTANCE_TOLERANCE_IN) {
                break;
            }

            double p = rampedPower(power, remaining, SLOW_DOWN_IN);
            p *= Math.min(1.0, Math.max(MIN_POWER, timer.seconds() / RAMP_UP_SEC));

            double forward = forwardInches != 0 ? forwardSign * p : 0;
            double strafe = forwardInches != 0 ? 0 : rightSign * p;

            //heading hold: keep the angle the move started at (setPowers turn: + = left = counterclockwise)
            double turn = 0;
            if (HEADING_HOLD) {
                double error = AngleUnit.normalizeDegrees(Math.toDegrees(startHeading) - getHeadingDegrees());
                turn = Math.max(-HEADING_MAX_CORRECTION, Math.min(HEADING_MAX_CORRECTION, HEADING_KP * error));
            }

            setPowers(forward, strafe, turn);
            opMode.idle();
        }

        stopMotors();
    }

    //+ = left, - = right
    public void turnDegrees(double degrees, double power, LinearOpMode opMode) {
        pinpoint.update();
        double targetHeading = getHeadingDegrees() + degrees;

        ElapsedTime timer = new ElapsedTime();

        while (opMode.opModeIsActive() && timer.seconds() < MOVE_TIMEOUT_SEC) {
            pinpoint.update();
            double error = AngleUnit.normalizeDegrees(targetHeading - getHeadingDegrees());

            if (Math.abs(error) <= TURN_TOLERANCE_DEG) {
                break;
            }

            double p = rampedPower(power, error, SLOW_DOWN_DEG);
            setPowers(0, 0, Math.signum(error) * p);
            opMode.idle();
        }

        stopMotors();
    }
}
