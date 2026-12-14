package org.firstinspires.ftc.teamcode.auton.pathing;


import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;


import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.Robot.AutoAim;
import org.firstinspires.ftc.teamcode.Robot.MecanumDrivetrain;
import org.firstinspires.ftc.teamcode.Robot.Shooter;
import org.firstinspires.ftc.teamcode.Robot.motor.Intake;
import org.firstinspires.ftc.teamcode.Robot.motor.Outtake;
import org.firstinspires.ftc.teamcode.Robot.servo.PollenServo;


// Exact copy of RedUpAuto reflected to blue. The BIOBUZZ field (manual Fig 9-2) is 180 deg rotationally
// symmetric, so every drive/strafe/turn value and sign is the same as red; only the start spot changes.
//face angles: 0 = facing the wall like at the start, -90 = facing the garden, -180 = facing down the field toward the audience
@Autonomous(name = "BlueUpAuto")
public class BlueUpAuto extends LinearOpMode {
    private MecanumDrivetrain drive = new MecanumDrivetrain();
    private Intake intake = new Intake();
    private Outtake outtake = new Outtake();
    private PollenServo pollenServo = new PollenServo();
    private AutoAim autoAim = new AutoAim();


    //only do the second shot if one of these tags is seen
    static final int[] SHOOT_TAGS = {38, 39, 40, 41};
    static final double TAG_TIMEOUT_SEC =3;


    @Override
    public void runOpMode() throws InterruptedException {
        drive.init(hardwareMap);
        intake.init(hardwareMap);
        outtake.init(hardwareMap);
        pollenServo.init(hardwareMap);
        autoAim.init(hardwareMap, SHOOT_TAGS);


        telemetry.addData("Place robot", "against the back wall (far from audience), Red Up spot spun around the field center, intake facing the wall, outtake facing the hive");
        telemetry.update();


        waitForStart();


        drive.driveInches(-5, 0.6, this);


        shoot();


        //drive.driveInches(-2.5, 0.6, this);


        drive.strafeInches(50,0.6,this);






        intake.goForward();
        drive.driveInches(8, 0.35, this);
        drive.driveInches(-5,0.35,this);
        drive.driveInches(5,0.35,this);
        sleep(1500);
        intake.stop();




        drive.driveInches(-5,0.6,this);
        drive.strafeInches(-10, 0.6, this);

        drive.driveInches(-65, 0.75, this);
        drive.strafeInches(8.5, 0.6, this);


        /*drive.driveInches(8, 0.6, this);


        //second shot: only shoot if tag 38-41 is seen within TAG_TIMEOUT_SEC, otherwise skip to parking
        if (waitForTag()) {
            shoot();
        }


        drive.driveInches(-12,0.75,this);
        drive.strafeInches(-44,0.8,this);


        // face(-90, 0.6);
        // drive.driveInches(32, 0.6, this);
        // face(-180, 0.6);
        //drive.driveInches(90, 0.6, this);
        // face(-90, 0.6);
        //  drive.driveInches(6, 0.6, this);*/


        // drive.drive(0, 0, 0);
        autoAim.stop();
    }


    //looks for tags 38-41 for up to TAG_TIMEOUT_SEC; true if one was seen
    private boolean waitForTag() {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < TAG_TIMEOUT_SEC) {
            autoAim.update(drive.updateHeading(), drive.getX(), drive.getY());
            if (autoAim.hasTarget()) {
                telemetry.addData("Tag", "saw ID " + autoAim.getTagId() + " -> shooting");
                telemetry.update();
                return true;
            }
            telemetry.addData("Looking for tag 38-41", "%.1f s", timer.seconds());
            telemetry.update();
            idle();
        }
        telemetry.addData("Tag", "not found -> parking");
        telemetry.update();
        return false;
    }


    //turns to an angle from the starting direction: + = left, - = right
    private void face(double degrees, double power) {
        drive.pinpoint.update();
        drive.turnDegrees(AngleUnit.normalizeDegrees(degrees - drive.getHeadingDegrees()), power, this);
    }


    //turns toward the center of the CELL (the 2 center tags of SHOOT_TAGS) while the wheel spins up, shoots,
    //then turns back to the angle it had before so the rest of the path is unchanged
    private void shoot() {
        Shooter.shoot(this, drive, autoAim, outtake, intake, pollenServo);
    }
}
