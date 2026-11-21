package org.firstinspires.ftc.teamcode.Robot;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.List;

//Turns the robot toward an alliance AprilTag using the Limelight.
//Call update() once per loop, then read hasTarget() / getTurnPower() / isAimed().
//Never crashes: a missing/unplugged Limelight or a bad frame just means "no target" (turn power 0).
public class AutoAim {

    //---- tune these ----
    public static double KP = 0.015;          //turn power per degree off center
    public static double MIN_POWER = 0.12;    //enough to actually turn the robot near center
    public static double MAX_POWER = 0.4;
    public static double TOLERANCE_DEG = 1.5; //"locked" when within this many degrees
    public static long MAX_STALENESS_MS = 250; //ignore frames older than this
    public static int PIPELINE = 0;           //Limelight pipeline set to AprilTag, family 36h11

    private Limelight3A limelight = null;
    private int[] targetTags = new int[0];

    //latest reading, refreshed by update()
    private double tx = Double.NaN;  //degrees, + = tag is right of center
    private int tagId = -1;

    //targetTags: which tag IDs to aim at (empty = any tag)
    public void init(HardwareMap hardwareMap, int... targetTags) {
        setTargetTags(targetTags);
        limelight = hardwareMap.tryGet(Limelight3A.class, "limelight");
        if (limelight == null) {
            return;
        }
        try {
            limelight.setPollRateHz(100);
            limelight.pipelineSwitch(PIPELINE);
            limelight.start();
        } catch (RuntimeException e) {
            limelight = null;
        }
    }

    public void setTargetTags(int... targetTags) {
        this.targetTags = targetTags == null ? new int[0] : targetTags.clone();
    }

    //reads the newest Limelight frame and picks the target tag closest to center
    public void update() {
        tx = Double.NaN;
        tagId = -1;
        if (limelight == null) {
            return;
        }

        try {
            LLResult result = limelight.getLatestResult();
            if (result == null || !result.isValid() || result.getStaleness() > MAX_STALENESS_MS) {
                return;
            }
            List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
            if (tags == null) {
                return;
            }
            for (LLResultTypes.FiducialResult tag : tags) {
                double tagTx = tag.getTargetXDegrees();
                if (!isTargetTag(tag.getFiducialId()) || Double.isNaN(tagTx) || Double.isInfinite(tagTx)) {
                    continue;
                }
                if (Double.isNaN(tx) || Math.abs(tagTx) < Math.abs(tx)) {
                    tx = tagTx;
                    tagId = tag.getFiducialId();
                }
            }
        } catch (RuntimeException e) {
            tx = Double.NaN;
            tagId = -1;
        }
    }

    public boolean isConnected() {
        return limelight != null;
    }

    public boolean hasTarget() {
        return !Double.isNaN(tx);
    }

    //degrees off center (+ = tag is right), NaN if no target
    public double getTx() {
        return tx;
    }

    //-1 if no target
    public int getTagId() {
        return tagId;
    }

    public boolean isAimed() {
        return hasTarget() && Math.abs(tx) <= TOLERANCE_DEG;
    }

    //yaw for MecanumDrivetrain.drive() (+ = turn right); 0 if no target or already aimed
    public double getTurnPower() {
        if (!hasTarget() || isAimed()) {
            return 0;
        }
        double power = KP * tx + Math.copySign(MIN_POWER, tx);
        return Math.max(-MAX_POWER, Math.min(MAX_POWER, power));
    }

    public void stop() {
        if (limelight == null) {
            return;
        }
        try {
            limelight.stop();
        } catch (RuntimeException ignored) {
        }
    }

    private boolean isTargetTag(int id) {
        if (targetTags.length == 0) {
            return true;
        }
        for (int t : targetTags) {
            if (t == id) {
                return true;
            }
        }
        return false;
    }
}
