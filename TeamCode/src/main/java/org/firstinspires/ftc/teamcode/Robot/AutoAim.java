package org.firstinspires.ftc.teamcode.Robot;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.BufferedReader;
import java.io.InputStreamReader;
import java.io.OutputStream;
import java.lang.reflect.Field;
import java.net.HttpURLConnection;
import java.net.URL;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.Iterator;
import java.util.List;
import java.util.TreeSet;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

//Turns the robot toward the center of an alliance CELL using the Limelight.
//Only the CENTER two AprilTags of each CELL are used: 31/32, 35/36 (red), 39/40, 43/44 (blue).
//All the aiming math and tuning numbers are in AimTracker.java.
//
//Every loop:  autoAim.update(drive.updateHeading(), drive.getX(), drive.getY());
//then, while aiming: yaw = autoAim.getTurnPower();  and drive with heading hold OFF.
//Never crashes: a missing/unplugged Limelight or a bad frame just means "no target" (turn power 0).
//
//LIMELIGHT SETUP (web page at http://limelight.local:5801 with the robot on):
//- Pipeline PIPELINE below is an "AprilTag" (fiducial) pipeline, family 36h11.
//- Its ID filter is empty, or includes 31, 32, 35, 36, 39, 40, 43, 44. (init() checks this and turns
//  the filter off for the run if it blocks any of them, e.g. a filter left on that only lets blue tags in.)
//- Tag size 82.55 mm (only matters for the distance shown on telemetry and the side-offset settings).
//- The camera must face the same way the shooter shoots, and must be able to see UP to the tags on the
//  bottom of the CELLS (about 4-5 ft off the floor).
public class AutoAim {

    public static int PIPELINE = 0;              //Limelight pipeline set to AprilTag, family 36h11
    public static long MAX_STALENESS_MS = 250;   //ignore results older than this (Limelight unplugged/frozen)

    public static final int[] RED_TAGS = {31, 32, 35, 36};
    public static final int[] BLUE_TAGS = {39, 40, 43, 44};

    private Limelight3A limelight = null;
    private final AimTracker tracker = new AimTracker();

    private double lastFrameKey = Double.NaN;
    private String seenIds = "none";
    private String pipelineType = "";
    private int pipelineIndex = -1;
    private double latencyMs = 0;
    private boolean stale = false;
    private final List<Integer> lastIds = new ArrayList<>();   //every tag ID in the newest frame
    private String limelightNote = "";                          //result of the startup ID filter check

    //targetTags: which CELLS to aim at (any tag ID of the cell works; empty = every cell)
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
            return;
        }
        checkIdFilter();
    }

    public void setTargetTags(int... targetTags) {
        tracker.setTargetTags(targetTags);
    }

    public void setAlliance(boolean red) {
        tracker.setTargetTags(red ? RED_TAGS : BLUE_TAGS);
    }

    //without the IMU (autos that only check whether a tag is seen)
    public void update() {
        update(0);
    }

    //headingDeg: Pinpoint heading in degrees, + = counterclockwise (MecanumDrivetrain.updateHeading())
    public void update(double headingDeg) {
        update(headingDeg, Double.NaN, Double.NaN);
    }

    //best: heading plus the Pinpoint position in inches (MecanumDrivetrain.getX()/getY() after
    //updateHeading()), so it stays on target while the robot strafes or drives
    public void update(double headingDeg, double xIn, double yIn) {
        double now = System.nanoTime() / 1e9;
        tracker.addPose(now, headingDeg, xIn, yIn);
        if (limelight == null) {
            return;
        }
        try {
            LLResult result = limelight.getLatestResult();
            if (result == null) {
                return;
            }
            stale = result.getStaleness() > MAX_STALENESS_MS;
            if (stale) {
                return;
            }
            //only use each camera frame once
            double key = result.getTimestamp();
            if (key == 0) {
                key = result.getControlHubTimeStamp();
            }
            if (key == lastFrameKey) {
                return;
            }
            lastFrameKey = key;

            pipelineType = result.getPipelineType();
            pipelineIndex = result.getPipelineIndex();
            latencyMs = result.getStaleness() + result.getCaptureLatency() + result.getTargetingLatency();

            List<AimTracker.TagObs> tags = new ArrayList<>();
            StringBuilder ids = new StringBuilder();
            lastIds.clear();
            List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();
            if (fiducials != null) {
                for (LLResultTypes.FiducialResult f : fiducials) {
                    int id = f.getFiducialId();
                    lastIds.add(id);
                    if (ids.length() > 0) {
                        ids.append(' ');
                    }
                    ids.append(id);
                    if (!AimTracker.isCenterTag(id)) {
                        continue;   //only the center two tags of each CELL
                    }
                    tags.add(new AimTracker.TagObs(id, f.getTargetXDegrees(), f.getTargetYDegrees(),
                            f.getTargetArea(), corners(f), rangeMeters(f)));
                }
            }
            seenIds = ids.length() > 0 ? ids.toString() : "none";
            tracker.addFrame(now, now - latencyMs / 1000.0, tags);
        } catch (RuntimeException e) {
            //bad frame: treat as no tags
        }
    }

    //forget which CELL is locked (call while the aim button is NOT held, so the next press picks the
    //CELL closest to where the robot is pointing)
    public void releaseTarget() {
        tracker.releaseLock();
    }

    public boolean isConnected() {
        return limelight != null;
    }

    //true while there is a CELL to aim at (seen now, or in the last AimTracker.HOLD_SEC)
    public boolean hasTarget() {
        return tracker.hasTarget();
    }

    //degrees still to turn (+ = target is to the right), NaN if no target
    public double getTx() {
        return tracker.getErrorDeg();
    }

    //lowest center tag ID seen on the target CELL, -1 if no target
    public int getTagId() {
        return tracker.getTagId();
    }

    //on target and steady: safe to shoot
    public boolean isAimed() {
        return tracker.isAimed();
    }

    //yaw for MecanumDrivetrain.drive() (+ = turn right); 0 if no target or already aimed
    public double getTurnPower() {
        return tracker.getTurnPower();
    }

    public void addTelemetry(Telemetry telemetry) {
        if (limelight == null) {
            telemetry.addLine("!! AUTO AIM: Limelight NOT FOUND (robot config name must be \"limelight\") !!");
            return;
        }
        if (stale) {
            telemetry.addLine("!! AUTO AIM: no new Limelight frames - check the USB cable !!");
        }
        if (!pipelineType.isEmpty() && !pipelineType.contains("fiducial")) {
            telemetry.addLine("!! AUTO AIM: Limelight pipeline " + pipelineIndex + " is " + pipelineType
                    + ", it must be an AprilTag pipeline !!");
        }
        if (!limelightNote.isEmpty()) {
            telemetry.addLine("!! AUTO AIM: " + limelightNote + " !!");
        }
        telemetry.addData("Aim: alliance", allianceName());
        telemetry.addData("Aim: tags in view", seenIds);
        telemetry.addData("Aim: target", tracker.getTargetName());
        if (!tracker.hasTarget()) {
            telemetry.addData("Aim: why no target", whyNoTarget());
        }
        if (tracker.hasTarget()) {
            telemetry.addData("Aim: using", tracker.getMethodName());
            telemetry.addData("Aim: off by", "%.1f deg %s", Math.abs(tracker.getErrorDeg()),
                    tracker.getErrorDeg() > 0 ? "(target to the right)" : "(target to the left)");
            if (tracker.getRangeIn() > 0) {
                telemetry.addData("Aim: distance", "%.0f in", tracker.getRangeIn());
            }
        }
        telemetry.addData("Aim: LOCKED", tracker.isAimed() ? "YES - shoot" : "no");
        telemetry.addData("Aim: camera delay", "%.0f ms", latencyMs);
        if (tracker.isImageUpsideDown()) {
            telemetry.addLine("Aim: Limelight image is upside down (detected and handled)");
        }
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

    //"RED (31/32, 35/36)" etc.
    private String allianceName() {
        boolean red = tracker.isCellActive(0) || tracker.isCellActive(1);
        boolean blue = tracker.isCellActive(2) || tracker.isCellActive(3);
        StringBuilder cells = new StringBuilder();
        for (int c = 0; c < 4; c++) {
            if (tracker.isCellActive(c)) {
                int left = 31 + 4 * c;
                cells.append(cells.length() > 0 ? ", " : "").append(left).append('/').append(left + 1);
            }
        }
        String name = red && blue ? "ANY" : red ? "RED" : "BLUE";
        return name + " (aims at tags " + cells + ")";
    }

    //plain-words reason when there is nothing to aim at, from the tag IDs in the newest frame
    private String whyNoTarget() {
        if (stale) {
            return "no new Limelight frames";
        }
        if (lastIds.isEmpty()) {
            return "no AprilTags in view (point the Limelight at the bottom of your CELL)";
        }
        StringBuilder otherAlliance = new StringBuilder();
        StringBuilder ownOuter = new StringBuilder();
        for (int id : lastIds) {
            int cell = AimTracker.cellOf(id);
            if (cell < 0) {
                continue;
            }
            if (!tracker.isCellActive(cell) && AimTracker.isCenterTag(id)) {
                otherAlliance.append(id).append(' ');
            } else if (tracker.isCellActive(cell) && !AimTracker.isCenterTag(id)) {
                ownOuter.append(id).append(' ');
            }
        }
        if (otherAlliance.length() > 0) {
            return "only the OTHER alliance's CELL is in view (" + otherAlliance.toString().trim()
                    + "). Wrong alliance? In INIT press X = blue, B = red";
        }
        if (ownOuter.length() > 0) {
            return "sees your CELL's outer tags (" + ownOuter.toString().trim()
                    + ") but not the 2 center ones: check the Limelight ID filter or what blocks them";
        }
        return "no CELL tags in view";
    }

    //If the Limelight pipeline has an AprilTag ID filter that leaves out any CELL center tag (e.g. a
    //filter that only lets the blue tags in), turn the filter off for this run (not saved on the
    //Limelight) and say so on telemetry. This code ignores every tag except the center ones anyway.
    private void checkIdFilter() {
        try {
            String base = limelightBaseUrl();
            JSONObject pipeline = httpGetJson(base + "/pipeline-atindex?index=" + PIPELINE);
            if (pipeline == null) {
                return;
            }
            Iterator<String> keys = pipeline.keys();
            while (keys.hasNext()) {
                String key = keys.next();
                String k = key.toLowerCase();
                if (!(k.contains("idfilter") || k.contains("id_filter"))) {
                    continue;
                }
                Object value = pipeline.opt(key);
                String text = value == null ? "" : value.toString();
                TreeSet<Integer> allowed = parseIds(text);
                if (allowed.isEmpty()) {
                    continue;   //no filter
                }
                List<Integer> blocked = new ArrayList<>();
                for (int id : new int[]{31, 32, 35, 36, 39, 40, 43, 44}) {
                    if (!allowed.contains(id)) {
                        blocked.add(id);
                    }
                }
                if (blocked.isEmpty()) {
                    continue;
                }
                JSONObject change = new JSONObject();
                change.put(key, value instanceof JSONArray ? new JSONArray() : "");
                boolean ok = httpPost(base + "/update-pipeline", change.toString());
                limelightNote = "Limelight pipeline " + PIPELINE + " ID filter \"" + text + "\" blocks tags " + blocked
                        + (ok ? ". Turned it off for this run - also clear it on the Limelight web page"
                              : ". Clear the ID filter on the Limelight web page");
            }
        } catch (Exception e) {
            //could not check: fine, telemetry still shows which tags are in view
        }
    }

    private String limelightBaseUrl() {
        try {
            Field f = Limelight3A.class.getDeclaredField("baseUrl");
            f.setAccessible(true);
            Object v = f.get(limelight);
            if (v instanceof String) {
                return (String) v;
            }
        } catch (Exception ignored) {
        }
        return "http://172.29.0.1:5807";   //Limelight 3A default over USB
    }

    //IDs in a filter string like "39,40,43,44", "38-45" or "[31, 32]"
    static TreeSet<Integer> parseIds(String text) {
        TreeSet<Integer> ids = new TreeSet<>();
        Matcher m = Pattern.compile("(\\d+)\\s*-\\s*(\\d+)|(\\d+)").matcher(text);
        while (m.find()) {
            if (m.group(3) != null) {
                ids.add(Integer.parseInt(m.group(3)));
            } else {
                int a = Integer.parseInt(m.group(1)), b = Integer.parseInt(m.group(2));
                for (int i = Math.min(a, b); i <= Math.max(a, b) && i - Math.min(a, b) < 1000; i++) {
                    ids.add(i);
                }
            }
        }
        return ids;
    }

    private static JSONObject httpGetJson(String url) {
        HttpURLConnection c = null;
        try {
            c = (HttpURLConnection) new URL(url).openConnection();
            c.setRequestMethod("GET");
            c.setConnectTimeout(500);
            c.setReadTimeout(1000);
            if (c.getResponseCode() != HttpURLConnection.HTTP_OK) {
                return null;
            }
            StringBuilder sb = new StringBuilder();
            try (BufferedReader r = new BufferedReader(new InputStreamReader(c.getInputStream(), StandardCharsets.UTF_8))) {
                String line;
                while ((line = r.readLine()) != null) {
                    sb.append(line);
                }
            }
            return new JSONObject(sb.toString());
        } catch (Exception e) {
            return null;
        } finally {
            if (c != null) {
                c.disconnect();
            }
        }
    }

    private static boolean httpPost(String url, String body) {
        HttpURLConnection c = null;
        try {
            c = (HttpURLConnection) new URL(url).openConnection();
            c.setRequestMethod("POST");
            c.setDoOutput(true);
            c.setRequestProperty("Content-Type", "application/json");
            c.setConnectTimeout(500);
            c.setReadTimeout(2000);
            try (OutputStream os = c.getOutputStream()) {
                os.write(body.getBytes(StandardCharsets.UTF_8));
            }
            return c.getResponseCode() == HttpURLConnection.HTTP_OK;
        } catch (Exception e) {
            return false;
        } finally {
            if (c != null) {
                c.disconnect();
            }
        }
    }

    private static double[] corners(LLResultTypes.FiducialResult f) {
        List<List<Double>> pts = f.getTargetCorners();
        if (pts == null || pts.size() != 4) {
            return null;
        }
        double[] c = new double[8];
        for (int i = 0; i < 4; i++) {
            List<Double> p = pts.get(i);
            if (p == null || p.size() < 2 || p.get(0) == null || p.get(1) == null) {
                return null;
            }
            c[2 * i] = p.get(0);
            c[2 * i + 1] = p.get(1);
        }
        return c;
    }

    private static double rangeMeters(LLResultTypes.FiducialResult f) {
        Pose3D pose = f.getTargetPoseCameraSpace();
        if (pose == null || pose.getPosition() == null) {
            return 0;
        }
        Position p = pose.getPosition().toUnit(DistanceUnit.METER);
        double range = Math.sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
        return (Double.isNaN(range) || range > 10) ? 0 : range;
    }
}
