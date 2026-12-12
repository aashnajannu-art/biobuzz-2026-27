package org.firstinspires.ftc.teamcode.Robot;

import java.util.List;

//The math behind AutoAim. It uses no FTC SDK classes on purpose, so it can be tested on a laptop.
//AutoAim reads the Limelight and passes each frame in here as plain numbers.
//
//HOW IT AIMS
//1. Each CELL has a row of 4 AprilTags stuck on its bottom face (game manual 9.9, Figure 9-15).
//   Only the CENTER two of each row are used: 31/32, 35/36, 39/40, 43/44. They are 5.5 in. apart and
//   the point halfway between them is the center of the cluster, right under the middle of the CELL.
//2. Both center tags seen: aim at the exact point halfway between them.
//   Only one seen (the other one blocked, e.g. by the HIVE post that hangs between them): the halfway
//   point is 2.75 in. from that tag along the row, so it is worked out from the tag's corners, or from
//   the last frame that showed both tags.
//3. A Limelight frame is 30-80 ms old by the time the code gets it. The old code steered straight from
//   that delayed angle, so it kept overshooting and wobbling. Now the camera angle is turned into a
//   target HEADING using the Pinpoint IMU heading from the moment the picture was taken. The robot then
//   turns to that heading using the IMU, which is read every loop with no delay.
//   With the Pinpoint X/Y as well, the CELL center is pinned to a spot on the field and the heading toward
//   that spot is worked out again every loop, which keeps it on target while the robot strafes or drives.
//   The distance comes from the Limelight 3D pose, or (if that is off) from how far apart the two center
//   tags look, since they are exactly 5.5 in. apart.
//4. If the tags drop out for a moment (motion blur, a robot in the way) it keeps aiming at the last seen
//   spot for HOLD_SEC.
//5. If the Limelight is mounted upside down (and not flipped in its web settings), it figures that out
//   by itself from how the tags move when the robot turns.
public class AimTracker {

    //================= TUNING =================
    //turning: these are yaw powers for MecanumDrivetrain.drive()
    public static double KP = 0.018;              //turn power per degree off target
    public static double KD = 0.0012;             //turn power per degree/second of spin (stops overshoot)
    public static double KS = 0.08;               //minimum push so small corrections actually move the robot
    public static double KV = 0.0022;             //turn power per degree/second the robot must turn to stay on target while moving
    public static double MAX_TURN_POWER = 0.6;  //keep under 0.63: drive() jumps to full power above 0.7 after its x1.1
    public static double STOP_DEG = 0.5;          //stops turning once this close
    public static double RESUME_DEG = 1.0;        //starts turning again if it ends up this far off
    public static double LOCKED_DEG = 1.5;        //"LOCKED" (safe to shoot) when this close...
    public static double LOCKED_MAX_SPIN_DEG_PER_SEC = 30; //...and turning slower than this
    public static double HOLD_SEC = 0.75;         //keeps aiming at the last seen spot this long after the tags disappear
    public static double SMOOTHING = 0.5;         //0-1: how much each new frame moves the aim point (1 = no smoothing)
    public static double MAX_LATENCY_SEC = 0.3;   //ignores frames older than this
    public static double MEMORY_SEC = 3.0;        //how long a "both tags" frame is used to fix up later "one tag" frames
    public static boolean USE_ODOMETRY = true;    //use Pinpoint X/Y to stay on target while moving (needs Limelight 3D)

    //camera mounting
    //Pitch only changes how fast it turns, never where it ends up, so it can stay 0 if unknown.
    public static double CAMERA_PITCH_DEG = 0;    //how far the Limelight is tilted UP from level
    public static boolean CAMERA_UPSIDE_DOWN = false;   //first guess only; checked automatically below
    public static boolean AUTO_DETECT_UPSIDE_DOWN = true;
    //Balls land LEFT of the CELL center -> make this positive (aims more to the right). Right -> negative.
    public static double AIM_TRIM_DEG = 0;
    //Only needed if the Limelight or the shooter is off to one side of the robot (inches from the robot's
    //center, right = +, toward the shooting side = +). Uses the tag distance, so in the Limelight web
    //settings the AprilTag size must be 82.55 mm (3.25 in., manual 9.9).
    public static double CAMERA_RIGHT_IN = 0;
    public static double CAMERA_FORWARD_IN = 0;
    public static double SHOOTER_RIGHT_IN = 0;

    //================= FIELD (game manual 9.9) =================
    public static final double TAG_SIZE_IN = 3.25;
    public static final double CENTER_TAG_TO_MIDDLE_IN = 2.75;   //each center tag's center to the cluster center
    private static final double MIDDLE_IN_TAG_WIDTHS = CENTER_TAG_TO_MIDDLE_IN / TAG_SIZE_IN;
    private static final int FIRST_ID = 30;                       //cells use IDs 30-33, 34-37, 38-41, 42-45
    public static final String[] CELL_NAMES = {
            "RED far CELL (31/32)",
            "RED audience CELL (35/36)",
            "BLUE audience CELL (39/40)",
            "BLUE far CELL (43/44)"};

    public static final int BOTH_TAGS = 0, ONE_TAG_CORNERS = 1, ONE_TAG_MEMORY = 2, ONE_TAG_ONLY = 3;
    private static final String[] METHOD_NAMES = {
            "both center tags (exact)",
            "one center tag + corners",
            "one center tag + last frame",
            "one center tag only (up to 2.75 in. off)"};

    //cell index (0-3) for any tag on a CELL, -1 for anything else
    public static int cellOf(int id) {
        return (id >= FIRST_ID && id < FIRST_ID + 16) ? (id - FIRST_ID) / 4 : -1;
    }

    //true for the center two tags of a cell (31, 32, 35, 36, 39, 40, 43, 44)
    public static boolean isCenterTag(int id) {
        int pos = (id - FIRST_ID) % 4;
        return cellOf(id) >= 0 && (pos == 1 || pos == 2);
    }

    //one AprilTag in one Limelight frame
    public static class TagObs {
        public final int id;
        public final double txDeg;      //+ = right of the crosshair
        public final double tyDeg;      //+ = above the crosshair
        public final double area;       //% of the image, 0 if unknown
        public final double[] corners;  //x0,y0,x1,y1,x2,y2,x3,y3 in pixels, or null
        public final double rangeM;     //camera to tag, meters, 0 if unknown

        public TagObs(int id, double txDeg, double tyDeg, double area, double[] corners, double rangeM) {
            this.id = id;
            this.txDeg = txDeg;
            this.tyDeg = tyDeg;
            this.area = area;
            this.corners = (corners != null && corners.length == 8) ? corners : null;
            this.rangeM = rangeM;
        }
    }

    //where one cell's center is in the image, in tangent units (tan(tx), tan(ty))
    private static class Estimate {
        double u, v, rangeM;
        int method;
        int lowestId;
    }

    //---- learned facts about this Limelight; static so they carry over between OpModes ----
    private static final int[] cornerVotes = new int[4];   //which corner edge points from tag 31 toward tag 32
    private static double fxLearned = 0;                   //focal length in pixels
    private static int xSignVotes = 0, ySignVotes = 0;     //how pixel x/y relate to tx/ty
    private static int invertScore = 0;                    //+ = image looks upside down
    private static Boolean detectedInverted = null;

    //---- state ----
    private final boolean[] activeCells = {true, true, true, true};

    private static final int HIST = 256;
    private final double[] histT = new double[HIST];
    private final double[] histH = new double[HIST];       //unwrapped heading (no jump at +-180)
    private final double[] histX = new double[HIST];       //odometry inches (NaN if not given)
    private final double[] histY = new double[HIST];
    private int histCount = 0, histHead = -1;
    private double lastRawHeading = Double.NaN, unwrapped = 0;
    private double now = 0;

    private boolean haveTarget = false;
    private double targetHeading = 0;     //unwrapped, degrees, + = counterclockwise
    private boolean targetIsPoint = false; //true: aim at the field spot (targetX, targetY) instead of a fixed heading
    private double targetX = 0, targetY = 0;
    private int targetCell = -1;
    private int lockedCell = -1;
    private double lastSeenTime = -1e9;
    private int lastMethod = -1;
    private int lastTagId = -1;
    private double lastBearingDeg = Double.NaN;
    private double lastRangeIn = 0;
    private boolean settled = false;
    private double offSince = -1;          //when the error first went past STOP_DEG after settling

    //remembered offsets from each center tag to the cluster center (from the last "both tags" frame)
    private final double[][] memLeft = new double[4][3];   //du, dv, sqrt(area)
    private final double[][] memRight = new double[4][3];
    private final double[] memTime = {-1e9, -1e9, -1e9, -1e9};
    private final double[][] memRange = new double[4][2];  //meters, sqrt(area) of the tags then

    //previous frame, for the upside-down check
    private int prevCell = -1, prevMethod = -1;
    private double prevCaptureTime = -1e9, prevHeadingAtCapture = 0, prevRawTx = 0;

    //which cells to aim at: pass any tag IDs of those cells (e.g. 31, 32). Empty = every cell.
    public void setTargetTags(int... ids) {
        boolean any = false;
        boolean[] cells = new boolean[4];
        if (ids != null) {
            for (int id : ids) {
                int c = cellOf(id);
                if (c >= 0) {
                    cells[c] = true;
                    any = true;
                }
            }
        }
        for (int c = 0; c < 4; c++) {
            activeCells[c] = !any || cells[c];
        }
        if (targetCell >= 0 && !activeCells[targetCell]) {
            haveTarget = false;
            targetCell = -1;
            lockedCell = -1;
        }
    }

    public boolean isCellActive(int cell) {
        return cell >= 0 && cell < 4 && activeCells[cell];
    }

    //call every loop with the IMU heading (degrees, + = counterclockwise) and the time in seconds
    public void addHeading(double timeSec, double headingDeg) {
        addPose(timeSec, headingDeg, Double.NaN, Double.NaN);
    }

    //same, plus the odometry position in inches (Pinpoint X/Y, same frame as the heading)
    public void addPose(double timeSec, double headingDeg, double xIn, double yIn) {
        now = timeSec;
        if (Double.isNaN(headingDeg) || Double.isInfinite(headingDeg)) {
            return;
        }
        if (Double.isNaN(lastRawHeading)) {
            unwrapped = headingDeg;
        } else {
            unwrapped += normalize(headingDeg - lastRawHeading);
        }
        lastRawHeading = headingDeg;
        histHead = (histHead + 1) % HIST;
        histT[histHead] = timeSec;
        histH[histHead] = unwrapped;
        histX[histHead] = xIn;
        histY[histHead] = yIn;
        if (histCount < HIST) {
            histCount++;
        }
    }

    //call once for each NEW Limelight frame. captureTimeSec = when the picture was taken (same clock).
    public void addFrame(double nowSec, double captureTimeSec, List<TagObs> tags) {
        now = nowSec;
        if (lockedCell >= 0 && nowSec - lastSeenTime > HOLD_SEC) {
            lockedCell = -1;
        }
        if (tags == null || nowSec - captureTimeSec > MAX_LATENCY_SEC) {
            return;
        }

        //sort the center tags by cell
        TagObs[] left = new TagObs[4];
        TagObs[] right = new TagObs[4];
        for (TagObs o : tags) {
            if (o == null || !finite(o.txDeg) || !finite(o.tyDeg) || !isCenterTag(o.id)) {
                continue;
            }
            int c = cellOf(o.id);
            if (!activeCells[c]) {
                continue;
            }
            if ((o.id - FIRST_ID) % 4 == 1) {
                left[c] = o;
            } else {
                right[c] = o;
            }
        }

        Estimate[] est = new Estimate[4];
        for (int c = 0; c < 4; c++) {
            if (left[c] != null || right[c] != null) {
                est[c] = estimate(c, left[c], right[c], nowSec);
            }
        }

        //pick the cell: stay on the locked one; otherwise the one closest to where the robot points
        int chosen = -1;
        if (lockedCell >= 0) {
            chosen = est[lockedCell] != null ? lockedCell : -1;
        } else {
            double best = Double.MAX_VALUE;
            for (int c = 0; c < 4; c++) {
                if (est[c] != null && Math.abs(est[c].u) < best) {
                    best = Math.abs(est[c].u);
                    chosen = c;
                }
            }
        }
        if (chosen < 0) {
            return;   //nothing new: keep holding the last target (until HOLD_SEC)
        }
        Estimate e = est[chosen];
        double headingAtCapture = headingAt(captureTimeSec);

        checkUpsideDown(chosen, e, captureTimeSec, headingAtCapture);

        //turn the image position into where the robot should point
        double bearing = bearingDeg(e.u, e.v, e.rangeM);
        boolean fresh = !haveTarget || chosen != targetCell;
        double[] rel = USE_ODOMETRY ? targetFromRobot(e.u, e.v, e.rangeM) : null;
        double[] pose = rel != null ? poseAt(captureTimeSec) : null;
        if (rel != null && pose != null) {
            //pin the CELL center to a spot on the field (robot position + heading when the picture was taken)
            double h = Math.toRadians(headingAtCapture);
            double x = pose[0] + rel[1] * Math.cos(h) + rel[0] * Math.sin(h);
            double y = pose[1] + rel[1] * Math.sin(h) - rel[0] * Math.cos(h);
            if (fresh || !targetIsPoint || Math.hypot(x - targetX, y - targetY) > 6.0) {
                targetX = x;
                targetY = y;
            } else {
                targetX += SMOOTHING * (x - targetX);
                targetY += SMOOTHING * (y - targetY);
            }
            targetIsPoint = true;
        } else {
            //no odometry: aim at a fixed heading
            double newTarget = headingAtCapture - bearing;   //target to the right (+ bearing) = smaller heading
            double jump = normalize(newTarget - targetHeading);
            if (fresh || targetIsPoint || Math.abs(jump) > 4.0) {
                targetHeading = newTarget;
            } else {
                targetHeading += SMOOTHING * jump;
            }
            targetIsPoint = false;
        }
        haveTarget = true;
        targetCell = chosen;
        lockedCell = chosen;
        lastSeenTime = nowSec;
        lastMethod = e.method;
        lastTagId = e.lowestId;
        lastBearingDeg = bearing;
        lastRangeIn = horizontalRangeIn(e.u, e.v, e.rangeM);
    }

    //forget which cell is locked, so the next frame picks the cell closest to where the robot points
    public void releaseLock() {
        lockedCell = -1;
        settled = false;
    }

    public boolean hasTarget() {
        return haveTarget && now - lastSeenTime <= HOLD_SEC;
    }

    //true only if a center tag was seen in the last 0.25 s (not just holding the last spot)
    public boolean isTargetVisible() {
        return haveTarget && now - lastSeenTime <= 0.25;
    }

    //degrees left to turn: + = target is to the right. NaN if no target.
    public double getErrorDeg() {
        if (!hasTarget()) {
            return Double.NaN;
        }
        return -normalize(desiredHeading() - currentHeading());
    }

    public boolean isAimed() {
        return isTargetVisible()
                && Math.abs(getErrorDeg()) <= LOCKED_DEG
                && Math.abs(headingRate()) <= LOCKED_MAX_SPIN_DEG_PER_SEC;
    }

    //yaw power for MecanumDrivetrain.drive() (+ = turn right). 0 if no target or already on target.
    public double getTurnPower() {
        if (!hasTarget()) {
            settled = false;
            return 0;
        }
        double error = normalize(desiredHeading() - currentHeading());   //+ = needs to turn left
        double abs = Math.abs(error);
        double targetRate = desiredHeadingRate();   //how fast the aim direction moves as the robot drives
        boolean tracking = Math.abs(targetRate) > 3;
        if (settled && !tracking) {
            //stay still unless clearly off: past RESUME_DEG, or past STOP_DEG for a quarter second
            if (abs <= STOP_DEG) {
                offSince = -1;
                return 0;
            }
            if (offSince < 0) {
                offSince = now;
            }
            if (abs <= RESUME_DEG && now - offSince < 0.25) {
                return 0;
            }
        }
        if (abs <= STOP_DEG && !tracking) {
            settled = true;
            offSince = -1;
            return 0;
        }
        settled = false;
        double left = KP * error + KD * (targetRate - headingRate()) + KV * targetRate;
        if (abs > STOP_DEG) {
            left += Math.signum(error) * KS;
        }
        left = Math.max(-MAX_TURN_POWER, Math.min(MAX_TURN_POWER, left));
        return -left;
    }

    //---- telemetry ----
    public String getTargetName() {
        return hasTarget() ? CELL_NAMES[targetCell] : "none";
    }

    public String getMethodName() {
        if (!hasTarget()) {
            return "-";
        }
        return isTargetVisible() ? METHOD_NAMES[lastMethod] : "tags lost, holding last aim";
    }

    public int getTagId() {
        return hasTarget() ? lastTagId : -1;
    }

    //camera angle to the target from the last frame (+ = right), NaN if none
    public double getLastBearingDeg() {
        return hasTarget() ? lastBearingDeg : Double.NaN;
    }

    //flat distance to the target in inches (Limelight 3D, or from the tag spacing), 0 if unknown
    public double getRangeIn() {
        return hasTarget() ? lastRangeIn : 0;
    }

    public boolean isImageUpsideDown() {
        return isInverted();
    }

    public boolean isSingleTagCornersLearned() {
        return cornerConventionConfirmed();
    }

    //================= internals =================

    private Estimate estimate(int cell, TagObs l, TagObs r, double nowSec) {
        Estimate e = new Estimate();
        if (l != null && r != null) {
            double ul = Math.tan(Math.toRadians(l.txDeg)), vl = Math.tan(Math.toRadians(l.tyDeg));
            double ur = Math.tan(Math.toRadians(r.txDeg)), vr = Math.tan(Math.toRadians(r.tyDeg));
            e.u = (ul + ur) / 2;
            e.v = (vl + vr) / 2;
            e.rangeM = (l.rangeM > 0 && r.rangeM > 0) ? (l.rangeM + r.rangeM) / 2 : Math.max(l.rangeM, r.rangeM);
            if (e.rangeM <= 0) {
                //no 3D from the Limelight: the two tags are 5.5 in. apart, so their angle apart gives the distance
                double dot = ul * ur + vl * vr + 1;
                double cos = dot / Math.sqrt((ul * ul + vl * vl + 1) * (ur * ur + vr * vr + 1));
                double angle = Math.acos(Math.max(-1, Math.min(1, cos)));
                if (angle > 1e-3) {
                    e.rangeM = CENTER_TAG_TO_MIDDLE_IN * 0.0254 / Math.tan(angle / 2);
                }
            }
            e.method = BOTH_TAGS;
            e.lowestId = l.id;
            learnFromPair(cell, l, r, ul, vl, ur, vr, e.u, e.v, nowSec);
            memRange[cell][0] = e.rangeM;
            memRange[cell][1] = (l.area > 0 && r.area > 0) ? Math.sqrt((l.area + r.area) / 2) : 0;
            return e;
        }

        TagObs t = l != null ? l : r;
        double side = l != null ? 1 : -1;   //the cluster center is toward + tag x from 31, toward - from 32
        double ut = Math.tan(Math.toRadians(t.txDeg)), vt = Math.tan(Math.toRadians(t.tyDeg));
        e.rangeM = t.rangeM;
        e.lowestId = t.id;
        if (e.rangeM <= 0 && nowSec - memTime[cell] <= MEMORY_SEC && memRange[cell][0] > 0) {
            //no 3D: scale the distance from the last "both tags" frame by how big the tag looks now
            e.rangeM = memRange[cell][0];
            if (memRange[cell][1] > 0 && t.area > 0) {
                e.rangeM *= memRange[cell][1] / Math.sqrt(t.area);
            }
        }
        double[] mem = l != null ? memLeft[cell] : memRight[cell];

        if (t.corners != null && cornerConventionConfirmed() && fxLearned > 0) {
            double[] axis = axisCandidate(t.corners, bestCornerConvention());
            double sx = xSignVotes >= 0 ? 1 : -1;
            double sy = ySignVotes > 0 ? 1 : -1;
            e.u = ut + sx * side * MIDDLE_IN_TAG_WIDTHS * axis[0] / fxLearned;
            e.v = vt + sy * side * MIDDLE_IN_TAG_WIDTHS * axis[1] / fxLearned;
            e.method = ONE_TAG_CORNERS;
        } else if (nowSec - memTime[cell] <= MEMORY_SEC) {
            double scale = (mem[2] > 0 && t.area > 0) ? Math.sqrt(t.area) / mem[2] : 1;
            e.u = ut + mem[0] * scale;
            e.v = vt + mem[1] * scale;
            e.method = ONE_TAG_MEMORY;
        } else {
            e.u = ut;
            e.v = vt;
            e.method = ONE_TAG_ONLY;
        }
        return e;
    }

    //a frame with both center tags: remember the offsets and learn how this camera reports corners
    private void learnFromPair(int cell, TagObs l, TagObs r, double ul, double vl, double ur, double vr,
                               double u, double v, double nowSec) {
        memLeft[cell][0] = u - ul;
        memLeft[cell][1] = v - vl;
        memLeft[cell][2] = l.area > 0 ? Math.sqrt(l.area) : 0;
        memRight[cell][0] = u - ur;
        memRight[cell][1] = v - vr;
        memRight[cell][2] = r.area > 0 ? Math.sqrt(r.area) : 0;
        memTime[cell] = nowSec;

        if (l.corners == null || r.corners == null) {
            return;
        }
        double dx = centroid(r.corners, 0) - centroid(l.corners, 0);
        double dy = centroid(r.corners, 1) - centroid(l.corners, 1);
        double dPx = Math.hypot(dx, dy);
        double du = ur - ul, dv = vr - vl;
        double dUv = Math.hypot(du, dv);
        if (dPx < 8 || dUv < 1e-4) {
            return;
        }
        double fx = dPx / dUv;
        fxLearned = fxLearned <= 0 ? fx : fxLearned * 0.9 + fx * 0.1;
        if (Math.abs(dx) > 4 && Math.abs(du) > 1e-4) {
            xSignVotes = clampInt(xSignVotes + (dx * du > 0 ? 1 : -1), -20, 20);
        }
        if (Math.abs(dy) > 4 && Math.abs(dv) > 1e-4) {
            ySignVotes = clampInt(ySignVotes + (dy * dv > 0 ? 1 : -1), -20, 20);
        }
        //which corner edge of each tag points from tag 31 toward tag 32 (the tag's own +x)
        for (double[] c : new double[][]{l.corners, r.corners}) {
            int bestK = -1;
            double bestCos = 0.85;
            for (int k = 0; k < 4; k++) {
                double[] a = axisCandidate(c, k);
                double len = Math.hypot(a[0], a[1]);
                if (len < 2) {
                    continue;
                }
                double cos = (a[0] * dx + a[1] * dy) / (len * dPx);
                if (cos > bestCos) {
                    bestCos = cos;
                    bestK = k;
                }
            }
            if (bestK >= 0) {
                cornerVotes[bestK]++;
                if (cornerVotes[bestK] > 500) {
                    for (int k = 0; k < 4; k++) {
                        cornerVotes[k] /= 2;
                    }
                }
            }
        }
    }

    //If the robot turns LEFT, a normal camera sees the tags slide RIGHT. If they slide left instead the
    //image is upside down: flip the sign. Needs a few frames in a row that agree before it changes.
    private void checkUpsideDown(int cell, Estimate e, double captureTime, double headingAtCapture) {
        double rawTx = Math.toDegrees(Math.atan(e.u));
        if (AUTO_DETECT_UPSIDE_DOWN && cell == prevCell) {
            double dt = captureTime - prevCaptureTime;
            double dh = headingAtCapture - prevHeadingAtCapture;
            double dtx = rawTx - prevRawTx;
            //a change of method (both tags -> one tag) can shift the estimate a little, so it needs a bigger turn
            boolean sameMethod = e.method == prevMethod;
            double minTurn = sameMethod ? 0.6 : 2.0;
            double minRatio = sameMethod ? 0.5 : 0.6;
            if (dt > 0 && dt <= 0.2 && Math.abs(dh) >= minTurn && Math.abs(dtx) >= minRatio * Math.abs(dh)) {
                boolean before = isInverted();
                if (detectedInverted == null) {
                    detectedInverted = CAMERA_UPSIDE_DOWN;
                }
                invertScore = clampInt(invertScore + (dtx * dh < 0 ? 1 : -1), -10, 10);
                if (invertScore >= 2) {
                    detectedInverted = true;
                } else if (invertScore <= -2) {
                    detectedInverted = false;
                }
                if (isInverted() != before) {
                    haveTarget = false;   //start the aim over with the corrected sign
                }
            }
        }
        prevCell = cell;
        prevMethod = e.method;
        prevCaptureTime = captureTime;
        prevHeadingAtCapture = headingAtCapture;
        prevRawTx = rawTx;
    }

    private boolean isInverted() {
        if (AUTO_DETECT_UPSIDE_DOWN && detectedInverted != null) {
            return detectedInverted;
        }
        return CAMERA_UPSIDE_DOWN;
    }

    //the heading (unwrapped degrees) that points the shooter at the target right now
    private double desiredHeading() {
        if (targetIsPoint) {
            double[] pose = poseAt(now);
            if (pose != null) {
                double h = headingTowardTarget(pose);
                return currentHeading() + normalize(h - currentHeading());
            }
        }
        return targetHeading;
    }

    //degrees per second the aim direction is moving because the robot is driving (0 without odometry)
    private double desiredHeadingRate() {
        if (!targetIsPoint || histCount < 2) {
            return 0;
        }
        int oldest = (histHead - histCount + 1 + HIST) % HIST;
        double t0 = Math.max(now - 0.05, histT[oldest]);
        double[] p1 = poseAt(now), p0 = poseAt(t0);
        if (p1 == null || p0 == null || now - t0 < 1e-3) {
            return 0;
        }
        return normalize(headingTowardTarget(p1) - headingTowardTarget(p0)) / (now - t0);
    }

    private double headingTowardTarget(double[] pose) {
        double dx = targetX - pose[0], dy = targetY - pose[1];
        double d = Math.hypot(dx, dy);
        double s = Math.max(-1, Math.min(1, SHOOTER_RIGHT_IN / Math.max(d, 1e-6)));
        return Math.toDegrees(Math.atan2(dy, dx) + Math.asin(s)) - AIM_TRIM_DEG;
    }

    //angle the robot has to turn (degrees, + = right) to point the shooter at image point (u, v)
    private double bearingDeg(double u, double v, double rangeM) {
        double bearing;
        double[] rel = targetFromRobot(u, v, rangeM);
        boolean offsets = CAMERA_RIGHT_IN != 0 || CAMERA_FORWARD_IN != 0 || SHOOTER_RIGHT_IN != 0;
        if (offsets && rel != null) {
            double d = Math.hypot(rel[0], rel[1]);
            double s = Math.max(-1, Math.min(1, SHOOTER_RIGHT_IN / Math.max(d, 1e-6)));
            bearing = Math.toDegrees(Math.atan2(rel[0], rel[1]) - Math.asin(s));
        } else {
            if (isInverted()) {
                u = -u;
                v = -v;
            }
            double p = Math.toRadians(CAMERA_PITCH_DEG);
            bearing = Math.toDegrees(Math.atan2(u, Math.cos(p) - v * Math.sin(p)));
        }
        return bearing + AIM_TRIM_DEG;
    }

    //target position from the robot's center in inches {right, forward}; null if no distance
    private double[] targetFromRobot(double u, double v, double rangeM) {
        if (rangeM <= 0) {
            return null;
        }
        if (isInverted()) {
            u = -u;
            v = -v;
        }
        double p = Math.toRadians(CAMERA_PITCH_DEG);
        double forward = Math.cos(p) - v * Math.sin(p);
        double scale = rangeM * 39.3701 / Math.sqrt(1 + u * u + v * v);
        return new double[]{u * scale + CAMERA_RIGHT_IN, forward * scale + CAMERA_FORWARD_IN};
    }

    private double horizontalRangeIn(double u, double v, double rangeM) {
        if (rangeM <= 0) {
            return 0;
        }
        if (isInverted()) {
            u = -u;
            v = -v;
        }
        double p = Math.toRadians(CAMERA_PITCH_DEG);
        double forward = Math.cos(p) - v * Math.sin(p);
        return rangeM * 39.3701 * Math.hypot(u, forward) / Math.sqrt(1 + u * u + v * v);
    }

    //the 4 possible directions of a tag's own +x axis in the image, from its corners
    private static double[] axisCandidate(double[] c, int k) {
        double ax = ((c[2] - c[0]) + (c[4] - c[6])) / 2;   //(p1 - p0) + (p2 - p3)
        double ay = ((c[3] - c[1]) + (c[5] - c[7])) / 2;
        double bx = ((c[4] - c[2]) + (c[6] - c[0])) / 2;   //(p2 - p1) + (p3 - p0)
        double by = ((c[5] - c[3]) + (c[7] - c[1])) / 2;
        switch (k) {
            case 0: return new double[]{ax, ay};
            case 1: return new double[]{-ax, -ay};
            case 2: return new double[]{bx, by};
            default: return new double[]{-bx, -by};
        }
    }

    private static int bestCornerConvention() {
        int best = 0;
        for (int k = 1; k < 4; k++) {
            if (cornerVotes[k] > cornerVotes[best]) {
                best = k;
            }
        }
        return best;
    }

    private static boolean cornerConventionConfirmed() {
        int total = 0;
        for (int v : cornerVotes) {
            total += v;
        }
        int best = cornerVotes[bestCornerConvention()];
        return best >= 3 && best >= 0.8 * total;
    }

    private static double centroid(double[] c, int axis) {
        return (c[axis] + c[2 + axis] + c[4 + axis] + c[6 + axis]) / 4;
    }

    private double currentHeading() {
        return histCount == 0 ? 0 : histH[histHead];
    }

    //odometry {x, y} at time t, or null if no odometry was given
    private double[] poseAt(double t) {
        if (histCount == 0 || Double.isNaN(histX[histHead])) {
            return null;
        }
        int newer = histHead;
        if (t < histT[histHead]) {
            for (int k = 1; k < histCount; k++) {
                int j = (histHead - k + HIST) % HIST;
                if (Double.isNaN(histX[j])) {
                    break;
                }
                if (histT[j] <= t) {
                    double span = histT[newer] - histT[j];
                    double f = span > 0 ? (t - histT[j]) / span : 0;
                    return new double[]{histX[j] + f * (histX[newer] - histX[j]), histY[j] + f * (histY[newer] - histY[j])};
                }
                newer = j;
            }
        }
        return new double[]{histX[newer], histY[newer]};
    }

    //unwrapped heading at time t, interpolated from the history
    private double headingAt(double t) {
        if (histCount == 0) {
            return 0;
        }
        double newerT = histT[histHead], newerH = histH[histHead];
        if (t >= newerT) {
            return newerH;
        }
        for (int k = 1; k < histCount; k++) {
            int j = (histHead - k + HIST) % HIST;
            if (histT[j] <= t) {
                double span = newerT - histT[j];
                double f = span > 0 ? (t - histT[j]) / span : 0;
                return histH[j] + f * (newerH - histH[j]);
            }
            newerT = histT[j];
            newerH = histH[j];
        }
        return newerH;   //older than the history: use the oldest sample
    }

    //degrees per second, + = counterclockwise, over the last ~50 ms
    private double headingRate() {
        if (histCount < 2) {
            return 0;
        }
        int oldest = (histHead - histCount + 1 + HIST) % HIST;
        double tNow = histT[histHead];
        double t0 = Math.max(tNow - 0.05, histT[oldest]);
        double dt = tNow - t0;
        if (dt < 1e-3) {
            return 0;
        }
        return (histH[histHead] - headingAt(t0)) / dt;
    }

    static double normalize(double deg) {
        deg %= 360;
        if (deg >= 180) {
            deg -= 360;
        } else if (deg < -180) {
            deg += 360;
        }
        return deg;
    }

    private static boolean finite(double d) {
        return !Double.isNaN(d) && !Double.isInfinite(d);
    }

    private static int clampInt(int v, int lo, int hi) {
        return Math.max(lo, Math.min(hi, v));
    }

    //for tests: forget everything learned about the camera
    static void resetLearned() {
        for (int k = 0; k < 4; k++) {
            cornerVotes[k] = 0;
        }
        fxLearned = 0;
        xSignVotes = 0;
        ySignVotes = 0;
        invertScore = 0;
        detectedInverted = null;
    }
}
