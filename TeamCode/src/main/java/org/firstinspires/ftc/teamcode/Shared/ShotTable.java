package org.firstinspires.ftc.teamcode.Shared;

import com.qualcomm.robotcore.util.ReadWriteFile;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.util.Locale;

/**
 * The flywheel speed for a distance to the hive. MAIN TURRET TELEOP only: the autos and MAIN
 * TELEOP keep shooting at the one set speed.
 *
 * The turret has no hood, so the flywheel speed is the only thing that makes a shot longer or
 * shorter. How fast a pollen has to leave to drop into the cell is plain projectile physics:
 * thrown at a fixed angle, the speed it needs grows with the distance d like
 *
 *     d / sqrt(d - c)        where c = RISE_INCHES / tan(LAUNCH_DEGREES)
 *
 * (it has to climb RISE_INCHES on the way, and gravity takes more off a longer flight). So
 * twice as far does NOT need twice the speed: more like 1.4 times.
 *
 * What physics can't know is how wheel speed turns into pollen speed (grip, squash, wear).
 * That comes from real shots: the drive team saves a few from the BACK menu ("Shot here"). At
 * each saved distance the speed is exactly the one saved; between and beyond them the physics
 * curve fills in. One saved shot is enough to start, and two or three (near, middle, far)
 * make it right everywhere.
 *
 * With nothing saved it gives NaN and the shooter uses the set speed, exactly as before.
 *
 * Why this is not the old shot table that made shots go weak: that one could be changed from
 * the gamepad in a match without anybody noticing, and its numbers were not on the screen.
 * This one only changes on the BACK menu's own line, a new shot replaces any older one that
 * disagrees with it, and the screen always says which speed is being used and why.
 */
public final class ShotTable {
    /**
     * How much higher the cell's opening is than the point where a pollen leaves the shooter,
     * inches. Measure it. It only bends the curve between saved shots, so a few inches out
     * hardly matters.
     */
    public static final double RISE_INCHES = 30;
    /** The angle the shooter throws at, degrees up from level. Measure it off the exit. */
    public static final double LAUNCH_DEGREES = 50;

    /** A shot saved this close to an older one replaces it: the same spot, tuned again. */
    public static final double SAME_SPOT_INCHES = 8;
    /**
     * Further than the closest-ever shot, a farther shot must not need LESS speed. When a new
     * shot says otherwise the older one is out of date (the wheels changed) and goes. One D-PAD
     * step of slack, so two shots tuned close together can't knock each other out.
     */
    private static final double DISAGREE_BY = 25;
    public static final int MAX_SHOTS = 12;
    /** Shots are only saved from a sensible distance; the camera can't measure past this anyway. */
    public static final double MIN_DISTANCE = 12;
    public static final double MAX_DISTANCE = 220;
    /** Right up against the hive the curve would shoot off to infinity, so it stops this close. */
    private static final double CLOSEST_GAP_INCHES = 10;

    private static final String FILE_NAME = "turret_shots_v1.txt";

    private final double[] distance = new double[MAX_SHOTS];
    private final double[] speed = new double[MAX_SHOTS];
    private int count;
    // What the last save knocked out, and where that save was. Only kept until the next save
    // (and not in the file): it is for undoing an overshoot while one spot is being tuned.
    private final double[] knockedOutDistance = new double[2 * MAX_SHOTS];
    private final double[] knockedOutSpeed = new double[2 * MAX_SHOTS];
    private int knockedOutCount;
    private double lastSaveInches = Double.NaN;

    public int size() {
        return count;
    }

    public boolean isEmpty() {
        return count == 0;
    }

    /** NaN with nothing saved. */
    public double closestShotInches() {
        return count == 0 ? Double.NaN : distance[0];
    }

    /**
     * The speed for a shot from this far (inches), between ShooterSettings.MIN_SPEED and full
     * power. NaN with no saved shots or no distance.
     */
    public double speedFor(double inches) {
        if (count == 0 || !Double.isFinite(inches)) return Double.NaN;
        // Past the ends: the end shot's speed, scaled by the physics curve.
        if (inches <= distance[0]) return clampSpeed(scaleAt(0) * physics(inches));
        if (inches >= distance[count - 1]) return clampSpeed(scaleAt(count - 1) * physics(inches));
        int i = 0;
        while (distance[i + 1] < inches) i++;
        // Between two shots: along the physics curve from one saved speed to the other. That
        // is exact even when the wheels need some speed just to grip (wheel speed = a x pollen
        // speed + b), which a plain scale is not. It only stays between the two speeds while
        // the curve goes one way between them, so not across its low point: with shots saved
        // at 30 and 100 inches it asked for the minimum speed at 55.
        double p0 = physics(distance[i]);
        double p1 = physics(distance[i + 1]);
        double low = lowestPointInches();
        boolean curveTurns = distance[i] < low && low < distance[i + 1];
        boolean agrees = (speed[i + 1] - speed[i]) * (p1 - p0) >= 0;
        double slowest = Math.min(speed[i], speed[i + 1]);
        double fastest = Math.max(speed[i], speed[i + 1]);
        if (agrees && !curveTurns && Math.abs(p1 - p0) >= 0.03 * p0) {
            double along = speed[i] + (speed[i + 1] - speed[i]) * (physics(inches) - p0) / (p1 - p0);
            return clampSpeed(Math.max(slowest, Math.min(fastest, along)));
        }
        // The two shots say the opposite of the curve (the closer one needed less, where the
        // curve says more), the curve turns between them, or it hardly changes. Then the curve
        // is no help here: a straight line between the two speeds.
        double t = (inches - distance[i]) / (distance[i + 1] - distance[i]);
        return clampSpeed(speed[i] + t * (speed[i + 1] - speed[i]));
    }

    private double scaleAt(int i) {
        return speed[i] / physics(distance[i]);
    }

    /** The physics part: how the needed speed grows with distance, in no particular units. */
    static double physics(double inches) {
        double c = RISE_INCHES / Math.tan(Math.toRadians(LAUNCH_DEGREES));
        double d = Math.max(inches, Math.max(1, c + CLOSEST_GAP_INCHES));
        return d / Math.sqrt(d - c);
    }

    /**
     * How far closer than the closest saved shot, or further than the furthest, this distance
     * is (0 between them). Between two shots the speed is pinned at both ends; out past them it
     * is the physics curve alone, which is only as good as RISE_INCHES and LAUNCH_DEGREES.
     */
    public double inchesOutsideSavedShots(double inches) {
        if (count == 0) return Double.POSITIVE_INFINITY;
        return Math.max(0, Math.max(distance[0] - inches, inches - distance[count - 1]));
    }

    /**
     * Saves a shot that went in: this far, this speed. Returns what happened, for the screen.
     * Older shots at the same spot, or that disagree with this one, are dropped.
     */
    public static boolean canSaveAt(double inches) {
        return Double.isFinite(inches) && inches >= MIN_DISTANCE && inches <= MAX_DISTANCE;
    }

    public String add(double inches, double ticksPerSecond) {
        if (!canSaveAt(inches)) {
            return String.format(Locale.US, "not saved: %.0f in is not a distance it can use", inches);
        }
        // Rounded the way the file keeps them, so reading the file back finds exactly these.
        inches = Math.round(inches * 10) / 10.0;
        double newSpeed = Math.round(clampSpeed(ticksPerSecond));

        // Everything to sort through: the saved shots, and if this is the same spot as the last
        // save (still being tuned), the shots that save knocked out. Holding the D-PAD a bit
        // too long and coming back then doesn't lose a good shot for ever.
        double[] d = new double[2 * MAX_SHOTS];
        double[] s = new double[2 * MAX_SHOTS];
        int n = 0;
        for (int i = 0; i < count; i++, n++) {
            d[n] = distance[i];
            s[n] = speed[i];
        }
        if (Math.abs(inches - lastSaveInches) < SAME_SPOT_INCHES) {
            for (int i = 0; i < knockedOutCount && n < d.length; i++, n++) {
                d[n] = knockedOutDistance[i];
                s[n] = knockedOutSpeed[i];
            }
        }
        knockedOutCount = 0;
        lastSaveInches = inches;

        double lowPoint = lowestPointInches();
        double[] keptD = new double[2 * MAX_SHOTS];
        double[] keptS = new double[2 * MAX_SHOTS];
        int kept = 0;
        for (int i = 0; i < n; i++) {
            if (Math.abs(d[i] - inches) < SAME_SPOT_INCHES) continue;
            // Only judged where physics says further = faster (past the curve's low point).
            boolean bothFar = d[i] >= lowPoint && inches >= lowPoint;
            boolean disagrees = bothFar && ((d[i] > inches && s[i] < newSpeed - DISAGREE_BY)
                    || (d[i] < inches && s[i] > newSpeed + DISAGREE_BY));
            if (disagrees && knockedOutCount < knockedOutDistance.length) {
                knockedOutDistance[knockedOutCount] = d[i];
                knockedOutSpeed[knockedOutCount] = s[i];
                knockedOutCount++;
            } else {
                keptD[kept] = d[i];
                keptS[kept] = s[i];
                kept++;
            }
        }
        // Full: the shots furthest from this one go (they say least about this spot).
        String forgot = "";
        while (kept >= MAX_SHOTS) {
            int far = 0;
            for (int i = 1; i < kept; i++) {
                if (Math.abs(keptD[i] - inches) > Math.abs(keptD[far] - inches)) far = i;
            }
            forgot += String.format(Locale.US, ", forgot the one at %.0f in (%d max)", keptD[far], MAX_SHOTS);
            keptD[far] = keptD[kept - 1];
            keptS[far] = keptS[kept - 1];
            kept--;
        }
        count = 0;
        for (int i = 0; i < kept; i++) insertSorted(keptD[i], keptS[i]);
        insertSorted(inches, newSpeed);

        String note = String.format(Locale.US, "shot saved: %.0f at %.0f in", newSpeed, inches);
        if (knockedOutCount > 0) {
            note += String.format(Locale.US, " (dropped %d older shot%s that disagreed: save here again to bring %s back)",
                    knockedOutCount, knockedOutCount == 1 ? "" : "s", knockedOutCount == 1 ? "it" : "them");
        }
        return note + forgot;
    }

    /** Where the physics curve is lowest (2c): closer than this, closer shots need MORE speed again. */
    private static double lowestPointInches() {
        double c = RISE_INCHES / Math.tan(Math.toRadians(LAUNCH_DEGREES));
        return Math.max(0, 2 * c);
    }

    public void clear() {
        count = 0;
        knockedOutCount = 0;
        lastSaveInches = Double.NaN;
    }

    private void insertSorted(double inches, double ticksPerSecond) {
        int at = count;
        while (at > 0 && distance[at - 1] > inches) {
            distance[at] = distance[at - 1];
            speed[at] = speed[at - 1];
            at--;
        }
        distance[at] = inches;
        speed[at] = ticksPerSecond;
        count++;
    }

    private static double clampSpeed(double ticksPerSecond) {
        if (!Double.isFinite(ticksPerSecond)) return Double.NaN;
        return Math.max(ShooterSettings.MIN_SPEED, Math.min(FlywheelControl.MAX_TICKS_PER_SECOND, ticksPerSecond));
    }

    /** For the INIT screen and the menu: "3 shots: 48 in 1450, 85 in 1700, 120 in 1950". */
    public String describe() {
        if (count == 0) return "no shots saved (set speed used)";
        StringBuilder text = new StringBuilder(String.format(Locale.US, "%d shot%s:", count, count == 1 ? "" : "s"));
        for (int i = 0; i < count; i++) {
            text.append(String.format(Locale.US, "%s %.0f in %.0f", i == 0 ? "" : ",", distance[i], speed[i]));
        }
        return text.toString();
    }

    /** One shot per line: "distance speed". */
    public String format() {
        StringBuilder text = new StringBuilder();
        for (int i = 0; i < count; i++) text.append(String.format(Locale.US, "%.1f %.0f\n", distance[i], speed[i]));
        return text.toString();
    }

    /** Reads what format() wrote. A damaged line is skipped, not the whole table. */
    public static ShotTable parse(String text) {
        ShotTable table = new ShotTable();
        if (text == null) return table;
        for (String line : text.split("\n")) {
            String[] parts = line.trim().split("\\s+");
            if (parts.length < 2) continue;
            try {
                double d = Double.parseDouble(parts[0]);
                double s = Double.parseDouble(parts[1]);
                if (!Double.isFinite(d) || !Double.isFinite(s) || d < MIN_DISTANCE || d > MAX_DISTANCE) continue;
                if (table.count == MAX_SHOTS) break;
                boolean taken = false;
                for (int i = 0; i < table.count; i++) taken |= Math.abs(table.distance[i] - d) < SAME_SPOT_INCHES;
                if (!taken) table.insertSorted(d, clampSpeed(s));
            } catch (NumberFormatException damaged) {
                // skip this line
            }
        }
        return table;
    }

    // Like ShooterSettings: reading or writing must never be able to stop an OpMode.
    public static ShotTable load() {
        try {
            File file = AppUtil.getInstance().getSettingsFile(FILE_NAME);
            if (!file.exists()) return new ShotTable();
            return parse(ReadWriteFile.readFile(file));
        } catch (Throwable problem) {
            return new ShotTable();
        }
    }

    public boolean save() {
        try {
            File file = AppUtil.getInstance().getSettingsFile(FILE_NAME);
            ReadWriteFile.writeFile(file, format());
            // Read it straight back: the only way to know the write really worked.
            ShotTable back = parse(ReadWriteFile.readFile(file));
            if (back.count != count) return false;
            for (int i = 0; i < count; i++) {
                if (Math.abs(back.distance[i] - distance[i]) > 0.1 || Math.abs(back.speed[i] - speed[i]) > 1) return false;
            }
            return true;
        } catch (Throwable problem) {
            return false;
        }
    }
}
