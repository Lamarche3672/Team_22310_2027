package org.firstinspires.ftc.teamcode.FinalTeleOp;

/** One Axon and its analog feedback. Positive angles and stick commands turn left. */
final class TurretMotion {
    // The last three measured reference points correspond to right 90, forward and left 90.
    // This is a single arc. Never wrap through a wire limit or the analog discontinuity.
    private static final double RIGHT_V = 0.404, ZERO_V = 1.222, LEFT_V = 2.029;
    static final double RIGHT = -85, LEFT = 85;
    static final double START_POSITION_US = 1260;
    static final double TOLERANCE = 2;
    private static final double MAX_CR = 0.24;
    private static final long SETTLE_NS = 220_000_000L;
    private final boolean continuous;
    private long started, previous, stillSince, progressSince, lockedSince;
    private double stillAt, progressAt, progressPulse, rate;
    private double neutralAt = Double.NaN, pulseAngle;
    private long idleSince;
    private int direction;
    private boolean seeking;
    private boolean initialized;
    boolean ready;
    String fault;
    double angle = Double.NaN, target = Double.NaN;
    double positionUs = START_POSITION_US, power;
    int outOfReach;

    TurretMotion(boolean continuous) {
        this.continuous = continuous;
    }

    void start(long now) {
        started = previous = now;
        initialized = true;
    }

    static double degrees(double volts) {
        if (!(volts >= RIGHT_V - 0.025 && volts <= LEFT_V + 0.025)) return Double.NaN;
        return (volts - ZERO_V) * 90 / (volts >= ZERO_V ? LEFT_V - ZERO_V : ZERO_V - RIGHT_V);
    }

    static double wrap(double degrees) {
        double d = degrees % 360;
        return d >= 180 ? d - 360 : d < -180 ? d + 360 : d;
    }

    private double reachable(double requested) {
        double d = wrap(requested);
        if (d >= RIGHT && d <= LEFT) {
            outOfReach = 0;
            return d;
        }
        // Prefer the previous side when the target is nearly behind the robot.
        double pastLeft = (d - LEFT + 360) % 360;
        double pastRight = (RIGHT - d + 360) % 360;
        if (Math.abs(pastLeft - pastRight) > 15) outOfReach = pastLeft < pastRight ? 1 : -1;
        else if (outOfReach == 0) outOfReach = angle >= 0 ? 1 : -1;
        return outOfReach > 0 ? LEFT : RIGHT;
    }

    // NaN for requested means direct manual control or idle, never an angle to seek.
    void update(long now, double volts, double requested, double stick) {
        power = 0;
        if (!initialized || fault != null) return;
        double sample = degrees(volts);
        long elapsed = now - previous;
        previous = now;
        if (!ready) {
            if (now - started >= 2_000_000_000L) {
                fail("angle did not settle at startup");
                return;
            }
            if (!Double.isFinite(sample)) {
                angle = Double.NaN;
                return;
            }
            if (continuous && Double.isFinite(angle) && Math.abs(sample - stillAt) > 4) {
                fail("motion at CR neutral");
                return;
            }
            if (!Double.isFinite(angle) || elapsed > 100_000_000L || Math.abs(sample - stillAt) > 2) {
                stillAt = sample;
                stillSince = now;
            }
            angle = sample;
            if (now - stillSince < SETTLE_NS) return;
            if (Math.abs(angle) >= 89) {
                fail("start within travel margin");
                return;
            }
            if (!continuous && Math.abs(angle) > 12) {
                fail("check Servo Mode centre and angle calibration");
                return;
            }
            pulseAngle = angle;
            progressPulse = positionUs;
            ready = true;
            target = angle;
            return;
        }
        if (!Double.isFinite(sample)) {
            fail("turretAngle0 outside calibrated arc");
            return;
        }
        if (elapsed <= 0 || elapsed > 250_000_000L) {
            fail("feedback delayed");
            return;
        }
        double dt = elapsed / 1e9;
        double delta = sample - angle;
        if (Math.abs(delta) > 5 + 200 * dt) {
            fail("angle jumped");
            return;
        }
        rate += (delta / dt - rate) * dt / (0.055 + dt);
        angle = sample;
        if (Math.abs(angle) >= 89) {
            fail("angle past travel margin");
            return;
        }
        if (Math.abs(angle - pulseAngle) >= 1 && (angle - pulseAngle) * (positionUs - progressPulse) > 0) {
            pulseAngle = angle;
            progressPulse = positionUs;
        }
        double demand;
        if (Double.isFinite(requested)) {
            target = reachable(requested);
            double error = target - angle;
            if (Math.abs(error) > TOLERANCE) seeking = true;
            if (Math.abs(error) <= 1) seeking = false;
            double remaining = Math.abs(error) - Math.max(0, rate * Math.signum(error)) * 0.055;
            demand = seeking ? Math.signum(error) * clip(remaining / 15.0, 0, 1) : 0;
            if (Math.abs(error) > TOLERANCE || Math.abs(rate) > 8 || outOfReach != 0) lockedSince = 0;
            else if (lockedSince == 0) lockedSince = now;
        } else {
            outOfReach = 0;
            lockedSince = 0;
            seeking = false;
            target = angle;
            demand = Double.isFinite(stick) ? clip(stick, -1, 1) : 0;
        }
        double room = demand > 0 ? LEFT - angle : angle - RIGHT;
        double coast = Math.max(0, Math.signum(demand) * rate) * 0.06;
        // Cap speed once. Multiplying two slowdowns can strand a reachable target
        // just beyond the lock tolerance at either end of the arc.
        double speedLimit = clip((room - coast) / 10, 0, 1);
        demand = clip(demand, -speedLimit, speedLimit);
        if (Math.abs(demand) < 0.06 || room <= 0.75) demand = 0;
        int sign = (int) Math.signum(demand);
        if (sign == 0) {
            if (direction != 0 || idleSince == 0) idleSince = now;
            direction = 0;
            if (now - idleSince >= 300_000_000L) {
                if (!Double.isFinite(neutralAt)) neutralAt = angle;
                if (Math.abs(angle - neutralAt) > 3) fail("angle drifting while idle");
            }
            return;
        }
        neutralAt = Double.NaN;

        // Watch actual motion, including at low power. Never keep winding the positional
        // command farther ahead of a stopped shaft while waiting for the stall timeout.
        double progress = (angle - progressAt) * sign;
        if (direction != sign || progress >= 1) {
            direction = sign;
            progressSince = now;
            progressAt = angle;
        } else if (progress < -4 || now - progressSince > 650_000_000L) {
            fail(progress < -4 ? "wrong direction" : "no angle progress");
            return;
        }
        if (continuous) {
            power = MAX_CR * demand;
        } else {
            // Integrate small changes to the last pulse. Releasing the stick freezes it.
            // No extrapolation from the two short bench moves to distant endpoints.
            double step = 360 * demand * Math.min(dt, 0.04);
            double next = clip(positionUs + step, progressPulse - 24, progressPulse + 24);
            positionUs = clip(next, 500, 2500);
        }
    }

    boolean settled(long now) {
        return ready && fault == null && lockedSince != 0 && now - lockedSince >= 100_000_000L;
    }

    void fail(String reason) {
        if (fault == null) fault = reason;
        power = 0;
        ready = false;
    }

    private static double clip(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}
