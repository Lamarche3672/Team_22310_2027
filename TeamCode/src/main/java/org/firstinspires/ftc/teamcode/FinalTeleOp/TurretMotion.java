package org.firstinspires.ftc.teamcode.FinalTeleOp;

/** One Axon and its analog feedback. Positive angles and stick commands turn left. */
final class TurretMotion {
    // Driver-side measurements. The gear and sensor must both repeat once per turret turn.
    private static final double RIGHT_V = 0.404, ZERO_V = 1.222, LEFT_V = 2.029;
    private static final double REAR_V = 2.863, PERIOD_V = 3.30;
    // Only positional firmware uses the bounded arc.
    static final double RIGHT = -85, LEFT = 85;
    static final double START_POSITION_US = 1260;
    static final double TOLERANCE = 2;
    // On this MINI MK2, 40 us produced no movement and 80 us moved both ways.
    private static final double CR_SLOW_US = 74, CR_FAST_US = 150, CR_SWEEP_US = 225;
    private double sweepOrigin;
    private long fastUntil;
    boolean fastSweep, verifiedStep;
    private long resetCheckSince;
    private boolean mixedReset;
    private double crossingCandidate = Double.NaN;
    boolean checkingReset() { return resetCheckSince != 0 || Double.isFinite(crossingCandidate); }
    private final long[] sweepTimes = new long[8];
    private final double[] sweepAngles = new double[8];
    private int sweepSamples, nextSample;
    private long lastVerified;
    private static final double FAST_RATE = 620;

    // Bulk reads can bunch up. Only accept a borderline step when the recent
    // same-direction sweep is within the normal speed bound over 40-75 ms.
    private boolean fitsSweep(long now, double nextRotation) {
        if (now-lastVerified < 80_000_000L) return false;
        for (int i=sweepSamples; i>0; i--) {
            int k=(nextSample-i+sweepTimes.length)%sweepTimes.length;
            long span=now-sweepTimes[k];
            if (span>75_000_000L) continue;
            if (span<40_000_000L) return false;
            double travel=(nextRotation-sweepAngles[k])*lastSign;
            return travel>0 && travel<=FAST_RATE*span/1e9;
        }
        return false;
    }
    private long driveSince, coastUntil, lastDrive, railSince;
    private int turnPreference;
    double rotation;
    double lastGoodV = Double.NaN;
    boolean crossedReset;
    long stalledMs;
    private int lastSign;
    int blockedSide;
    private double blockedAt;
    private static final long SETTLE_NS = 220_000_000L;
    private final boolean continuous;
    private long started, previous, stillSince, progressSince, lockedSince;
    private double stillAt, progressAt, progressPulse, rate;
    private double neutralAt = Double.NaN, pulseAngle;
    private long idleSince;
    boolean parked;
    private long disturbance, backSince;
    boolean checkingIdle() { return disturbance!=0; }

    boolean canPark() {
        return continuous && ready && fault==null && power==0 && Double.isFinite(neutralAt)
                && previous-idleSince>=300_000_000L && !checkingReset() && railSince==0 && blockedSide==0;
    }

    // Only with verified PWM off. Require a return to the original reference,
    // never learn a shifted zero, and discard inputs until the stick is released.
    private boolean disturbed(long now, long elapsed, double sample) {
        if (!parked) return false;
        double shift=Math.abs(wrap(sample-neutralAt));
        if (!Double.isFinite(shift) || elapsed<=0 || elapsed>100_000_000L || shift>3.5) {
            fail("invalid or drifting idle feedback");
            return true;
        }
        if (!checkingIdle()) {
            if (shift<=3) return false;
            disturbance=now;
            lockedSince=0;
        }
        if (shift>.75) {
            backSince=0;
            if (now-disturbance>=350_000_000L) fail("angle drifting while idle");
        } else if (backSince==0) {
            if (now-disturbance>350_000_000L) fail("angle drifting while idle");
            else backSince=now;
        } else if (now-backSince>=300_000_000L) {
            disturbance=backSince=0;
            rate=0;
        }
        return true;
    }
    private int direction;
    private boolean seeking;
    private boolean initialized;
    boolean ready;
    private double startAngle = Double.NaN;
    private boolean retried;
    boolean watchNeutral, retryReady;
    private long passiveSince, passiveLast;
    private double passiveAt = Double.NaN;

    // Called only after the hardware has disabled PWM. A new click can request
    // one neutral check. Never restart a stalled, reversed or running axis here.
    boolean observeOff(long now, double volts, boolean click) {
        if (!watchNeutral) return false;
        double a = continuousDegrees(volts);
        retryReady = false;
        if (!Double.isFinite(a) || Math.abs(wrap(a-startAngle)) > 5) {
            watchNeutral = false;
            return false;
        }
        if (!Double.isFinite(passiveAt) || now <= passiveLast || now-passiveLast > 100_000_000L
                || Math.abs(wrap(a-passiveAt)) > .75) {
            passiveAt = a;
            passiveSince = now;
        }
        passiveLast = now;
        retryReady = now-passiveSince >= 500_000_000L;
        if (!retryReady || !click) return false;
        retried = true;
        watchNeutral = retryReady = false;
        fault = null;
        angle = stillAt = startAngle = a;
        stillSince = now;
        start(now);
        return true;
    }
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

    static double continuousDegrees(double v) {
        if (!(v > .002 && v < PERIOD_V-.002)) return Double.NaN;
        if (v >= RIGHT_V && v <= LEFT_V) return degrees(v);
        if (v > LEFT_V && v <= REAR_V) return wrap(90 + 90*(v-LEFT_V)/(REAR_V-LEFT_V));
        // The electrical reset falls between rear and right, not at straight ahead.
        double afterRear = v < RIGHT_V ? v+PERIOD_V-REAR_V : v-REAR_V;
        return -180 + 90*afterRear/(PERIOD_V+RIGHT_V-REAR_V);
    }

    boolean fullRotation() { return continuous; }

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
        crossedReset = false;
        verifiedStep = false;
        fastSweep = false;
        stalledMs = 0;
        if (!initialized || fault != null) return;
        double sample = continuous ? continuousDegrees(volts) : degrees(volts);
        long elapsed = now - previous;
        previous = now;
        if (!ready) {
            if (now - started >= 2_000_000_000L) {
                if (!continuous && volts > LEFT_V + .025 && volts < 3.25)
                    fail("above left range - STOP and check wiring and orientation");
                else if (!Double.isFinite(sample))
                    fail("check turretAngle0 voltage and orientation");
                else fail("angle did not settle at startup");
                return;
            }
            if (!Double.isFinite(sample)) {
                if (continuous && Double.isFinite(startAngle)) fail("lost startup feedback");
                angle = Double.NaN;
                return;
            }
            if (continuous) {
                if (!Double.isFinite(startAngle)) startAngle = sample;
                double drift = Math.abs(wrap(sample-startAngle));
                if (drift > 4 || (Double.isFinite(angle) && Math.abs(wrap(sample-stillAt)) > 4)) {
                    watchNeutral = !retried && drift > 4 && drift <= 5 && now-started <= 120_000_000L;
                    fail("motion at CR neutral");
                    return;
                }
            }
            if (!Double.isFinite(angle) || elapsed > 100_000_000L || Math.abs(wrap(sample - stillAt)) > 2) {
                stillAt = sample;
                stillSince = now;
            }
            angle = sample;
            if (now - stillSince < SETTLE_NS) return;
            if (!continuous && Math.abs(angle) >= 89) {
                fail("start within travel margin");
                return;
            }
            if (!continuous && Math.abs(angle) > 12) {
                fail("check Servo Mode centre and angle calibration");
                return;
            }
            lastGoodV = volts;
            pulseAngle = angle;
            progressPulse = positionUs;
            if (continuous) {
                neutralAt=angle;
                idleSince=now;
            }
            ready = true;
            target = angle;
            return;
        }
        if (disturbed(now, elapsed, sample)) return;
        // One out-of-sequence sample occasionally arrives as the voltage
        // rolls over. Neutral for that frame. Require the very next sample
        // to confirm the crossing from the last trusted angle.
        if (Double.isFinite(crossingCandidate)) {
            // A mid-scale sample between rails needs a second coherent reading.
            double step = wrap(sample-crossingCandidate)*lastSign;
            crossingCandidate = Double.NaN;
            if (!Double.isFinite(step) || elapsed<=0 || elapsed>40_000_000L
                    || step<=0 || step>5+FAST_RATE*elapsed/1e9) {
                fail("unconfirmed sensor reset");
                return;
            }
        }
        if (resetCheckSince!=0) {
            long total = now-resetCheckSince;
            resetCheckSince = 0;
            boolean across = lastSign>0 ? volts<.30 : volts>3.0;
            double advance=wrap(sample-angle)*lastSign;
            if (!across || !Double.isFinite(sample) || elapsed<=0 || total>55_000_000L
                    || advance<=0 || advance>Math.min(32,(mixedReset?18:5)+FAST_RATE*total/1e9)) {
                fail("unconfirmed sensor reset");
                return;
            }
            if (mixedReset) crossingCandidate = sample;
            mixedReset = false;
            elapsed = total;
        }
        if (!Double.isFinite(sample)) {
            // At the reset a rail reading can also be an unplugged reader. Send
            // neutral immediately and accept only a short, plausible crossing.
            sweepSamples = 0;
            double toReset = wrap(continuousDegrees(.003)-angle);
            double resetWindow = now<fastUntil && toReset*lastSign>0 && rate*lastSign>80
                    ? clip(3+FAST_RATE*elapsed/1e9,10,22) : 10;
            if (continuous && volts >= 0 && volts <= PERIOD_V && elapsed > 0 &&
                    elapsed <= 80000000L && Math.abs(toReset) < resetWindow) {
                if (railSince == 0) railSince = now-elapsed;
                lockedSince = 0;
                if (stick==0 && !Double.isFinite(requested)) driveSince=0;
                if (now-railSince < 60000000L) return;
            }
            fail("turretAngle0 lost or outside range");
            return;
        }
        if (railSince != 0) {
            elapsed = now-railSince;
            railSince = 0;
        }
        if (elapsed <= 0 || elapsed > 250_000_000L) {
            fail("feedback delayed");
            return;
        }
        double dt = elapsed / 1e9;
        double delta = continuous ? wrap(sample-angle) : sample-angle;
        boolean fastMotion = continuous && now < fastUntil && rate*lastSign>80 && delta*lastSign>0;
        if (continuous && now < fastUntil && elapsed>80_000_000L) {
            fail("feedback delayed during fast turn");
            return;
        }
        double maxRate = fastMotion ? FAST_RATE : continuous ? 360 : 200;
        double limit = 5 + maxRate*dt;
        // The sensor can skip a narrow band at the electrical reset. Only accept
        // extra travel across opposite rails during recent, same-direction motion.
        int crossing = lastGoodV>3.0 && volts<.30 ? 1 : lastGoodV<.30 && volts>3.0 ? -1 : 0;
        if (continuous && crossing!=0 && lastSign==crossing && now-lastDrive<=120_000_000L
                && rate*crossing>10 && delta*crossing>0) {
            limit = Math.max(limit, Math.min(32, 18 + maxRate*dt));
        }
        if (Math.abs(delta)>limit) {
            boolean atReset = lastSign>0 ? lastGoodV>3.17 && volts>2.80 : lastGoodV<.13 && volts<.50;
            boolean reverseGlitch = atReset && delta*lastSign<0 && Math.abs(delta)<=40;
            // A conversion spanning the voltage reset can land between the rails.
            // Ignore it only at the end of a verified full-stick sweep.
            boolean mixed = (lastSign>0 ? lastGoodV>3.22 : lastGoodV<.08)
                    && volts>=.5 && volts<=2.80 && delta*lastSign>40;
            if (continuous && now<fastUntil && now-lastDrive==elapsed && elapsed<=25_000_000L
                    && (reverseGlitch || mixed) && rate*lastSign>180
                    && sweepSamples>=2 && !Double.isFinite(requested) && stick*lastSign>.75) {
                mixedReset = mixed;
                resetCheckSince = now-elapsed;
                sweepSamples = 0;
                lockedSince = 0;
                driveSince = 0;
                return;
            }
            if (!fastMotion || crossing!=0 || now-lastDrive>40_000_000L || elapsed>25_000_000L
                    || Math.abs(delta)>limit+3 || !fitsSweep(now,rotation+delta)) {
                fail("angle jumped");
                return;
            }
            verifiedStep = true;
            lastVerified = now;
        }
        if (!fastMotion || crossing!=0 || verifiedStep) {
            sweepSamples = 0;
        } else {
            sweepTimes[nextSample]=now;
            sweepAngles[nextSample]=rotation+delta;
            nextSample=(nextSample+1)%sweepTimes.length;
            sweepSamples=Math.min(sweepSamples+1,sweepTimes.length);
        }
        crossedReset = continuous && crossing!=0;
        lastGoodV = volts;
        rotation += delta;
        double velocity = crossedReset ? clip(delta/dt,-400,400) : delta/dt;
        rate += (velocity - rate) * dt / (0.055 + dt);
        angle = sample;
        if (Double.isFinite(crossingCandidate)) return;
        if (!continuous && Math.abs(angle) >= 89) {
            fail("angle past travel margin");
            return;
        }
        if (Math.abs(angle - pulseAngle) >= 1 && (angle - pulseAngle) * (positionUs - progressPulse) > 0) {
            pulseAngle = angle;
            progressPulse = positionUs;
        }
        double demand, toGo = Double.NaN;
        if (Double.isFinite(requested)) {
            target = continuous ? wrap(requested) : reachable(requested);
            double error = continuous ? wrap(target-angle) : target-angle;
            if (continuous) {
                // At the antipode noise must not flip the chosen route every loop.
                if (Math.abs(error)>178 && turnPreference!=0 && error*turnPreference<0)
                    error += 360*turnPreference;
                turnPreference = (int)Math.signum(error);
                toGo = error;
            }
            if (Math.abs(error) > TOLERANCE) seeking = true;
            if (Math.abs(error) <= (continuous ? 1.65 : 1)) seeking = false;
            double remaining = Math.abs(error) - Math.max(0, rate * Math.signum(error)) * 0.055;
            demand = seeking ? Math.signum(error) * clip(remaining / 15.0, 0, 1) : 0;
            if (Math.abs(error) > TOLERANCE || Math.abs(rate) > 8 || outOfReach != 0) lockedSince = 0;
            else if (lockedSince == 0) lockedSince = now;
        } else {
            outOfReach = 0;
            lockedSince = 0;
            seeking = false;
            turnPreference = 0;
            target = angle;
            demand = Double.isFinite(stick) ? clip(stick, -1, 1) : 0;
        }
        if (continuous) {
            double drive = Double.isFinite(toGo) ? (seeking ? clip(toGo/45, -1, 1) : 0) : demand;
            driveContinuous(now, drive, toGo);
            return;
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
        double step = 360 * demand * Math.min(dt, 0.04);
        double next = clip(positionUs + step, progressPulse - 24, progressPulse + 24);
        positionUs = clip(next, 500, 2500);
    }

    private void driveContinuous(long now, double drive, double toGo) {
        int sign = (int)Math.signum(drive);
        // A loaded mechanism can rebound by 4-5 degrees on release. Require
        // actual commanded retreat before accepting the blocked side again.
        boolean manual = !Double.isFinite(toGo);
        if (blockedSide != 0) {
            if (direction == -blockedSide && (blockedAt-rotation)*blockedSide >= 3) blockedSide = 0;
            else if (!manual || sign == blockedSide) sign = 0;
        }
        double room = Double.isFinite(toGo) ? Math.abs(toGo) : Double.POSITIVE_INFINITY;
        if (sign == 0 || room <= 1.65) {
            if (direction != 0 || idleSince == 0) idleSince = now;
            direction = 0;
            driveSince = 0;
            if (Double.isFinite(neutralAt) || now-idleSince >= 300_000_000L) {
                if (!Double.isFinite(neutralAt)) neutralAt = angle;
                if (Math.abs(wrap(angle-neutralAt))>3) fail("angle drifting while idle");
            }
            return;
        }
        parked = false;
        neutralAt = Double.NaN;
        idleSince = 0;
        // The measured shaft response trails a command by about 60 ms.
        if (now < coastUntil) return;
        if (lastSign != 0 && lastSign != sign && now-lastDrive < (now<fastUntil ? 160_000_000L : 110_000_000L)) {
            driveSince = 0;
            direction = 0;
            return;
        }
        if (blockedSide != 0 && direction != sign) blockedAt = rotation;
        double progress = wrap(angle-progressAt)*sign;
        if (direction != sign || progress >= 1) {
            direction = sign;
            progressAt = angle;
            progressSince = now;
        } else if (progress < -4) {
            fail("wrong direction");
            return;
        } else if (now-progressSince > (manual ? 230_000_000L : 500_000_000L)) {
            if (blockedSide == 0 && !Double.isFinite(toGo)) {
                // A manual stall allows only backing away. Two stalled directions latch off.
                blockedSide = sign;
                blockedAt = rotation;
                direction = 0;
                driveSince = 0;
                return;
            }
            fail("no angle progress");
            return;
        }
        stalledMs = (now-progressSince)/1_000_000L;
        double approach = Math.max(0,rate*sign);
        // Slow down before entering the measured coast distance. Near a target,
        // use short commands separated by neutral instead of sub-deadband PWM.
        if (driveSince != 0 && (room <= 1.65 + approach*0.14 ||
                (room < 10 && now-driveSince >= (room < 4 ? 24000000L : 55000000L)))) {
            driveSince = 0;
            coastUntil = now + 150_000_000L;
            return;
        }
        if (driveSince == 0) {
            driveSince = now;
            sweepOrigin = rotation;
        }
        if (!manual || stalledMs>=60 || approach<60 || blockedSide!=0) sweepOrigin = rotation;
        double ramp = clip((now-driveSince)/130000000.0,0,1);
        double limit = clip((room-20)/35,0,1);
        double strength = Math.min(Math.abs(drive),Math.min(ramp,limit));
        double us = CR_SLOW_US + (CR_FAST_US-CR_SLOW_US)*strength;
        // No extra torque to break through a stop. Only increase the manual
        // command during a sustained turn, with fresh forward progress.
        double travel = (rotation-sweepOrigin)*sign;
        if (manual && travel>90 && strength>.75 && stalledMs<35 && approach>90) {
            us += (CR_SWEEP_US-CR_FAST_US)*clip((travel-90)/40,0,1)*(strength-.75)/.25;
            fastSweep = true;
            fastUntil = now + 180_000_000L;
        }
        power = sign*us/350.0;
        lastDrive = now;
        lastSign = sign;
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
