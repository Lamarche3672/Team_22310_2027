import com.pedropathing.algorithm.Foresight;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.I2cDeviceSynchSimple;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.FinalAuto.pedro.PedroTuning.PinpointGuard;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType;
import java.lang.reflect.Field;
import java.lang.reflect.Proxy;
import java.util.HashMap;
import java.util.Map;
import org.firstinspires.ftc.teamcode.FinalAuto.FinalMechanismsAuto.FlywheelAuto;
import org.firstinspires.ftc.teamcode.FinalAuto.FinalMechanismsAuto.IndexIntakeAuto;
import org.firstinspires.ftc.teamcode.FinalAuto.FinalMechanismsAuto.MecanumDriveAuto;
import org.firstinspires.ftc.teamcode.FinalAuto.AutoBase;
import org.firstinspires.ftc.teamcode.FinalAuto.pedro.PedroTuning.Constants;

/**
 * Runs a real autonomous routine (any AutoBase class) against fake motors and a simple physics model.
 * The scenario name picks the routine and what goes wrong: it may start with "blue" and/or contain
 * "weak" (default is Red Alliance Strong), and may contain wall, deadflywheel, capped, crawl,
 * frozen or sticky. Also:
 *   friction  each wheel needs 10 % power before it turns at all (a real drive)
 *   sag       drive power is 15 % weaker while the flywheels run (battery sagging ~2 V)
 *   blips     the Pinpoint misses reads for 80 ms every 0.7 s while driving
 *   gap       the Pinpoint misses reads for 400 ms once, on the way back from the garden
 * The real PinpointGuard sits between Pedro and a fake Pinpoint, as on the robot.
 */
public class Sim {
    static String scenario;
    static long t0;

    static double now() { return (System.nanoTime() - t0) / 1e9; }

    static void log(String s) { System.out.printf("[%6.2fs] %s%n", now(), s); }

    /** Robot body: first-order velocity response, coasts at the tuned natural deceleration. */
    static class Bot implements Localizer, Drivetrain {
        double x, y, h, vf, vs, w;
        DrivePowers powers = DrivePowers.zero();
        long last = 0;
        MotionState state = MotionState.ofVelocity(new Pose(0, 0, 0), Velocity.zero());

        public void setPose(Pose p) { x = p.x(); y = p.y(); h = p.heading(); publish(); }
        public MotionState state() { return state; }
        public void reset() { }
        public void update() {
            long n = System.nanoTime();
            double dt = last == 0 ? 0 : (n - last) / 1e9;
            last = n;
            double f = powers.forward(), s = powers.strafe(), t = powers.turn();
            double max = Math.max(1.0, Math.abs(f) + Math.abs(s) + Math.abs(t));
            f /= max; s /= max; t /= max;
            if (scenario.contains("sag") && motors.containsKey("right_flywheel") && motors.get("right_flywheel").target > 0) {
                f *= 0.85; s *= 0.85; t *= 0.85;
            }
            if (scenario.contains("friction")) {
                // Friction works against the way each wheel turns (so it helps braking). A
                // wheel at rest stays put until it gets more than the friction.
                double[] w = {f - s - t, f + s + t, f + s - t, f - s + t};
                double nf = vf / 96.19, ns = vs / 88.03, nt = this.w / 7.0;
                double[] spin = {nf - ns - nt, nf + ns + nt, nf + ns - nt, nf - ns + nt};
                for (int i = 0; i < 4; i++) {
                    if (Math.abs(spin[i]) < 0.02) w[i] = Math.abs(w[i]) <= 0.10 ? 0 : w[i] - Math.signum(w[i]) * 0.10;
                    else w[i] -= Math.signum(spin[i]) * 0.10;
                }
                f = (w[0] + w[1] + w[2] + w[3]) / 4;
                s = (-w[0] + w[1] + w[2] - w[3]) / 4;
                t = (-w[0] + w[1] - w[2] + w[3]) / 4;
            }
            vf = step(vf, f * 96.19, f, 51.9, dt);
            vs = step(vs, s * 88.03, s, 72.3, dt);
            w = step(w, t * 7.0, t, 12.0, dt);
            if (scenario.contains("frozen")) { vf = vs = w = 0; }
            if (scenario.contains("crawl")) { vf = Math.max(-6, Math.min(6, vf)); vs = Math.max(-6, Math.min(6, vs)); }
            double vx = vf * Math.cos(h) - vs * Math.sin(h), vy = vf * Math.sin(h) + vs * Math.cos(h);
            x += vx * dt; y += vy * dt; h += w * dt;
            if (scenario.contains("wall") && x < 12.5) { x = 12.5; vf = vs = 0; }
            if (scenario.contains("wall") && x > 131.5) { x = 131.5; vf = vs = 0; }   // same wall, blue side
            publish();
        }
        double step(double v, double target, double power, double coastDecel, double dt) {
            // "sticky": below 20 % power the wheels do not overcome friction (a real mecanum drive).
            if (scenario.contains("sticky") && Math.abs(power) < 0.20) power = 0;
            if (Math.abs(power) < 0.02) {
                double d = coastDecel * dt;
                return Math.abs(v) <= d ? 0 : v - Math.signum(v) * d;
            }
            return v + (target - v) * (1 - Math.exp(-dt / 0.30));
        }
        double fvx, fvy;
        void publish() {
            double vx = vf * Math.cos(h) - vs * Math.sin(h), vy = vf * Math.sin(h) + vs * Math.cos(h);
            fvx = vx; fvy = vy;
            state = MotionState.ofVelocity(new Pose(x, y, h), new Velocity(vx, vy, w));
        }
        public void drive(DrivePowers p, boolean manual) { powers = p; }
        public double maxScaling(DrivePowers c, DrivePowers d) {
            double lambda = 1.0;
            double[] a = wheels(c), b = wheels(d);
            for (int i = 0; i < 4; i++) {
                if (Math.abs(b[i]) < 1e-9) continue;
                double t1 = (1.0 - a[i]) / b[i], t2 = (-1.0 - a[i]) / b[i];
                if (t1 >= 0 && t1 < lambda) lambda = t1;
                if (t2 >= 0 && t2 < lambda) lambda = t2;
            }
            return Math.max(0, Math.min(1, lambda));
        }
        double[] wheels(DrivePowers p) {
            double f = p.forward(), s = p.strafe(), t = p.turn();
            return new double[] {f - s - t, f + s + t, f + s - t, f - s + t};
        }
        public void stop() { powers = DrivePowers.zero(); }
        public void stop(boolean brake) {
            // A stop in the middle of a drive is the blind-Pinpoint brake (or something else
            // stopping the robot dead); count them.
            if (running && Math.hypot(vf, vs) > 5) { hardStops++; log("   HARD STOP at " + String.format("%.0f in/s", Math.hypot(vf, vs))); }
            stop();
        }
        public Map<String, Object> debug() { return new HashMap<>(); }
        public double interpolateVelocity(double xr, double yr, double theta) {
            return 1.0 / (Math.abs(Math.cos(theta)) / xr + Math.abs(Math.sin(theta)) / yr);
        }
    }

    static boolean running;
    static int hardStops, droppedReads;

    /** When the scenario makes the Pinpoint miss its reads. */
    static boolean dropped(double t) {
        if (!running) return false;
        if (scenario.contains("blips") && t > 8.9 && t < 26) return (t - 8.9) % 0.7 < 0.08;
        if (scenario.contains("gap")) return t > 12.4 && t < 12.8;
        if (scenario.contains("lostearly")) return t > 3.0;
        if (scenario.contains("lost")) return t > 12.4;
        return false;
    }

    /**
     * The Pinpoint: reports where the simulated robot really is. Like the real one it keeps
     * tracking while the hub cannot read it; a missed read comes back NOT_READY and all zeros.
     */
    static class FakePinpoint extends GoBildaPinpointDriver {
        final Bot bot;
        boolean miss;
        double xOffMm, yOffMm;
        FakePinpoint(I2cDeviceSynchSimple c, Bot bot) { super(c, false); this.bot = bot; }
        @Override public void update() {
            bot.update();
            miss = dropped(now());
            if (miss) droppedReads++;
        }
        @Override public DeviceStatus getDeviceStatus() { return miss ? DeviceStatus.NOT_READY : DeviceStatus.READY; }
        @Override public double getPosX(DistanceUnit u) { return miss ? 0 : u.fromInches(bot.x); }
        @Override public double getPosY(DistanceUnit u) { return miss ? 0 : u.fromInches(bot.y); }
        @Override public double getHeading(AngleUnit u) { return miss ? 0 : u.fromRadians(AngleUnit.normalizeRadians(bot.h)); }
        @Override public double getHeading(UnnormalizedAngleUnit u) { return miss ? 0 : u.fromRadians(bot.h); }
        @Override public double getVelX(DistanceUnit u) { return miss ? 0 : u.fromInches(bot.fvx); }
        @Override public double getVelY(DistanceUnit u) { return miss ? 0 : u.fromInches(bot.fvy); }
        @Override public double getHeadingVelocity(UnnormalizedAngleUnit u) { return miss ? 0 : u.fromRadians(bot.w); }
        @Override public void setOffsets(double x, double y, DistanceUnit u) { xOffMm = u.toMm(x); yOffMm = u.toMm(y); }
        @Override public float getXOffset(DistanceUnit u) { return miss ? 0 : (float) u.fromMm(xOffMm); }
        @Override public float getYOffset(DistanceUnit u) { return miss ? 0 : (float) u.fromMm(yOffMm); }
        @Override public void setPosition(Pose2D p) {
            bot.x = p.getX(DistanceUnit.INCH); bot.y = p.getY(DistanceUnit.INCH); bot.h = p.getHeading(AngleUnit.RADIANS);
            bot.publish();
        }
        @Override public void resetPosAndIMU() { }
        @Override public void recalibrateIMU() { }
        @Override public void setEncoderResolution(GoBildaOdometryPods p) { }
        @Override public void setEncoderResolution(double r, DistanceUnit u) { }
        @Override public void setEncoderDirections(EncoderDirection x, EncoderDirection y) { }
        @Override public int getEncoderX() { return 0; }
        @Override public int getEncoderY() { return 0; }
        @Override public int getDeviceID() { return 2; }
        @Override public int getDeviceVersion() { return 3; }
    }

    /** One fake motor. Flywheels follow their velocity target with a lag; pollen passing slows them. */
    static class Motor {
        final String name;
        double power, target, velocity;
        long last = System.nanoTime();
        Motor(String name) { this.name = name; }
        double velocity() {
            long n = System.nanoTime();
            double dt = (n - last) / 1e9;
            last = n;
            // "capped": wheels that cannot reach the target (asked for 3000, top out at 2400).
            double reachable = scenario.contains("capped") ? Math.min(target, 2000) : target;
            velocity += (reachable - velocity) * (1 - Math.exp(-dt / 0.22));
            return scenario.contains("deadflywheel") ? 0 : velocity;
        }
    }

    static final Map<String, Motor> motors = new HashMap<>();
    static int pollen = 4;
    static long lastShot = 0;
    static int shots = 0;

    static DcMotorEx fake(String name) {
        Motor m = new Motor(name);
        motors.put(name, m);
        MotorConfigurationType type = new MotorConfigurationType();
        return (DcMotorEx) Proxy.newProxyInstance(Sim.class.getClassLoader(), new Class<?>[] {DcMotorEx.class}, (proxy, method, args) -> {
            switch (method.getName()) {
                case "setPower": m.power = (Double) args[0]; if (name.contains("flywheel")) m.target = m.power * 2800 * 0.95; return null;
                case "getPower": return m.power;
                case "setVelocity": m.target = (Double) args[0]; return null;
                case "getVelocity": return m.velocity();
                case "getMotorType": return type;
                case "setPIDFCoefficients": log(name + " PIDF = " + args[1]); return null;
                case "getDeviceName": return name;
                case "getConnectionInfo": return "sim";
                case "getVersion": return 1;
                case "getManufacturer": return HardwareDevice.Manufacturer.Other;
                case "hashCode": return System.identityHashCode(proxy);
                case "equals": return proxy == args[0];
                case "toString": return "fake:" + name;
                default:
                    Class<?> r = method.getReturnType();
                    if (r == boolean.class) return false;
                    if (r == int.class) return 0;
                    if (r == double.class) return 0.0;
                    return null;
            }
        });
    }

    static Object field(Object o, String name) throws Exception {
        // The fields live in RedAllianceStrong; BlueAllianceStrong only inherits them.
        for (Class<?> c = o.getClass(); c != null; c = c.getSuperclass()) {
            try {
                Field f = c.getDeclaredField(name);
                f.setAccessible(true);
                return f.get(o);
            } catch (NoSuchFieldException notHere) {
                // look in the parent class
            }
        }
        throw new NoSuchFieldException(name);
    }

    public static void main(String[] a) throws Exception {
        scenario = a.length > 0 ? a[0] : "normal";
        t0 = System.nanoTime();
        Map<String, Object> fakes = new HashMap<>();
        for (String n : new String[] {"intake_motor", "index_motor", "right_flywheel", "left_flywheel"}) fakes.put(n, fake(n));
        HardwareMap map = new HardwareMap(null, null) {
            @Override public <T> T get(Class<? extends T> c, String n) { return c.cast(fakes.get(n)); }
            // The real tryGet needs Android classes. This robot has no gate servo, so: not there.
            @Override public <T> T tryGet(Class<? extends T> c, String n) {
                Object d = fakes.get(n);
                return d != null && c.isInstance(d) ? c.cast(d) : null;
            }
        };

        String className = (scenario.startsWith("blue") ? "Blue" : "Red") + "Alliance" + (scenario.contains("weak") ? "Weak" : "Strong");
        AutoBase op = (AutoBase) Class.forName("org.firstinspires.ftc.teamcode.FinalAuto." + className)
                .getDeclaredConstructor().newInstance();
        MecanumDriveAuto drive = (MecanumDriveAuto) field(op, "drive");
        IndexIntakeAuto intake = (IndexIntakeAuto) field(op, "intake");
        FlywheelAuto flywheel = (FlywheelAuto) field(op, "flywheel");
        Pose start = (Pose) field(op, "start");

        Bot bot = new Bot();
        I2cDeviceSynchSimple i2c = (I2cDeviceSynchSimple) Proxy.newProxyInstance(Sim.class.getClassLoader(),
                new Class<?>[] {I2cDeviceSynchSimple.class}, (p, m, args) -> {
                    Class<?> r = m.getReturnType();
                    if (r == boolean.class) return false;
                    if (r == int.class) return 0;
                    if (m.getName().equals("hashCode")) return System.identityHashCode(p);
                    return null;
                });
        fakes.put(Constants.localizerConfig.name.get(), new FakePinpoint(i2c, bot));
        op.initMechanisms(map);
        // The real guard, on the fake Pinpoint, exactly as the auto builds it (Constants.createLocalizer).
        Follower follower = new Follower(PinpointGuard.open(map, Constants.localizerConfig, false), bot,
                new Foresight(Constants.foresightConfig));
        Field ff = MecanumDriveAuto.class.getDeclaredField("follower");
        ff.setAccessible(true);
        ff.set(drive, follower);
        follower.setPose(start);
        follower.update();

        Scheduler.reset();
        t0 = System.nanoTime();
        running = true;
        Scheduler.schedule(op.autoRoutine());
        String lastStep = "";
        java.util.List<String> samples = new java.util.ArrayList<>(), steps = new java.util.ArrayList<>(), shotTimes = new java.util.ArrayList<>();
        double lastSample = -1, doneAt = -1;
        double lastIntake = 0, lastIndex = 0, lastTarget = 0;
        long loops = 0;
        boolean gardenLoaded = false;
        while (now() < 31) {
            // Same as AutoBase: a Pinpoint gone for a whole second stops the driving, not the auto.
            if (drive.canDrive()) {
                try {
                    drive.update();
                } catch (IllegalStateException gone) {
                    drive.stopForGood();
                    log("PINPOINT LOST: " + gone.getMessage());
                }
            }
            flywheel.update();
            intake.update();
            Scheduler.execute();
            loops++;

            Motor in = motors.get("intake_motor"), ix = motors.get("index_motor"), r = motors.get("right_flywheel"), l = motors.get("left_flywheel");
            // A pollen leaves every 250 ms while the index feeds and the wheels are turning.
            if (ix.power < -0.5 && pollen > 0 && r.target > 0 && (System.nanoTime() - lastShot) > 250e6) {
                lastShot = System.nanoTime();
                pollen--; shots++;
                log(String.format("   SHOT #%d at right=%.0f left=%.0f (target %.0f)", shots, r.velocity, l.velocity, r.target));
                shotTimes.add(String.format(java.util.Locale.US, "%.2f", now()));
                r.velocity -= 300; l.velocity -= 300;
            }
            String step = (String) field(op, "currentStep");
            if (!step.equals(lastStep)) {
                log(String.format("STEP %-40s pose=(%.1f, %.1f, %.0f deg) speedLimit=%s", step, bot.x, bot.y, Math.toDegrees(bot.h),
                        Constants.foresightConfig.maxVelocityConstraint.get()));
                if ((step.contains("other side") || step.contains("start side")) && !gardenLoaded) { pollen = 4; gardenLoaded = true; }
                if (step.startsWith("Flower: back")) pollen = 4;
                steps.add(String.format(java.util.Locale.US, "{\"t\":%.2f,\"name\":\"%s\"}", Math.max(0, now()), step.replaceAll("\\s+", " ")));
                lastStep = step;
            }
            if (in.power != lastIntake || ix.power != lastIndex) {
                log(String.format("   intake=%.1f index=%.1f", in.power, ix.power));
                lastIntake = in.power; lastIndex = ix.power;
            }
            if (r.target != lastTarget) { log(String.format("   flywheel target=%.0f", r.target)); lastTarget = r.target; }
            if (now() - lastSample >= 0.04) {
                lastSample = now();
                boolean dead = scenario.contains("deadflywheel");
                samples.add(String.format(java.util.Locale.US, "[%.2f,%.2f,%.2f,%.1f,%d,%.2f,%.2f,%.0f,%.0f,%.0f,%.1f,%d]",
                        Math.max(0, now()), bot.x, bot.y, Math.toDegrees(bot.h), steps.size() - 1, in.power, ix.power,
                        r.target, dead ? 0 : r.velocity, dead ? 0 : l.velocity, Math.hypot(bot.vf, bot.vs), pollen));
            }
            if (step.equals("Done") && doneAt < 0) doneAt = now();
            if (doneAt >= 0 && now() - doneAt > 0.8) break;
            Thread.sleep(4);
        }
        running = false;
        log(String.format("END step=%s pose=(%.1f, %.1f, %.0f deg) shots=%d loops=%d", lastStep, bot.x, bot.y, Math.toDegrees(bot.h), shots, loops));
        log(String.format("END pinpoint: %d reads dropped, %d hard stops while moving", droppedReads, hardStops));
        log(String.format("END intake=%.1f index=%.1f flywheelTarget=%.0f followerMode=%s speedLimit=%s drivePowers=%s",
                motors.get("intake_motor").power, motors.get("index_motor").power, motors.get("right_flywheel").target,
                follower.mode(), Constants.foresightConfig.maxVelocityConstraint.get(), bot.powers));
        // What the OpMode's finally block does:
        Scheduler.reset();
        intake.stop(); flywheel.stop(); drive.stop();
        log("AFTER FINALLY speedLimit=" + Constants.foresightConfig.maxVelocityConstraint.get() + " mode=" + follower.mode());
        if (a.length > 1) {
            StringBuilder poses = new StringBuilder();
            String[] poseNames = scenario.contains("weak")
                    ? new String[] {"start", "parkatSpawn"}
                    : new String[] {"start", "point12CollectLeftGarden", "secondShotNearStart", "parking"};
            for (String n : poseNames) {
                Pose p = (Pose) field(op, n);
                if (poses.length() > 0) poses.append(',');
                poses.append(String.format(java.util.Locale.US, "[%.2f,%.2f,%.1f]", p.x(), p.y(), Math.toDegrees(p.heading())));
            }
            String json = "{\"scenario\":\"" + scenario + "\",\"poseNames\":[\"" + String.join("\",\"", poseNames)
                    + "\"],\"poses\":[" + poses + "],\"steps\":[" + String.join(",", steps)
                    + "],\"shots\":[" + String.join(",", shotTimes) + "],\"samples\":[\n" + String.join(",\n", samples) + "\n]}\n";
            java.nio.file.Files.write(java.nio.file.Paths.get(a[1]), json.getBytes(java.nio.charset.StandardCharsets.UTF_8));
        }
    }
}
