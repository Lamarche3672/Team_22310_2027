package org.firstinspires.ftc.teamcode.FinalTeleOp;

import com.qualcomm.robotcore.hardware.*;
import java.lang.reflect.Proxy;
import java.util.Random;
import java.util.Properties;

public final class TurretTest {
    static final double NONE = Double.NaN;
    static void check(boolean ok, String label) {
        if (!ok) throw new AssertionError(label);
    }
    static double volts(double angle) { return 1.222 + angle * (angle >= 0 ? .807 : .818) / 90; }
    static final class Rig {
        long now = 1_000_000_000L;
        final TurretMotion m;
        final boolean cr;
        double angle, speed, maxAngle;
        final Random random = new Random(47);
        Rig(boolean cr) {
            this.cr = cr;
            m = new TurretMotion(cr);
            m.start(now);
            for (int i=0;i<15;i++) m.update(now+=20_000_000L, volts(0), NONE, 0);
            check(m.ready,"start");
        }
        void step(double target, double stick, int ms, double lag, double noise) {
            now += ms*1_000_000L;
            double measured = angle + noise * (random.nextDouble() * 2 - 1);
            m.update(now, volts(measured), target, stick);
            double dt = ms/1000.0;
            check(m.fault == null, "fault " + m.fault + " at " + angle + " cr=" + cr);
            check(Double.isFinite(m.positionUs) && m.positionUs >= 500 && m.positionUs <= 2500, "pwm");
            check(Double.isFinite(m.power) && Math.abs(m.power) <= .24, "power");
            if (cr) {
                speed += (m.power*380-speed)*(1-Math.exp(-dt/lag));
                angle += speed*dt;
            } else {
                double wanted = (m.positionUs-1260) * (m.positionUs < 1260 ? .12 : .22);
                angle += (wanted-angle)*(1-Math.exp(-dt/lag));
            }
            maxAngle = Math.max(maxAngle, Math.abs(angle));
            check(maxAngle < 90, "arc " + maxAngle);
        }
        void run(double target, double stick, double seconds, double lag, double noise) {
            long until = now + Math.round(1e9 * seconds);
            while (now < until) step(target, stick, 10+random.nextInt(25), lag, noise);
        }
    }
    static void travel(boolean cr, double lag, double noise) {
        Rig r = new Rig(cr);
        for (int side : new int[]{1,-1}) {
            r.run(NONE, side, 6, lag, noise);
            check(r.angle*side > 80, "travel " + r.angle);
            double held = r.m.positionUs;
            r.run(NONE, 0, .5, lag, noise);
            check(r.m.positionUs == held && r.m.power == 0, "release");
            System.out.printf("%s lag %.0fms, noise %.2f, side %d: %.2f deg%n",
                    cr?"CR":"Servo",lag*1000,noise,side,r.angle);
        }
        for (double target : new double[]{0, 33, -45, 5, 75, -75, 85, -85, 0}) {
            r.run(target, 0, 5, lag, noise);
            check(Math.abs(r.angle-target)<2.5,"seek " + target + " got " + r.angle);
            check(r.m.settled(r.now), "false unlock " + target + " at " + r.angle);
        }
        r.step(179,0,20,lag,noise);
        int side = r.m.outOfReach;
        r.step(-179,0,20,lag,noise);
        check(side!=0 && side==r.m.outOfReach, "seam");
        double held = r.m.positionUs;
        r.step(NONE,0,20,lag,noise);
        check(r.m.positionUs == held && r.m.power == 0 && r.m.outOfReach==0, "target loss");
    }
    static void faults(boolean cr) {
        TurretMotion m = new TurretMotion(cr);
        m.start(0);
        for (long t=0;t<1_000_000_000L;t+=20_000_000L) m.update(t,0,NONE,1);
        check(m.fault == null && !m.ready && m.power==0 && m.positionUs==1260,"injector delay");
        m.update(2_100_000_000L,0,NONE,1);
        check(m.fault!=null,"timeout");
        for (double bad : new double[]{0, 3.3, Double.NaN, Double.POSITIVE_INFINITY, volts(30)}) {
            Rig r = new Rig(cr);
            r.m.update(r.now+=20_000_000L, bad, NONE,1);
            check(r.m.fault!=null && !r.m.ready && r.m.power==0,"bad signal");
            r.m.update(r.now+=20_000_000L, volts(0),NONE,1);
            check(r.m.fault!=null && r.m.power==0,"latch");
        }
        Rig r = new Rig(cr);
        for(int i=0;i<50;i++) r.m.update(r.now+=20_000_000L,volts(i*.2),NONE,0);
        check(r.m.fault!=null && r.m.fault.contains("drifting"), "idle creep");
        r = new Rig(cr);
        for(int i=0;i<80;i++) r.m.update(r.now+=20_000_000L,volts(0),NONE,i%5==0?0:1);
        check(r.m.positionUs<=1284, "ratcheting on a stuck encoder");
        r = new Rig(cr);
        r.m.update(r.now+=300_000_000L,volts(0),NONE,1);
        check(r.m.fault!=null,"delay");
        for (int i=0;i<2;i++) {
            r = new Rig(cr);
            for(int n=0;n<40;n++) r.m.update(r.now+=20_000_000L,volts(-n*i),NONE,1);
            check(r.m.fault!=null && r.m.power==0 && r.m.positionUs<=1284, "blocked/reversed");
        }
    }
    static class Fake {
        int writes, disables;
        double command;
        boolean broken;
        <T> T device(Class<T> type) {
            return type.cast(Proxy.newProxyInstance(type.getClassLoader(), new Class[]{type,PwmControl.class},
                    (self,method,args)->{
                        switch(method.getName()){
                            case "setPwmDisable": disables++; break;
                            case "setPower": case "setPosition":
                                if (broken) throw new IllegalStateException("lost");
                                writes++; command=(double)args[0]; break;
                        }
                        return null;
                    }));
        }
    }
    static void hardware(boolean cr) {
        Fake f = new Fake();
        Servo s = cr ? null : f.device(Servo.class);
        CRServo c = cr ? f.device(CRServo.class) : null;
        AnalogInput input=new AnalogInput(null,0) {
            @Override public double getVoltage() {return volts(0);}
        };
        if (cr) {
            try { new TurretAxis(null,c,input); throw new AssertionError("no CR calibration"); }
            catch (IllegalArgumentException expected) { check(f.writes==0,"CR lockout"); }
        }
        Properties calibration = new Properties();
        if (cr) {
            for (String value:new String[]{"", "NaN", "0", "9999", "1500"}) {
                calibration.setProperty("neutralUs", value);
                calibration.setProperty("leftSign", "0");
                try { new TurretAxis(s,c,input,calibration); throw new AssertionError("bad CR calibration"); }
                catch (IllegalArgumentException expected) { check(f.writes==0,"bad settings lockout"); }
            }
        }
        calibration.setProperty("neutralUs", "1500");
        calibration.setProperty("leftSign", "-1");
        TurretAxis a = new TurretAxis(s,c,input,calibration);
        check(f.writes==0,"INIT");
        a.start();
        check(f.writes==1 && f.command==(cr?0:.38),"startup pulse");
        long now=System.nanoTime();
        for(int i=0;i<20;i++) a.update(NONE,1,now+=20_000_000L);
        check(cr?f.command<0:f.command>.38, "direction");
        f.broken=true;
        a.update(NONE,1,now+=20_000_000L);
        check(f.disables==1 && a.motion.fault!=null,"write exception");
        a.stop();
        f.broken=false;
        calibration.setProperty("leftSign", "1");
        a=new TurretAxis(s,c,input,calibration);
        a.start();
        a.stop();
        int before=f.writes;
        a.update(NONE,1,System.nanoTime());
        check(f.disables==2 && before==f.writes,"STOP");
    }
    public static void main(String[] args) {
        for(boolean cr:new boolean[]{false,true}) {
            hardware(cr);
            faults(cr);
            for(double lag:new double[]{.025,.060,.1}) for(double noise:new double[]{0,.15})
                travel(cr,lag,noise);
        }
        MainTurretTeleOp.HiveSpot h = new MainTurretTeleOp.HiveSpot(0,0,80);
        h.notePose(100,0,0,0);
        h.onPicture(100,0,80,2,1,0,true);
        check(!h.isKnown(),"ignore down cell");
        h.onPicture(101,0,NONE,1,1,1,false);
        check(h.isKnown() && !h.distanceIsSure(0,0),"one tag");
        h.onPicture(102,1,80,2,NONE,1,false);
        h.onPicture(99,1,80,2,1,0,false);
        check(Math.abs(h.y())<.01, "stale and invalid frames");
        h.onPicture(103,0,50,2,1,1,false);
        check(h.distanceIsSure(0,0),"measured distance");
        h.reset();
        check(!h.isKnown(),"restart");
        System.out.println("All tests passed");
    }
}
