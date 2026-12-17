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
    static double fullVolts(double angle) {
        double a=TurretMotion.wrap(angle);
        if (Math.abs(a)<=90) return volts(a);
        if (a>90) return 2.029+(a-90)*.834/90;
        return (2.863+(a+180)*.841/90)%3.30;
    }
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
            m.update(now, cr?fullVolts(measured):volts(measured), target, stick);
            double dt = ms/1000.0;
            check(m.fault == null, "fault " + m.fault + " at " + angle + " cr=" + cr);
            check(Double.isFinite(m.positionUs) && m.positionUs >= 500 && m.positionUs <= 2500, "pwm");
            check(Double.isFinite(m.power) && Math.abs(m.power) <= (cr && !Double.isFinite(target) && Math.abs(stick)>.75 ? 225.0 : 150.0)/350, "power");
            if (cr) {
                speed += (m.power*380-speed)*(1-Math.exp(-dt/lag));
                angle += speed*dt;
            } else {
                double wanted = (m.positionUs-1260) * (m.positionUs < 1260 ? .12 : .22);
                angle += (wanted-angle)*(1-Math.exp(-dt/lag));
            }
            maxAngle = Math.max(maxAngle, Math.abs(angle));
            if (!cr) check(maxAngle < 90, "arc " + maxAngle);
        }
        void run(double target, double stick, double seconds, double lag, double noise) {
            long until = now + Math.round(1e9 * seconds);
            while (now < until) step(target, stick, 10+random.nextInt(25), lag, noise);
        }
    }
    static void travel(boolean cr, double lag, double noise) {
        Rig r = new Rig(cr);
        for (int side : new int[]{1,-1}) {
            double before=r.angle;
            r.run(NONE, side, 6, lag, noise);
            check(cr ? (r.angle-before)*side > 720 : r.angle*side > 80, "travel " + r.angle);
            double held = r.m.positionUs;
            r.run(NONE, 0, .5, lag, noise);
            check(r.m.positionUs == held && r.m.power == 0, "release");
            System.out.printf("%s lag %.0fms, noise %.2f, side %d: %.2f deg%n",
                    cr?"CR":"Servo",lag*1000,noise,side,r.angle);
        }
        double[] targets = cr ? new double[]{0,33,-45,5,75,-75,85,-85,-130,-140,175,-175,179,-179,0}
                : new double[]{0,33,-45,5,75,-75,85,-85,0};
        for (double target : targets) {
            r.run(target, 0, 5, lag, noise);
            check(Math.abs(TurretMotion.wrap(r.angle-target))<2.5,"seek " + target + " got " + r.angle);
            check(r.m.settled(r.now), "false unlock " + target + " at " + r.angle);
        }
        r.step(179,0,20,lag,noise);
        int side = r.m.outOfReach;
        r.step(-179,0,20,lag,noise);
        check(cr ? side==0 && r.m.outOfReach==0 : side!=0 && side==r.m.outOfReach, "seam");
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
            if (cr && i==0) {
                check(r.m.blockedSide==1 && r.m.power==0, "blocked direction");
                for(int n=0;n<40;n++) r.m.update(r.now+=20000000L,volts(0),NONE,-1);
            }
            check(r.m.fault!=null && r.m.power==0 && r.m.positionUs<=1284, "blocked/reversed");
        }
    }
    static class Fake {
        int writes, disables;
        double command;
        boolean broken, enabled, stuckOn;
        <T> T device(Class<T> type) {
            return type.cast(Proxy.newProxyInstance(type.getClassLoader(), new Class[]{type,PwmControl.class},
                    (self,method,args)->{
                        switch(method.getName()){
                            case "setPwmDisable": disables++; enabled=stuckOn; break;
                            case "isPwmEnabled": return enabled;
                            case "setPulseWidth": case "setPosition":
                                if (broken) throw new IllegalStateException("lost");
                                enabled=true; writes++; command=(double)args[0]; break;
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
        check(cr ? f.writes==0 : f.writes==1 && f.command==.38,"startup output");
        long now=System.nanoTime();
        for(int i=0;i<32;i++) a.update(NONE,1,now+=20_000_000L);
        check(cr?f.command<1500 && f.command>=1350:f.command>.38, "direction");
        f.broken=true;
        a.update(NONE,1,now+=20_000_000L);
        check(f.disables==(cr?2:1) && a.motion.fault!=null,"write exception");
        a.stop();
        f.broken=false;
        calibration.setProperty("leftSign", "1");
        a=new TurretAxis(s,c,input,calibration);
        a.start();
        if (cr) {
            now=System.nanoTime();
            for(int i=0;i<15;i++) a.update(NONE,0,now+=20_000_000L);
        }
        a.stop();
        if (cr) check(f.command==1500,"stop pulse");
        int before=f.writes;
        a.update(NONE,1,System.nanoTime());
        check(f.disables==(cr?4:2) && before==f.writes,"STOP");
    }
    static void endRecovery() {
        for (int side : new int[]{1,-1}) {
            TurretMotion m = new TurretMotion(true);
            m.start(0);
            long t=0;
            double start = TurretMotion.degrees(1.507)*side;
            double end = TurretMotion.degrees(1.926)*side;
            for(int i=0;i<20;i++) m.update(t+=20000000L,volts(start),NONE,0);
            for(int i=0;i<=50;i++) m.update(t+=20000000L,volts(start+(end-start)*i/50),NONE,side);
            for(int i=0;i<70;i++) m.update(t+=20000000L,volts(end),NONE,side);
            check(m.ready && m.fault==null && m.blockedSide==side && m.power==0,"end block");
            for(int i=0;i<8;i++) m.update(t+=20000000L,volts(end),NONE,side);
            check(m.power==0,"no repeated push");
            m.update(t+=20000000L,volts(end),NONE,-side);
            check(m.power*side<0,"escape blocked end");
            for(int i=1;i<30;i++) m.update(t+=20000000L,volts(end-side*i),NONE,-side);
            check(m.blockedSide==0 && m.fault==null && Math.abs(m.power)>.24,"recover full speed");
            m.update(t+=20000000L,volts(end-side*30),NONE,0);
            check(m.power==0,"release to neutral");
        }
    }

    // Exercise delayed readings and a servo that does not turn at small pulse offsets.
    static void delayedCR(int dt, int delay, double gain) {
        TurretMotion m=new TurretMotion(true);
        m.start(0);
        long t=0;
        double x=TurretMotion.degrees(1.507), speed=0, peak=0;
        double[] history=new double[delay];
        java.util.Arrays.fill(history,x);
        for(int i=0;i<20;i++) m.update(t+=20000000L,volts(x),NONE,0);
        int index=0;
        for (int side:new int[]{1,-1,1}) {
            double before=x;
            for (int i=0;i<5000/dt;i++) {
                double sensor=history[index];
                history[index]=x;
                index=(index+1)%delay;
                m.update(t+=dt*1000000L,fullVolts(sensor),NONE,side);
                check(m.fault==null,"delayed "+dt+" "+delay+" "+gain+" "+m.fault+" x="+x+" read="+sensor);
                double us=350*m.power;
                double target=Math.signum(us)*Math.max(0,Math.abs(us)-54)*gain;
                speed+=(target-speed)*(1-Math.exp(-dt/22.0));
                x+=speed*dt/1000;
                peak=Math.max(peak,Math.abs(x));
                check(m.outOfReach==0 && m.blockedSide==0,"unexpected limit");
            }
            check(side*(x-before)>540,"not enough travel "+x);
        }
        System.out.printf("CR delay %dms, gain %.1f, peak %.2f%n",dt*delay,gain,peak);
    }

    static void fullCircle() {
        for (double a : new double[]{-180,-179,-135,-90,0,90,179,180,270,440}) {
            check(Math.abs(TurretMotion.wrap(TurretMotion.continuousDegrees(fullVolts(a))-a))<.001,"map "+a);
        }
        for (int side:new int[]{-1,1}) {
            TurretMotion m=new TurretMotion(true);
            m.start(0);
            long t=0;
            for(int n=0;n<20;n++) m.update(t+=20000000L,n%2==0?2.862:2.864,NONE,0);
            check(m.ready && Math.abs(m.angle)>179,"backwards INIT");
            m.update(t+=20000000L,2.863,-side*170.0,0);
            check(m.power*side>0 && m.outOfReach==0,"short route at rear");
            for(int n=1;n<=1080;n++) {
                m.update(t+=15000000L,fullVolts(180+side*n),NONE,side);
                check(m.fault==null && m.ready,"multiple turns "+n+" "+m.fault);
            }
            check(Math.abs(m.rotation-side*1080)<1,"net turns");
        }
        TurretMotion m=new TurretMotion(true);
        m.start(0);
        long t=0;
        for(int n=0;n<20;n++) m.update(t+=20000000L,3.28,NONE,0);
        m.update(t+=20000000L,0,NONE,1);
        check(m.power==0 && m.fault==null,"neutral on seam");
        m.update(t+=20000000L,.019,NONE,1);
        check(m.power>0 && m.fault==null,"recover seam");
        for(int n=0;n<6;n++) m.update(t+=20000000L,0,NONE,1);
        check(m.power==0 && m.fault!=null,"persistent zero");
        System.out.println("Backward start, shortest route, three turns each way and rail loss passed");
    }

    // The last accepted angle (-142.65) implies 3.212 V immediately before
    // the recorded 0.068 V sample. Exercise both directions at short loop times.
    static void sensorReset() {
        for(int sign:new int[]{1,-1}) for(int ms:new int[]{8,12,20,30}) {
            TurretMotion m=new TurretMotion(true);
            m.start(0);
            long t=0;
            double start=sign>0 ? 3.122 : .158;
            for(int i=0;i<20;i++) m.update(t+=20000000L,start,NONE,0);
            for(int i=0;i<=5;i++) m.update(t+=ms*1000000L,start+sign*i*.018,NONE,sign);
            m.update(t+=ms*1000000L,sign>0?.068:3.212,NONE,sign);
            check(m.fault==null && m.power*sign>0,"live reset "+sign+" "+ms+"ms: "+m.fault);
            check(sign*m.rotation>24 && sign*m.rotation<29,"reset total");
            m.update(t+=ms*1000000L,sign>0?.105:3.175,NONE,0);
            check(m.fault==null && m.power==0,"stop after reset");
        }
        for (double bad:new double[]{.068,.6,1.8,Double.NaN}) {
            TurretMotion m=new TurretMotion(true);
            m.start(0);
            long t=0;
            for(int i=0;i<20;i++) m.update(t+=20000000L,3.212,NONE,0);
            m.update(t+=10000000L,bad,NONE,0);
            check(m.fault!=null && m.power==0,"uncommanded jump "+bad);
        }
    }

    static void rejectFalseReset() {
        for(int sign:new int[]{1,-1}) {
            TurretMotion m=new TurretMotion(true);
            m.start(0);
            long t=0;
            double from=sign>0 ? .068 : 3.212;
            for(int i=0;i<20;i++) m.update(t+=20000000L,from,NONE,0);
            m.update(t+=10000000L,from,NONE,sign);
            m.update(t+=10000000L,sign>0 ? 3.212 : .068,NONE,sign);
            check(m.fault!=null && m.power==0,"opposite reset must stop");
        }
        TurretMotion m=new TurretMotion(true);
        m.start(0);
        long t=0;
        for(int i=0;i<20;i++) m.update(t+=20000000L,3.05,NONE,0);
        for(int i=0;i<6;i++) m.update(t+=10000000L,3.05+i*.02,NONE,1);
        m.update(t+=10000000L,.29,NONE,1);
        check(m.fault!=null && m.power==0,"excess reset must stop");
    }

    static void startupReplay() {
        for (int scenario=0;scenario<7;scenario++) {
            Fake f=new Fake();
            double[] v={.347};
            AnalogInput input=new AnalogInput(null,0) {
                @Override public double getVoltage() {return v[0];}
            };
            Properties settings=new Properties();
            settings.setProperty("neutralUs","1500");
            settings.setProperty("leftSign","1");
            TurretAxis axis = new TurretAxis(null,f.device(CRServo.class),input,settings);
            axis.start();
            long t=System.nanoTime();
            for(int n=0;n<14;n++) axis.update(NONE,0,t+=20_000_000L);
            check(f.writes==1 && f.command==1500,"first neutral after baseline");
            v[0]=scenario==1 ? .45 : .385;
            axis.update(NONE,0,t+=42090000L);
            check(f.disables==2 && axis.motion.fault!=null && f.command==1500,"42ms cutoff");
            int writes=f.writes;
            if (scenario==2) v[0]=0;
            if (scenario==3) axis.stop();
            for (int i=0;i<35;i++) {
                if (scenario==4) v[0]=i%2==0 ? .38 : .36;
                axis.update(NONE,0,t+=20000000L,i==3);
            }
            check(writes==f.writes,"no spontaneous retry");
            axis.update(NONE,1,t+=20000000L,true);
            axis.update(0,0,t+=20000000L,true);
            check(writes==f.writes,"no retry with stick or aim request");
            axis.update(NONE,0,t+=20000000L,true);
            if (scenario>=1 && scenario<=4) {
                check(writes==f.writes && axis.motion.fault!=null,"locked "+scenario);
                continue;
            }
            check(f.writes==writes+1 && f.command==1500 && !axis.motion.ready,"neutral only");
            if (scenario==5) {
                v[0]=.347;
                axis.update(NONE,0,t+=42090000L);
                writes=f.writes;
                for (int i=0;i<40;i++) axis.update(NONE,0,t+=20000000L,true);
                check(f.disables==3 && f.writes==writes && !axis.motion.watchNeutral,"no second retry");
                continue;
            }
            for(int i=0;i<14;i++) axis.update(NONE,0,t+=20000000L);
            check(f.command==1500 && axis.motion.ready,"steady neutral");
            if (scenario==6) {
                for (int i=0;i<22;i++) axis.update(NONE,0,t+=20000000L);
                v[0]=.422;
                axis.update(NONE,0,t+=20000000L);
                check(!axis.motion.watchNeutral && f.disables==3 && axis.motion.fault.contains("drifting"),"idle drift lock");
            } else {
                axis.update(NONE,-1,t+=20000000L);
                check(f.command<1500 && f.disables==2,"manual after recheck");
            }
            axis.stop();
        }
        System.out.println("Startup log replay, passive checks, STOP, single recheck and idle lock passed");
    }

    static void manualSweep() {
        for (int side:new int[]{-1,1}) {
            for(int scenario=0;scenario<4;scenario++) {
                Rig r=new Rig(true);
                TurretMotion m=r.m;
                double x=0;
                for(int i=1;i<=80;i++) {
                    x=i*side*4.0;
                    m.update(r.now+=20_000_000L,fullVolts(x),NONE,side);
                    check(m.fault==null && m.power*side>0,"continuous sweep");
                    if(i<=22) check(Math.abs(m.power)*350<=150,"no boost in short arc");
                }
                check(Math.abs(m.power*350-side*225)<.01,"full sweep speed");
                if(scenario==0) {
                    m.update(r.now+=20_000_000L,fullVolts(x),NONE,0);
                    check(m.power==0 && !m.fastSweep,"instant release");
                } else if(scenario==1) {
                    m.update(r.now+=20_000_000L,fullVolts(x),NONE,-side);
                    check(m.power==0,"coast before reversal");
                } else if(scenario==2) {
                    m.update(r.now+=90_000_000L,fullVolts(x),NONE,side);
                    check(m.power==0 && m.fault!=null,"delayed fast feedback");
                } else {
                    for(int i=0;i<12;i++) {
                        m.update(r.now+=20_000_000L,fullVolts(x),NONE,side);
                        if(i>=1) check(!m.fastSweep,"drop boost on stalled reading");
                    }
                    check(m.power==0 && m.blockedSide==side,"stop on stall");
                }
            }
            // Observed 1.351 -> 1.307 V spring-back with stick held.
            Rig r=new Rig(true);
            TurretMotion m=r.m;
            double stop=side>0?14.39:-59.52;
            for(int i=1;i<=20;i++) m.update(r.now+=20_000_000L,volts(stop*i/20),NONE,side);
            for(int i=0;i<14;i++) m.update(r.now+=20_000_000L,volts(stop),NONE,side);
            double bounce=stop-side*4.9;
            for(int i=0;i<15;i++) {
                m.update(r.now+=20_000_000L,volts(bounce),NONE,side);
                check(m.blockedSide==side && m.power==0,"rebound cannot re-arm");
            }
            m.update(r.now+=20_000_000L,volts(bounce),0,0);
            check(m.power==0 && m.blockedSide==side,"auto cannot clear stall");
            m.update(r.now+=20_000_000L,volts(bounce),NONE,-side);
            check(m.power*side<0 && m.blockedSide==side,"back away: "+m.fault+" power="+m.power+" blocked="+m.blockedSide);
            m.update(r.now+=20_000_000L,volts(bounce-4*side),NONE,-side);
            check(m.blockedSide==0 && m.fault==null,"unblocked by measured retreat");
        }
        System.out.println("Fast sweeps both directions, short arc, release, lag, stall and rebound passed");
    }

    static void fastFeedback() {
        // Last trace: 2.185 -> 2.030 -> 1.909 V in 61 ms. Last interval 13.30 ms.
        double first=TurretMotion.continuousDegrees(2.185);
        double middle=TurretMotion.continuousDegrees(2.030);
        double last=TurretMotion.continuousDegrees(1.909);
        for (int side : new int[]{-1,1}) for (int test=0;test<6;test++) {
            TurretMotion m=new TurretMotion(true);
            long t=0;
            m.start(t);
            double origin=test==2 ? first+13 : first;
            double x=-side*(origin+160);
            for (int i=0;i<18;i++) m.update(t+=20_000_000L,fullVolts(x),NONE,0);
            for (int i=1;i<=40;i++) m.update(t+=14_000_000L,fullVolts(x+i*side*4),NONE,side);
            check(m.fastSweep,"fast before jitter");
            for (int i=1;i<=3;i++) {
                double a=origin+(middle-origin)*i/3;
                m.update(t+=15_900_000L,fullVolts(-side*a),NONE,side);
            }
            check(m.fastSweep && m.fault==null,"pre-jump");
            double end=test==1 ? last-6 : test==3 ? middle+(middle-last) : last;
            m.update(t+=13_300_000L,fullVolts(-side*end),NONE,test==4?0:side);
            if (test>=1 && test<=3) {
                check(m.fault!=null && m.power==0,"unsafe jump "+test);
            } else {
                check(m.fault==null,"measured fast step "+side);
                if (test==4) check(m.power==0,"release during jitter");
                else check(m.power*side>0,"keep turning");
                if (test==5) {
                    m.update(t+=13_300_000L,fullVolts(-side*(last-(middle-last))),NONE,side);
                    check(m.fault!=null && m.power==0,"no repeated exceptions");
                }
            }
        }
        System.out.println("Recorded fast step, mirror, release, overspeed, reverse and repeated jumps passed");
    }

    static void passiveStart() {
        for(int scenario=0;scenario<6;scenario++) {
            Fake f=new Fake();
            double[] v={1.415};
            AnalogInput input=new AnalogInput(null,0) {
                @Override public double getVoltage() {return v[0];}
            };
            Properties settings=new Properties();
            settings.setProperty("neutralUs","1500");
            settings.setProperty("leftSign","1");
            TurretAxis axis = new TurretAxis(null,f.device(CRServo.class),input,settings);
            axis.start();
            long t=System.nanoTime();
            double[] recorded={1.415,1.385,1.377,1.368};
            for(int i=0;i<120;i++) {
                v[0]=recorded[Math.min(i,3)];
                if(scenario==1) v[0]=1.3+(i%2)*.02;
                if(scenario==2 && i<16) v[0]=0;
                if(scenario==3 && i==4) axis.stop();
                if(scenario==4 && i>=5) v[0]=0;
                if(scenario==5 && i>=20) v[0]=1.415;
                axis.update(NONE,0,t+=20_000_000L);
                if(i<12 || scenario==1 || scenario==3 || scenario==4)
                    check(f.writes==0,"unexpected startup PWM "+scenario);
                if(f.writes>0) check(f.command==1500,"neutral only");
            }
            if(scenario==0 || scenario==2) check(axis.motion.ready && !axis.checkingBaseline(),"settled "+scenario);
            else if(scenario!=3) check(axis.motion.fault!=null && !axis.motion.ready,"startup failure "+scenario);
        }
        System.out.println("Passive startup, injector wake, STOP, loss and powered drift passed");
    }

    static void resetOutlier() {
        // Real trace: 3.212 -> 2.918 -> .108 V. Only the middle sample reverses.
        for(int side:new int[]{1,-1}) for(int test=0;test<7;test++) {
            TurretMotion m=new TurretMotion(true);
            long t=0;
            m.start(t);
            double end=TurretMotion.continuousDegrees(side>0?3.212:.088);
            double origin=end-side*180;
            for(int i=0;i<20;i++) m.update(t+=20_000_000L,fullVolts(origin),NONE,0);
            for(int i=1;i<=36;i++) m.update(t+=14_000_000L,fullVolts(origin+side*i*5),NONE,side);
            check(m.fastSweep,"approaching sensor reset");
            double at=m.rotation;
            m.update(t+=13_470_000L,side>0?2.918:.382,NONE,side);
            check(m.checkingReset() && m.fault==null && m.power==0 && at==m.rotation,"neutral on outlier");
            double v=test==1?2.918:test==2?Double.NaN:test==3?.26:.108;
            m.update(t+=(test==4?50_000_000L:20_680_000L),side>0?v:3.3-v,NONE,test==5?0:test==6?-side:side);
            if (test>0 && test<5) check(m.fault!=null && m.power==0,"invalid crossing "+test);
            else {
                check(m.fault==null && m.crossedReset && Math.abs((m.rotation-at)*side-21)<.2,"trusted rotation");
                check(test==0 ? m.power*side>0 && !m.fastSweep : m.power==0,"fresh ramp, release or reverse");
            }
        }
        System.out.println("Reset outlier both ways, unconfirmed, lost, delayed, release and reverse passed");
    }

    static void mixedReset() {
        // 0.051 -> 2.170 -> 3.100 -> 3.058 V on the third crossing of a fast right turn.
        for(int side:new int[]{-1,1}) for(int test=0;test<10;test++) {
            TurretMotion m = new TurretMotion(true);
            long t=0;
            m.start(t);
            double origin=TurretMotion.continuousDegrees(side<0?.051:3.249)-side*180;
            for(int i=0;i<20;i++) m.update(t+=20_000_000L,fullVolts(origin),NONE,0);
            for(int i=1;i<=36;i++) m.update(t+=14_000_000L,fullVolts(origin+side*i*5),NONE,side);
            double at=m.rotation;
            m.update(t+=12_670_000L,side<0?2.170:1.130,NONE,side);
            check(m.checkingReset() && m.power==0 && at==m.rotation,"pause at mixed voltage");
            double across=test==1?2.17:test==2?0:test==3?2.96:3.10;
            m.update(t+=(test==4?50_000_000L:14_660_000L),side<0?across:3.3-across,NONE,side);
            check(m.power==0,"second reading neutral");
            if(test>=1 && test<=4) {
                check(m.fault!=null,"bad first confirmation");
                continue;
            }
            check(m.fault==null && m.checkingReset() && m.crossedReset,"confirm across reset");
            double next=test==5?3.15:test==6?Double.NaN:3.058;
            m.update(t+=(test==7?60_000_000L:29_300_000L),side<0?next:3.3-next,NONE,test==8?0:test==9?-side:side);
            if(test>=5 && test<=7) check(m.fault!=null && m.power==0,"bad second confirmation");
            else {
                check(m.fault==null && !m.checkingReset() && Math.abs((m.rotation-at)*side-31.36)<.15,"valid reset");
                check(test==0 ? m.power*side>0 && !m.fastSweep : m.power==0,"release or reverse");
            }
        }
        System.out.println("Mixed reset, both directions, delayed, invalid, release and reversal passed");
    }

    static void disarmedStart() {
        for(int scenario=0;scenario<6;scenario++) {
            Fake f=new Fake();
            double[] v={2.881};
            AnalogInput input=new AnalogInput(null,0) {
                @Override public double getVoltage() { return v[0]; }
            };
            Properties p=new Properties();
            p.setProperty("neutralUs","1500");
            p.setProperty("leftSign","1");
            int n=scenario;
            TurretAxis a=new TurretAxis(null,f.device(CRServo.class),input,p,new TurretAxis.OffCheck(){
                public boolean disabled(){return !f.enabled && n!=4;}
                public boolean neutral(int pulse){return n!=3 && f.enabled && pulse==1500;}
            });
            a.standby();
            long t=System.nanoTime();
            for(int i=0;i<150;i++) {
                a.armInput(t,true,true);
                a.update(0,1,t+=20_000_000L);
            }
            a.armInput(t,false,true);
            a.armInput(t,true,false);
            a.armInput(t,true,true);
            check(f.writes==0 && !f.enabled,"no startup pulse or held button");
            if(scenario==1) a.stop();
            a.armInput(t,false,true);
            a.armInput(t,true,true);
            for(int i=0;i<60;i++) {
                if(scenario==2 && i>=15) v[0]=2.827;
                a.update(NONE,0,t+=20_000_000L);
            }
            if(scenario==1 || scenario==4) check(f.writes==0,"stop or unverified output");
            else if(scenario==2 || scenario==3) check(!f.enabled && a.motion.fault!=null,"startup lock");
            else check(a.motion.ready && !f.enabled && f.command==1500,"neutral verified and idle");
            if(scenario==5) {
                a.update(NONE,1,t+=20_000_000L);
                check(f.enabled && f.command>1500,"fresh control");
                a.stop();
                check(!f.enabled && f.command==1500,"brake before shutdown");
            }
        }
        System.out.println("Disarmed start, deliberate click, STOP, readback and neutral drift passed");
    }

    public static void main(String[] args) {
        mixedReset();
        disarmedStart();
        resetOutlier();
        passiveStart();
        fastFeedback();
        manualSweep();
        startupReplay();
        sensorReset();
        rejectFalseReset();
        fullCircle();
        endRecovery();
        for (int dt : new int[]{10,20,30}) for (double gain:new double[]{1.5,2.5,3.5})
            for(int lag:new int[]{60,90}) delayedCR(dt,lag/dt,gain);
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
