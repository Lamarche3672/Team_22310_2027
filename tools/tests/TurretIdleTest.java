package org.firstinspires.ftc.teamcode.FinalTeleOp;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import java.util.Properties;
import java.nio.file.Files;
import java.nio.file.Paths;
import static org.firstinspires.ftc.teamcode.FinalTeleOp.TurretTest.*;

public class TurretIdleTest {
    final Fake f = new Fake();
    double v=1.222;
    long t;
    final TurretAxis axis;
    TurretIdleTest() {
        Properties p=new Properties();
        p.setProperty("neutralUs","1500");
        p.setProperty("leftSign","1");
        axis=new TurretAxis(null,f.device(CRServo.class),new AnalogInput(null,0){
            @Override public double getVoltage(){return v;}
        },p);
        axis.start();
        t=System.nanoTime();
    }
    void step(double sample,int ms,double stick) {
        v=sample;
        axis.update(NONE,stick,t+=ms*1000000L);
    }
    static void replay(String file,boolean transientOnly) throws Exception {
        TurretIdleTest r=new TurretIdleTest();
        long prev=0;
        boolean checked=false;
        int writes=-1;
        for(String line:Files.readAllLines(Paths.get(file))) {
            if(line.startsWith("ms,")) continue;
            String[] a=line.split(",",-1);
            long time=Long.parseLong(a[0]);
            r.step(Double.parseDouble(a[1]),prev==0?1:(int)(time-prev),0);
            prev=time;
            checked |= r.axis.motion.checkingIdle();
            if(r.axis.motion.parked && writes<0) writes=r.f.writes;
            if(writes>=0) check(!r.f.enabled && writes==r.f.writes,"output resumed");
            if(r.f.writes>0) check(r.f.command==1500,"motion commanded");
        }
        if(transientOnly) {
            check(checked && r.axis.motion.parked && !r.axis.motion.checkingIdle() &&
                  r.axis.motion.ready && r.axis.motion.fault==null,"failed recovery: "+r.axis.motion.fault);
            r.step(1.236,20,1);
            check(r.f.enabled && r.f.command>1500,"fresh manual");
        } else check(r.axis.motion.fault!=null && !r.f.enabled,"uncontained movement");
        System.out.println(file+" -> "+(transientOnly?"off, recovered, fresh manual accepted":r.axis.motion.fault));
    }
    public static void main(String[] args) throws Exception {
        for(int i=0;i<args.length;i++) replay(args[i],i==0);
        for(int c=0;c<10;c++) {
            TurretIdleTest r=new TurretIdleTest();
            r.f.stuckOn=c==0;
            for(int i=0;i<60;i++) r.step(1.222,20,0);
            if(c==0) {
                check(!r.axis.motion.ready && r.axis.motion.fault.contains("unconfirmed"),"failed disable");
                continue;
            }
            int writes=r.f.writes;
            check(!r.f.enabled && r.axis.motion.parked,"idle");
            if(c<6) {
                r.step(1.251,20,1);
                check(r.axis.motion.checkingIdle() && !r.f.enabled,"pause");
                if(c==1) r.axis.stop();
                for(int i=0;i<45;i++) r.step(c==2?1.251:c==3?0:c==4?1.32:1.222,c==5?150:20,1);
                check(r.f.writes==writes && !r.f.enabled,"no wake after fault/stop");
                if(c!=1) check(r.axis.motion.fault!=null,"persistent, missing, large or delayed");
            } else {
                int side=c%2==0?1:-1;
                r.step(1.222,20,side);
                check((r.f.command-1500)*side>0 && r.f.enabled,"sign");
                r.step(1.222,20,0);
                check(r.f.command==1500,"neutral on release");
                for(int i=0;i<25;i++)r.step(1.222,20,0);
                check(!r.f.enabled && r.axis.motion.parked,"park after brake");
                if(c>=8) {
                    r.axis.update(35*side,0,r.t+=20000000L);
                    check(r.f.enabled && (r.f.command-1500)*side>0,"aim after idle");
                }
                r.axis.stop();
                check(!r.f.enabled,"STOP");
            }
        }
        System.out.println("Idle, off verification, signal loss, drift, STOP, manual both ways and aim passed");
    }
}
