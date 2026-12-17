package org.firstinspires.ftc.teamcode.FinalTeleOp;

public final class TurretSignalTestRegression {
    static void check(boolean ok){ if (!ok) throw new AssertionError(); }
    public static void main(String[] args) {
        check(TurretSignalTest.NEUTRAL_US==1500);
        for (int test=0;test<7;test++) {
            TurretSignalTest.Gate gate=new TurretSignalTest.Gate();
            long t=0;
            for(int i=0;i<35;i++) check(!gate.update(t+=10000000L,0,true,true));
            for(int i=0;i<30;i++) check(!gate.update(t+=10000000L,.001,false,true));
            check(gate.update(t+=10000000L,.001,true,true));
            if(test==0) {
                for(int i=0;i<299;i++) check(gate.update(t+=10000000L,.001,true,true));
                check(!gate.update(t+=10000000L,0,true,true));
            } else {
                double v=test==1?1.222:test==2?Double.NaN:test==3?-.01:0;
                check(!gate.update(t+=test==4?120000000L:10000000L,v,test!=5,test!=6));
            }
            check(!gate.sending && gate.end!=null);
            for(int i=0;i<80;i++) check(!gate.update(t+=10000000L,0,i>40,true));
        }
        for(double v:new double[]{1.222,.003,Double.NaN,-.001}) {
            TurretSignalTest.Gate gate=new TurretSignalTest.Gate();
            check(!gate.update(0,v,false,true) && gate.end!=null);
        }
        System.out.println("Signal test passed: fresh press, release, STOP, timeout, delay, feedback, no restart");
    }
}
