package org.firstinspires.ftc.teamcode.FinalTeleOp;

public final class TurretReturnTest {
    static void check(boolean ok){ if(!ok) throw new AssertionError(); }
    static TurretReturnControl ready() {
        TurretReturnControl r=new TurretReturnControl();
        for(int t=0;t<=500;t+=10) check(r.update(t,2.863,false,true)==1500);
        check(r.update(510,2.863,true,false)==1500);
        check(r.update(520,2.863,false,true)==1420);
        return r;
    }
    public static void main(String[] args) {
        for(double bad:new double[]{0,Double.NaN,3.3,2.90,2.70}) {
            TurretReturnControl c=ready();
            check(c.update(530,bad,false,true)==0 && c.finished());
            check(c.update(540,2.863,false,true)==0);
        }
        check(ready().update(600,2.863,false,true)==0);
        check(ready().update(525,2.863,true,false)==1500);
        TurretReturnControl c=ready();
        for(int t=530;t<950;t+=10) c.update(t,2.863,false,true);
        check(c.finished() && c.pulse==0 && c.status.contains("No movement"));
        c=ready();
        for(int t=530;t<=1100;t+=5) {
            double v=2.863-.030*Math.min(1,Math.max(0,(t-580)/70.0));
            check(c.update(t,v,false,true)==(t<585?1420:1500));
        }
        check(c.update(1110,2.833,true,false)==1500);
        check(c.update(1120,2.833,false,true)==1420);
        c=new TurretReturnControl();
        double v=2.863;
        int pulses=0;
        for (int t=0;t<30000 && !c.finished();t+=5) {
            boolean hold=t%600>=450;
            int us=c.update(t,v,!hold,hold);
            if (us==1420) { check(hold); v-=.002; pulses++; }
        }
        check(c.finished() && c.status.contains("Inside travel") && pulses>0 && v>1.82 && v<=1.84);
        System.out.println("Return checks passed");
    }
}
