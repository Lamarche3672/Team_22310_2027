package org.firstinspires.ftc.teamcode.FinalTeleOp;
import java.nio.file.*;
class SweepReplay {
  public static void main(String[] args)throws Exception {
    TurretMotion m=new TurretMotion(true);
    long now=1_000_000_000L, prev=0;
    m.start(now);
    int line=0, resets=0, held=0, verified=0;
    for(String raw:Files.readAllLines(Paths.get(args[0]))) {
      if(++line<18)continue;
      String[] r=raw.split(",",-1);
      long ms=Long.parseLong(r[0]);
      double stick=Double.parseDouble(r[8]);
      if (prev>0) now += line>82 ? Math.round(Double.parseDouble(r[12])*1e6) : (ms-prev)*1000000L;
      prev=ms;
      m.update(now,Double.parseDouble(r[1]),Double.NaN,stick);
      if (m.fault!=null) throw new AssertionError(line+" "+m.fault+" v="+r[1]+" dt="+r[12]+" rot="+m.rotation);
      if (m.crossedReset)resets++;
      if (m.verifiedStep)verified++;
      if (m.checkingReset()) {
        if (m.power!=0) throw new AssertionError("outlier powered");
        held++;
      }
      if (line>142 && line<147)System.out.println(line+" v="+r[1]+" power="+m.power+" degrees="+m.rotation+" resetHold="+m.checkingReset());
      if (line>=145 && m.power!=0) throw new AssertionError("nonzero after stick release");
    }
    System.out.println("rows="+line+" ready="+m.ready+" resets="+resets+" held="+held+" verified="+verified+" net="+m.rotation);
    if (held!=1 || resets!=2 || !m.ready) throw new AssertionError("reset handling");
  }
}
