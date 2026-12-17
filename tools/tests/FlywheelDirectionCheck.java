package org.firstinspires.ftc.teamcode.Shared;
import com.qualcomm.robotcore.hardware.*;
import java.lang.reflect.Proxy;
public class FlywheelDirectionCheck {
    static class Wheel {
        double shaft, velocity;
        DcMotorSimple.Direction dir;
        DcMotorEx motor() {
            return (DcMotorEx) Proxy.newProxyInstance(getClass().getClassLoader(),new Class[]{DcMotorEx.class},(obj,method,args)->{
                switch(method.getName()) {
                    case "setDirection": dir=(DcMotorSimple.Direction)args[0]; return null;
                    case "setPower": shaft=(Double)args[0]*(dir==DcMotorSimple.Direction.REVERSE?-1:1); return null;
                    case "getVelocity": return velocity*(dir==DcMotorSimple.Direction.REVERSE?-1:1);
                    default: return null;
                }
            });
        }
    }
    static void check(boolean ok,String s){if(!ok)throw new AssertionError(s);}
    public static void main(String[] args) throws Exception {
        Wheel r=new Wheel(),l=new Wheel();
        VoltageSensor sensor=(VoltageSensor)Proxy.newProxyInstance(VoltageSensor.class.getClassLoader(),new Class[]{VoltageSensor.class},(obj,m,a)->12.5);
        FlywheelControl c=new FlywheelControl(r.motor(),l.motor(),new Battery(sensor));
        check(r.dir==DcMotorSimple.Direction.REVERSE && l.dir==r.dir,"both reversed");
        check(r.shaft==0 && l.shaft==0,"init stopped");
        for(double target:new double[]{3000,900,-1600,900}){
            c.setTarget(target);
            for(int i=0;i<5;i++){Thread.sleep(15); c.update();}
            check(r.shaft*target<0 && l.shaft*target<0,"output direction "+target);
            r.velocity=l.velocity=-Math.signum(target)*450;
            c.update();
            check(c.rightVelocity()*target>0 && c.leftVelocity()*target>0,"feedback sign");
            c.stop();
            check(r.shaft==0 && l.shaft==0,"STOP");
            r.velocity=l.velocity=0;
        }
        System.out.println("Both wheels reversed. Init, full speed, regulated speed, outtake, feedback signs and STOP passed.");
    }
}
