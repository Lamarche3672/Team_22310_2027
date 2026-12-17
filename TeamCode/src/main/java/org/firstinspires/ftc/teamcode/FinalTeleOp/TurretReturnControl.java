package org.firstinspires.ftc.teamcode.FinalTeleOp;

/** Retrace only the known high-voltage arc, stopping inside the normal range. */
final class TurretReturnControl {
    private enum Phase { CHECK, RELEASE, READY, STEP, SETTLE, DONE, FAULT }
    private Phase phase = Phase.CHECK;
    private long last, since;
    private double anchor = Double.NaN, previous = Double.NaN;
    private boolean releasedEarly;
    private int steps;
    String status = "Checking angle. Release controls.";
    int pulse;

    private int finish(String message, boolean success) {
        status = message;
        phase = success ? Phase.DONE : Phase.FAULT;
        return pulse = 0;
    }

    boolean finished() { return phase == Phase.FAULT || phase == Phase.DONE; }

    int update(long ms, double v, boolean released, boolean held) {
        if (finished()) return 0;
        if (last != 0 && (ms < last || ms-last > 70)) return finish("Feedback delayed",false);
        last = ms;
        if (!(v >= 1.50 && v <= 2.95)) return finish("Outside return range",false);
        if (Math.abs(v-previous)>.050) return finish("Angle jumped",false);
        previous = v;
        if (v <= 1.84) return finish("Inside travel. STOP, then use MANUAL.",true);
        if (!Double.isFinite(anchor)) {
            anchor = v;
            since = ms;
        }
        double travel = anchor-v;
        if (travel < -.012) return finish("Wrong direction",false);
        if (travel > .080) return finish("Step too large",false);
        pulse = 1500;
        switch (phase) {
            case CHECK:
            case READY:
            case RELEASE:
                if (Math.abs(travel)>.012) return finish("Motion at neutral",false);
                if (phase == Phase.CHECK && ms-since >= 350) phase=Phase.RELEASE;
                if (phase == Phase.RELEASE) {
                    status = "Release bumper and D-pad";
                    if (released) phase=Phase.READY;
                }
                if (phase==Phase.READY) {
                    status = "Clear path only. G1 left bumper + D-pad RIGHT for one step.";
                    if (held && !released) {
                        phase=Phase.STEP;
                        anchor=v;
                        since=ms;
                        pulse=1420;
                        status="Stepping right";
                    }
                }
                break;
            case STEP:
                if (held && ms-since < 65 && travel < .022) pulse=1420;
                else {
                    releasedEarly = !held && ms-since<50;
                    phase=Phase.SETTLE;
                    since=ms;
                    status="Checking stop";
                }
                break;
            case SETTLE:
                if (ms-since>=300) {
                    if (travel<.007 && !releasedEarly) return finish("No movement. STOP and inspect drive.",false);
                    if (++steps>=60) return finish("Step limit. STOP and inspect.",false);
                    anchor=v;
                    phase=Phase.RELEASE;
                    status="Release bumper and D-pad";
                }
                break;
            default: return 0;
        }
        return pulse;
    }
}
