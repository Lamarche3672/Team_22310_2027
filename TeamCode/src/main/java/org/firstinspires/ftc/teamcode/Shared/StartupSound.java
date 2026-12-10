package org.firstinspires.ftc.teamcode.Shared;

import android.content.Context;

import com.qualcomm.ftccommon.FtcEventLoop;
import com.qualcomm.ftccommon.SoundPlayer;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerImpl;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerNotifier;

import org.firstinspires.ftc.ftccommon.external.OnCreateEventLoop;
import org.firstinspires.ftc.teamcode.R;

/**
 * The robot's startup sound: a metal pipe clang the first time any OpMode is INITed after the
 * robot is turned on or new code is uploaded.
 *
 * The Control Hub has no speaker. The SDK sends the sound to the Driver Hub, so that is where
 * it comes out, at the Driver Hub's media volume. It waits for an INIT instead of playing the
 * moment the robot boots because at boot the Driver Hub is usually not connected yet.
 *
 * The sound is TeamCode/src/main/res/raw/pipe_clang.wav, the "Metal pipe clang" from
 * myinstants.com. Swap in any short .wav with the same name to change it.
 */
public final class StartupSound {
    /** true clangs on every INIT, not just the first one. */
    public static final boolean EVERY_INIT = false;

    private static OpModeManagerImpl manager;
    private static OpModeManagerNotifier.Notifications listener;
    private static boolean played;

    private StartupSound() {
    }

    /** The SDK calls this when the robot app starts, and again after a Restart Robot. */
    @OnCreateEventLoop
    public static void attach(Context context, FtcEventLoop eventLoop) {
        if (manager != null) manager.unregisterListener(listener);
        Context app = context.getApplicationContext();
        listener = new OpModeManagerNotifier.Notifications() {
            @Override
            public void onOpModePreInit(OpMode opMode) {
                // The SDK runs its own idle OpMode whenever nothing else is running. That is
                // not someone pressing INIT.
                if (opMode instanceof OpModeManagerImpl.DefaultOpMode) return;
                if (played && !EVERY_INIT) return;
                played = true;
                play(app);
            }

            @Override
            public void onOpModePreStart(OpMode opMode) {
            }

            @Override
            public void onOpModePostStop(OpMode opMode) {
            }
        };
        manager = eventLoop.getOpModeManager();
        manager.registerListener(listener);
    }

    private static void play(Context context) {
        // Loading the file takes a moment, so it happens off the thread that runs the OpModes
        // and INIT is not held up. A sound must never be the reason an OpMode fails to start.
        new Thread(() -> {
            try {
                // Full volume: 1 is the most the SDK goes. Past that it is the Driver Hub's own
                // volume, which the robot can't change, so turn that all the way up.
                SoundPlayer.PlaySoundParams loud = new SoundPlayer.PlaySoundParams(true);
                loud.volume = 1f;
                SoundPlayer.getInstance().setMasterVolume(1f);
                SoundPlayer.getInstance().startPlaying(context, R.raw.pipe_clang, loud, null, null);
            } catch (RuntimeException ignored) {
            }
        }, "startup sound").start();
    }
}
