package org.firstinspires.ftc.teamcode.Shared;

import android.content.Context;

import com.qualcomm.ftccommon.FtcEventLoop;
import com.qualcomm.ftccommon.SoundPlayer;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerImpl;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerNotifier;

import org.firstinspires.ftc.ftccommon.external.OnCreateEventLoop;
import org.firstinspires.ftc.robotcore.internal.network.NetworkConnectionHandler;
import org.firstinspires.ftc.teamcode.R;

/**
 * The robot's startup sound: a metal pipe clang when the robot is turned on (or new code is
 * uploaded), as soon as the Driver Hub has connected to it.
 *
 * The Control Hub has no speaker. The SDK sends the sound to the Driver Hub, so that is where
 * it comes out: the Driver Station app's Sound setting has to be on and the Driver Hub's media
 * volume up. At power-on the Driver Hub connects a few seconds after the robot, so the clang
 * waits for it. If that is ever missed, the first INIT plays it instead.
 *
 * The sound is TeamCode/src/main/res/raw/pipe_clang.wav, the "Metal pipe clang" from
 * myinstants.com. Swap in any short .wav with the same name to change it.
 */
public final class StartupSound {
    /** true clangs on every INIT as well, not just once at power-on. */
    public static final boolean EVERY_INIT = false;

    // Right after it connects the Driver Hub is still busy fetching the OpMode list and
    // settings, and a sound sent in that moment can get lost.
    private static final long AFTER_CONNECT_MS = 1500;
    private static final long CHECK_EVERY_MS = 250;

    private static OpModeManagerImpl manager;
    private static OpModeManagerNotifier.Notifications listener;
    private static volatile boolean played;
    private static Thread waiter;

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
                if (EVERY_INIT || claim()) {
                    // Off the OpMode thread: loading the file takes a moment, and a sound must
                    // never be the reason an OpMode is slow to start.
                    new Thread(() -> clang(app), "startup sound").start();
                }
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
        waitForDriverHub(app);
    }

    /** True for whoever gets to play it first: the power-on wait or an INIT, never both. */
    private static synchronized boolean claim() {
        if (played) return false;
        played = true;
        return true;
    }

    private static synchronized void waitForDriverHub(Context app) {
        // A Restart Robot calls attach() again; one waiter is enough, and none once it played.
        if (played || (waiter != null && waiter.isAlive())) return;
        waiter = new Thread(() -> {
            try {
                while (!played) {
                    if (!driverHubConnected()) {
                        Thread.sleep(CHECK_EVERY_MS);
                        continue;
                    }
                    Thread.sleep(AFTER_CONNECT_MS);
                    // Still there? A Driver Hub that dropped straight off again gets waited for.
                    if (driverHubConnected() && claim()) clang(app);
                }
            } catch (InterruptedException appClosing) {
                // the robot app is shutting down; nothing to play
            }
        }, "startup sound: waiting for the Driver Hub");
        waiter.setDaemon(true);
        waiter.start();
    }

    private static boolean driverHubConnected() {
        try {
            return NetworkConnectionHandler.getInstance().isPeerConnected();
        } catch (RuntimeException notYet) {
            return false;
        }
    }

    private static void clang(Context context) {
        try {
            // Full volume: 1 is the most the SDK goes. Past that it is the Driver Hub's own
            // volume, which the robot can't change, so turn that all the way up.
            SoundPlayer.PlaySoundParams loud = new SoundPlayer.PlaySoundParams(true);
            loud.volume = 1f;
            SoundPlayer.getInstance().setMasterVolume(1f);
            SoundPlayer.getInstance().startPlaying(context, R.raw.pipe_clang, loud, null, null);
        } catch (RuntimeException | LinkageError ignored) {
            // A sound is never worth crashing the robot app over. LinkageError too: on Android
            // an error escaping any thread, not just an OpMode, takes the whole app down.
        }
    }
}
