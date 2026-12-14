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
 * Plays the metal pipe clang once after each Robot Controller startup or Restart Robot.
 * The SDK sends it to the Driver Hub once the Driver Station connection settles.
 */
public final class StartupSound implements OpModeManagerNotifier.Notifications {
    /** Play on subsequent INITs too when enabled. */
    public static final boolean EVERY_INIT = false;

    // Give the Driver Station time to fetch its OpMode list and settings.
    private static final long AFTER_CONNECT_MS = 1500;
    private static final long CHECK_EVERY_MS = 250;

    private static StartupSound current;

    private final Context app;
    private final OpModeManagerImpl manager;
    private final Thread waiter;
    private boolean closed;
    private boolean played;

    private StartupSound(Context app, OpModeManagerImpl manager) {
        this.app = app;
        this.manager = manager;
        waiter = new Thread(this::waitForDriverHub, "startup sound: waiting for the Driver Hub");
        waiter.setDaemon(true);
    }

    /** The SDK creates a fresh event loop on startup and after Restart Robot. */
    @OnCreateEventLoop
    public static synchronized void attach(Context context, FtcEventLoop eventLoop) {
        if (current != null) current.close();
        current = new StartupSound(context.getApplicationContext(), eventLoop.getOpModeManager());
        current.manager.registerListener(current);
        current.waiter.start();
    }

    private void close() {
        synchronized (this) {
            closed = true;
        }
        waiter.interrupt();
        manager.unregisterListener(this);
    }

    @Override
    public void onOpModePreInit(OpMode opMode) {
        // A driver pressing INIT can play the sound before the connection wait finishes.
        if (opMode instanceof OpModeManagerImpl.DefaultOpMode) return;
        new Thread(() -> play(EVERY_INIT), "startup sound").start();
    }

    @Override
    public void onOpModePreStart(OpMode opMode) {
    }

    @Override
    public void onOpModePostStop(OpMode opMode) {
    }

    private void waitForDriverHub() {
        try {
            while (pending()) {
                if (!driverHubConnected()) {
                    Thread.sleep(CHECK_EVERY_MS);
                    continue;
                }
                Thread.sleep(AFTER_CONNECT_MS);
                if (driverHubConnected()) play(false);
            }
        } catch (InterruptedException stopped) {
            Thread.currentThread().interrupt();
        }
    }

    private synchronized boolean pending() {
        return !closed && !played;
    }

    // Both paths play on background threads. They share one claim per event loop.
    private synchronized void play(boolean repeat) {
        if (closed || (played && !repeat)) return;
        played = true;
        clang(app);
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
