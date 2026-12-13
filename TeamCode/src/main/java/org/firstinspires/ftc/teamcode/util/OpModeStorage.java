package org.firstinspires.ftc.teamcode.util;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.util.Locale;

/**
 * Hands the robot's pose from an autonomous to TeleOp, and from one TeleOp run to the next.
 *
 * The pose is kept in memory (updated every loop) and also written to a file on the robot
 * when the OpMode stops, so it survives a Robot Controller app restart between auto and TeleOp,
 * which wipes static memory. A saved pose older than MAX_AGE_MS is ignored, so an old match's
 * pose is never reused.
 */
public final class OpModeStorage {
    public static final long MAX_AGE_MS = 5 * 60 * 1000;
    private static final File FILE = new File(AppUtil.FIRST_FOLDER, "autoEndPose.txt");

    private static Pose pose = null;
    private static long savedAtMs = 0;
    private static String lastLoadSource = "nothing loaded yet";

    private OpModeStorage() {
    }

    /** Remembers the pose in memory only. Cheap: call it every loop. */
    public static void remember(Pose current) {
        pose = current;
        savedAtMs = System.currentTimeMillis();
    }

    /** Remembers the pose and writes it to the file. Call it when the auto stops. */
    public static void persist(Pose current) {
        remember(current);
        try {
            ReadWriteFile.writeFile(FILE, String.format(Locale.US, "%f,%f,%f,%d",
                current.x(), current.y(), current.heading(), savedAtMs));
        } catch (RuntimeException e) {
            // The in-memory copy still works if the file can't be written.
        }
    }

    /** The last auto's pose if it is recent enough, from memory or else the file; null if none. */
    public static Pose load() {
        long now = System.currentTimeMillis();
        if (pose != null && isRecent(now, savedAtMs)) {
            lastLoadSource = "memory";
            return pose;
        }
        try {
            String[] parts = ReadWriteFile.readFile(FILE).trim().split(",");
            long fileSavedAt = Long.parseLong(parts[3]);
            if (isRecent(now, fileSavedAt)) {
                lastLoadSource = "file";
                return new Pose(Double.parseDouble(parts[0]), Double.parseDouble(parts[1]),
                    Double.parseDouble(parts[2]));
            }
            lastLoadSource = "file too old";
        } catch (RuntimeException e) {
            lastLoadSource = pose != null ? "memory too old, no file" : "no saved pose";
        }
        return null;
    }

    // A timestamp in the future means the clock jumped (e.g. hub power cycle): not trusted.
    private static boolean isRecent(long now, long savedAt) {
        long age = now - savedAt;
        return age >= 0 && age <= MAX_AGE_MS;
    }

    /** Where the last load() found its pose, or why it found none. */
    public static String lastLoadSource() {
        return lastLoadSource;
    }
}
