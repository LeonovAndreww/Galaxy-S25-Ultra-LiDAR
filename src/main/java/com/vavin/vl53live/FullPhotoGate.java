package com.vavin.vl53live;

import java.util.Arrays;
import java.util.LinkedHashMap;
import java.util.Map;
import java.util.concurrent.TimeUnit;

/** One pending JPEG per recording, paired with the accepted pose of its sensor timestamp. */
final class FullPhotoGate {
    private static final long MIN_INTERVAL_NS = 1_000_000_000L;
    private static final long REQUEST_TIMEOUT_NS = 2_000_000_000L;
    private static final int MAX_PHOTOS = 300;
    private static final float MIN_MOVE_M = .04f, MIN_TURN_DEG = 6;

    static final class Shot {
        private final RawScan.Writer writer;
        private final long timestamp;
        private Shot(RawScan.Writer writer, long timestamp) {
            this.writer = writer;
            this.timestamp = timestamp;
        }
    }

    private final LinkedHashMap<Long, float[]> poses = new LinkedHashMap<Long, float[]>() {
        @Override protected boolean removeEldestEntry(Map.Entry<Long, float[]> entry) { return size() > 120; }
    };
    private RawScan.Writer writer;
    private Shot active;
    private float[] lastPose;
    private long lastTs, requestedAt, lastRequest;
    private int count, missed;

    synchronized void begin(RawScan.Writer writer) {
        stop();
        this.writer = writer;
        lastPose = null;
        lastTs = lastRequest = 0;
        count = missed = 0;
    }

    synchronized void stop() {
        writer = null;
        cameraClosed();
    }

    synchronized void cameraClosed() {
        poses.clear();
        requestedAt = 0;
        active = null;
        notifyAll();
    }

    synchronized int count() { return count; }
    synchronized int missed() { return missed; }

    synchronized void observe(long timestamp, float[] pose, boolean steady) {
        if (writer == null || timestamp <= 0) return;
        // A later JPEG must be steady itself, not merely preceded by a steady frame.
        if (!steady) {
            requestedAt = 0;
            return;
        }
        poses.put(timestamp, pose);
        notifyAll();
        if (active != null || (requestedAt != 0 && timestamp - requestedAt < REQUEST_TIMEOUT_NS)) return;
        requestedAt = 0;
        if (count >= MAX_PHOTOS || (lastRequest != 0 && timestamp - lastRequest < MIN_INTERVAL_NS)
                || (lastPose != null && (timestamp - lastTs < MIN_INTERVAL_NS || !moved(pose, lastPose)))) return;
        requestedAt = lastRequest = timestamp;
    }

    synchronized Shot claim(long timestamp) {
        if (writer == null || active != null || requestedAt == 0 || timestamp < requestedAt) return null;
        if (timestamp - requestedAt >= REQUEST_TIMEOUT_NS) {
            requestedAt = 0;
            return null;
        }
        requestedAt = 0;
        return active = new Shot(writer, timestamp);
    }

    synchronized void abandon(Shot shot) {
        if (active == shot) {
            active = null;
            missed++;
            notifyAll();
        }
    }

    synchronized int store(Shot shot, int w, int h, byte[] jpeg) {
        if (active != shot) return 0;
        long deadline = System.nanoTime() + TimeUnit.MILLISECONDS.toNanos(500);
        try {
            float[] pose;
            while ((pose = poses.get(shot.timestamp)) == null) {
                long remaining = deadline - System.nanoTime();
                if (remaining <= 0) return 0;
                TimeUnit.NANOSECONDS.timedWait(this, remaining);
                if (active != shot) return 0;
            }
            // Holding the same lock as stop()/begin() makes admission linearizable.
            if (!shot.writer.fullPhoto(shot.timestamp, Arrays.copyOf(pose, 3),
                    Arrays.copyOfRange(pose, 3, 7), pose[7], pose[8], pose[9], pose[10], w, h, jpeg)) return 0;
            lastPose = pose;
            lastTs = shot.timestamp;
            active = null;
            return ++count;
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
            return 0;
        } finally {
            abandon(shot);
        }
    }

    private static boolean moved(float[] a, float[] b) {
        float dx = a[0] - b[0], dy = a[1] - b[1], dz = a[2] - b[2];
        if (dx * dx + dy * dy + dz * dz >= MIN_MOVE_M * MIN_MOVE_M) return true;
        float dot = Math.abs(a[3] * b[3] + a[4] * b[4] + a[5] * b[5] + a[6] * b[6]);
        return Math.toDegrees(2 * Math.acos(Math.min(1, dot))) >= MIN_TURN_DEG;
    }
}
