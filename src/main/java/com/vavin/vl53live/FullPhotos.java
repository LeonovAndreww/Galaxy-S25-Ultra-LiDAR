package com.vavin.vl53live;

import android.graphics.ImageFormat;
import android.hardware.camera2.params.StreamConfigurationMap;
import android.media.Image;
import android.media.ImageReader;
import android.os.Handler;
import android.os.HandlerThread;
import android.util.Log;
import android.util.Size;
import android.view.Surface;

import java.nio.ByteBuffer;
import java.util.LinkedHashMap;
import java.util.Map;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.RejectedExecutionException;
import java.util.function.Supplier;

/**
 * Full-resolution camera frames for photogrammetry on a PC. In shared-camera mode ARCore
 * puts app surfaces into its own repeating request, so a large JPEG stream (the camera's
 * hardware encoder) delivers every frame. Nearly all are closed at once without copying;
 * about once a second, when the phone is steady and has moved, the next frame is kept with
 * the ARCore pose of the same sensor timestamp and goes to the raw scan.
 */
final class FullPhotos {
    private static final String TAG = "VL53TableScan";
    static final long MIN_INTERVAL_NS = 1_000_000_000L;
    /** about 4 MB each at 10 MP: 300 keep a long scan near 1.2 GB */
    static final int MAX_PHOTOS = 300;
    static final float MIN_MOVE_M = .04f, MIN_TURN_DEG = 6;
    /** ARCore's repeating request makes the camera encode this stream on every frame, 30 times
     *  a second, which heats the phone and eats memory bandwidth. The S25 Ultra offers 12, 10
     *  and then 2.8 MP at 30 fps; 10 MP is still more than the PC uses (stereo at 1600 px,
     *  textures at ~2000 px) and costs a fifth less than 12 MP */
    private static final int MAX_AREA = 3648 * 2736;

    private final Supplier<RawScan.Writer> raw;
    private final LinkedHashMap<Long, float[]> poses = new LinkedHashMap<Long, float[]>() {
        @Override protected boolean removeEldestEntry(Map.Entry<Long, float[]> e) { return size() > 120; }
    };
    private HandlerThread thread;
    private Handler handler;
    private ExecutorService encoder;
    private ImageReader reader;
    private Size size;
    private volatile boolean pending;
    /** set when Android reports memory is running low: the app is then next in line to be killed */
    volatile boolean lowMemory;
    private volatile long requestedAt;
    private float[] lastT, lastQ;
    private long lastTs;
    volatile int count, missed, frames;
    /** largest area allowed; lowered when the camera refuses a session with the stream */
    private int areaLimit = MAX_AREA;

    FullPhotos(Supplier<RawScan.Writer> raw) { this.raw = raw; }

    /** largest 4:3 JPEG size the camera encodes at full frame rate, within the current limit */
    Size choose(StreamConfigurationMap cfg) {
        Size best = null;
        for (Size s: cfg.getOutputSizes(ImageFormat.JPEG)) {
            long area = (long) s.getWidth() * s.getHeight();
            if (area > areaLimit || area < 1920L * 1440) continue;
            if (Math.abs(s.getWidth() * 3 - s.getHeight() * 4) > s.getHeight() / 50) continue;
            // it runs in ARCore's repeating request: a slower stream would slow tracking down
            if (cfg.getOutputMinFrameDuration(ImageFormat.JPEG, s) > 34_000_000L) continue;
            if (best == null || area > (long) best.getWidth() * best.getHeight()) best = s;
        }
        return best;
    }
    /** the camera refused the session: next time try a smaller stream; false = give up */
    boolean shrink() {
        if (size == null) return false;
        areaLimit = size.getWidth() * size.getHeight() - 1;
        return areaLimit >= 1920 * 1440;
    }

    Surface open(Size s) {
        close();
        size = s;
        thread = new HandlerThread("full-photo");
        thread.start();
        handler = new Handler(thread.getLooper());
        encoder = Executors.newSingleThreadExecutor(r -> new Thread(r, "full-photo-jpeg"));
        reader = ImageReader.newInstance(s.getWidth(), s.getHeight(), ImageFormat.JPEG, 2);
        reader.setOnImageAvailableListener(this::onImage, handler);
        Log.i(TAG, "Full photos " + s.getWidth() + "x" + s.getHeight());
        return reader.getSurface();
    }
    Surface surface() { return reader == null ? null: reader.getSurface(); }
    Size size() { return size; }

    void close() {
        if (reader != null) reader.close();
        reader = null;
        if (encoder != null) encoder.shutdown();
        encoder = null;
        if (thread != null) thread.quitSafely();
        thread = null;
        pending = false;
    }
    void reset() {
        synchronized (poses) { poses.clear(); }
        lastT = lastQ = null;
        lastTs = 0;
        count = missed = 0;
        lowMemory = false;
        pending = false;
    }

    /**
     * Notes the pose of an accepted ARCore frame (camera pose in the scan frame, intrinsics of
     * the CPU image) and decides whether the next full-resolution frame is kept.
     */
    void observe(long ts, float[] t, float[] q, float fx, float fy, float cx, float cy, int w, int h, boolean steady) {
        if (reader == null || size == null) return;
        float sx = size.getWidth() / (float) w, sy = size.getHeight() / (float) h;
        float[] v = {t[0], t[1], t[2], q[0], q[1], q[2], q[3], fx * sx, fy * sy, (cx + .5f) * sx - .5f, (cy + .5f) * sy - .5f};
        synchronized (poses) { poses.put(ts, v); }
        if (lowMemory) { pending = false; return; }
        if (pending && ts - requestedAt < 2_000_000_000L) return;
        pending = false;
        if (!steady || count >= MAX_PHOTOS || ts - lastTs < MIN_INTERVAL_NS) return;
        if (lastT != null) {
            float dx = t[0] - lastT[0], dy = t[1] - lastT[1], dz = t[2] - lastT[2];
            float move = (float) Math.sqrt(dx * dx + dy * dy + dz * dz);
            float dot = Math.abs(q[0] * lastQ[0] + q[1] * lastQ[1] + q[2] * lastQ[2] + q[3] * lastQ[3]);
            float turn = (float) Math.toDegrees(2 * Math.acos(Math.min(1, dot)));
            if (move < MIN_MOVE_M && turn < MIN_TURN_DEG) return;
        }
        lastTs = ts;
        lastT = t.clone();
        lastQ = q.clone();
        requestedAt = ts;
        pending = true;
    }

    private void onImage(ImageReader r) {
        Image im;
        try { im = r.acquireNextImage(); }
        catch (IllegalStateException e) { return; }
        if (im == null) return;
        frames++;
        long ts = im.getTimestamp();
        // not wanted (almost every frame): release the buffer, copy nothing
        if (!pending || ts < requestedAt) { im.close(); return; }
        int w = im.getWidth(), h = im.getHeight();
        byte[] jpeg = null;
        try {
            ByteBuffer b = im.getPlanes()[0].getBuffer();
            jpeg = new byte[b.remaining()];
            b.get(jpeg);
        }
        catch (OutOfMemoryError oom) {
            // the scan itself needs the memory more: skip this shot
            missed++;
            jpeg = null;
        }
        finally { im.close(); }
        pending = false;
        ExecutorService e = encoder;
        if (e == null || jpeg == null) return;
        byte[] data = jpeg;
        try {
            e.execute(() -> store(ts, w, h, data));
        }
        catch (RejectedExecutionException ignored) {
        }
    }
    private void store(long ts, int w, int h, byte[] jpeg) {
        // the ARCore frame of this timestamp may be processed a moment after the image arrives
        float[] v = null;
        for (int i = 0; i < 20 && v == null; i++) {
            synchronized (poses) { v = poses.get(ts); }
            if (v == null) try { Thread.sleep(25); } catch (InterruptedException ex) { return; }
        }
        RawScan.Writer wr = raw.get();
        if (v == null || wr == null) { missed++; return; }
        wr.fullPhoto(ts, new float[]{v[0], v[1], v[2]}, new float[]{v[3], v[4], v[5], v[6]}, v[7], v[8], v[9], v[10], w, h, jpeg);
        count++;
        if (count % 10 == 1) Log.i(TAG, "Full photo " + count + " " + w + "x" + h + " " + jpeg.length / 1024 + " KB, frames seen " + frames
            + ", missed " + missed);
    }
}
