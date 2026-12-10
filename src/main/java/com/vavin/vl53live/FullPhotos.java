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
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.RejectedExecutionException;

/**
 * Full-resolution camera frames for photogrammetry on a PC. In shared-camera mode ARCore
 * puts app surfaces into its own repeating request, so a large JPEG stream (the camera's
 * hardware encoder) delivers every frame. Nearly all are closed at once without copying;
 * about once a second, when the phone is steady and has moved, the next frame is kept with
 * the ARCore pose of the same sensor timestamp and goes to the raw scan.
 */
final class FullPhotos {
    private static final String TAG = "VL53TableScan";
    /** ARCore's repeating request makes the camera encode this stream on every frame, 30 times
     *  a second, which heats the phone and eats memory bandwidth. The S25 Ultra offers 12, 10
     *  and then 2.8 MP at 30 fps; 10 MP is still more than the PC uses (stereo at 1600 px,
     *  textures at ~2000 px) and costs a fifth less than 12 MP */
    private static final int MAX_AREA = 3648 * 2736;

    private final FullPhotoGate gate = new FullPhotoGate();
    private HandlerThread thread;
    private ExecutorService encoder;
    private ImageReader reader;
    private Size size;
    private int frames;
    /** Set when Android reports memory is running low. */
    volatile boolean lowMemory;
    /** largest area allowed; lowered when the camera refuses a session with the stream */
    private int areaLimit = MAX_AREA;

    /** largest 4:3 JPEG size the camera encodes at full frame rate, within the current limit */
    synchronized Size choose(StreamConfigurationMap cfg) {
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
    synchronized boolean shrink() {
        if (size == null) return false;
        areaLimit = size.getWidth() * size.getHeight() - 1;
        return areaLimit >= 1920 * 1440;
    }

    synchronized Surface open(Size s) {
        close();
        size = s;
        thread = new HandlerThread("full-photo");
        thread.start();
        Handler handler = new Handler(thread.getLooper());
        encoder = Executors.newSingleThreadExecutor(r -> new Thread(r, "full-photo-jpeg"));
        reader = ImageReader.newInstance(s.getWidth(), s.getHeight(), ImageFormat.JPEG, 2);
        reader.setOnImageAvailableListener(this::onImage, handler);
        Log.i(TAG, "Full photos " + s.getWidth() + "x" + s.getHeight());
        return reader.getSurface();
    }
    synchronized void close() {
        gate.cameraClosed();
        if (reader != null) reader.close();
        reader = null;
        if (encoder != null) encoder.shutdownNow();
        encoder = null;
        if (thread != null) thread.quitSafely();
        thread = null;
    }

    synchronized void begin(RawScan.Writer writer) {
        gate.begin(writer);
        frames = 0;
        lowMemory = false;
    }

    void stop() { gate.stop(); }
    int count() { return gate.count(); }

    /** Use intrinsics of the unrotated image and match only an exact sensor timestamp. */
    synchronized void observe(long ts, float[] t, float[] q, float fx, float fy, float cx, float cy,
                              int w, int h, boolean steady) {
        if (reader == null) return;
        float sx = size.getWidth() / (float) w, sy = size.getHeight() / (float) h;
        float[] pose = {t[0], t[1], t[2], q[0], q[1], q[2], q[3], fx * sx, fy * sy,
                        (cx + .5f) * sx - .5f, (cy + .5f) * sy - .5f};
        gate.observe(ts, pose, steady && !lowMemory);
    }

    private synchronized void onImage(ImageReader source) {
        // A callback already posted by an old camera session must not use the new reader/gate.
        if (source != reader) return;
        FullPhotoGate.Shot shot = null;
        try (Image image = source.acquireNextImage()) {
            if (image == null) return;
            int seen = ++frames;
            if (lowMemory) return;
            shot = gate.claim(image.getTimestamp());
            if (shot == null) return;
            ByteBuffer buffer = image.getPlanes()[0].getBuffer();
            byte[] jpeg = new byte[buffer.remaining()];
            buffer.get(jpeg);
            int w = image.getWidth(), h = image.getHeight();
            FullPhotoGate.Shot claimed = shot;
            encoder.execute(() -> {
                int count = gate.store(claimed, w, h, jpeg);
                if (count % 10 == 1) Log.i(TAG, "Full photo " + count + " " + w + "x" + h + " "
                    + jpeg.length / 1024 + " KB, frames seen " + seen + ", missed " + gate.missed());
            });
        } catch (OutOfMemoryError | IllegalStateException | RejectedExecutionException ignored) {
            // Return the reservation if copying or handing off the JPEG failed.
            if (shot != null) gate.abandon(shot);
        }
    }
}
