package com.vavin.vl53live;

import android.graphics.Bitmap;
import android.media.Image;
import android.os.SystemClock;
import com.google.mlkit.vision.common.InputImage;
import com.google.mlkit.vision.label.*;
import com.google.mlkit.vision.label.defaults.ImageLabelerOptions;
import java.nio.ByteBuffer;
import java.util.Locale;
import java.util.concurrent.atomic.AtomicBoolean;
/** вспомогательный анализ изображения и условий съёмки для подсказок пользователю. */

// оцениваем условия съёмки и подсказываем, когда лучше изменить ракурс.
final class SceneAdvisor implements AutoCloseable {
    private ImageLabeler model;
    private final AtomicBoolean busy = new AtomicBoolean();
    private volatile boolean closed;
    private long next, visualNext;
    private volatile long visualTime;
    private volatile float light = 128, texture = 20;
    private volatile String label = "", guidance = "";
    private String candidate = "";
    private int repeats;
    SceneAdvisor() {
        try {
            model = ImageLabeling.getClient(ImageLabelerOptions.DEFAULT_OPTIONS);
        }
        catch (RuntimeException ignored) {
        }
    }
    private static int val(Image.Plane p, ByteBuffer b, int x, int y) {
        int i = b.position() + y * p.getRowStride() + x * p.getPixelStride();
        return i >= b.limit() ? 128: b.get(i) & 255;
    }
    private static int clip(int x) {
        return Math.max(0, Math.min(255, x));
    }
    void observe(Image image, int rotation) {
        if (closed || image == null) return;
        long now = SystemClock.elapsedRealtime();
        if (now < visualNext) return;
        visualNext = now + 180;
        Image.Plane[] p = image.getPlanes();
        if (p.length != 3) return;
        int w = image.getWidth(), h = image.getHeight();
        ByteBuffer y = p[0].getBuffer();
        long sum = 0, diff = 0;
        int samples = 0;
        int sx = Math.max(2, w / 40), sy = Math.max(2, h / 30);
        for (int j = sy; j < h; j += sy) for (int i = sx; i < w; i += sx) {
            int z = val(p[0], y, i, j);
            sum += z;
            diff += Math.abs(z - val(p[0], y, i - sx, j)) + Math.abs(z - val(p[0], y, i, j - sy));
            samples++;
        }
        if (samples > 0) {
            light = sum / (float) samples;
            texture = diff / (2f * samples);
            visualTime = now;
        }
        if (model == null || now < next || !busy.compareAndSet(false, true)) return;
        next = now + 1300;
        Bitmap bmp = null;
        try {
            int dw = Math.min(192, w), dh = Math.max(1, Math.round(h * dw / (float) w));
            int[] rgb = new int[dw * dh];
            ByteBuffer u = p[1].getBuffer(), v = p[2].getBuffer();
            for (int j = 0; j < dh; j++) for (int i = 0; i < dw; i++) {
                int xx = i * w / dw, yy = j * h / dh;
                int l = val(p[0], y, xx, yy), cb = val(p[1], u, xx / 2, yy / 2) - 128, cr = val(p[2], v, xx / 2, yy / 2) - 128;
                int lum = Math.max(0, l - 16) * 298;
                rgb[j * dw + i] = 0xff000000 |(clip((lum + 409 * cr + 128) >> 8) << 16) |(clip((lum - 100 * cb - 208 * cr
                    + 128) >> 8) << 8) | clip((lum + 516 * cb + 128) >> 8);
            }
            bmp = Bitmap.createBitmap(rgb, dw, dh, Bitmap.Config.ARGB_8888);
            final Bitmap input = bmp;
            model.process(InputImage.fromBitmap(input, rotation)).addOnSuccessListener(labels -> {
                if (closed) return;
                String best = "";
                float confidence = .70f;
                for (ImageLabel l: labels) if (l.getConfidence() > confidence) {
                    best = l.getText();
                    confidence = l.getConfidence();
                }
                if (best.equals(candidate)) repeats++;
                else {
                    candidate = best;
                    repeats = 1;
                }
                if (repeats >= 2) {
                    label = best;
                    String s = best.toLowerCase(Locale.ROOT);
                    guidance = s.contains("table") || s.contains("desk") || s.contains("furniture") ?
                        "ИИ: сканируй поверхность параллельными проходами": s.contains("person") || s.contains("animal")
                        || s.contains("cat") || s.contains("dog") ? "ИИ: объект должен оставаться неподвижным": "";
                }
            }
            ).addOnCompleteListener(t -> {
                input.recycle();
                busy.set(false);
            }
            );
        }
        catch (RuntimeException e) {
            if (bmp != null) bmp.recycle();
            busy.set(false);
        }
    }
    boolean dark() {
        return SystemClock.elapsedRealtime() - visualTime < 800 && visualTime > 0 && light < 24;
    }
    boolean lowTexture() {
        return visualTime > 0 && SystemClock.elapsedRealtime() - visualTime < 800 && texture < 3.0f;
    }
    String hint() {
        if (dark()) return"Недостаточно света для трекинга";
        if (lowTexture()) return"Мало деталей для трекинга • добавь фактурный ориентир";
        return guidance;
    }
    String summary() {
        return"ИИ локально: " + (model == null ? "недоступен": label.isEmpty() ? "анализ": label) + String.format(Locale.US,
            " • свет %.0f • фактура %.1f", light, texture);
    }
    public void close() {
        closed = true;
        if (model != null) model.close();
    }
}
