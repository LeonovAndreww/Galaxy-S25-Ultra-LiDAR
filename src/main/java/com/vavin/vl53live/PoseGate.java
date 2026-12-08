package com.vavin.vl53live;
/** проверяем непрерывность трекинга, не экстраполируем сомнительные позы. */

// отсекаем сомнительное движение, чтобы скан не уехал вслед за потерянным трекингом.
final class PoseGate {
    private long previousTs;
    private float[] previousT, previousQ, goodT, goodQ;
    private int stable;
    // ARCore can relocalize into its original map after a loss (anchor TRACKING again).
    // If the phone is then far from the last accepted pose, accept it after a sustained
    // stable streak instead of demanding a return to that pose, which may be impossible
    // when the user walks around the object.
    static final long RELOCALIZE_NS = 1_000_000_000L;
    private long relocStart;
    private boolean lost, blocked, safe;
    String reason = "Стабилизация";
    void reset() {
        previousTs = 0;
        previousT = previousQ = goodT = goodQ = null;
        stable = 0;
        relocStart = 0;
        lost = blocked = safe = false;
        reason = "Стабилизация";
    }
    void loss() {
        previousTs = 0;
        previousT = previousQ = null;
        stable = 0;
        relocStart = 0;
        lost = true;
        safe = false;
        reason = "Потеря трекинга";
    }
    boolean safeForRender() {
        return safe && !lost && !blocked;
    }
    static float angle(float[] a, float[] b) {
        double d = 0, aa = 0, bb = 0;
        for (int i = 0; i < 4; i++) {
            d +=(double) a[i] * b[i];
            aa +=(double) a[i] * a[i];
            bb +=(double) b[i] * b[i];
        }
        return aa * bb < 1e-12 ? 180:(float) Math.toDegrees(2 * Math.acos(Math.min(1, Math.abs(d) / Math.sqrt(aa * bb))));
    }
    boolean accept(long ts, float[] t, float[] q) {
        return accept(ts, t, q, Float.NaN);
    }
    boolean accept(long ts, float[] t, float[] q, float imuAngle) {
        safe = false;
        if (!finite(t) || !finite(q)) {
            loss();
            return false;
        }
        if (previousT == null) {
            previousT = t.clone();
            previousQ = q.clone();
            previousTs = ts;
            reason = "Стабилизация позы";
            return false;
        }
        double dt = (ts - previousTs) * 1e-9;
        float d = ScanMap.distance(t, previousT), a = angle(q, previousQ);
        previousT = t.clone();
        previousQ = q.clone();
        previousTs = ts;
        if (dt <= 0 || dt > .35 || d > .045 || a > 12 || (Float.isFinite(imuAngle) && Math.abs(a - imuAngle) > 4.5f)) {
            stable = 0;
            relocStart = 0;
            lost = true;
            reason = "Скачок позы / рассогласование IMU";
            return false;
        }
        if (d / dt > .18 || a / dt > 42) {
            stable = 0;
            relocStart = 0;
            safe = !lost && !blocked;
            reason = "Двигай медленнее";
            return false;
        }
        if (++stable < 4) {
            safe = !lost && !blocked;
            reason = "Стабилизация позы";
            return false;
        }
        if ((lost || blocked) && goodT != null && (ScanMap.distance(t, goodT) > .065 || angle(q, goodQ) > 18)) {
            blocked = true;
            if (relocStart == 0) relocStart = ts;
            if (ts - relocStart < RELOCALIZE_NS) {
                reason = "Восстановление позиции";
                return false;
            }
        }
        lost = blocked = false;
        relocStart = 0;
        safe = true;
        goodT = t.clone();
        goodQ = q.clone();
        reason = "OK";
        return true;
    }
    private static boolean finite(float[] a) {
        for (float v: a) if (!Float.isFinite(v)) return false;
        return true;
    }
}
