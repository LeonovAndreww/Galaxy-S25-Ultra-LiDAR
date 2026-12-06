package com.vavin.vl53live;

import android.content.Context;
import android.hardware.*;
import android.os.*;
import java.util.ArrayDeque;
/** imu помогает оценивать качество движения, координаты по-прежнему даёт vio. */

// следим за движением телефона, чтобы резкие рывки не превращались в геометрию.
final class ImuMonitor implements SensorEventListener {
    private final SensorManager manager;
    private final Sensor gyro, accel, rawAccel, rotation;
    private HandlerThread thread;
    private volatile long gyroTs, accelTs, rawTs, lastFastTs;
    private volatile float angular, linear, rawDelta, gyroHz, accelHz, rawHz;
    private long rateStart;
    private int ng, na, nr;
    private static final class R {
        long ts;
        float[] q;
        R(long ts, float[] q) {
            this.ts = ts;
            this.q = q;
        }
    }
    private final ArrayDeque<R> rotations = new ArrayDeque<> ();
    private final ArrayDeque<Long> fastSamples = new ArrayDeque<> ();
    ImuMonitor(Context c) {
        manager = (SensorManager) c.getSystemService(Context.SENSOR_SERVICE);
        gyro = manager.getDefaultSensor(Sensor.TYPE_GYROSCOPE);
        accel = manager.getDefaultSensor(Sensor.TYPE_LINEAR_ACCELERATION);
        rawAccel = manager.getDefaultSensor(Sensor.TYPE_ACCELEROMETER);
        rotation = manager.getDefaultSensor(Sensor.TYPE_GAME_ROTATION_VECTOR);
    }
    synchronized void start(Handler ignored) {
        if (thread != null) return;
        gyroTs = accelTs = rawTs = lastFastTs = 0;
        angular = linear = rawDelta = gyroHz = accelHz = rawHz = 0;
        ng = na = nr = 0;
        rateStart = SystemClock.elapsedRealtimeNanos();
        rotations.clear();
        fastSamples.clear();
        thread = new HandlerThread("imu-200hz");
        thread.start();
        Handler h = new Handler(thread.getLooper());
        if (gyro != null) manager.registerListener(this, gyro, 5000, h);
        if (accel != null) manager.registerListener(this, accel, 5000, h);
        if (rawAccel != null) manager.registerListener(this, rawAccel, 5000, h);
        if (rotation != null) manager.registerListener(this, rotation, 5000, h);
    }
    synchronized void stop() {
        manager.unregisterListener(this);
        if (thread != null) {
            thread.quitSafely();
            thread = null;
        }
        gyroTs = accelTs = rawTs = lastFastTs = 0;
        rotations.clear();
        fastSamples.clear();
    }
    public void onAccuracyChanged(Sensor s, int a) {
    }
    public synchronized void onSensorChanged(SensorEvent e) {
        if (thread == null) return;
        float[] v = e.values;
        if (e.sensor.getType() == Sensor.TYPE_GAME_ROTATION_VECTOR) {
            float[] wxyz = new float[4];
            SensorManager.getQuaternionFromVector(wxyz, v);
            rotations.addLast(new R(e.timestamp, new float[] {
                wxyz[1], wxyz[2], wxyz[3], wxyz[0]
            }
            ));
            while (!rotations.isEmpty() && e.timestamp - rotations.peekFirst().ts > 1_500_000_000L) rotations.removeFirst();
            return;
        }
        float n = (float) Math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
        boolean fast = false;
        if (e.sensor.getType() == Sensor.TYPE_GYROSCOPE) {
            angular = .8f * angular + .2f * (float) Math.toDegrees(n);
            gyroTs = e.timestamp;
            ng++;
            fast = angular > 45;
        }
        else if (e.sensor.getType() == Sensor.TYPE_LINEAR_ACCELERATION) {
            linear = .8f * linear + .2f * n;
            accelTs = e.timestamp;
            na++;
            fast = linear > 1.0f;
        }
        else if (e.sensor.getType() == Sensor.TYPE_ACCELEROMETER) {
            rawDelta = .8f * rawDelta + .2f * Math.abs(n - SensorManager.GRAVITY_EARTH);
            rawTs = e.timestamp;
            nr++;
            fast = rawDelta > 1.0f;
        }
        if (fast) {
            lastFastTs = e.timestamp;
            fastSamples.addLast(e.timestamp);
        }
        while (!fastSamples.isEmpty() && e.timestamp - fastSamples.peekFirst() > 2_000_000_000L) fastSamples.removeFirst();
        long now = SystemClock.elapsedRealtimeNanos(), dt = now - rateStart;
        if (dt >= 1_000_000_000L) {
            gyroHz = ng * 1e9f / dt;
            accelHz = na * 1e9f / dt;
            rawHz = nr * 1e9f / dt;
            ng = na = nr = 0;
            rateStart = now;
        }
    }
    private boolean fresh(long t) {
        long dt = SystemClock.elapsedRealtimeNanos() - t;
        return t > 0 && dt >= 0 && dt < 250_000_000L;
    }
    boolean fast() {
        return (fresh(gyroTs) && angular > 45) || (fresh(accelTs) && linear > 1.0f) || (fresh(rawTs) && rawDelta > 1.0f)
            || fresh(lastFastTs);
    }
    synchronized boolean fastAt(long ts) {
        long now = SystemClock.elapsedRealtimeNanos();
        if (ts <= 0 || Math.abs(now - ts) > 2_000_000_000L) return fast();
        for (long sample: fastSamples) if (sample >= ts - 200_000_000L && sample <= ts + 30_000_000L) return true;
        return false;
    }
    private float[] at(long ts) {
        R lo = null, hi = null;
        for (R r: rotations) {
            if (r.ts <= ts) lo = r;
            if (r.ts >= ts) {
                hi = r;
                break;
            }
        }
        if (lo == null || hi == null || hi.ts - lo.ts > 40_000_000L) return null;
        if (lo.ts == hi.ts) return lo.q;
        return PoseInterpolation.rotation(lo.q, hi.q,(ts - lo.ts) / (float)(hi.ts - lo.ts));
    }
    synchronized float rotationBetween(long a, long b) {
        if (a <= 0 || b <= a) return Float.NaN;
        float[] x = at(a), y = at(b);
        return x == null || y == null ? Float.NaN: PoseGate.angle(x, y);
    }
    String summary() {
        return String.format(java.util.Locale.US, "IMU гир/лин/акс %.0f/%.0f/%.0f Гц • %.1f°/с • %.2f м/с²", gyroHz, accelHz,
            rawHz, angular, linear);
    }
}
