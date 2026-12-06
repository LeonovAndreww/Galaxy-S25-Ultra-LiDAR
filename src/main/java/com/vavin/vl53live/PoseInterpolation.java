package com.vavin.vl53live;

// согласуем положение и ориентацию телефона со временем измерения.
final class PoseInterpolation {
    static final long MAX_GAP = 55_000_000L;
    static float[] position(float[] a, float[] b, float f) {
        return new float[] {
            a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f, a[2] + (b[2] - a[2]) * f
        };
    }
    static float[] rotation(float[] a, float[] b, float f) {
        double dot = 0;
        for (int i = 0; i < 4; i++) dot +=(double) a[i] * b[i];
        double sign = dot < 0 ? - 1: 1;
        dot = Math.min(1, Math.abs(dot));
        double u = 1 - f, v = f;
        if (dot < .9995) {
            double th = Math.acos(dot), s = Math.sin(th);
            u = Math.sin((1 - f) * th) / s;
            v = Math.sin(f * th) / s;
        }
        float[] q = new float[4];
        double n = 0;
        for (int i = 0; i < 4; i++) {
            q[i] = (float)(a[i] * u + b[i] * v * sign);
            n +=(double) q[i] * q[i];
        }
        if (n > 0) for (int i = 0; i < 4; i++) q[i] /= Math.sqrt(n);
        return q;
    }
}
