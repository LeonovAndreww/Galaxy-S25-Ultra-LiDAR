package com.vavin.vl53live;

import java.util.Arrays;
/** наблюдаемый формат dof samsung; назначение старших бит пока не подтверждено. */

// храним одно аппаратное измерение и его временную метку.
final class DepthFrame {
    final int[] mm = new int[64];
    final int[] flags = new int[64];
    final long timeNs;
    int count, min = Integer.MAX_VALUE, max;
    private DepthFrame(long timestamp) {
        timeNs = timestamp;
    }
    static DepthFrame decode(int[] info, int[] data, long timestamp) {
        if (info == null || info.length < 2 || info[0] != 13 || info[1] != 9 || data == null || data.length != 468) return null;
        DepthFrame f = new DepthFrame(timestamp);
        for (int y = 0; y < 8; y++) for (int x = 0; x < 8; x++) {
            int i = index(x, y), raw = data[(y * 13 + x) * 4 + 1] & 0xffff;
            int d = raw & 0x1fff;
            f.flags[i] = (raw >>> 13) & 7;
            // нулевая дальность не становится измерением даже при наличии флагов.
            if (d == 0) continue;
            f.mm[i] = d;
            f.count++;
            f.min = Math.min(f.min, d);
            f.max = Math.max(f.max, d);
        }
        return f;
    }
    /** rebuilds a frame stored by RawScan (values already in zone order). */
    static DepthFrame of(long timestamp, int[] mm, int[] flags) {
        DepthFrame f = new DepthFrame(timestamp);
        for (int i = 0; i < 64; i++) {
            f.flags[i] = flags[i];
            if (mm[i] <= 0) continue;
            f.mm[i] = mm[i];
            f.count++;
            f.min = Math.min(f.min, mm[i]);
            f.max = Math.max(f.max, mm[i]);
        }
        return f;
    }
    // ориентация tof samsung: поворот на 90 градусов по часовой относительно камеры.
    static int index(int x, int y) {
        return x * 8 + 7 - y;
    }
    int median() {
        if (count == 0) return 0;
        int[] a = new int[count];
        int n = 0;
        for (int d: mm) if (d > 0) a[n++] = d;
        Arrays.sort(a);
        return a[n / 2];
    }
    boolean sameValues(DepthFrame other) {
        return other != null && Arrays.equals(mm, other.mm) && Arrays.equals(flags, other.flags);
    }
}
