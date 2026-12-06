package com.vavin.vl53live;
public class ScanMapTest {
    static final float[] Q = {
        0, 0, 0, 1
    };
    static DepthFrame plane(long ts, int z, int variation) {
        int[] a = new int[468];
        double k = Math.tan(Math.toRadians(22.5));
        for (int y = 0; y < 8; y++) for (int x = 0; x < 8; x++) {
            double u = ((x + .5) / 4 - 1) * k, v = ((y + .5) / 4 - 1) * k;
            a[(y * 13 + x) * 4 + 1] = (int) Math.round(z * Math.sqrt(1 + u * u + v * v)) + variation;
        }
        return DepthFrame.decode(new int[] {
            13, 9, 0
        }, a, ts);
    }
    public static void main(String[] args) throws Exception {
        ScanMap m = new ScanMap();
        float[] t = {
            0, 0, 0
        };
        long ts = 100_000_000L;
        DepthFrame a = plane(ts, 180, 0);
        m.add(a, t, Q, 80, 300, 45, false);
        if (m.size() != 0 || m.snapshot().pending < 40) throw new AssertionError("first frame pending");
        for (int j = 0; j < 10; j++) m.add(plane(ts += 66_000_000L, 180, 0), t, Q, 80, 300, 45, false);
        if (m.size() != 0) throw new AssertionError("duplicate metadata must not confirm");
        for (int j = 1; j <= 2; j++) m.add(plane(ts += 66_000_000L, 180, j), t, Q, 80, 300, 45, false);
        if (m.size() != 0) throw new AssertionError("less than four distinct observations");
        m.add(plane(ts += 66_000_000L, 180, 3), t, Q, 80, 300, 45, false);
        int n = m.size();
        if (n < 40) throw new AssertionError("stationary temporal confirmation " + n);
        for (int j = 0; j < 12; j++) m.add(plane(ts += 66_000_000L, 180, 1 + j % 2), new float[] {
            j % 2 == 0 ? .002f: 0, 0, 0
        }, Q, 80, 300, 45, false);
        if (m.size() > n + 12 || m.snapshot().registered == 0) throw new AssertionError("duplicate fusion/registration " + m.size()
            + " vs " + n);
        ScanMap.Snapshot s = m.snapshot();
        for (int i = 2; i < s.xyz.length; i += 3) if (Math.abs(s.xyz[i] + .18) > .008) throw new AssertionError("planarity");
        int stableSize = m.size(), stableFrames = s.frames;
        for (int j = 0; j < 4; j++) m.add(plane(ts += 66_000_000L, 220, j), new float[] {
            .004f, 0, 0
        }, Q, 80, 300, 45, false);
        if (m.size() != stableSize || m.snapshot().frames != stableFrames
            || !m.trackingConflict()) throw new AssertionError("inconsistent plane rejected and conflict raised");
        m.add(plane(ts += 66_000_000L, 180, 1), t, Q, 80, 300, 45, false);
        if (m.trackingConflict()) throw new AssertionError("recover after matching known geometry");
        int before = m.size();
        m.add(plane(ts += 66_000_000L, 900, 0), new float[] {
            .1f, 0, 0
        }, Q, 80, 300, 45, false);
        if (m.size() != before) throw new AssertionError("range");
        for (int j = 0; j < 22; j++) m.add(plane(ts += 66_000_000L, 180, j % 3), new float[] {
            .005f + j * .0015f, 0, 0
        }, Q, 80, 300, 45, false);
        if (m.size() <= before) throw new AssertionError("new area not growing: " + m.size());
        s = m.snapshot();
        float[] mesh = SurfaceMesh.build(s.xyz, s.normals);
        if (mesh.length < 300) throw new AssertionError("fused mesh");
        float h = (float) Math.sqrt(.5);
        float[] r = ScanMap.transform(new float[] {
            0, 0, - 1
        }, new float[3], new float[] {
            0, h, 0, h
        }
        );
        if (Math.abs(r[0] + 1) > 1e-5 || Math.abs(r[2]) > 1e-5) throw new AssertionError("quaternion");
        System.out.println("ScanMap passed: initial " + n + ", extended " + m.size() + ", merges " + s.merged + ", faces "
            + mesh.length / 12);
    }
}
