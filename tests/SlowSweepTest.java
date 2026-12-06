package com.vavin.vl53live;
public class SlowSweepTest {
    public static void main(String[] args) {
        ScanMap m = new ScanMap();
        long ts = 100_000_000L;
        float[] q = {
            0, 0, 0, 1
        };
        for (int j = 0; j < 12; j++) m.add(ScanMapTest.plane(ts += 66_000_000L, 400, j % 3), new float[3], q, 200, 850, 45, false);
        int before = m.size();
        if (before < 40) throw new AssertionError("initial surface " + before);
        for (int j = 0; j < 101; j++) m.add(ScanMapTest.plane(ts += 66_000_000L, 400, j % 3), new float[] {
            j * .002f, 0, 0
        }, q, 200, 850, 45, false);
        int extended = m.size();
        if (extended <= before || m.trackingConflict()) throw new AssertionError("slow scan " + extended);
        for (int j = 100; j >= 0; j--) m.add(ScanMapTest.plane(ts += 66_000_000L, 400, j % 3), new float[] {
            j * .002f, 0, 0
        }, q, 200, 850, 45, false);
        ScanMap.Snapshot s = m.snapshot();
        for (int i = 2; i < s.xyz.length; i += 3) if (Math.abs(s.xyz[i] + .4f) > .008f) throw new AssertionError("duplicate layer");
        float[] mesh = SurfaceMesh.build(s.xyz, s.normals);
        if (mesh.length < 98 * 12 || SurfaceMeshTest.connected(mesh) != 1) throw new AssertionError("disconnected sweep "
            + mesh.length / 12 + " " + SurfaceMeshTest.connected(mesh));
        System.out.println("SlowSweep passed: " + before + " -> " + extended + " -> " + m.size() + " surfels, " + mesh.length / 12
            + " connected faces; no second layer");
    }
}
