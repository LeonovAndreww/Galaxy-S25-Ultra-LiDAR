package com.vavin.vl53live;
public class ConflictRecoveryTest {
    public static void main(String[] args) {
        ScanMap m = new ScanMap();
        long ts = 100_000_000L;
        float[] t = {
            0, 0, 0
        }, q = {
            0, 0, 0, 1
        };
        for (int j = 0; j < 8; j++) m.add(ScanMapTest.plane(ts += 66_000_000L, 180, j % 3), t, q, 80, 300, 45, false);
        int before = m.size();
        if (before < 40) throw new AssertionError("initial plane");
        for (int j = 0; j < 4; j++) m.add(ScanMapTest.plane(ts += 66_000_000L, 220, j), t, q, 80, 300, 45, false);
        if (!m.trackingConflict() || m.size() != before) throw new AssertionError("conflict preservation");
        float[] next = {
            .35f, 0, 0
        };
        for (int j = 0; j < 8; j++) m.add(ScanMapTest.plane(ts += 66_000_000L, 180, j % 3), next, q, 80, 300, 45, false);
        if (m.trackingConflict() || m.size() < before + 40) throw new AssertionError("new region must recover, points=" + m.size());
        for (int j = 0; j < 8; j++) m.add(ScanMapTest.plane(ts += 66_000_000L, 220, j % 3), t, q, 80, 300, 45, false);
        m.add(ScanMapTest.plane(ts += 66_000_000L, 180, 4), next, q, 80, 300, 45, false);
        if (m.trackingConflict()) throw new AssertionError("matching frame clears warning");
        PoseGate g = new PoseGate();
        long ns = 100_000_000L;
        for (int j = 0; j < 8; j++) g.accept(ns += 33_000_000L, t, q);
        if (g.accept(ns += 33_000_000L, new float[] {
            .012f, 0, 0
        }, q) || !g.safeForRender()) throw new AssertionError("fast motion must pause integration, not hide trusted overlay");
        g.loss();
        if (g.safeForRender()) throw new AssertionError("actual tracking loss cannot render registered overlay");
        float[] triangle = {
            0, 0, 0, 1, 1, 0, 0, 1, 0, 1, 0, 1
        };
        double a = SurfaceMesh.area(triangle);
        if (Math.abs(a - .5) > 1e-8 || SurfaceMesh.usableReplacement(a, 0) || SurfaceMesh.usableReplacement(a,
            .2) || !SurfaceMesh.usableReplacement(a, .49)) throw new AssertionError("mesh retention");
        System.out.println("ConflictRecovery passed: new region unlocked, prior geometry retained, render gating separated, mesh area guard");
    }
}
