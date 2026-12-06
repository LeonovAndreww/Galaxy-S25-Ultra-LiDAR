package com.vavin.vl53live;

import java.util.*;
/** предпросмотр остаётся быстрым, а финальная сетка получает усиленное ограниченное сглаживание. */
public class FastPreviewTest {
    public static void main(String[] args) {
        if (MeshUpdatePolicy.intervalMs(0) != 300 || MeshUpdatePolicy.intervalMs(3000) != 420
            || MeshUpdatePolicy.intervalMs(6000) != 600 || MeshUpdatePolicy.intervalMs(18000) != 850
            || MeshUpdatePolicy.intervalMs(30000) != 1100) throw new AssertionError("adaptive rebuild cadence")
        ;
        if (MeshUpdatePolicy.previewStep(2000) >= MeshUpdatePolicy.previewStep(9000)) throw new
            AssertionError("preview density should decrease as map grows");
        float[] noisy = MeshPolishTest.wavy(18), live = MeshPolish.smooth(noisy, 2), previous = MeshPolish.smooth(noisy),
            high = MeshPolish.smooth(noisy, 10);
        double input = SurfaceNormalizationTest.rms(noisy, - .4), fast = SurfaceNormalizationTest.rms(live, - .4);
        double last = SurfaceNormalizationTest.rms(previous, - .4), finalRms = SurfaceNormalizationTest.rms(high, - .4);
        if (fast >= input || finalRms > last * 1.03 || finalRms > fast * .95) throw new AssertionError("preview/final polish: "
            + input + " -> " + fast + " -> " + last + " -> " + finalRms);
        if (SurfaceMeshTest.connected(high) != 1) throw new AssertionError("HQ mesh disconnected");
        for (int i = 0; i < high.length; i += 4) {
            float[] a = Arrays.copyOfRange(noisy, i, i + 3), b = Arrays.copyOfRange(high, i, i + 3);
            if (ScanMap.distance(a, b) > .0201f) throw new AssertionError("HQ displacement unsafe");
        }
        float[] flatXyz = new float[64 * 3], normals = new float[64 * 3];
        for (int y = 0; y < 8; y++) for (int x = 0; x < 8; x++) {
            int i = y * 8 + x;
            flatXyz[i * 3] = x * .009f;
            flatXyz[i * 3 + 1] = y * .009f;
            flatXyz[i * 3 + 2] = - .4f;
            normals[i * 3 + 2] = 1;
        }
        float[] original = SurfaceMesh.build(flatXyz, normals), coarse = SurfaceMesh.build(flatXyz, normals, .014f);
        if (original.length == 0 || coarse.length == 0 || coarse.length > original.length) throw new
            AssertionError("coarse preview mesh");
        PoseGate gate = new PoseGate();
        long time = 100_000_000L;
        float[] q = {
            0, 0, 0, 1
        };
        boolean accepted = false;
        for (int k = 0; k < 15; k++) {
            accepted = gate.accept(time, new float[] {
                k * .0044f, 0, 0
            }, q);
            time += 33_000_000L;
        }
        if (!accepted) throw new AssertionError("continuous ~13 cm/s sweep rejected");
        if (gate.accept(time, new float[] {
            15 * .012f, 0, 0
        }, q)) throw new AssertionError("fast unsafe sweep accepted");
        ScanMap m = new ScanMap();
        long ts = 100_000_000L;
        for (int k = 0; k < 10; k++) {
            m.add(ScanMapTest.plane(ts += 66_000_000L, 400, k % 3), new float[3], q, 200, 850, 45, false);
            ScanMap.Status state = m.status();
            if (state.confirmed != m.size() || state.pending < 0 || state.confirmed + state.pending != m.snapshot().xyz.length / 3
                + state.pending) throw new AssertionError("map status counters");
        }
        System.out.printf(Locale.US,
            "FastPreview v0.12: RMS input %.2f / live %.2f / v0.11 %.2f / final %.2f mm, triangles full %d / coarse %d, 13cm/s pose passes%n", input * 1000, fast * 1000, last * 1000, finalRms * 1000, original.length / 12, coarse.length / 12)
        ;
    }
}
