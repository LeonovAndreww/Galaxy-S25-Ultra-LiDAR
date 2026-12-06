package com.vavin.vl53live;

import java.util.*;
public class SurfaceNormalizationTest {
    static double rms(float[] mesh, double z) {
        double s = 0;
        for (int i = 2; i < mesh.length; i += 4) {
            double d = mesh[i] - z;
            s += d * d;
        }
        return Math.sqrt(s / (mesh.length / 4));
    }
    public static void main(String[] args) {
        float[] p = SurfaceMeshTest.plane(16, 16, .018f, false);
        Random rng = new Random(42);
        double before = 0;
        for (int i = 2; i < p.length; i += 3) {
            double d = (rng.nextDouble() - .5) * .021;
            if (i == 3 * 85 + 2) d = .024;
            p[i] += d;
            before += d * d;
        }
        before = Math.sqrt(before / (p.length / 3));
        float[] out = SurfaceMesh.build(p, SurfaceMeshTest.normals(p));
        double after = rms(out, - .3);
        if (out.length < 1000 || SurfaceMeshTest.connected(out) != 1 || after > before
            * .40) throw new AssertionError("noisy plane " + before + " -> " + after + " faces " + out.length / 12 + " comps "
            + SurfaceMeshTest.connected(out));
        float[] curved = SurfaceMeshTest.plane(18, 18, .018f, false), normal = new float[curved.length];
        for (int i = 0; i < curved.length; i += 3) {
            float x = curved[i] - .153f;
            curved[i + 2] += .9f * x * x;
            normal[i] = - 1.8f * x;
            normal[i + 2] = 1;
            float[] n = {
                normal[i], 0, 1
            };
            ScanMap.normalize(n);
            normal[i] = n[0];
            normal[i + 2] = n[2];
        }
        float[] curve = SurfaceMesh.build(curved, normal);
        double min = 1, max = - 1;
        for (int i = 2; i < curve.length; i += 4) {
            min = Math.min(min, curve[i]);
            max = Math.max(max, curve[i]);
        }
        if (curve.length < 1000 || max - min < .013) throw new AssertionError("curvature lost " + (max - min));
        float[] steps = SurfaceMeshTest.plane(16, 10, .020f, false);
        for (int i = 0; i < steps.length; i += 3) if (steps[i] >= .15f) steps[i + 2] += .06f;
        float[] step = SurfaceMesh.build(steps, SurfaceMeshTest.normals(steps));
        int low = 0, high = 0;
        for (int i = 2; i < step.length; i += 4) {
            if (Math.abs(step[i] + .3) < .003) low++;
            if (Math.abs(step[i] + .24) < .003) high++;
        }
        if (low < 30 || high < 30) throw new AssertionError("step erased");
        System.out.printf(Locale.US,
            "SurfaceNormalization passed: noisy plane RMS %.2f -> %.2f mm; curvature span %.1f mm; 60 mm step preserved%n",
            before * 1000, after * 1000,(max - min) * 1000);
    }
}
