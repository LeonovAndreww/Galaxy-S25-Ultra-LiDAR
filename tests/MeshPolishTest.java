package com.vavin.vl53live;

import java.util.*;
public class MeshPolishTest {
    static float[] wavy(int n) {
        float[] m = new float[(n - 1) * (n - 1) * 24];
        float[][] p = new float[n * n][3];
        Random r = new Random(19);
        for (int y = 0; y < n; y++) for (int x = 0; x < n; x++) p[y * n + x] = new float[] {
            x * .018f, y * .018f, - .4f + (r.nextFloat() - .5f) * .018f
        };
        int i = 0;
        for (int y = 0; y < n - 1; y++) for (int x = 0; x < n - 1; x++) {
            int a = y * n + x;
            for (int j: new int[] {
                a, a + 1, a + n, a + 1, a + n + 1, a + n
            }
            ) {
                for (float k: p[j]) m[i++] = k;
                m[i++] = 1;
            }
        }
        return m;
    }
    public static void main(String[] args) {
        float[] m = wavy(14), out = MeshPolish.smooth(m);
        double a = SurfaceNormalizationTest.rms(m, - .4), b = SurfaceNormalizationTest.rms(out, - .4);
        if (out.length != m.length || SurfaceMeshTest.connected(out) != 1 || b > a * .65) throw new AssertionError("polish " + a
            + " -> " + b);
        if (Math.abs(SurfaceMesh.area(out) / SurfaceMesh.area(m) - 1) > .25) throw new AssertionError("area changed");
        for (int i = 0; i < m.length; i += 4) {
            float d = ScanMap.distance(Arrays.copyOfRange(m, i, i + 3), Arrays.copyOfRange(out, i, i + 3));
            if (d > .0151) throw new AssertionError("displacement");
        }
        System.out.printf(Locale.US, "MeshPolish: connected mesh RMS %.2f -> %.2f mm, bounded displacement%n", a * 1000, b * 1000);
    }
}
