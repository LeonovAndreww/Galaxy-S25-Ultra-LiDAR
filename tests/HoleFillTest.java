package com.vavin.vl53live;

import java.util.*;
public class HoleFillTest {
    public static void main(String[] args) {
        ArrayList<Float> m = new ArrayList<> ();
        for (int y = 0; y < 3; y++) for (int x = 0; x < 3; x++) {
            if (x == 1 && y == 1) continue;
            float[] a = {
                x * .02f, y * .02f, 0
            }, b = {
                (x + 1) * .02f, y * .02f, 0
            }, c = {
                x * .02f,(y + 1) * .02f, 0
            }, d = {
                (x + 1) * .02f,(y + 1) * .02f, 0
            };
            SeamJoinTest.tri(m, a, b, c);
            SeamJoinTest.tri(m, b, d, c);
        }
        float[] p = new float[m.size()];
        for (int i = 0; i < p.length; i++) p[i] = m.get(i);
        float[] filled = HoleFill.fill(p);
        if (filled.length != p.length + 48 || Math.abs(SurfaceMesh.area(filled)
            - .0036) > 1e-6) throw new AssertionError("small hole fill " + filled.length);
        float[] patch = Arrays.copyOf(p, 24);
        if (HoleFill.fill(patch).length != patch.length) throw new AssertionError("external cap");
        System.out.println("HoleFill passed: bounded enclosed planar hole filled, outer edges left open");
    }
}
