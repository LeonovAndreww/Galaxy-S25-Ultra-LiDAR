package com.vavin.vl53live;

import java.util.*;
public class SeamJoinTest {
    static void tri(ArrayList<Float> m, float[] a, float[] b, float[] c) {
        for (float[] p: new float[][] {
            a, b, c
        }
        ) {
            for (float v: p) m.add(v);
            m.add(1f);
        }
    }
    static float[] corner(float gap) {
        ArrayList<Float> m = new ArrayList<> ();
        float[] a = {
            gap, 0, 0
        }, b = {
            gap, .08f, 0
        }, c = {
            gap + .08f, 0, 0
        }, d = {
            gap + .08f, .08f, 0
        };
        tri(m, a, c, b);
        tri(m, b, c, d);
        float[] e = {
            0, 0, gap
        }, f = {
            0, .08f, gap
        }, g = {
            0, 0, gap + .08f
        }, h = {
            0, .08f, gap + .08f
        };
        tri(m, e, f, g);
        tri(m, g, f, h);
        float[] out = new float[m.size()];
        for (int i = 0; i < out.length; i++) out[i] = m.get(i);
        return out;
    }
    public static void main(String[] args) {
        float[] input = corner(.025f), out = SeamJoin.join(input);
        if (out.length != input.length + 48) throw new AssertionError("corner bridge " + (out.length - input.length));
        double expected = SurfaceMesh.area(input) + 2 * .025 * .08;
        if (Math.abs(SurfaceMesh.area(out) - expected) > 1e-6) throw new AssertionError("incorrect bridge area");
        if (SurfaceMeshTest.connected(out) != 1) throw new AssertionError("corner not connected");
        float[] wide = corner(.09f);
        if (SeamJoin.join(wide).length != wide.length) throw new AssertionError("unmeasured gap filled");
        System.out.println("SeamJoin passed: observed right-angle corner connected, wide gap left open");
    }
}
