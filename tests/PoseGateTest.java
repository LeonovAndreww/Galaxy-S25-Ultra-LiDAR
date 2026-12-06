package com.vavin.vl53live;
public class PoseGateTest {
    public static void main(String[] args) {
        PoseGate g = new PoseGate();
        float[] q = {
            0, 0, 0, 1
        }, t = {
            0, 0, 0
        };
        long ns = 100_000_000L;
        boolean ok = false;
        for (int j = 0; j < 7; j++, ns += 33_000_000L) ok = g.accept(ns, t, q);
        if (!ok) throw new AssertionError("stable");
        if (g.accept(ns, new float[] {
            .25f, 0, 0
        }, q)) throw new AssertionError("jump");
        ns += 33_000_000L;
        for (int j = 0; j < 7; j++, ns += 33_000_000L) if (g.accept(ns, new float[] {
            .25f, 0, 0
        }, q)) throw new AssertionError("unsafe relocation");
        for (int j = 0; j < 8; j++, ns += 33_000_000L) ok = g.accept(ns, t, q);
        if (!ok) throw new AssertionError("recovery");
        g.loss();
        if (g.accept(ns, t, q)) throw new AssertionError("loss");
        System.out.println("PoseGate tests passed");
    }
}
