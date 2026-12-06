package com.vavin.vl53live;
public class PoseInterpolationTest {
    public static void main(String[] args) {
        float h = (float) Math.sqrt(.5);
        float[] q = PoseInterpolation.rotation(new float[] {
            0, 0, 0, 1
        }, new float[] {
            0, h, 0, h
        }, .5f);
        if (Math.abs(PoseGate.angle(q, new float[] {
            0, 0, 0, 1
        }
        ) - 45) > 1e-3) throw new AssertionError("slerp");
        float[] p = PoseInterpolation.position(new float[] {
            0, 0, 0
        }, new float[] {
            2, 4, 6
        }, .5f);
        if (p[0] != 1 || p[1] != 2 || p[2] != 3) throw new AssertionError("translation");
        PoseGate g = new PoseGate();
        long t = 1_000_000_000L;
        for (int i = 0; i < 6; i++) g.accept(t += 33_000_000L, new float[3], new float[] {
            0, 0, 0, 1
        }
        );
        if (!g.safeForRender()) throw new AssertionError("good");
        if (g.accept(t += 33_000_000L, new float[3], new float[] {
            0, 0, 0, 1
        }, 9) || g.safeForRender()) throw new AssertionError("IMU disagreement hidden");
        System.out.println("PoseInterpolation/IMU passed");
    }
}
