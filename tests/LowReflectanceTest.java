package com.vavin.vl53live;

import java.util.*;
/** при слабом отражении могут остаться две соседние зоны; доверяем только измеренной дальности. */
public class LowReflectanceTest {
    static DepthFrame sparse(long t, int variation) {
        int[] data = new int[468];
        double a = Math.tan(Math.toRadians(22.5));
        int[][] coords = {
            {
                1, 1
            }, {
                2, 1
            }, {
                1, 2
            }, {
                5, 5
            }, {
                6, 5
            }, {
                5, 6
            }
        };
        for (int[] c: coords) {
            int x = c[0], y = c[1];
            double u = ((x + .5) / 4 - 1) * a, v = ((y + .5) / 4 - 1) * a;
            data[(y * 13 + x) * 4 + 1] = (int) Math.round(400 * Math.sqrt(1 + u * u + v * v)) + variation;
        }
        return DepthFrame.decode(new int[] {
            13, 9, 0
        }, data, t);
    }
    public static void main(String[] args) throws Exception {
        DepthFrame a = sparse(100_000_000L, 0);
        if (a.count != 6) throw new AssertionError("only real returns should exist");
        DepthQuality.Result quality = DepthQuality.inspect(a, 200, 850, 45);
        if (quality.valid < 6) throw new AssertionError("two-neighbour real depth lost: " + quality.valid);
        for (int i = 0; i < 64; i++) if (a.mm[i] == 0
            && quality.points[i] != null) throw new AssertionError("fabricated zero depth");
        ScanMap map = new ScanMap();
        float[] camera = {
            0, 0, 0
        }, q = {
            0, 0, 0, 1
        };
        for (int i = 0; i < 6; i++) map.add(sparse(100_000_000L + i * 90_000_000L, i % 3), camera, q, 200, 850, 45, false, false);
        if (map.size() < 4) throw new AssertionError("sparse dark surface not confirmed: " + map.size());
        System.out.println("LowReflectanceTest passed: sparse real returns accepted/confirmed, absent zones not fabricated");
    }
}
