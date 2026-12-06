package com.vavin.vl53live;
/** участок зеленеет от повторных проходов, а не от количества пакетов. */
public class CoverageMapTest {
    private static void eq(boolean condition, String message) {
        if (!condition) throw new AssertionError(message);
    }
    public static void main(String[] args) {
        CoverageMap coverage = new CoverageMap();
        float[] p = {
            0, 0, - .4f
        }, n = {
            0, 0, 1
        }, camera = {
            0, 0, 0
        };
        long t = 1_000_000_000L;
        coverage.record(p, n, camera, t, 0, 0);
        for (int i = 1; i < 40; i++) coverage.record(p, n, camera, t + i * 80_000_000L, 0, 0);
        eq(coverage.confidence(p, n) == 0, "stationary repeated packets increased quality");
        // одного короткого прохода недостаточно: зелёный ещё нужно заслужить.
        for (int i = 1; i <= 16; i++) {
            float[] moving = {
                i * .01f, 0, 0
            };
            coverage.record(p, n, moving, t + 4_000_000_000L + i * 100_000_000L, i * .01f, 0);
        }
        eq(coverage.confidence(p, n) < .5, "one pass incorrectly counted as multiple traversals");
        // возвращаемся к участку после реального перемещения и паузы между наблюдениями.
        for (int pass = 1; pass < 5; pass++) {
            float[] viewpoint = {
                pass % 2 == 0 ? - .06f: .06f, 0, 0
            };
            coverage.record(p, n, viewpoint, t + 7_000_000_000L + pass * 1_200_000_000L, .16f + pass * .14f, 0);
            eq(coverage.confidence(p, n) <= 1, "confidence above 1");
        }
        eq(coverage.confidence(p, n) > .99f, "five distinct traversals should make a patch green: " + coverage.confidence(p, n));
        float[] other = {
            .24f, 0, - .4f
        };
        coverage.record(other, n, camera, t + 15_000_000_000L, 2.4f, 0);
        eq(coverage.confidence(other, n) == 0, "a new patch inherited nearby completed quality");
        CoverageMap.Summary s = coverage.summary();
        eq(s.patches == 2 && s.green == 1 && s.percentage() == 50, "local quality summary " + s.patches + "/" + s.green);
        coverage.clear();
        eq(coverage.summary().patches == 0, "new scan retained quality from old one");
        System.out.println("CoverageMap passed: duplicates ignored; separate traversals -> green; missing region -> red");
    }
}
