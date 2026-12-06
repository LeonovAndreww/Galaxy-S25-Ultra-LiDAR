package com.vavin.vl53live;
/** первый проход может отобразиться красным, но не попадает в подтверждённую модель. */
public class ProvisionalCoverageTest {
    public static void main(String[] args) {
        ScanMap map = new ScanMap();
        long t = 100_000_000L;
        map.add(ScanMapTest.plane(t, 400, 0), new float[3], new float[] {
            0, 0, 0, 1
        }, 200, 900, 45, false);
        if (map.snapshot().xyz.length != 0) throw new AssertionError("provisional scan leaked into confirmed model");
        ScanMap.Snapshot live = map.snapshot(true);
        if (live.xyz.length < 60 * 3 || live.coverage.length != live.xyz.length
            / 3) throw new AssertionError("red preview missing");
        for (float c: live.coverage) if (c != 0) throw new AssertionError("first frame must stay red, got " + c);
        System.out.println("ProvisionalCoverage passed: live red preview, final confirmed-only map");
    }
}
