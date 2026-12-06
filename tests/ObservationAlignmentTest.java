package com.vavin.vl53live;
public class ObservationAlignmentTest {
    public static void main(String[] args) {
        ScanMap m = new ScanMap();
        long ts = 100_000_000L;
        float[] q = {
            0, 0, 0, 1
        };
        for (int i = 0; i < 10; i++) m.add(ScanMapTest.plane(ts += 66_000_000L, 400, i % 3), new float[3], q, 200, 850, 45, false);
        int before = m.size();
        m.add(ScanMapTest.plane(ts += 66_000_000L, 400, 4), new float[] {
            0, 0, .007f
        }, q, 200, 850, 45, false);
        if (m.alignmentMm() < 2 || m.alignmentMm() > 6.01 || m.size() != before || ScanMap.norm(m.correctionVector()) > 0) throw
            new AssertionError("bounded local alignment " + m.alignmentMm());
        System.out.println("ObservationAlignment passed: small overlap correction without map/anchor displacement");
    }
}
