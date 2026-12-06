package com.vavin.vl53live;
public class DepthQualityTest {
    public static void main(String[] args) {
        DepthFrame f = ScanMapTest.plane(200_000_000L, 180, 0);
        DepthQuality.Result r = DepthQuality.inspect(f, 80, 300, 45);
        if (r.valid < 58) throw new AssertionError("plane " + r.valid);
        f.mm[27] = 260;
        r = DepthQuality.inspect(f, 80, 300, 45);
        if (r.points[27] != null || r.valid < 45) throw new AssertionError("outlier " + r.valid);
        DepthQuality.Guide g = new DepthQuality.Guide();
        if (g.target() != 400) throw new AssertionError("initial distance");
        for (int j = 0; j < 6; j++) {
            DepthFrame d = ScanMapTest.plane(500_000_000L + j * 250_000_000L, 400, j % 2);
            g.observe(d, DepthQuality.inspect(d, 200, 850, 45), true);
        }
        if (g.target() != 600) throw new AssertionError("second distance " + g.target());
        for (int j = 0; j < 6; j++) {
            DepthFrame d = ScanMapTest.plane(3_000_000_000L + j * 250_000_000L, 600, j % 2);
            g.observe(d, DepthQuality.inspect(d, 200, 850, 45), true);
        }
        if (g.target() != 400) throw new AssertionError("best distance " + g.target());
        System.out.println("Depth quality: plane and isolated outlier passed; 40/60 cm comparison");
    }
}
