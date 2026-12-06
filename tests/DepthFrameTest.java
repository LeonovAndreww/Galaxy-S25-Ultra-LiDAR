package com.vavin.vl53live;
public class DepthFrameTest {
    public static void main(String[] args) {
        int[] a = new int[468];
        for (int y = 0; y < 8; y++) for (int x = 0; x < 8; x++) a[(y * 13 + x) * 4 + 1] = 100 + y * 8 + x;
        a[1] = - 7884;
        DepthFrame f = DepthFrame.decode(new int[] {
            13, 9, 0
        }, a, 1);
        if (f.count != 64 || f.mm[7] != 308 || f.flags[7] != 7 || f.mm[56] != 163
            || f.max != 308) throw new AssertionError("decode");
        if (f.mm[DepthFrame.index(7, 7)] != 163 || f.mm[DepthFrame.index(7, 0)] != 107 || f.mm[DepthFrame.index(0,
            7)] != 156) throw new AssertionError("fixed 90 degree mapping");
        a[1] = 0;
        f = DepthFrame.decode(new int[] {
            13, 9, 0
        }, a, 2);
        if (f.count != 63 || f.mm[7] != 0) throw new AssertionError("zero");
        if (DepthFrame.decode(new int[] {
            8, 8, 0
        }, a, 0) != null) throw new AssertionError("layout");
        System.out.println("DepthFrame tests passed");
    }
}
