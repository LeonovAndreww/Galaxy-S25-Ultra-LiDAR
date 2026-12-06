package com.vavin.vl53live;
public class PoseSurfaceTest {
    public static void main(String[] args) {
        ScanMap map = new ScanMap();
        long ts = 100_000_000L;
        for (int frame = 0; frame < 32; frame++) {
            float angle = (float) Math.toRadians(frame < 12 ? 0:(frame - 12) * .6);
            float[] q = {
                0,(float) Math.sin(angle / 2), 0,(float) Math.cos(angle / 2)
            };
            float[] t = {
                0, 0, 0
            };
            int[] raw = new int[468];
            for (int y = 0; y < 8; y++) for (int x = 0; x < 8; x++) {
                int rotated = DepthFrame.index(x, y);
                float[] ray = ScanMap.ray(rotated % 8, rotated / 8, 1000, 45);
                float[] world = ScanMap.transform(ray, t, q);
                raw[(y * 13 + x) * 4 + 1] = (int) Math.round(180 / (- world[2])) + frame % 3 - 1;
            }
            DepthFrame f = DepthFrame.decode(new int[] {
                13, 9, 0
            }, raw, ts += 66_000_000L);
            map.add(f, t, q, 80, 300, 45, false);
        }
        ScanMap.Snapshot s = map.snapshot();
        if (s.xyz.length < 150) throw new AssertionError("too few points");
        float max = 0;
        for (int i = 2; i < s.xyz.length; i += 3) max = Math.max(max, Math.abs(s.xyz[i] + .18f));
        if (max > .005) throw new AssertionError("fixed surface shifted by " + max);
        float[] mesh = SurfaceMesh.build(s.xyz, s.normals);
        if (mesh.length < 600 || SurfaceMeshTest.connected(mesh) != 1) throw new AssertionError("surface fragmented on rotation");
        System.out.println("PoseSurface passed: static plane while rotating, max error " + max * 1000 + " mm (synthetic), "
            + mesh.length / 12 + " faces");
    }
}
