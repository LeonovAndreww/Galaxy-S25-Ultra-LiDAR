package com.vavin.vl53live;
/** первый кадр даёт красный предпросмотр, но итоговая сетка строится только по подтверждённым точкам. */
public class CoveragePipelineTest {
    public static void main(String[] args) {
        ScanMap m = new ScanMap();
        float[] camera = new float[3], rot = {
            0, 0, 0, 1
        };
        m.add(ScanMapTest.plane(100_000_000L, 400, 0), camera, rot, 200, 850, 45, false);
        ScanMap.Snapshot live = m.snapshot(true);
        float[] triangles = SurfaceMesh.build(live.xyz, live.normals);
        if (triangles.length < 300) throw new AssertionError("first frame has no red triangle overlay");
        float[] heat = CoverageProjector.project(triangles, live.xyz, live.normals, live.coverage);
        if (heat.length != triangles.length / 4) throw new AssertionError("bad triangle confidence buffer");
        for (float q: heat) if (q != 0) throw new AssertionError("first pass not red: " + q);
        if (m.snapshot().xyz.length != 0) throw new AssertionError("pending surface was exported");
        System.out.println("CoveragePipeline passed: first real ToF frame displays red geometry, confirmed export remains empty");
    }
}
