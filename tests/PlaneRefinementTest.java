package com.vavin.vl53live;

import java.util.*;
public class PlaneRefinementTest {
    public static void main(String[] args) {
        float[] p = SurfaceMeshTest.plane(20, 20, .017f, false);
        Random r = new Random(109);
        for (int i = 2; i < p.length; i += 3) p[i] +=(r.nextFloat() - .5f) * .027f;
        double before = 0;
        for (int i = 2; i < p.length; i += 3) {
            double z = p[i] + .3;
            before += z * z;
        }
        before = Math.sqrt(before / (p.length / 3));
        float[] mesh = SurfaceMesh.build(p, SurfaceMeshTest.normals(p));
        if (mesh.length < 1000) throw new AssertionError("mesh lost");
        double after = SurfaceNormalizationTest.rms(mesh, - .3f);
        if (after > before * .45) throw new AssertionError("not planar enough: " + before + "->" + after);
        float[] polished = MeshPolish.smooth(mesh, 12);
        double finalErr = SurfaceNormalizationTest.rms(polished, - .3f);
        if (finalErr > before * .45 || SurfaceMeshTest.connected(polished) != 1) throw new AssertionError("final quality "
            + finalErr);
        // 60 mm ridge must survive earlier chart segmentation and final polishing.
        float[] step = SurfaceMeshTest.plane(18, 12, .020f, false);
        for (int i = 0; i < step.length; i += 3) if (step[i] >= .17f) step[i + 2] += .060f;
        float[] done = MeshPolish.smooth(SurfaceMesh.build(step, SurfaceMeshTest.normals(step)), 12);
        int low = 0, high = 0;
        for (int i = 2; i < done.length; i += 4) {
            if (Math.abs(done[i] + .3f) < .012) low++;
            if (Math.abs(done[i] + .24f) < .012) high++;
        }
        if (low < 20 || high < 20) throw new AssertionError("edge collapsed " + low + "/" + high);
        System.out.printf(Locale.US, "PlaneRefinementTest passed: RMS %.2f->%.2f mm, step intact%n", before * 1000,
            finalErr * 1000);
    }
}
