package com.vavin.vl53live;

import java.io.*;
public class MeshExportTest {
    public static void main(String[] args) throws Exception {
        float[] p = SurfaceMeshTest.plane(8, 8, .025f, false);
        float[] m = SurfaceMesh.build(p, SurfaceMeshTest.normals(p));
        StringWriter w = new StringWriter();
        MeshExport.obj(w, m);
        if (!w.toString().startsWith("# S25 Ultra LiDAR") || !w.toString().contains("\nf 1 2 3\n")) throw new
            AssertionError("plain OBJ export");
        System.out.println("MeshExportTest passed: untextured OBJ fallback");
    }
}
