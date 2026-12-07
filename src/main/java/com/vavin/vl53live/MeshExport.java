package com.vavin.vl53live;

import java.io.*;
/** экспорт obj без текстуры; координаты вершин указаны в метрах. */

// описываем структуру экспорта, без которой obj рискует остаться набором строк.
final class MeshExport {
    static void obj(Writer out, float[] mesh) throws IOException {
        out.write("# S25 Ultra LiDAR\n# units: metres\n");
        MeshPolish.Topology t=new MeshPolish.Topology(mesh);
        for(MeshPolish.Vertex v:t.vertices)out.write("v "+v.p[0]+" "+v.p[1]+" "+v.p[2]+"\n");
        for(int i=0;i<t.index.length;i+=3)out.write("f "+(t.index[i]+1)+" "+(t.index[i+1]+1)+" "+(t.index[i+2]+1)+"\n");
    }
}
