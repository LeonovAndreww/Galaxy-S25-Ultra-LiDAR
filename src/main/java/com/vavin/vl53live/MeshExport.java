package com.vavin.vl53live;
import java.io.*;
/** Standard untextured OBJ fallback; all vertices are in metres. */
final class MeshExport {
    static void obj(Writer out,float[] mesh)throws IOException {
        out.write("# S25 Ultra LiDAR\n# units: metres\n");
        for(int i=0;i<mesh.length;i+=4)out.write("v "+mesh[i]+" "+mesh[i+1]+" "+mesh[i+2]+"\n");
        for(int i=0;i<mesh.length/4;i+=3)out.write("f "+(i+1)+" "+(i+2)+" "+(i+3)+"\n");
    }
}
