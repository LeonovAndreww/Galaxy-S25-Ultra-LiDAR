package com.vavin.vl53live;

import java.util.*;
/** переносим достоверность скана на вершины сетки, не меняя формат модели. */

// переносим уверенность с измерений на готовую сетку, не склеивая соседние стены.
final class CoverageProjector {
    private static final float CELL = .04f, MAX_DISTANCE = .075f;
    private static long key(int a, int b, int c) {
        return ((a & 0x1fffffL) << 42) |((b & 0x1fffffL) << 21) |(c & 0x1fffffL);
    }
    private static int cell(float v) {
        return (int) Math.floor(v / CELL);
    }
    static float[] project(float[] mesh, float[] source, float[] confidence) {
        return project(mesh, source, null, confidence);
    }
    static float[] project(float[] mesh, float[] source, float[] normals, float[] confidence) {
        if (source.length % 3 != 0 || source.length / 3 != confidence.length || mesh.length % SurfaceMesh.STRIDE != 0
            || (normals != null && normals.length != source.length)) throw new IllegalArgumentException("coverage arrays");
        HashMap<Long, ArrayList<Integer>> spatial = new HashMap<> ();
        for (int i = 0; i < confidence.length; i++) {
            int k = i * 3;
            spatial.computeIfAbsent(key(cell(source[k]), cell(source[k + 1]), cell(source[k + 2])), x -> new ArrayList<> ()).add(i);
        }
        MeshPolish.Topology topology=new MeshPolish.Topology(mesh);
        topology.normals();
        float[] values=new float[topology.vertices.size()];
        for(int i=0;i<values.length;i++) {
            MeshPolish.Vertex vertex=topology.vertices.get(i);
            float x=vertex.p[0],y=vertex.p[1],z=vertex.p[2];
            float[] nearest={Float.MAX_VALUE,Float.MAX_VALUE,Float.MAX_VALUE};
            float[] grades=new float[3];
            float bestGreen=Float.POSITIVE_INFINITY,bestAny=Float.POSITIVE_INFINITY;
            int cx=cell(x),cy=cell(y),cz=cell(z);
            for(int dx=-2;dx<=2;dx++) for(int dy=-2;dy<=2;dy++) for(int dz=-2;dz<=2;dz++) {
                ArrayList<Integer> near=spatial.get(key(cx+dx,cy+dy,cz+dz));
                if(near==null) continue;
                for(int idx:near) {
                    int j=idx*3;
                    float a=source[j]-x,b=source[j+1]-y,c=source[j+2]-z;
                    float d2=a*a+b*b+c*c;
                    if(d2>MAX_DISTANCE*MAX_DISTANCE) continue;
                    float h=0;
                    if(normals!=null) {
                        float agreement=Math.abs(normals[j]*vertex.n[0]+normals[j+1]*vertex.n[1]+normals[j+2]*vertex.n[2]);
                        if(agreement<.50f) continue;
                        h=a*normals[j]+b*normals[j+1]+c*normals[j+2];
                        if(Math.abs(h)>.025f) continue;
                    }
                    float tangent=Math.max(0,d2-h*h);
                    float score=tangent+4*h*h;
                    bestAny=Math.min(bestAny,score);
                    if(confidence[idx]>=.95f && tangent<=.032f*.032f && Math.abs(h)<=.014f)
                        bestGreen=Math.min(bestGreen,score);
                    for(int t=0;t<3;t++) if(score<nearest[t]) {
                        for(int q=2;q>t;q--) {nearest[q]=nearest[q-1];grades[q]=grades[q-1];}
                        nearest[t]=score;grades[t]=confidence[idx];break;
                    }
                }
            }
            float sum=0,weights=0;
            for(int j=0;j<3;j++) if(nearest[j]!=Float.MAX_VALUE) {
                float w=1/(.0001f+nearest[j]);sum+=grades[j]*w;weights+=w;
            }
            // Stable, compatible physical support wins over a nearby fresh measurement,
            // but never across a depth discontinuity.
            values[i]=bestGreen<Float.POSITIVE_INFINITY && bestGreen<=bestAny+.0006f?1:
                weights>0?ScanMap.clamp(sum/weights,0,1):0;
        }
        // Remove isolated red speckles inside a measured, continuous green neighbourhood.
        float[] stableValues=values.clone();
        for(int i=0;i<values.length;i++) {
            if(values[i]>=.95f) continue;
            MeshPolish.Vertex v=topology.vertices.get(i);
            int compatible=0,green=0;
            for(int j:v.adjacent) {
                MeshPolish.Vertex b=topology.vertices.get(j);
                float[] d=ScanMap.sub(b.p,v.p);
                if(ScanMap.norm(d)>.045f || Math.abs(ScanMap.dot(v.n,b.n))<.80f || Math.abs(ScanMap.dot(d,v.n))>.012f) continue;
                compatible++;
                if(values[j]>=.95f) green++;
            }
            // Interpolate within an observed patch, without counting an additional scan pass.
            if(values[i]>=.60f && green>=3 && green==compatible) stableValues[i]=Math.max(values[i],.8f);
        }
        values=stableValues;
        float[] result=new float[topology.index.length];
        for(int i=0;i<result.length;i++) result[i]=values[topology.index[i]];
        return result;
    }
}
