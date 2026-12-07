package com.vavin.vl53live;

import java.util.*;
/** закрываем только небольшие внутренние пробелы, внешние границы не выдумываем. */

// заполняем только небольшие локальные пробелы, где геометрия это позволяет.
final class HoleFill {
    private static final float MAX_DIAMETER = .065f;
    static final class Edge {
        String a, b;
        float[] p, q, inside, n;
        float shade;
        int count = 1;
        Edge(String a, String b, float[] p, float[] q, float[] in, float[] n, float s) {
            this.a = a;
            this.b = b;
            this.p = p;
            this.q = q;
            inside = in;
            this.n = n;
            shade = s;
        }
    }
    static float[] fill(float[] mesh){return fill(mesh,false);}
    static float[] fillInterior(float[] mesh){return fill(mesh,true);}
    private static float[] fill(float[] mesh,boolean interior){
        Map<String, Edge> all = new HashMap<> ();
        for (int i = 0; i < mesh.length; i += 12) {
            float[][] p = {
                SeamJoin.v(mesh, i), SeamJoin.v(mesh, i + 4), SeamJoin.v(mesh, i + 8)
            };
            float[] n = ScanMap.cross(ScanMap.sub(p[1], p[0]), ScanMap.sub(p[2], p[0]));
            if (!ScanMap.normalize(n)) continue;
            for (int j = 0; j < 3; j++) {
                float[] a = p[j], b = p[(j + 1) % 3];
                String x = SeamJoin.id(a), y = SeamJoin.id(b), key = x.compareTo(y) < 0 ? x + "/" + y: y + "/" + x;
                Edge old = all.get(key);
                if (old == null) all.put(key, new Edge(x, y, a, b, p[(j + 2) % 3], n, mesh[i + 3]));
                else old.count++;
            }
        }
        HashMap<String, ArrayList<Edge>> links = new HashMap<> ();
        for (Edge e: all.values()) if (e.count == 1) {
            links.computeIfAbsent(e.a, k -> new ArrayList<> ()).add(e);
            links.computeIfAbsent(e.b, k -> new ArrayList<> ()).add(e);
        }
        HashSet<Edge> visited = new HashSet<> ();
        ArrayList<Float> extra = new ArrayList<> ();
        for (Edge start: all.values()) {
            if (start.count != 1 || visited.contains(start)) continue;
            ArrayList<Edge> loop = new ArrayList<> ();
            String vertex = start.a, first = vertex;
            Edge e = start;
            boolean closed = false;
            while (e != null && !visited.contains(e)) {
                visited.add(e);
                loop.add(e);
                vertex = vertex.equals(e.a) ? e.b: e.a;
                if (vertex.equals(first)) {
                    closed = true;
                    break;
                }
                ArrayList<Edge> adjacent = links.get(vertex);
                if (adjacent == null || adjacent.size() != 2) break;
                e = adjacent.get(0) == e ? adjacent.get(1): adjacent.get(0);
            }
            if(closed&&loop.size()>=3){
                if(interior&&loop.size()<=512)capInterior(loop,extra);
                else if(!interior&&loop.size()<=16)cap(loop,extra);
            }
        }
        float[] out = Arrays.copyOf(mesh, mesh.length + extra.size());
        for (int i = 0; i < extra.size(); i++) out[mesh.length + i] = extra.get(i);
        return out;
    }
    private static double cross(double[] a,double[] b,double[] c){
        return (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0]);
    }
    private static boolean insideTriangle(double[] p,double[] a,double[] b,double[] c,double sign){
        return cross(a,b,p)*sign>=-1e-10&&cross(b,c,p)*sign>=-1e-10&&cross(c,a,p)*sign>=-1e-10;
    }
    private static double[] project(float[] p,float[] origin,float[] u,float[] v){
        float[] d=ScanMap.sub(p,origin);return new double[]{ScanMap.dot(d,u),ScanMap.dot(d,v)};
    }
    // A closed outer contour is not a hole. Determine which side of every
    // boundary edge already has a measured triangle, in a common tangent chart.
    // Ear clipping handles concave interior outlines without overlapping fans.
    private static void capInterior(List<Edge> loop,List<Float> out){
        int n=loop.size();float[][] p=new float[n][];float[] normal=new float[3],origin=new float[3];
        String vertex=loop.get(0).a,first=vertex;
        for(int i=0;i<n;i++){
            Edge e=loop.get(i);if(!vertex.equals(e.a)&&!vertex.equals(e.b))return;
            p[i]=vertex.equals(e.a)?e.p:e.q;vertex=vertex.equals(e.a)?e.b:e.a;
            float sign=ScanMap.dot(loop.get(0).n,e.n)<0?-1:1;
            for(int j=0;j<3;j++){origin[j]+=p[i][j]/n;normal[j]+=sign*e.n[j];}
        }
        if(!vertex.equals(first)||!ScanMap.normalize(normal))return;
        float[] u=ScanMap.cross(Math.abs(normal[1])<.9f?new float[]{0,1,0}:new float[]{1,0,0},normal);
        if(!ScanMap.normalize(u))return;
        float[] v=ScanMap.cross(normal,u);
        double[][] xy=new double[n][];float radius=0,height=0,minAgreement=1;
        for(int i=0;i<n;i++){
            xy[i]=project(p[i],origin,u,v);
            radius=Math.max(radius,ScanMap.distance(p[i],origin));
            height=Math.max(height,Math.abs(ScanMap.dot(ScanMap.sub(p[i],origin),normal)));
            minAgreement=Math.min(minAgreement,Math.abs(ScanMap.dot(loop.get(i).n,normal)));
        }
        if(radius>.070f&&minAgreement<.55f)return;
        if(height>Math.max(.025f,radius*.22f))return;
        double area=0;
        for(int i=0;i<n;i++){double[] a=xy[i],b=xy[(i+1)%n];area+=a[0]*b[1]-a[1]*b[0];}
        if(Math.abs(area)<1e-8)return;
        double sign=Math.signum(area);int outside=0,inside=0;
        for(int i=0;i<n;i++){
            double side=cross(xy[i],xy[(i+1)%n],project(loop.get(i).inside,origin,u,v))*sign;
            if(side<-1e-9)outside++;else if(side>1e-9)inside++;
        }
        if(outside<Math.ceil(n*.85)||inside>0)return;
        ArrayList<Integer> ring=new ArrayList<>();for(int i=0;i<n;i++)ring.add(i);
        ArrayList<int[]> triangles=new ArrayList<>();
        while(ring.size()>3){
            if(Thread.currentThread().isInterrupted())return;
            int best=-1;double bestQuality=-1;
            for(int i=0;i<ring.size();i++){
                int a=ring.get((i+ring.size()-1)%ring.size()),b=ring.get(i),c=ring.get((i+1)%ring.size());
                double ar=cross(xy[a],xy[b],xy[c])*sign;if(ar<=1e-10)continue;
                boolean empty=true;
                for(int q:ring)if(q!=a&&q!=b&&q!=c&&insideTriangle(xy[q],xy[a],xy[b],xy[c],sign)){empty=false;break;}
                if(!empty)continue;
                float length=ScanMap.distance(p[a],p[b])+ScanMap.distance(p[b],p[c])+ScanMap.distance(p[c],p[a]);
                double quality=ar/(length*length);
                if(quality>bestQuality){best=i;bestQuality=quality;}
            }
            if(best<0)return;
            int a=ring.get((best+ring.size()-1)%ring.size()),b=ring.get(best),c=ring.get((best+1)%ring.size());
            triangles.add(new int[]{a,b,c});ring.remove(best);
        }
        if(cross(xy[ring.get(0)],xy[ring.get(1)],xy[ring.get(2)])*sign<=1e-10)return;
        triangles.add(new int[]{ring.get(0),ring.get(1),ring.get(2)});
        float shade=0;for(Edge e:loop)shade+=e.shade/n;
        for(int[] tri:triangles)for(int j:tri){for(float value:p[j])out.add(value);out.add(shade);}
    }
    private static void cap(List<Edge> loop, List<Float> out) {
        float[] center = new float[3], n = loop.get(0).n;
        float shade = 0;
        for (Edge e: loop) {
            for (int j = 0; j < 3; j++) center[j] +=(e.p[j] + e.q[j]) / (2 * loop.size());
            shade += e.shade / loop.size();
        }
        for (Edge e: loop) {
            if (Math.abs(ScanMap.dot(n, e.n)) < .94f || Math.abs(ScanMap.dot(ScanMap.sub(e.p, center),
                n)) > .005f || ScanMap.distance(e.p, center) > MAX_DIAMETER / 2 || ScanMap.distance(e.q, center) > MAX_DIAMETER
                / 2) return;
            float[] edge = ScanMap.sub(e.q, e.p), toCenter = ScanMap.sub(center, e.p), toInside = ScanMap.sub(e.inside, e.p);
            float len = ScanMap.dot(edge, edge);
            if (len < 1e-10) return;
            toCenter = ScanMap.sub(toCenter, SeamJoin.scale(edge, ScanMap.dot(toCenter, edge) / len));
            toInside = ScanMap.sub(toInside, SeamJoin.scale(edge, ScanMap.dot(toInside, edge) / len));
            if (ScanMap.dot(toCenter, toInside) >= - 1e-7) return;
        }
        for (Edge e: loop) {
            for (float[] p: new float[][] {
                e.p, e.q, center
            }
            ) {
                for (float f: p) out.add(f);
                out.add(shade);
            }
        }
    }
}
