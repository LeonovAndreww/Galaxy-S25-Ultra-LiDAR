package com.vavin.vl53live;

import java.util.*;
/** объединяем одинаковые вершины и сглаживаем геометрию, а не только освещение. */

// убираем бугорки с поверхности, не отправляя за ними углы и выступы.
final class MeshPolish {
    static final class Vertex {
        final float[] original;
        float[] p, n;
        final HashSet<Integer> adjacent = new HashSet<> ();
        final ArrayList<Integer> faces = new ArrayList<> ();
        Vertex(float[] p) {
            this.p = p;
            original = p.clone();
        }
    }
    static final class Topology {
        final ArrayList<Vertex> vertices = new ArrayList<> ();
        final int[] index;
        Topology(float[] m) {
            index = new int[m.length / 4];
            HashMap<String, Integer> ids = new HashMap<> ();
            for (int i = 0; i < index.length; i++) {
                float[] p = Arrays.copyOfRange(m, i * 4, i * 4 + 3);
                String key = SeamJoin.id(p);
                Integer id = ids.get(key);
                if (id == null) {
                    id = vertices.size();
                    ids.put(key, id);
                    vertices.add(new Vertex(p));
                }
                index[i] = id;
            }
            for (int i = 0; i < index.length; i += 3) {
                for (int j = 0; j < 3; j++) {
                    Vertex v = vertices.get(index[i + j]);
                    v.faces.add(i);
                    for (int k = 0; k < 3; k++) if (index[i + k] != index[i + j]) v.adjacent.add(index[i + k]);
                }
            }
        }
        float[] faceNormal(int at) {
            return ScanMap.cross(ScanMap.sub(vertices.get(index[at + 1]).p, vertices.get(index[at]).p),
                ScanMap.sub(vertices.get(index[at + 2]).p, vertices.get(index[at]).p));
        }
        void normals() {
            for (Vertex v: vertices) {
                float[] sum = new float[3], reference = null;
                for (int f: v.faces) {
                    float[] n = faceNormal(f);
                    if (ScanMap.norm(n) < 1e-10f) continue;
                    if (reference == null) reference = n;
                    float sign = ScanMap.dot(reference, n) < 0 ? - 1: 1;
                    for (int k = 0; k < 3; k++) sum[k] += sign * n[k];
                }
                if (!ScanMap.normalize(sum)) sum = new float[] {
                    0, 0, 1
                };
                v.n = sum;
            }
        }
    }
    private static boolean safeFace(Topology t,float[][] next,int i) {
        int a=t.index[i],b=t.index[i+1],c=t.index[i+2];
        float[] old=t.faceNormal(i);
        float len=ScanMap.norm(old);
        if(len<=1e-10f) return true;
        float[] now=ScanMap.cross(ScanMap.sub(next[b],next[a]),ScanMap.sub(next[c],next[a]));
        return ScanMap.dot(old,now)>=.25f*len*len && ScanMap.norm(now)>=.25f*len;
    }
    static void protect(Topology t,float[][] next) {
        ArrayDeque<Integer> queue=new ArrayDeque<>();
        boolean[] queued=new boolean[t.index.length/3];
        for(int i=0;i<t.index.length;i+=3) if(!safeFace(t,next,i)) {
            queue.add(i);queued[i/3]=true;
        }
        while(!queue.isEmpty()) {
            int i=queue.removeFirst();queued[i/3]=false;
            if(safeFace(t,next,i)) continue;
            for(int j=0;j<3;j++) {
                int k=t.index[i+j];Vertex v=t.vertices.get(k);
                if(next[k]==v.p) continue;
                next[k]=v.p;
                for(int face:v.faces) if(!queued[face/3]) {queue.add(face);queued[face/3]=true;}
            }
        }
    }
    static float[] smooth(float[] mesh) {
        return smooth(mesh, 6);
    }
    /** Двустороннее сглаживание шума с ограничением накопленного смещения. */
    static float[] smooth(float[] mesh, int passes) {
        if (mesh.length == 0) return mesh;
        if (passes < 0 || passes > 12) throw new IllegalArgumentException("polish passes");
        Topology t = new Topology(mesh);
        int n = t.vertices.size();
        float overallLimit = passes >= 9 ? .022f: .018f;
        double heightSigma = passes >= 9 ? .034: .030, strength = passes >= 9 ? .88: .84;
        // двустороннее сглаживание вдоль нормали без стягивания поверхности по касательной.
        for (int pass = 0; pass < passes; pass++) {
            if (Thread.currentThread().isInterrupted()) return mesh;
            t.normals();
            float[][] next = new float[n][];
            for (int i = 0; i < n; i++) {
                Vertex v = t.vertices.get(i);
                double s = 0, w = 0;
                for (int j: v.adjacent) {
                    Vertex b = t.vertices.get(j);
                    float[] d = ScanMap.sub(b.p, v.p);
                    float len = ScanMap.norm(d);
                    if (len < 1e-6f) continue;
                    double cos = Math.abs(ScanMap.dot(v.n, b.n));
                    if (cos < .48) continue;
                    double h = ScanMap.dot(d, v.n), weight = Math.exp(- len * len / (2 * .060 * .060) - h * h / (2 * heightSigma
                        * heightSigma)) * Math.pow(cos, 3) / Math.max(.008, len);
                    s += weight * h;
                    w += weight;
                }
                float move = w > 0 ?(float) Math.max(- .005, Math.min(.005, strength * s / w)): 0;
                float[] p = ScanMap.sum(v.p, SeamJoin.scale(v.n, move));
                float[] delta = ScanMap.sub(p, v.original);
                float l = ScanMap.norm(delta);
                if (l > overallLimit) p = ScanMap.sum(v.original, SeamJoin.scale(delta, overallLimit / l));
                next[i] = p;
            }
            // Плохая грань блокирует только свои вершины, а не сглаживание всей модели.
            protect(t,next);
            for (int i=0;i<n;i++) t.vertices.get(i).p=next[i];
        }
        SpikeFilter.apply(t,passes>=9?3:2);
        WaveFilter.apply(t,passes>=9?5:passes==0?1:3);
        // финальная обработка ищет устойчивые локальные плоскости вокруг выбросов.
        // обычный bilateral-фильтр бережёт отдельные горы как «детали» — исправляем эту любезность.
        if (passes >= 9) PlanarMeshRefine.refine(t);
        if(passes>=9)SpikeFilter.apply(t,2);
        t.normals();
        float[] light = new float[n];
        for (int i = 0; i < n; i++) {
            Vertex v = t.vertices.get(i);
            float[] sum = v.n.clone();
            for (int j: v.adjacent) {
                float[] b = t.vertices.get(j).n;
                float d = ScanMap.dot(v.n, b);
                if (Math.abs(d) < .35f) continue;
                for (int k = 0; k < 3; k++) sum[k] += Math.signum(d) * b[k] * .5f;
            }
            ScanMap.normalize(sum);
            light[i] = .70f + .30f * Math.abs(sum[0] * .36f + sum[1] * .8f + sum[2] * .48f);
        }
        float[] out = mesh.clone();
        for (int i = 0; i < t.index.length; i++) {
            int j = t.index[i];
            System.arraycopy(t.vertices.get(j).p, 0, out, i * 4, 3);
            out[i * 4 + 3] = light[j];
        }
        return out;
    }
}
