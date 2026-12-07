package com.vavin.vl53live;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashSet;
import java.util.HashMap;

/** локально восстанавливаем плоскости по соседям, а не пытаемся полировать выбросы вместе с рельефом. */
final class PlanarMeshRefine {
    private static final float MAX_NEIGHBOR_DISTANCE = .065f;
    private static final float INLIER_DISTANCE = .006f;
    private static final float MAX_SPIKE_HEIGHT = .055f;
    private static final int MAX_NEIGHBORS = 72;
    private static final int RANSAC_TRIALS = 24;

    private PlanarMeshRefine() { }

    static void refine(MeshPolish.Topology topology) {
        final int count = topology.vertices.size();
        if (count < 12) return;

        // Search spatially as well as topologically: detached noisy fragments
        // otherwise never see the stable surrounding surface.
        for(int pass=0;pass<2;pass++){
            topology.normals();
            HashMap<Long,ArrayList<Integer>> spatial=new HashMap<>();
            for(int i=0;i<count;i++){
                float[] p=topology.vertices.get(i).p;
                spatial.computeIfAbsent(spatialKey(p),k->new ArrayList<>()).add(i);
            }
            if (Thread.currentThread().isInterrupted()) return;
            float[][] candidates = new float[count][];
            for (int i = 0; i < count; i++) {
                if ((i & 255) == 0 && Thread.currentThread().isInterrupted()) return;
                ArrayList<Integer> neighbors = neighborhood(topology,i,spatial);
                if (neighbors.size() < 9) continue;
                Plane plane = consensus(topology, neighbors);
                if (plane == null) continue;
                float[] center = topology.vertices.get(i).p;
                float signed = plane.distance(center);
                float error = Math.abs(signed);
                if (error < .002f || error > MAX_SPIKE_HEIGHT) continue;
                if (!surrounded(topology, center, neighbors, plane)) continue;

                // Даже два соседних измерения с согласованным рельефом защищают выступ.
                MeshPolish.Vertex vertex = topology.vertices.get(i);
                if(Math.abs(ScanMap.dot(vertex.n,plane.normal))<.60f && plane.inliers<neighbors.size()*.88f)continue;
                int sameSide = 0, directSupport = 0;
                for (int j : vertex.adjacent) {
                    MeshPolish.Vertex neighbor = topology.vertices.get(j);
                    float h = plane.distance(neighbor.p);
                    if(h*signed>0&&Math.abs(h)>=error*.40f&&Math.abs(ScanMap.dot(vertex.n,neighbor.n))>=.70f)sameSide++;
                    if (Math.abs(h) <= INLIER_DISTANCE) directSupport++;
                }
                if(sameSide>=Math.max(3,vertex.adjacent.size()/2) || (directSupport<2&&plane.inliers<neighbors.size()*.90f))continue;
                float move=ScanMap.clamp(signed*.88f,-.028f,.028f);
                candidates[i] = ScanMap.sub(center, SeamJoin.scale(plane.normal, move));
            }
            // синхронное обновление: иначе результат зависит от порядка обхода хеш-таблицы.
            // отвергаем перемещения, способные вывернуть треугольники наизнанку.
            for(int i=0;i<count;i++)if(candidates[i]==null)candidates[i]=topology.vertices.get(i).p;
            MeshPolish.protect(topology,candidates);
            int accepted=0;
            for(int i=0;i<count;i++)if(candidates[i]!=topology.vertices.get(i).p){topology.vertices.get(i).p=candidates[i];accepted++;}
            if (accepted == 0) break;
        }
    }

    private static int cell(float x){return (int)Math.floor(x/MAX_NEIGHBOR_DISTANCE);}
    private static long spatialKey(float[] p){return SeamJoin.key(cell(p[0]),cell(p[1]),cell(p[2]));}
    private static ArrayList<Integer> neighborhood(MeshPolish.Topology topology,int vertex,HashMap<Long,ArrayList<Integer>> spatial){
        MeshPolish.Vertex center = topology.vertices.get(vertex);
        HashSet<Integer> indices = new HashSet<>();
        indices.add(vertex);
        indices.addAll(center.adjacent);
        // второй топологический круг даёт устойчивую опору даже при одиночном высоком выбросе.
        ArrayList<Integer> first = new ArrayList<>(center.adjacent);
        for(int i:first)indices.addAll(topology.vertices.get(i).adjacent);
        int x=cell(center.p[0]),y=cell(center.p[1]),z=cell(center.p[2]);
        for(int a=-1;a<=1;a++)for(int b=-1;b<=1;b++)for(int c=-1;c<=1;c++){
            ArrayList<Integer> list=spatial.get(SeamJoin.key(x+a,y+b,z+c));if(list!=null)indices.addAll(list);
        }
        ArrayList<Integer> near = new ArrayList<>();
        float max2 = MAX_NEIGHBOR_DISTANCE * MAX_NEIGHBOR_DISTANCE;
        for (int i : indices) {
            if (i == vertex) continue;
            float[] p = topology.vertices.get(i).p;
            float dx = center.p[0] - p[0], dy = center.p[1] - p[1], dz = center.p[2] - p[2];
            if (dx * dx + dy * dy + dz * dz < max2) near.add(i);
        }
        if (near.size() > MAX_NEIGHBORS) {
            near.sort((a, b) -> Float.compare(
                squared(center.p, topology.vertices.get(a).p), squared(center.p, topology.vertices.get(b).p)));
            near.subList(MAX_NEIGHBORS, near.size()).clear();
        }
        return near;
    }

    private static float squared(float[] a, float[] b) {
        float x = a[0] - b[0], y = a[1] - b[1], z = a[2] - b[2];
        return x * x + y * y + z * z;
    }

    private static final class Plane {
        final float[] normal;
        final float offset;
        final int inliers;
        final float rms;
        Plane(float[] normal, float offset, int inliers, float rms) {
            this.normal = normal;
            this.offset = offset;
            this.inliers = inliers;
            this.rms = rms;
        }
        float distance(float[] p) {
            return ScanMap.dot(normal, p) - offset;
        }
    }

    private static Plane consensus(MeshPolish.Topology topology, ArrayList<Integer> ids) {
        int n = ids.size(), bestInliers = 0;
        float bestError = Float.MAX_VALUE;
        Plane best = null;
        for (int trial = 0; trial < RANSAC_TRIALS; trial++) {
            int a = (trial * 13 + 1) % n;
            int b = (trial * 17 + n / 3 + 2) % n;
            int c = (trial * 19 + 2 * n / 3 + 3) % n;
            if (a == b || a == c || b == c) continue;
            float[] p = topology.vertices.get(ids.get(a)).p;
            float[] q = topology.vertices.get(ids.get(b)).p;
            float[] r = topology.vertices.get(ids.get(c)).p;
            float[] normal = ScanMap.cross(ScanMap.sub(q, p), ScanMap.sub(r, p));
            if (ScanMap.norm(normal) < .00004f || !ScanMap.normalize(normal)) continue;
            float offset = ScanMap.dot(normal, p);
            int hits = 0;
            float error = 0;
            for (int id : ids) {
                float d = Math.abs(ScanMap.dot(normal, topology.vertices.get(id).p) - offset);
                if (d <= INLIER_DISTANCE) {
                    hits++;
                    error += d * d;
                }
            }
            if (hits > bestInliers || (hits == bestInliers && error < bestError)) {
                bestInliers = hits;
                bestError = error;
                best = new Plane(normal, offset, hits, (float) Math.sqrt(error / Math.max(1, hits)));
            }
        }
        if (best == null || bestInliers < Math.max(9, (int) Math.ceil(n * .76f))) return null;
        Plane refined = refit(topology, ids, best);
        if (refined == null || refined.inliers < Math.max(9, (int) Math.ceil(n * .74f)) || refined.rms > .0025f) return null;
        return refined;
    }

    private static Plane refit(MeshPolish.Topology topology, ArrayList<Integer> ids, Plane initial) {
        float[] n = initial.normal;
        float[] u = ScanMap.cross(Math.abs(n[1]) < .8f ? new float[]{0, 1, 0} : new float[]{1, 0, 0}, n);
        if (!ScanMap.normalize(u)) return null;
        float[] v = ScanMap.cross(n, u);
        float[] origin = new float[3];
        int hits = 0;
        for (int id : ids) {
            float[] p = topology.vertices.get(id).p;
            if (Math.abs(initial.distance(p)) > INLIER_DISTANCE) continue;
            for (int j = 0; j < 3; j++) origin[j] += p[j];
            hits++;
        }
        if (hits < 9) return null;
        for (int j = 0; j < 3; j++) origin[j] /= hits;
        double[][] a = new double[3][4];
        for (int id : ids) {
            float[] p = topology.vertices.get(id).p;
            if (Math.abs(initial.distance(p)) > INLIER_DISTANCE) continue;
            float[] d = ScanMap.sub(p, origin);
            double x = ScanMap.dot(d, u), y = ScanMap.dot(d, v), z = ScanMap.dot(d, n);
            double[] q = {x, y, 1};
            for (int j = 0; j < 3; j++) {
                for (int k = 0; k < 3; k++) a[j][k] += q[j] * q[k];
                a[j][3] += q[j] * z;
            }
        }
        double[] solution = solve(a);
        if (solution == null || Math.hypot(solution[0], solution[1]) > .6) return null;
        float[] normal = ScanMap.sub(n, ScanMap.sum(SeamJoin.scale(u, (float) solution[0]),
            SeamJoin.scale(v, (float) solution[1])));
        if (!ScanMap.normalize(normal)) return null;
        float[] onPlane = ScanMap.sum(origin, SeamJoin.scale(n, (float) solution[2]));
        float offset = ScanMap.dot(normal, onPlane);
        int inliers = 0;
        float sum = 0;
        for (int id : ids) {
            float d = Math.abs(ScanMap.dot(normal, topology.vertices.get(id).p) - offset);
            if (d < INLIER_DISTANCE) {
                inliers++;
                sum += d * d;
            }
        }
        return new Plane(normal, offset, inliers, (float) Math.sqrt(sum / Math.max(1, inliers)));
    }

    private static double[] solve(double[][] m) {
        for (int i = 0; i < 3; i++) {
            int pivot = i;
            for (int j = i + 1; j < 3; j++) if (Math.abs(m[j][i]) > Math.abs(m[pivot][i])) pivot = j;
            if (Math.abs(m[pivot][i]) < 1e-12) return null;
            double[] tmp = m[i];
            m[i] = m[pivot];
            m[pivot] = tmp;
            double div = m[i][i];
            for (int k = i; k < 4; k++) m[i][k] /= div;
            for (int j = 0; j < 3; j++) {
                if (j == i) continue;
                double f = m[j][i];
                for (int k = i; k < 4; k++) m[j][k] -= f * m[i][k];
            }
        }
        return new double[]{m[0][3], m[1][3], m[2][3]};
    }

    private static boolean surrounded(MeshPolish.Topology topology, float[] center, ArrayList<Integer> ids, Plane plane) {
        float[] u = ScanMap.cross(Math.abs(plane.normal[1]) < .8f ? new float[]{0, 1, 0} :
            new float[]{1, 0, 0}, plane.normal);
        if (!ScanMap.normalize(u)) return false;
        float[] v = ScanMap.cross(plane.normal, u);
        boolean[] sector = new boolean[8];
        for (int id : ids) {
            float[] p = topology.vertices.get(id).p;
            if (Math.abs(plane.distance(p)) > INLIER_DISTANCE) continue;
            float[] d = ScanMap.sub(p, center);
            double x = ScanMap.dot(d, u), y = ScanMap.dot(d, v);
            if (x * x + y * y < .000025) continue;
            int k = (int) Math.floor((Math.atan2(y, x) + Math.PI) * 4 / Math.PI) & 7;
            sector[k] = true;
        }
        int populated = 0;
        for (boolean s : sector) if (s) populated++;
        if (populated < 5) return false;
        // односторонняя опора часто означает край объекта. не превращаем углы в мыло.
        for (int i = 0; i < 8; i++) {
            if (!sector[i] && !sector[(i + 1) & 7] && !sector[(i + 2) & 7] && !sector[(i + 3) & 7]) return false;
        }
        return true;
    }

    private static boolean safe(MeshPolish.Topology topology, int vertex, float[] replacement) {
        // менять вершину можно только если все её грани остаются ориентированы как прежде.
        for (int face : topology.vertices.get(vertex).faces) {
            int a = topology.index[face], b = topology.index[face + 1], c = topology.index[face + 2];
            float[] p = topology.vertices.get(a).p, q = topology.vertices.get(b).p, r = topology.vertices.get(c).p;
            float[] original = ScanMap.cross(ScanMap.sub(q, p), ScanMap.sub(r, p));
            if (a == vertex) p = replacement;
            if (b == vertex) q = replacement;
            if (c == vertex) r = replacement;
            float[] after = ScanMap.cross(ScanMap.sub(q, p), ScanMap.sub(r, p));
            float beforeArea = ScanMap.norm(original), afterArea = ScanMap.norm(after);
            if (beforeArea < 1e-10f || afterArea < 1e-10f) return false;
            if (ScanMap.dot(original, after) <= 0 || afterArea < .40f * beforeArea) return false;
        }
        return true;
    }
}
