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
    static float[] fill(float[] mesh) { return fill(mesh,false); }
    static float[] fill(float[] mesh, boolean preview) {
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
            if (closed && loop.size() >= 3 && loop.size() <= (preview ? 24 : 16)) cap(loop, extra, preview);
        }
        float[] out = Arrays.copyOf(mesh, mesh.length + extra.size());
        for (int i = 0; i < extra.size(); i++) out[mesh.length + i] = extra.get(i);
        return out;
    }
    private static void cap(List<Edge> loop, List<Float> out, boolean preview) {
        float diameter=preview ? .075f : MAX_DIAMETER;
        float[] center = new float[3], n = loop.get(0).n;
        float shade = 0;
        for (Edge e: loop) {
            for (int j = 0; j < 3; j++) center[j] +=(e.p[j] + e.q[j]) / (2 * loop.size());
            shade += e.shade / loop.size();
        }
        for (Edge e: loop) {
            if (Math.abs(ScanMap.dot(n, e.n)) < (preview ? .82f : .94f) || Math.abs(ScanMap.dot(ScanMap.sub(e.p, center),
                n)) > (preview ? .010f : .005f) || ScanMap.distance(e.p, center) > diameter / 2 || ScanMap.distance(e.q, center) > diameter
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
