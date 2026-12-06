package com.vavin.vl53live;

import java.util.*;
public class SurfaceMeshTest {
    static float[] plane(int w, int h, float spacing, boolean noise) {
        float[] p = new float[w * h * 3];
        int a = 0;
        for (int y = 0; y < h; y++) for (int x = 0; x < w; x++) {
            p[a] = x * spacing;
            p[a + 1] = y * spacing;
            p[a + 2] = - .3f + (noise ?(((x * 13 + y * 7) % 7) - 3) * .0004f: 0);
            a += 3;
        }
        return p;
    }
    static float[] normals(float[] p) {
        float[] n = new float[p.length];
        for (int i = 2; i < n.length; i += 3) n[i] = 1;
        return n;
    }
    static String key(float[] m, int i) {
        return Math.round(m[i] * 1e6) + ":" + Math.round(m[i + 1] * 1e6) + ":" + Math.round(m[i + 2] * 1e6);
    }
    static int connected(float[] m) {
        Map<String, ArrayList<Integer>> faces = new HashMap<> ();
        int n = m.length / 12;
        for (int t = 0; t < n; t++) for (int j = 0; j < 3; j++) {
            String a = key(m, t * 12 + j * 4), b = key(m, t * 12 + (j + 1) % 3 * 4);
            String k = a.compareTo(b) < 0 ? a + "|" + b: b + "|" + a;
            faces.computeIfAbsent(k, z -> new ArrayList<> ()).add(t);
        }
        int[] parent = new int[n];
        for (int i = 0; i < n; i++) parent[i] = i;
        for (ArrayList<Integer> l: faces.values()) {
            int a = l.get(0);
            for (int b: l) {
                int x = a, y = b;
                while (parent[x] != x) x = parent[x];
                while (parent[y] != y) y = parent[y];
                parent[y] = x;
            }
        }
        int comps = 0;
        for (int i = 0; i < n; i++) if (parent[i] == i) comps++;
        return comps;
    }
    static float area(float[] m) {
        float a = 0;
        for (int i = 0; i < m.length; i += 12) {
            float[] p = {
                m[i], m[i + 1], m[i + 2]
            }, q = {
                m[i + 4], m[i + 5], m[i + 6]
            }, r = {
                m[i + 8], m[i + 9], m[i + 10]
            };
            a += ScanMap.norm(ScanMap.cross(ScanMap.sub(q, p), ScanMap.sub(r, p))) * .5f;
        }
        return a;
    }
    public static void main(String[] args) throws Exception {
        if (SurfaceMesh.build(new float[] {
            .1f, .2f, - .3f
        }, new float[] {
            0, 0, 1
        }
        ).length != 0) throw new AssertionError("isolated sample");
        float[] p = plane(8, 8, .025f, true), v = SurfaceMesh.build(p, normals(p));
        if (v.length < 12 * 85 || connected(v) != 1) throw new AssertionError("sparse grid must be one joined mesh: " + v.length
            / 12 + " comps " + connected(v));
        float expected = .175f * .175f;
        if (area(v) < expected * .95f) throw new AssertionError("surface coverage " + area(v));
        for (int i = 0; i < v.length; i += 4) if (Math.abs(v[i + 2]
            + .3f) > .001f) throw new AssertionError("robust plane normalization");
        float[] wide = plane(8, 8, .025f, false), two = Arrays.copyOf(wide, wide.length * 2);
        for (int i = 0; i < wide.length; i += 3) {
            two[wide.length + i] = wide[i] + .30f;
            two[wide.length + i + 1] = wide[i + 1];
            two[wide.length + i + 2] = wide[i + 2];
        }
        float[] gap = SurfaceMesh.build(two, normals(two));
        if (connected(gap) != 2) throw new AssertionError("wide unmeasured gap not joined");
        float[] far = plane(8, 8, .062f, false), fm = SurfaceMesh.build(far, normals(far));
        if (fm.length < 12 * 85 || connected(fm) != 1) throw new AssertionError("60 cm mesh " + fm.length / 12);
        float[] dense = plane(15, 15, .008f, false), m = SurfaceMesh.build(dense, normals(dense));
        if (m.length < 2000 || connected(m) != 1) throw new AssertionError("dense connected mesh");
        java.io.StringWriter w = new java.io.StringWriter();
        SurfaceMesh.ply(w, v);
        if (!w.toString().contains("element face ")) throw new AssertionError("PLY faces");
        System.out.println("SurfaceMesh passed: sparse " + v.length / 12 + " connected faces; " + String.format(Locale.US,
            "%.1f%% coverage", area(v) / expected * 100) + "; gap preserved; dense " + m.length / 12 + " faces");
    }
}
