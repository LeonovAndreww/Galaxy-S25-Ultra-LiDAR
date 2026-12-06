package com.vavin.vl53live;

import java.util.*;
/** соединяем границы пересекающихся участков поверхности, не закрывая неизмеренные дыры. */

// сопоставляем соседние фрагменты поверхности без видимых щелей.
final class SeamJoin {
    static final float MAX_GAP = .055f, CELL = .12f;
    static final class E {
        float[] a, b, n, inside;
        float shade;
        int count = 1;
        E(float[] a, float[] b, float[] n, float[] inside, float s) {
            this.a = a;
            this.b = b;
            this.n = n;
            this.inside = inside;
            shade = s;
        }
    }
    static String id(float[] p) {
        return Math.round(p[0] * 100000) + ":" + Math.round(p[1] * 100000) + ":" + Math.round(p[2] * 100000);
    }
    static float[] v(float[] m, int i) {
        return Arrays.copyOfRange(m, i, i + 3);
    }
    static float[] scale(float[] a, float s) {
        return new float[] {
            a[0] * s, a[1] * s, a[2] * s
        };
    }
    static float[] mix(float[] a, float[] b, float t) {
        return ScanMap.sum(a, scale(ScanMap.sub(b, a), t));
    }
    static long key(int x, int y, int z) {
        return ((x & 0x1fffffL) << 42) |((y & 0x1fffffL) << 21) |(z & 0x1fffffL);
    }
    static int cell(float x) {
        return (int) Math.floor(x / CELL);
    }
    static float[] join(float[] mesh) { return join(mesh,false); }
    static float[] join(float[] mesh, boolean preview) {
        Map<String, E> edges = new HashMap<> ();
        for (int i = 0; i < mesh.length; i += 12) {
            float[] a = v(mesh, i), b = v(mesh, i + 4), c = v(mesh, i + 8), n = ScanMap.cross(ScanMap.sub(b, a), ScanMap.sub(c, a));
            if (!ScanMap.normalize(n)) continue;
            float[][] p = {
                a, b, c
            };
            for (int k = 0; k < 3; k++) {
                float[] x = p[k], y = p[(k + 1) % 3];
                String u = id(x), w = id(y), s = u.compareTo(w) < 0 ? u + "/" + w: w + "/" + u;
                E old = edges.get(s);
                if (old == null) edges.put(s, new E(x, y, n, p[(k + 2) % 3], mesh[i + 3]));
                else old.count++;
            }
        }
        ArrayList<E> boundary = new ArrayList<> ();
        Map<Long, ArrayList<Integer>> grid = new HashMap<> ();
        for (E e: edges.values()) if (e.count == 1) {
            float[] m = mix(e.a, e.b, .5f);
            grid.computeIfAbsent(key(cell(m[0]), cell(m[1]), cell(m[2])), k -> new ArrayList<> ()).add(boundary.size());
            boundary.add(e);
        }
        ArrayList<Float> extra = new ArrayList<> ();
        boolean[] joined = new boolean[boundary.size()];
        for (int i = 0; i < boundary.size(); i++) {
            if (Thread.currentThread().isInterrupted()) return mesh;
            E a = boundary.get(i);
            float[] mid = mix(a.a, a.b, .5f);
            int x = cell(mid[0]), y = cell(mid[1]), z = cell(mid[2]);
            int best=-1; float bestGap=Float.POSITIVE_INFINITY;
            for (int dx = - 1; dx <= 1; dx++) for (int dy = - 1; dy <= 1; dy++) for (int dz = - 1; dz <= 1; dz++) {
                List<Integer> near = grid.get(key(x + dx, y + dy, z + dz));
                if (near == null) continue;
                for (int j: near) if (j > i) {
                    E b=boundary.get(j);
                    if (preview && !joined[i] && !joined[j]) {
                        float gap=parallelGap(a,b);
                        if (gap<bestGap) {bestGap=gap;best=j;}
                    }
                    if (Math.abs(ScanMap.dot(a.n,b.n))<=.78f && !joined[i] && !joined[j]) {
                        int before=extra.size(); bridge(a,b,extra);
                        if(extra.size()>before) joined[i]=joined[j]=true;
                    }
                }
            }
            if(preview && best>=0 && !joined[i] && !joined[best]) {
                E b=boundary.get(best);
                boolean reverse=ScanMap.distance(a.a,b.b)+ScanMap.distance(a.b,b.a)<ScanMap.distance(a.a,b.a)+ScanMap.distance(a.b,b.b);
                float[] c=reverse?b.b:b.a,d=reverse?b.a:b.b;
                tri(extra,a.a,a.b,d,a.shade);tri(extra,a.a,d,c,b.shade);
                joined[i]=joined[best]=true;
            }
        }
        float[] out = Arrays.copyOf(mesh, mesh.length + extra.size());
        for (int i = 0; i < extra.size(); i++) out[mesh.length + i] = extra.get(i);
        return out;
    }
    private static float parallelGap(E a,E b) {
        if(Math.abs(ScanMap.dot(a.n,b.n))<.88f) return Float.POSITIVE_INFINITY;
        float[] ea=ScanMap.sub(a.b,a.a),eb=ScanMap.sub(b.b,b.a);
        float la=ScanMap.norm(ea),lb=ScanMap.norm(eb);
        if(la<.003f || lb<.003f || Math.min(la,lb)<.5f*Math.max(la,lb)
            || Math.abs(ScanMap.dot(ea,eb))/(la*lb)<.82f) return Float.POSITIVE_INFINITY;
        float[] ma=mix(a.a,a.b,.5f),mb=mix(b.a,b.b,.5f),gap=ScanMap.sub(mb,ma);
        float distance=ScanMap.norm(gap);
        if(distance<.001f || distance>.020f || Math.abs(ScanMap.dot(gap,a.n))>.007f
            || Math.abs(ScanMap.dot(gap,b.n))>.007f || Math.abs(ScanMap.dot(gap,ea))/la>distance*.5f)
            return Float.POSITIVE_INFINITY;
        if(ScanMap.dot(gap,ScanMap.sub(a.inside,ma))>=-1e-7f
            || ScanMap.dot(gap,ScanMap.sub(b.inside,mb))<=1e-7f) return Float.POSITIVE_INFINITY;
        boolean reverse=ScanMap.distance(a.a,b.b)+ScanMap.distance(a.b,b.a)<ScanMap.distance(a.a,b.a)+ScanMap.distance(a.b,b.b);
        float[] c=reverse?b.b:b.a,d=reverse?b.a:b.b;
        if(Math.max(ScanMap.distance(a.a,c),ScanMap.distance(a.b,d))>.025f) return Float.POSITIVE_INFINITY;
        return distance;
    }
    private static void bridge(E a, E b, List<Float> out) {
        float dot = ScanMap.dot(a.n, b.n);
        if (Math.abs(dot) > .78f) return;
        float[] d = ScanMap.cross(a.n, b.n);
        if (!ScanMap.normalize(d)) return;
        float[] ea = ScanMap.sub(a.b, a.a), eb = ScanMap.sub(b.b, b.a);
        float la = ScanMap.dot(ea, d), lb = ScanMap.dot(eb, d);
        if (Math.abs(la) < .80f * ScanMap.norm(ea) || Math.abs(lb) < .80f * ScanMap.norm(eb)) return;
        // пересечение двух локальных плоскостей с началом около первого ребра.
        float[] base = a.a;
        float h = ScanMap.dot(b.n, ScanMap.sub(b.a, base));
        float[] line = ScanMap.sum(base, scale(ScanMap.sub(b.n, scale(a.n, dot)), h / (1 - dot * dot)));
        float aa = ScanMap.dot(ScanMap.sub(a.a, line), d), ab = ScanMap.dot(ScanMap.sub(a.b, line), d),
            ba = ScanMap.dot(ScanMap.sub(b.a, line), d), bb = ScanMap.dot(ScanMap.sub(b.b, line), d);
        float lo = Math.max(Math.min(aa, ab), Math.min(ba, bb)), hi = Math.min(Math.max(aa, ab), Math.max(ba, bb));
        if (hi - lo < .005f) return;
        float[] l = ScanMap.sum(line, scale(d, lo)), r = ScanMap.sum(line, scale(d, hi)), a0 = mix(a.a, a.b,(lo - aa) / la),
            a1 = mix(a.a, a.b,(hi - aa) / la), b0 = mix(b.a, b.b,(lo - ba) / lb), b1 = mix(b.a, b.b,(hi - ba) / lb);
        if (Math.max(Math.max(ScanMap.distance(l, a0), ScanMap.distance(r, a1)), Math.max(ScanMap.distance(l, b0),
            ScanMap.distance(r, b1))) > MAX_GAP) return;
        // не достраиваем геометрию сквозь измеренную поверхность или через пересечение.
        if (ScanMap.dot(ScanMap.sub(l, a0), ScanMap.sub(r, a1)) < 0 || ScanMap.dot(ScanMap.sub(l, b0), ScanMap.sub(r,
            b1)) < 0) return;
        float[] outwardA = ScanMap.sub(mix(l, r, .5f), mix(a0, a1, .5f)), outwardB = ScanMap.sub(mix(l, r, .5f), mix(b0, b1, .5f));
        if (ScanMap.dot(outwardA, ScanMap.sub(a.inside, a0)) > 1e-6f || ScanMap.dot(outwardB, ScanMap.sub(b.inside,
            b0)) > 1e-6f) return;
        tri(out, a0, a1, r, a.shade);
        tri(out, a0, r, l, a.shade);
        tri(out, b0, l, r, b.shade);
        tri(out, b0, r, b1, b.shade);
    }
    private static void tri(List<Float> out, float[] a, float[] b, float[] c, float s) {
        if (ScanMap.norm(ScanMap.cross(ScanMap.sub(b, a), ScanMap.sub(c, a))) < 1e-7f) return;
        for (float[] p: new float[][] {
            a, b, c
        }
        ) {
            for (float f: p) out.add(f);
            out.add(s);
        }
    }
}
