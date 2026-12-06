package com.vavin.vl53live;

import java.util.*;
import java.io.*;
/** сетка из связанных участков подтверждённых измерений, без отдельных квадратов на зону. */

// строим треугольники из подтверждённых измерений. пустоту стараемся не выдавать за геометрию.
final class SurfaceMesh {
    static final int STRIDE = 4;
    static final float STEP = .006f, LINK = .100f, MAX_EDGE = .098f, MAX_CIRCLE = .060f;
    private static long key(int x, int y, int z) {
        return ((x & 0x1fffffL) << 42) |((y & 0x1fffffL) << 21) |(z & 0x1fffffL);
    }
    private static int cell(float x) {
        return (int) Math.floor(x / LINK);
    }
    private static float[] point(float[] a, int i) {
        return Arrays.copyOfRange(a, 3 * i, 3 * i + 3);
    }
    private static final class V {
        double x, y;
        float h;
        float[] p;
        V(double x, double y, float h, float[] p) {
            this.x = x;
            this.y = y;
            this.h = h;
            this.p = p;
        }
    }
    // проверка описанной окружности нужна для триангуляции делоне.
    private static final class T {
        final int a, b, c;
        final double x, y, r2, right;
        T(int a, int b, int c, ArrayList<V> v) {
            this.a = a;
            this.b = b;
            this.c = c;
            V p = v.get(a), q = v.get(b), r = v.get(c);
            double ux = q.x - p.x, uy = q.y - p.y, vx = r.x - p.x, vy = r.y - p.y, d = 2 * (ux * vy - uy * vx);
            if (Math.abs(d) < 1e-12) {
                x = y = 0;
                r2 = - 1;
                right = - 1;
                return;
            }
            double u = ux * ux + uy * uy, w = vx * vx + vy * vy;
            x = p.x + (u * vy - w * uy) / d;
            y = p.y + (ux * w - vx * u) / d;
            r2 = (x - p.x) * (x - p.x) + (y - p.y) * (y - p.y);
            right = x + Math.sqrt(r2);
        }
        boolean contains(V v) {
            double dx = v.x - x, dy = v.y - y;
            return r2 >= 0 && dx * dx + dy * dy <= r2 + 1e-12;
        }
    }
    private static long edge(int a, int b) {
        return ((long) Math.min(a, b) << 32) |(Math.max(a, b) & 0xffffffffL);
    }
    private static void toggle(HashSet<Long> s, int a, int b) {
        long k = edge(a, b);
        if (!s.add(k)) s.remove(k);
    }
    private static final class Builder {
        float[] a = new float[4096];
        int n;
        void vertex(float[] p, float shade) {
            if (n + 4 > a.length) a = Arrays.copyOf(a, a.length * 2);
            for (float q: p) a[n++] = q;
            a[n++] = shade;
        }
    }
    static float[] build(float[] xyz, float[] normals) {
        return build(xyz, normals, STEP);
    }
    static float[] build(float[] xyz, float[] normals, float step) {
        if (!Float.isFinite(step) || step <STEP || step > .024f) throw new IllegalArgumentException("mesh step");
        if (xyz.length != normals.length || xyz.length % 3 != 0) throw new IllegalArgumentException("surface arrays");
        int n = xyz.length / 3;
        if (n < 6) return new float[0];
        float[][] p = new float[n][], normal = new float[n][];
        boolean[] used = new boolean[n];
        HashMap<Long, ArrayList<Integer>> grid = new HashMap<> ();
        for (int i = 0; i < n; i++) {
            p[i] = point(xyz, i);
            normal[i] = point(normals, i);
            if (!ScanMap.normalize(normal[i]) || !Float.isFinite(p[i][0] + p[i][1] + p[i][2])) {
                used[i] = true;
                continue;
            }
            grid.computeIfAbsent(key(cell(p[i][0]), cell(p[i][1]), cell(p[i][2])), k -> new ArrayList<> ()).add(i);
        }
        Builder out = new Builder();
        // растим связанный участок по согласованным нормалям и общей локальной поверхности.
        for (int seed = 0; seed < n; seed++) {
            if (Thread.currentThread().isInterrupted()) return new float[0];
            if (used[seed]) continue;
            ArrayList<Integer> group = new ArrayList<> ();
            group.add(seed);
            used[seed] = true;
            for (int at = 0; at < group.size(); at++) {
                int i = group.get(at);
                float[] a = p[i], na = normal[i];
                int x = cell(a[0]), y = cell(a[1]), z = cell(a[2]);
                for (int dx = - 1; dx <= 1; dx++) for (int dy = - 1; dy <= 1; dy++) for (int dz = - 1; dz <= 1; dz++) {
                    ArrayList<Integer> bin = grid.get(key(x + dx, y + dy, z + dz));
                    if (bin == null) continue;
                    for (int j: bin) {
                        if (used[j] || ScanMap.dot(na, normal[j]) < .82f || ScanMap.dot(normal[seed], normal[j]) < .72f) continue;
                        float[] d = ScanMap.sub(p[j], a);
                        float l = ScanMap.norm(d);
                        if (l > LINK || Math.abs(ScanMap.dot(d, na)) > .009f + l * .13f || Math.abs(ScanMap.dot(d,
                            normal[j])) > .009f + l * .13f) continue;
                        used[j] = true;
                        group.add(j);
                    }
                }
            }
            if (group.size() >= 6) chart(group, p, normal, out, step);
        }
        return HoleFill.fill(SeamJoin.join(Arrays.copyOf(out.a, out.n)));
    }
    private static void chart(ArrayList<Integer> group, float[][] p, float[][] normals, Builder out, float step) {
        float[] center = new float[3], n = new float[3];
        for (int i: group) for (int j = 0; j < 3; j++) {
            center[j] += p[i][j] / group.size();
            n[j] += normals[i][j];
        }
        if (!ScanMap.normalize(n)) return;
        float[] u = ScanMap.cross(Math.abs(n[1]) < .8f ? new float[] {
            0, 1, 0
        }
        : new float[] {
            1, 0, 0
        }, n);
        ScanMap.normalize(u);
        float[] v = ScanMap.cross(n, u);
        // уменьшаем плотность внутри участка, совпадающие измерения дают одну вершину.
        HashMap<Long, ArrayList<float[]>> bins = new HashMap<> ();
        for (int i: group) {
            float[] d = ScanMap.sub(p[i], center);
            float x = ScanMap.dot(d, u), y = ScanMap.dot(d, v), h = ScanMap.dot(d, n);
            long k = ((long) Math.floor(x / step) << 32) |((long) Math.floor(y / step) & 0xffffffffL);
            bins.computeIfAbsent(k,z->new ArrayList<>()).add(new float[]{x,y,h});
        }
        ArrayList<V> vertices = new ArrayList<> ();
        for(Map.Entry<Long,ArrayList<float[]>> entry:bins.entrySet()) {
            ArrayList<float[]> bin=entry.getValue();
            int bx=(int)(entry.getKey()>>32),by=(int)(long)entry.getKey();
            bin.sort((a,b)->Float.compare(b[2],a[2]));
            int first=0,bestFirst=0,bestCount=0;
            while(first<bin.size()) {
                int end=first+1;
                while(end<bin.size() && bin.get(first)[2]-bin.get(end)[2]<=.010f) end++;
                int count=end-first;
                if(count>bestCount) {bestFirst=first;bestCount=count;}
                if(count>=2 || supportedHeight(bins,bx,by,bin.get(first)[2])) {bestFirst=first;bestCount=count;break;}
                first=end;
            }
            float x=0,y=0,h=0;
            for(int i=bestFirst;i<bestFirst+bestCount;i++) {float[] v0=bin.get(i);x+=v0[0];y+=v0[1];h+=v0[2];}
            vertices.add(new V(x/bestCount,y/bestCount,h/bestCount,null));
        }
        if (vertices.size() < 6) return;
        vertices.sort(Comparator.comparingDouble((V a) -> a.x).thenComparingDouble(a -> a.y));
        // Сначала согласуем шум высоты, затем строим связную сетку без глобального сплющивания рельефа.
        normalizeHeights(vertices);
        for (V a: vertices) {
            a.p = new float[3];
            for (int j = 0; j < 3; j++) a.p[j] = center[j] + (float) a.x * u[j] + (float) a.y * v[j] + a.h * n[j];
        }
        int count = vertices.size();
        double minX = vertices.get(0).x, maxX = vertices.get(count - 1).x, minY = Double.POSITIVE_INFINITY,
            maxY = Double.NEGATIVE_INFINITY;
        for (V a: vertices) {
            minY = Math.min(minY, a.y);
            maxY = Math.max(maxY, a.y);
        }
        double span = Math.max(.02, Math.max(maxX - minX, maxY - minY)), cx = (minX + maxX) / 2, cy = (minY + maxY) / 2;
        vertices.add(new V(cx - 32 * span, cy - 16 * span, 0, null));
        vertices.add(new V(cx, cy + 32 * span, 0, null));
        vertices.add(new V(cx + 32 * span, cy - 16 * span, 0, null));
        ArrayList<T> active = new ArrayList<> (), faces = new ArrayList<> ();
        active.add(new T(count, count + 1, count + 2, vertices));
        HashSet<Long> boundary = new HashSet<> ();
        for (int i = 0; i < count; i++) {
            if ((i & 127) == 0 && Thread.currentThread().isInterrupted()) return;
            V a = vertices.get(i);
            boundary.clear();
            for (int k = active.size() - 1; k >= 0; k--) {
                T t = active.get(k);
                if (t.right < a.x - 1e-10) {
                    active.remove(k);
                    keep(t, count, vertices, faces);
                }
                else if (t.contains(a)) {
                    active.remove(k);
                    toggle(boundary, t.a, t.b);
                    toggle(boundary, t.b, t.c);
                    toggle(boundary, t.c, t.a);
                }
            }
            for (long e: boundary) {
                T t = new T((int)(e >>> 32),(int) e, i, vertices);
                if (t.r2 >= 0) active.add(t);
            }
        }
        for (T t: active) keep(t, count, vertices, faces);
        // сохраняем только связанные грани, не натягиваем полигоны на большие пустоты.
        HashMap<Long, Integer> edgeOwner = new HashMap<> ();
        int[] parent = new int[faces.size()], size = new int[faces.size()];
        for (int i = 0; i < faces.size(); i++) {
            parent[i] = i;
            size[i] = 1;
            T t = faces.get(i);
            long[] e = {
                edge(t.a, t.b), edge(t.b, t.c), edge(t.c, t.a)
            };
            for (long k: e) {
                Integer prev = edgeOwner.putIfAbsent(k, i);
                if (prev != null) union(parent, size, i, prev);
            }
        }
        // нормали с весом по площади дают плавное освещение на общих вершинах.
        float[][] smooth = new float[count][3];
        for (int i = 0; i < faces.size(); i++) {
            if (size[root(parent, i)]< 6) continue;
            T t = faces.get(i);
            float[] norm = ScanMap.cross(ScanMap.sub(vertices.get(t.b).p, vertices.get(t.a).p), ScanMap.sub(vertices.get(t.c).p,
                vertices.get(t.a).p));
            if (ScanMap.dot(norm, n) < 0) for (int k = 0; k < 3; k++) norm[k] = - norm[k];
            for (int idx: new int[] {
                t.a, t.b, t.c
            }
            ) for (int k = 0; k < 3; k++) smooth[idx][k] += norm[k];
        }
        float[] shade = new float[count];
        for (int i = 0; i < count; i++) {
            if (!ScanMap.normalize(smooth[i])) smooth[i] = n;
            shade[i] = .70f + .30f * Math.abs(smooth[i][0] * .36f + smooth[i][1] * .8f + smooth[i][2] * .48f);
        }
        for (int i = 0; i < faces.size(); i++) {
            if (size[root(parent, i)]< 6) continue;
            T t = faces.get(i);
            for (int idx: new int[] {
                t.a, t.b, t.c
            }
            ) out.vertex(vertices.get(idx).p, shade[idx]);
        }
    }
    private static void keep(T t, int count, ArrayList<V> v, ArrayList<T> out) {
        if (t.a >= count || t.b >= count || t.c >= count || t.r2 > MAX_CIRCLE * MAX_CIRCLE) return;
        float[] a = v.get(t.a).p, b = v.get(t.b).p, c = v.get(t.c).p;
        if (ScanMap.distance(a, b) > MAX_EDGE || ScanMap.distance(a, c) > MAX_EDGE || ScanMap.distance(b, c) > MAX_EDGE) return;
        if (ScanMap.norm(ScanMap.cross(ScanMap.sub(b, a), ScanMap.sub(c, a))) < 1e-7f) return;
        out.add(t);
    }
    private static int root(int[] p, int i) {
        while (i != p[i]) {
            p[i] = p[p[i]];
            i = p[i];
        }
        return i;
    }
    private static void union(int[] p, int[] s, int a, int b) {
        a = root(p, a);
        b = root(p, b);
        if (a == b) return;
        if (s[a]< s[b]) {
            int k = a;
            a = b;
            b = k;
        }
        p[b] = a;
        s[a] += s[b];
    }
    private static long xyKey(int x, int y) {
        return ((long) x << 32) |(y & 0xffffffffL);
    }
    private static boolean supportedHeight(HashMap<Long,ArrayList<float[]>> bins,int x,int y,float h) {
        int support=0;
        for(int dx=-2;dx<=2;dx++) for(int dy=-2;dy<=2;dy++) {
            if(dx==0 && dy==0) continue;
            ArrayList<float[]> near=bins.get(xyKey(x+dx,y+dy));
            if(near==null) continue;
            for(float[] p:near) if(Math.abs(p[2]-h)<=.010f) {
                if(++support>=2) return true;
                break;
            }
        }
        return false;
    }
    private static double predicted(V a, double[] f) {
        return f[0] * a.x + f[1] * a.y + f[2];
    }
    /** согласование плоскостей и локальная регрессия без добавления выдуманных точек. */
    private static void normalizeHeights(ArrayList<V> v) {
        double[] global = fitPlane(v);
        int in = 0, large = 0;
        double ss = 0;
        for (V a: v) {
            double e = Math.abs(a.h - predicted(a, global));
            if (e <= .016) {
                in++;
                ss += e * e;
            }
            if (e > .027) large++;
        }
        // согласованные отклонения могут быть настоящим рельефом, а не шумом.
        HashMap<Long, double[]> patches = new HashMap<> ();
        for (V a: v) {
            double e = a.h - predicted(a, global);
            double[] b = patches.computeIfAbsent(xyKey((int) Math.floor(a.x / .055),(int) Math.floor(a.y / .055)),
                k -> new double[4]);
            b[0] += e;
            b[1]++;
            if (e > .004) b[2]++;
            if (e < - .004) b[3]++;
        }
        boolean relief = false;
        for (double[] b: patches.values()) if (b[1] >= 3 && Math.abs(b[0] / b[1]) > .006 && Math.max(b[2], b[3]) >= b[1] * .80) {
            relief = true;
            break;
        }
        // уверенные плоские участки выравниваем сильнее даже при умеренном
        // шуме отражений; согласованные изгибы и выступы сохраняем.
        boolean flat = !relief && v.size() >= 12 && in >= v.size() * .82 && large <= v.size() * .08 && Math.sqrt(ss / Math.max(1,
            in)) <= .012;
        if (flat) {
            for (V a: v) {
                double target = predicted(a, global);
                double residual=target-a.h;
                // Полируем шум плоскости, но не убираем выступы величиной с отдельный предмет.
                if (Math.abs(residual)<=.009) a.h+=ScanMap.clamp((float)(residual*.70),-.005f,.005f);
            }
        }
        final double radius = .060, cell = .04;
        HashMap<Long, ArrayList<V>> bins = new HashMap<> ();
        for (V a: v) bins.computeIfAbsent(xyKey((int) Math.floor(a.x / cell),(int) Math.floor(a.y / cell)),
            k -> new ArrayList<> ()).add(a);
        float[] result = new float[v.size()];
        for (int i = 0; i < v.size(); i++) {
            V a = v.get(i);
            result[i] = a.h;
            if ((i & 127) == 0 && Thread.currentThread().isInterrupted()) return;
            int x = (int) Math.floor(a.x / cell), y = (int) Math.floor(a.y / cell);
            ArrayList<V> near = new ArrayList<> (), rim = new ArrayList<>();
            for (int dx = - 2; dx <= 2; dx++) for (int dy = - 2; dy <= 2; dy++) {
                ArrayList<V> bin = bins.get(xyKey(x + dx, y + dy));
                if (bin == null) continue;
                for (V b: bin) {
                    double ux = b.x - a.x, uy = b.y - a.y;
                    if(b==a || ux*ux+uy*uy>radius*radius) continue;
                    if(Math.abs(b.h-a.h)<.023) near.add(b);
                    rim.add(b);
                }
            }
            float repaired=repairDip(a,rim);
            if(repaired>a.h) {result[i]=repaired;continue;}
            if (near.size() < 5) continue;
            // ограничиваем число соседей в плотном облаке, выбирая ближайшие по геометрии.
            if (near.size() > 48) {
                near.sort(Comparator.comparingDouble(b ->(b.x - a.x) * (b.x - a.x) + (b.y - a.y) * (b.y - a.y)));
                near.subList(48, near.size()).clear();
            }
            double[] f = {
                0, 0, a.h
            };
            boolean ok = true;
            for (int it = 0; it < 3; it++) {
                double[][] m = new double[3][4];
                for (V b: near) {
                    double dx = b.x - a.x, dy = b.y - a.y;
                    double[] q = {
                        dx, dy, 1
                    };
                    double r = b.h - (f[0] * dx + f[1] * dy + f[2]);
                    double w = Math.exp(- (dx * dx + dy * dy) / (.038 * .038)) * Math.min(1, .007 / Math.max(.0001, Math.abs(r)));
                    for (int j = 0; j < 3; j++) {
                        for (int k = 0; k < 3; k++) m[j][k] += w * q[j] * q[k];
                        m[j][3] += w * q[j] * b.h;
                    }
                }
                if (!solve(m, f)) {
                    ok = false;
                    break;
                }
            }
            if (!ok || Math.hypot(f[0], f[1]) > .8) continue;
            int agree = 0;
            for (V b: near) if (Math.abs(b.h - (f[0] * (b.x - a.x) + f[1] * (b.y - a.y) + f[2])) < .009) agree++;
            if (agree < near.size() * .70) continue;
            // Protect coherent relief: smooth height noise, not the whole object.
            float correction=(float)(f[2]-a.h);
            int same=0;
            for(V b:near) if(Math.abs(b.h-a.h)<.006 && Math.hypot(b.x-a.x,b.y-a.y)<.035) same++;
            if(Math.abs(correction)>.010f && same>=2) continue;
            result[i]=a.h+ScanMap.clamp(correction*.70f,-.006f,.007f);
        }
        for (int i = 0; i < v.size(); i++) v.get(i).h = result[i];
    }
    // A real concavity has neighbouring low measurements. A single rear outlier
    // surrounded by a locally planar rim can be lifted without flattening a protrusion.
    private static float repairDip(V center,ArrayList<V> rim) {
        if(rim.size()<8) return center.h;
        float[] heights=new float[rim.size()];
        for(int i=0;i<rim.size();i++) heights[i]=rim.get(i).h;
        Arrays.sort(heights);
        float median=heights[heights.length/2];
        if(median-center.h<.012f || median-center.h>.045f) return center.h;
        double[][] m=new double[3][4];int count=0,low=0,sectorMask=0;
        for(V b:rim) {
            double x=b.x-center.x,y=b.y-center.y;
            if(Math.abs(b.h-center.h)<.008f && x*x+y*y<.035*.035) low++;
            if(Math.abs(b.h-median)>.010f) continue;
            double[] q={x,y,1};
            double w=Math.exp(-(x*x+y*y)/(.045*.045));
            for(int j=0;j<3;j++) {
                for(int k=0;k<3;k++) m[j][k]+=w*q[j]*q[k];
                m[j][3]+=w*q[j]*b.h;
            }
            if(x*x+y*y>.000025) sectorMask|=1<<(((int)Math.floor((Math.atan2(y,x)+Math.PI)*4/Math.PI))&7);
            count++;
        }
        if(low>=2 || count<Math.max(8,(int)Math.ceil(rim.size()*.78)) || Integer.bitCount(sectorMask)<6) return center.h;
        double[] fit=new double[3];
        if(!solve(m,fit) || Math.hypot(fit[0],fit[1])>.5) return center.h;
        int agree=0;
        for(V b:rim) if(Math.abs(b.h-(fit[0]*(b.x-center.x)+fit[1]*(b.y-center.y)+fit[2]))<.007) agree++;
        if(agree<rim.size()*.78) return center.h;
        float gap=(float)(fit[2]-center.h);
        if(gap<.012f || gap>.045f) return center.h;
        return center.h+Math.min(.020f,gap*.75f);
    }
    private static boolean solve(double[][] m, double[] f) {
        for (int j = 0; j < 3; j++) {
            int k = j;
            for (int z = j + 1; z < 3; z++) if (Math.abs(m[z][j]) > Math.abs(m[k][j])) k = z;
            double[] row = m[k];
            m[k] = m[j];
            m[j] = row;
            if (Math.abs(m[j][j]) < 1e-10) return false;
            double d = m[j][j];
            for (k = j; k < 4; k++) m[j][k] /= d;
            for (k = 0; k < 3; k++) if (k != j) {
                d = m[k][j];
                for (int z = j; z < 4; z++) m[k][z] -= d * m[j][z];
            }
        }
        for (int j = 0; j < 3; j++) f[j] = m[j][3];
        return Double.isFinite(f[0] + f[1] + f[2]);
    }
    private static double[] fitPlane(ArrayList<V> v) {
        double[] fit = new double[3];
        for (int it = 0; it < 4; it++) {
            double[][] a = new double[3][4];
            for (V p: v) {
                double[] q = {
                    p.x, p.y, 1
                };
                double r = p.h - (fit[0] * p.x + fit[1] * p.y + fit[2]);
                double w = it == 0 ? 1: Math.min(1, .004 / Math.max(.0001, Math.abs(r)));
                for (int j = 0; j < 3; j++) {
                    for (int k = 0; k < 3; k++) a[j][k] += w * q[j] * q[k];
                    a[j][3] += w * q[j] * p.h;
                }
            }
            for (int j = 0; j < 3; j++) {
                int k = j;
                for (int z = j + 1; z < 3; z++) if (Math.abs(a[z][j]) > Math.abs(a[k][j])) k = z;
                double[] row = a[k];
                a[k] = a[j];
                a[j] = row;
                if (Math.abs(a[j][j]) < 1e-12) return fit;
                double d = a[j][j];
                for (k = j; k < 4; k++) a[j][k] /= d;
                for (k = 0; k < 3; k++) if (k != j) {
                    d = a[k][j];
                    for (int z = j; z < 4; z++) a[k][z] -= d * a[j][z];
                }
            }
            for (int j = 0; j < 3; j++) fit[j] = a[j][3];
        }
        return fit;
    }
    /** при перестроении нельзя внезапно потерять большую часть уже построенной поверхности. */
    static double area(float[] mesh) {
        double sum = 0;
        for (int i = 0; i + 11 < mesh.length; i += 12) {
            double ax = mesh[i + 4] - mesh[i], ay = mesh[i + 5] - mesh[i + 1], az = mesh[i + 6] - mesh[i + 2], bx = mesh[i + 8]
                - mesh[i], by = mesh[i + 9] - mesh[i + 1], bz = mesh[i + 10] - mesh[i + 2];
            double x = ay * bz - az * by, y = az * bx - ax * bz, z = ax * by - ay * bx;
            sum += .5 * Math.sqrt(x * x + y * y + z * z);
        }
        return sum;
    }
    static boolean usableReplacement(double previousArea, double newArea) {
        return Double.isFinite(newArea) && newArea > 0 && newArea >= previousArea * .75;
    }
    static void ply(Writer out, float[] mesh) throws IOException {
        // объединяем совпадающие пересечения рёбер с квантованием 1 мкм.
        HashMap<String, Integer> ids = new HashMap<> ();
        ArrayList< float[]> vertices = new ArrayList<> ();
        int[] indices = new int[mesh.length / 4];
        int at = 0;
        for (int i = 0; i < mesh.length; i += 4) {
            String k = Math.round(mesh[i] * 1e6) + ":" + Math.round(mesh[i + 1] * 1e6) + ":" + Math.round(mesh[i + 2] * 1e6);
            Integer id = ids.get(k);
            if (id == null) {
                id = vertices.size();
                ids.put(k, id);
                vertices.add(new float[] {
                    mesh[i], mesh[i + 1], mesh[i + 2]
                }
                );
            }
            indices[at++] = id;
        }
        int faces = 0;
        for (int i = 0; i < indices.length; i += 3) if (indices[i] != indices[i + 1] && indices[i] != indices[i + 2] && indices[i
            + 1] != indices[i + 2]) faces++;
        out.write("ply\nformat ascii 1.0\ncomment reconstructed surface in meters\nelement vertex " + vertices.size()
            + "\nproperty float x\nproperty float y\nproperty float z\nelement face " + faces
            + "\nproperty list uchar int vertex_indices\nend_header\n")
        ;
        for (float[] p: vertices) out.write(p[0] + " " + p[1] + " " + p[2] + "\n");
        for (int i = 0; i < indices.length; i += 3) if (indices[i] != indices[i + 1] && indices[i] != indices[i + 2] && indices[i
            + 1] != indices[i + 2]) out.write("3 " + indices[i] + " " + indices[i + 1] + " " + indices[i + 2] + "\n");
    }
}
