package com.vavin.vl53live;

import java.util.*;
import java.io.*;
/** текстурируем по ключевым rgb-кадрам с учётом их собственных временных меток и поз. */

// натягиваем фотографии на геометрию, выбирая ракурсы и пряча швы.
final class PhotoMesh {
    static final int W = 256, H = 192, COLS = 8, ROWS = 4, MAX = COLS * ROWS, AW = 2048, AH = 2048;
    // кадр содержит позу и параметры проекции, а не просто красивую фотографию.
    static final class Frame {
        final long ts;
        final float[] t, q;
        final float fx, fy, cx, cy;
        final int[] rgb;
        Frame(long ts, float[] t, float[] q, float fx, float fy, float cx, float cy, int[] rgb) {
            this.ts = ts;
            this.t = t.clone();
            this.q = q.clone();
            this.fx = fx;
            this.fy = fy;
            this.cx = cx;
            this.cy = cy;
            this.rgb = rgb;
        }
        boolean project(float x, float y, float z, float[] out) {
            // переносим точку из координат якоря в камеру и применяем перспективную проекцию.
            float px = x - t[0], py = y - t[1], pz = z - t[2], qx = - q[0], qy = - q[1], qz = - q[2], qw = q[3];
            float a = 2 * (qy * pz - qz * py), b = 2 * (qz * px - qx * pz), c = 2 * (qx * py - qy * px);
            float xx = px + qw * a + qy * c - qz * b, yy = py + qw * b + qz * a - qx * c, zz = - (pz + qw * c + qx * b - qy * a);
            if (zz < .05f) return false;
            out[0] = fx * xx / zz + cx;
            out[1] = - fy * yy / zz + cy;
            out[2] = zz;
            return out[0] >= 1 && out[0]<W - 1 && out[1] >= 1 && out[1]<H - 1;
        }
    }
    private final ArrayList<Frame> frames = new ArrayList<> ();
    synchronized void clear() {
        frames.clear();
    }
    synchronized int size() {
        return frames.size();
    }
    synchronized boolean needed(float[] t, float[] q, long ts) {
        if (frames.isEmpty()) return true;
        Frame last = frames.get(frames.size() - 1);
        if (ts - last.ts < 350_000_000L) return false;
        for (Frame f: frames) if (ScanMap.distance(t, f.t) < .030f && PoseGate.angle(q, f.q) < 7) return false;
        return true;
    }
    synchronized void add(Frame f) {
        if (frames.size() >= MAX) {
            int drop = 0;
            float best = Float.MAX_VALUE;
            for (int i = 0; i < frames.size(); i++) {
                Frame a = frames.get(i);
                float closest = Float.MAX_VALUE;
                for (int j = 0; j < frames.size(); j++) if (i != j) {
                    Frame b = frames.get(j);
                    closest = Math.min(closest, ScanMap.distance(a.t, b.t) + .005f * PoseGate.angle(a.q, b.q));
                }
                if (closest < best) {
                    best = closest;
                    drop = i;
                }
            }
            frames.remove(drop);
        }
        frames.add(f);
    }
    synchronized ArrayList<Frame> snapshot() {
        return new ArrayList<> (frames);
    }
    static final class Baked {
        final float[] uv;
        final int[] pixels;
        final int textured, faces;
        Baked(float[] uv, int[] pixels, int textured, int faces) {
            this.uv = uv;
            this.pixels = pixels;
            this.textured = textured;
            this.faces = faces;
        }
    }
    private static final int ZW = 64, ZH = 48;
    private static int zi(float x, float y) {
        return Math.max(0, Math.min(ZH - 1,(int)(y * ZH / H))) * ZW + Math.max(0, Math.min(ZW - 1,(int)(x * ZW / W)));
    }
    /** общие веса ракурсов на вершинах и проекция каждого текселя уменьшают швы. */
    private static final class Views {
        final int[] ids = {
            - 1, - 1, - 1
        };
        final float[] weight = new float[3];
        void offer(int id, float w) {
            for (int i = 0; i < 3; i++) if (w > weight[i]) {
                for (int j = 2; j > i; j--) {
                    ids[j] = ids[j - 1];
                    weight[j] = weight[j - 1];
                }
                ids[i] = id;
                weight[i] = w;
                break;
            }
        }
        void normalize() {
            float s = weight[0] + weight[1] + weight[2];
            if (s > 0) for (int i = 0; i < 3; i++) weight[i] /= s;
        }
    }
    static boolean visible(Frame fr, float[] depth, float[] p, float[] out) {
        return fr.project(p[0], p[1], p[2], out) && out[2] <= depth[zi(out[0], out[1])] + .022f;
    }
    private static int sample(Frame f, float x, float y) {
        int ix = (int) x, iy = (int) y;
        float u = x - ix, v = y - iy;
        int a = f.rgb[iy * W + ix], b = f.rgb[iy * W + ix + 1], c = f.rgb[(iy + 1) * W + ix], d = f.rgb[(iy + 1) * W + ix + 1];
        int color = 0xff000000;
        for (int shift: new int[] {
            16, 8, 0
        }
        ) {
            float k = ((a >> shift) & 255) * (1 - u) * (1 - v) + ((b >> shift) & 255) * u * (1 - v) + ((c >> shift) & 255) * (1
                - u) * v + ((d >> shift) & 255) * u * v;
            color |= Math.round(k) << shift;
        }
        return color;
    }
    private static void addView(int[] ids, float[] weights, int id, float weight) {
        if (id < 0 || weight <= 0) return;
        for (int i = 0; i < ids.length; i++) {
            if (ids[i] == id) {
                weights[i] += weight;
                return;
            }
            if (ids[i]< 0) {
                ids[i] = id;
                weights[i] = weight;
                return;
            }
        }
    }
    static float[] depthBuffer(float[] m, Frame frame) {
        float[] depth = new float[ZW * ZH];
        Arrays.fill(depth, Float.POSITIVE_INFINITY);
        float[] a = new float[3], b = new float[3], c = new float[3];
        for (int i = 0; i < m.length; i += 12) {
            if (frame.project(m[i], m[i + 1], m[i + 2], a)
                && frame.project(m[i + 4], m[i + 5], m[i + 6], b)
                && frame.project(m[i + 8], m[i + 9], m[i + 10], c))
                raster(depth, a, b, c);
        }
        return depth;
    }

    static Baked bake(float[] m, List<Frame> f) {
        int nf = m.length / 12;
        float[] uv = new float[nf * 6];
        Arrays.fill(uv, - 1);
        int[] pixels = new int[AW * AH];
        Arrays.fill(pixels, 0xff909090);
        if (nf == 0 || f.isEmpty()) return new Baked(uv, pixels, 0, nf);
        float[][] z = new float[f.size()][ZW * ZH];
        float[] a = new float[3], b = new float[3], c = new float[3], center = new float[3];
        for (int k = 0; k < f.size(); k++) {
            Frame frame = f.get(k);
            Arrays.fill(z[k], Float.POSITIVE_INFINITY);
            for (int i = 0; i < m.length; i += 12) {
                if (!frame.project(m[i], m[i + 1], m[i + 2], a) || !frame.project(m[i + 4], m[i + 5], m[i + 6],
                    b) || !frame.project(m[i + 8], m[i + 9], m[i + 10], c)) continue;
                raster(z[k], a, b, c);
            }
        }
        MeshPolish.Topology topology = new MeshPolish.Topology(m);
        topology.normals();
        Views[] views = new Views[topology.vertices.size()];
        for (int i = 0; i < views.length; i++) {
            MeshPolish.Vertex vertex = topology.vertices.get(i);
            Views v = new Views();
            views[i] = v;
            for (int k = 0; k < f.size(); k++) {
                Frame fr = f.get(k);
                if (!visible(fr, z[k], vertex.p, center)) continue;
                float[] delta = ScanMap.sub(fr.t, vertex.p);
                float dist = ScanMap.norm(delta), cos = Math.abs(ScanMap.dot(delta, vertex.n)) / Math.max(.001f, dist);
                if (cos < .25f) continue;
                float margin = Math.min(Math.min(center[0], W - 1 - center[0]), Math.min(center[1], H - 1 - center[1]));
                float w = cos * cos * cos / Math.max(.05f, dist) * Math.min(1, margin / 18);
                v.offer(k, w);
            }
            v.normalize();
        }
        // выделяем каждому треугольнику uv-область с отступом и проецируем тексели
        // в 3d, не подменяя перспективу линейной интерполяцией uv.
        int tile = Math.min(48, AW / (int) Math.ceil(Math.sqrt(nf)));
        if (tile < 4) return new Baked(uv, pixels, 0, nf);
        int cols = AW / tile;
        int textured = 0;
        int[] ids = new int[9];
        float[] weights = new float[9], p = new float[3], projection = new float[3];
        for (int face = 0; face < nf; face++) {
            if ((face & 127) == 0 && Thread.currentThread().isInterrupted()) break;
            int at = face * 3;
            MeshPolish.Vertex va = topology.vertices.get(topology.index[at]), vb = topology.vertices.get(topology.index[at + 1]),
                vc = topology.vertices.get(topology.index[at + 2]);
            Views av = views[topology.index[at]], bv = views[topology.index[at + 1]], cv = views[topology.index[at + 2]];
            if (av.ids[0]< 0 && bv.ids[0]< 0 && cv.ids[0]< 0) continue;
            for (int j = 0; j < 3; j++) p[j] = (va.p[j] + vb.p[j] + vc.p[j]) / 3;
            boolean centerVisible = false;
            for (int k = 0; k < f.size(); k++) if (visible(f.get(k), z[k], p, projection)) {
                centerVisible = true;
                break;
            }
            if (!centerVisible) continue;
            int tx = face % cols * tile, ty = face / cols * tile;
            float span = tile - 3;
            int valid = 0;
            for (int y = 0; y < tile; y++) for (int x = 0; x < tile; x++) {
                float u = Math.max(0, Math.min(1,(x - 1) / span)), v = Math.max(0, Math.min(1,(y - 1) / span));
                if (u + v > 1) {
                    float sum = u + v;
                    u /= sum;
                    v /= sum;
                }
                float w = 1 - u - v;
                Arrays.fill(ids, - 1);
                Arrays.fill(weights, 0);
                for (int j = 0; j < 3; j++) {
                    addView(ids, weights, av.ids[j], w * av.weight[j]);
                    addView(ids, weights, bv.ids[j], u * bv.weight[j]);
                    addView(ids, weights, cv.ids[j], v * cv.weight[j]);
                }
                for (int j = 0; j < 3; j++) p[j] = w * va.p[j] + u * vb.p[j] + v * vc.p[j];
                float r = 0, g = 0, bl = 0, total = 0;
                for (int j = 0; j < ids.length && ids[j] >= 0; j++) {
                    int k = ids[j];
                    Frame fr = f.get(k);
                    if (!visible(fr, z[k], p, projection)) continue;
                    int rgb = sample(fr, projection[0], projection[1]);
                    float weight = weights[j];
                    r += weight * ((rgb >> 16) & 255);
                    g += weight * ((rgb >> 8) & 255);
                    bl += weight * (rgb & 255);
                    total += weight;
                }
                if (total > 0) {
                    pixels[(ty + y) * AW + tx + x] = 0xff000000 |(Math.round(r / total) << 16) |(Math.round(g
                        / total) << 8) | Math.round(bl / total);
                    valid++;
                }
            }
            if (valid == 0) continue;
            int base = face * 6;
            uv[base] = (tx + 1.5f) / AW;
            uv[base + 1] = (ty + 1.5f) / AH;
            uv[base + 2] = (tx + 1.5f + span) / AW;
            uv[base + 3] = uv[base + 1];
            uv[base + 4] = uv[base];
            uv[base + 5] = (ty + 1.5f + span) / AH;
            textured++;
        }
        return new Baked(uv, pixels, textured, nf);
    }
    private static void raster(float[] z, float[] a, float[] b, float[] c) {
        float ax = a[0] * ZW / W, ay = a[1] * ZH / H, bx = b[0] * ZW / W, by = b[1] * ZH / H, cx = c[0] * ZW / W,
            cy = c[1] * ZH / H;
        float d = (by - cy) * (ax - cx) + (cx - bx) * (ay - cy);
        if (Math.abs(d) < 1e-6) return;
        int l = Math.max(0,(int) Math.floor(Math.min(ax, Math.min(bx, cx)))), r = Math.min(ZW - 1,(int) Math.ceil(Math.max(ax,
            Math.max(bx, cx)))), t = Math.max(0,(int) Math.floor(Math.min(ay, Math.min(by, cy)))), bot = Math.min(ZH
            - 1,(int) Math.ceil(Math.max(ay, Math.max(by, cy))))
        ;
        for (int y = t; y <= bot; y++) for (int x = l; x <= r; x++) {
            float u = ((by - cy) * (x + .5f - cx) + (cx - bx) * (y + .5f - cy)) / d, v = ((cy - ay) * (x + .5f - cx) + (ax - cx)
                * (y + .5f - cy)) / d, w = 1 - u - v;
            if (Math.min(u, Math.min(v, w)) >= 0) {
                float depth = 1 / (u / a[2] + v / b[2] + w / c[2]);
                z[y * ZW + x] = Math.min(z[y * ZW + x], depth);
            }
        }
    }
    static int color(Baked b, int vertex) {
        float u = b.uv[vertex * 2], v = b.uv[vertex * 2 + 1];
        if (u < 0) return 0xff909090;
        return b.pixels[Math.min(AH - 1,(int)(v * AH)) * AW + Math.min(AW - 1,(int)(u * AW))];
    }
    static void obj(Writer out, float[] mesh, Baked b, String material) throws IOException {
        out.write("# VL53L8 surface, meters\nmtllib " + material + "\n");
        for (int i = 0; i < mesh.length; i += 4) out.write("v " + mesh[i] + " " + mesh[i + 1] + " " + mesh[i + 2] + "\n");
        for (int i = 0; i < b.uv.length; i += 2) {
            float u = b.uv[i], v = b.uv[i + 1];
            out.write("vt " + Math.max(0, u) + " " + (1 - Math.max(0, v)) + "\n");
        }
        boolean last = false;
        out.write("usemtl gray\n");
        for (int i = 0; i < mesh.length / 4; i += 3) {
            boolean textured = b.uv[2 * i] >= 0;
            if (textured != last) {
                out.write("usemtl " + (textured ? "photo": "gray") + "\n");
                last = textured;
            }
            int a = i + 1, c = i + 2, d = i + 3;
            out.write("f " + a + "/" + a + " " + c + "/" + c + " " + d + "/" + d + "\n");
        }
    }
    static void mtl(Writer out, String atlas) throws IOException {
        out.write("newmtl gray\nKa 0.1 0.1 0.1\nKd 0.65 0.65 0.65\nillum 1\n\nnewmtl photo\nKa 0.1 0.1 0.1\nKd 1 1 1\nillum 1\nmap_Kd " + atlas + "\n");
    }
}
