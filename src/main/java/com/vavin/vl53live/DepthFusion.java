package com.vavin.vl53live;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.concurrent.ConcurrentHashMap;

/** Dense volumetric reconstruction from ARCore raw depth maps (160x90 on the S25 Ultra),
 * metrically corrected by the hardware ToF sensor.
 *
 * Storage is a sparse truncated signed distance field (TSDF): 8x8x8 voxel blocks in a hash
 * map, allocated only near observed surfaces. Each depth pixel updates the voxels along its
 * ray inside the truncation band with a confidence- and range-weighted running average
 * (KinectFusion-style). The surface is the zero level set, extracted with marching tetrahedra
 * into the app's triangle-soup format (x,y,z,1 per vertex).
 *
 * The field is directional (after Splietker & Behnke, "Directional TSDF", 2019): every voxel
 * keeps up to six fields, one per axis direction, and a measurement updates the fields whose
 * direction matches its surface normal. The two sides of a thin object (a laptop lid, a plate)
 * live in opposite fields and no longer cancel out within one voxel. Fields are allocated per
 * block on demand and stored as 16-bit values.
 *
 * Coordinates: the depth camera follows the ARCore camera convention (X right in the
 * unrotated sensor image, Y up, looking along -Z). Poses map camera to scan coordinates.
 */
final class DepthFusion {
    static final int B = 8, B3 = B * B * B;
    static final float MIN_DEPTH = .12f, MAX_DEPTH = 1.2f;
    private static final float MAX_WEIGHT = 48;
    private static final int MAX_BLOCKS = 60_000;
    /** one channel is 2 KB; about 220 MB in all keeps a room-sized scan inside the large heap */
    private static final int MAX_CHANNELS = 110_000;
    private static final int[][] TETS = {{0,1,3,7},{0,3,2,7},{0,2,6,7},{0,6,4,7},{0,4,5,7},{0,5,1,7}};

    static final float[][] AXES = {{1,0,0},{-1,0,0},{0,1,0},{0,-1,0},{0,0,1},{0,0,-1}};
    private static final float SDF_SCALE = 30000, WEIGHT_SCALE = 256;
    /** minimum alignment of a measured normal with a field direction to update that field */
    private static final float CHANNEL_MIN = .3f;

    static final class Block {
        final int bx, by, bz;
        final short[][] sdf = new short[6][], weight = new short[6][];
        Block(int x, int y, int z) {
            bx = x; by = y; bz = z;
        }
        boolean has(int c) { return sdf[c] != null; }
    }

    /** Scale correction from ToF: median of tof/arcore range ratios over a sliding window. */
    static final class Calibration {
        private final float[] ratios = new float[1500];
        private int count, next;
        private float scale = 1;
        synchronized void add(float tofMeters, float arMeters) {
            if (!(tofMeters > .1f) || !(arMeters > .1f)) return;
            float r = tofMeters / arMeters;
            if (r < .6f || r > 1.6f) return;
            ratios[next] = r;
            next = (next + 1) % ratios.length;
            count = Math.min(count + 1, ratios.length);
            if (count >= 200 && (count % 25 == 0 || count == ratios.length)) {
                float[] a = Arrays.copyOf(ratios, count);
                Arrays.sort(a);
                float median = a[count / 2];
                // a single sensor model mismatch must not distort geometry: stay conservative.
                scale = ScanMap.clamp(median, .93f, 1.07f);
            }
        }
        /** Adds one ToF frame's ratios only if its zones agree with each other (no stale or
         * misaligned frame): interquartile spread below 8%. Returns whether it was used. */
        boolean addFrame(float[] tof, float[] ar, int n) {
            if (n < 8) return false;
            float[] r = new float[n];
            for (int i = 0; i < n; i++) r[i] = tof[i] / ar[i];
            Arrays.sort(r);
            float q1 = r[n / 4], q3 = r[n * 3 / 4];
            if (!(q1 > 0) || q3 / q1 > 1.08f) return false;
            for (int i = 0; i < n; i++) add(tof[i], ar[i]);
            return true;
        }
        synchronized float scale() { return scale; }
        synchronized int samples() { return count; }
        synchronized void clear() { count = next = 0; scale = 1; }
    }

    final float voxel, trunc;
    // concurrent: the live preview reads blocks while depth frames are being integrated
    private final ConcurrentHashMap<Long, Block> blocks = new ConcurrentHashMap<>();
    final Calibration calibration = new Calibration();
    private int frames, version, channels;
    private Block cache;

    DepthFusion(float voxelMeters) {
        voxel = voxelMeters;
        trunc = voxelMeters * 4;
    }

    private static long key(int x, int y, int z) {
        return ((long) (x & 0x1fffff) << 42) | ((long) (y & 0x1fffff) << 21) | (z & 0x1fffff);
    }
    private Block block(int bx, int by, int bz, boolean create) {
        Block c = cache;
        if (c != null && c.bx == bx && c.by == by && c.bz == bz) return c;
        Block b = blocks.get(key(bx, by, bz));
        if (b == null && create && blocks.size() < MAX_BLOCKS) {
            b = new Block(bx, by, bz);
            blocks.put(key(bx, by, bz), b);
        }
        if (b != null) cache = b;
        return b;
    }

    synchronized void clear() {
        blocks.clear();
        cache = null;
        channels = 0;
        frames = 0;
        version++;
        calibration.clear();
    }
    synchronized int blocks() { return blocks.size(); }
    synchronized int channels() { return channels; }
    private boolean ensure(Block b, int c) {
        if (b.sdf[c] != null) return true;
        if (channels >= MAX_CHANNELS) return false;
        // publish weights first and a filled field second: a concurrent reader then sees
        // either no channel or an empty one (weight 0), never a half-initialised field.
        short[] sdf = new short[B3];
        Arrays.fill(sdf, (short) SDF_SCALE);
        b.weight[c] = new short[B3];
        b.sdf[c] = sdf;
        channels++;
        return true;
    }
    synchronized int frames() { return frames; }
    synchronized int version() { return version; }

    /** Integrates one depth map.
     * @param depthMm depth along the optical axis in millimetres, row-major w*h, 0 = invalid
     * @param confidence 0..255 per pixel, or null for full confidence
     * @param t,q camera-to-scan translation and rotation quaternion (x,y,z,w)
     * @return number of pixels used */
    synchronized int integrate(short[] depthMm, byte[] confidence, int w, int h, float fx, float fy, float cx, float cy,
                               float[] t, float[] q, int minConfidence, float maxDepth) {
        return integrate(depthMm, confidence, null, 0, w, h, fx, fy, cx, cy, t, q, minConfidence, maxDepth);
    }
    /** As above; where raw depth is missing or unconfident, the dense (smoothed) depth map fills in
     * with a reduced weight, so smooth surfaces close while raw measurements dominate details. */
    synchronized int integrate(short[] depthMm, byte[] confidence, short[] dense, float denseWeight, int w, int h, float fx,
                               float fy, float cx, float cy, float[] t, float[] q, int minConfidence, float maxDepth) {
        float scale = calibration.scale();
        float[][] r = rotation(q);
        // pass 1: chosen depth (metres along the axis) and weight factor per pixel
        float[] depth = new float[w * h], factor = new float[w * h];
        for (int v = 0; v < h; v++) for (int u = 0; u < w; u++) {
            int i = v * w + u;
            int dm = depthMm[i] & 0xffff;
            int conf = confidence == null ? 255: confidence[i] & 0xff;
            short[] source = depthMm;
            float f = 1;
            if (dm == 0 || conf < minConfidence) {
                if (dense == null || denseWeight <= 0) continue;
                dm = dense[i] & 0xffff;
                source = dense;
                f = denseWeight;
                conf = 255;
            }
            if (dm == 0) continue;
            float d = dm * .001f * scale;
            if (d < MIN_DEPTH || d > maxDepth) continue;
            // reject depth discontinuities: flying pixels between foreground and background.
            if (edge(source, w, h, u, v, dm)) continue;
            depth[i] = d;
            factor[i] = f * (conf / 255f);
        }
        int used = 0;
        float[] cw = new float[6];
        for (int v = 0; v < h; v++) for (int u = 0; u < w; u++) {
            int i = v * w + u;
            float d = depth[i];
            if (d == 0) continue;
            float xc = (u + .5f - cx) / fx, yc = -(v + .5f - cy) / fy;
            float len = (float) Math.sqrt(xc * xc + yc * yc + 1);
            // unit ray in camera space, then world
            float rx = xc / len, ry = yc / len, rz = -1 / len;
            float wx = r[0][0] * rx + r[0][1] * ry + r[0][2] * rz;
            float wy = r[1][0] * rx + r[1][1] * ry + r[1][2] * rz;
            float wz = r[2][0] * rx + r[2][1] * ry + r[2][2] * rz;
            // surface normal from neighbouring depth, facing the camera; the ray if unknown.
            float[] n = normal(depth, w, h, u, v, fx, fy, cx, cy);
            float nx, ny, nz;
            if (n != null) {
                nx = r[0][0] * n[0] + r[0][1] * n[1] + r[0][2] * n[2];
                ny = r[1][0] * n[0] + r[1][1] * n[1] + r[1][2] * n[2];
                nz = r[2][0] * n[0] + r[2][1] * n[1] + r[2][2] * n[2];
            } else {
                nx = -wx; ny = -wy; nz = -wz;
            }
            int channels = 0;
            for (int c = 0; c < 6; c++) {
                float a = nx * AXES[c][0] + ny * AXES[c][1] + nz * AXES[c][2];
                cw[c] = a > CHANNEL_MIN ? a: 0;
                if (cw[c] > 0) channels++;
            }
            if (channels == 0) continue;
            float range = d * len;
            // measurement weight: confidence and the quadratic growth of stereo depth noise.
            float weight = factor[i] * Math.min(1, .25f / (d * d));
            float step = voxel * .5f;
            for (float s = range - trunc; s <= range + trunc; s += step) {
                if (s <= 0) continue;
                float px = t[0] + wx * s, py = t[1] + wy * s, pz = t[2] + wz * s;
                int ix = floor(px / voxel), iy = floor(py / voxel), iz = floor(pz / voxel);
                Block b = block(ix >> 3, iy >> 3, iz >> 3, true);
                if (b == null) continue;
                int k = ((iz & 7) * B + (iy & 7)) * B + (ix & 7);
                float sdf = ScanMap.clamp((range - s) / trunc, -1, 1);
                for (int c = 0; c < 6; c++) {
                    if (cw[c] == 0) continue;
                    if (!ensure(b, c)) continue;
                    float w0 = b.weight[c][k] / WEIGHT_SCALE;
                    // behind the surface only a short band is trusted (occluded space is unknown).
                    if (sdf < -1 + 1e-4f && w0 > 0) continue;
                    float wi = weight * cw[c];
                    float old = b.sdf[c][k] / SDF_SCALE;
                    b.sdf[c][k] = (short) Math.round((old * w0 + sdf * wi) / (w0 + wi) * SDF_SCALE);
                    b.weight[c][k] = (short) Math.round(Math.min(MAX_WEIGHT, w0 + wi) * WEIGHT_SCALE);
                }
            }
            used++;
        }
        if (used > 0) { frames++; version++; }
        return used;
    }
    /** Camera-space unit normal at a pixel from its neighbours' depth, oriented towards the camera. */
    private static float[] normal(float[] depth, int w, int h, int u, int v, float fx, float fy, float cx, float cy) {
        int u2 = u + 1 < w && depth[v * w + u + 1] > 0 ? u + 1: u - 1 >= 0 && depth[v * w + u - 1] > 0 ? u - 1: -1;
        int v2 = v + 1 < h && depth[(v + 1) * w + u] > 0 ? v + 1: v - 1 >= 0 && depth[(v - 1) * w + u] > 0 ? v - 1: -1;
        if (u2 < 0 || v2 < 0) return null;
        float[] p = point(depth[v * w + u], u, v, fx, fy, cx, cy);
        float[] a = point(depth[v * w + u2], u2, v, fx, fy, cx, cy);
        float[] b = point(depth[v2 * w + u], u, v2, fx, fy, cx, cy);
        float[] n = ScanMap.cross(ScanMap.sub(a, p), ScanMap.sub(b, p));
        if (!ScanMap.normalize(n)) return null;
        if (n[0] * -p[0] + n[1] * -p[1] + n[2] * -p[2] < 0) { n[0] = -n[0]; n[1] = -n[1]; n[2] = -n[2]; }
        return n;
    }
    private static float[] point(float d, int u, int v, float fx, float fy, float cx, float cy) {
        return new float[] {(u + .5f - cx) / fx * d, -(v + .5f - cy) / fy * d, -d};
    }
    private static boolean edge(short[] d, int w, int h, int u, int v, int dm) {
        float limit = Math.max(30, dm * .06f);
        if (u > 0 && Math.abs((d[v * w + u - 1] & 0xffff) - dm) > limit && (d[v * w + u - 1] & 0xffff) != 0) return true;
        if (u < w - 1 && Math.abs((d[v * w + u + 1] & 0xffff) - dm) > limit && (d[v * w + u + 1] & 0xffff) != 0) return true;
        if (v > 0 && Math.abs((d[(v - 1) * w + u] & 0xffff) - dm) > limit && (d[(v - 1) * w + u] & 0xffff) != 0) return true;
        return v < h - 1 && Math.abs((d[(v + 1) * w + u] & 0xffff) - dm) > limit && (d[(v + 1) * w + u] & 0xffff) != 0;
    }
    static int floor(float v) { return (int) Math.floor(v); }
    static float[][] rotation(float[] q) {
        float x = q[0], y = q[1], z = q[2], w = q[3];
        return new float[][] {
            {1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)},
            {2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)},
            {2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)}
        };
    }

    /** Samples the stored range along a camera ray (for ToF calibration); NaN if unknown. */
    static float sampleDepth(short[] depthMm, int w, int h, float fx, float fy, float cx, float cy, float[] pc) {
        if (pc[2] >= -.05f) return Float.NaN;
        float z = -pc[2];
        float u = fx * pc[0] / z + cx, v = -fy * pc[1] / z + cy;
        int iu = (int) u, iv = (int) v;
        if (iu < 1 || iv < 1 || iu >= w - 1 || iv >= h - 1) return Float.NaN;
        int[] window = new int[9];
        int n = 0;
        for (int dv = -1; dv <= 1; dv++) for (int du = -1; du <= 1; du++) {
            int d = depthMm[(iv + dv) * w + iu + du] & 0xffff;
            if (d > 0) window[n++] = d;
        }
        if (n < 5) return Float.NaN;
        Arrays.sort(window, 0, n);
        return window[n / 2] * .001f;
    }

    private float value(int x, int y, int z, int c, float[] weightOut) {
        Block b = block(x >> 3, y >> 3, z >> 3, false);
        short[] sdf = b == null ? null: b.sdf[c], wt = b == null ? null: b.weight[c];
        if (sdf == null || wt == null) { weightOut[0] = 0; return 1; }
        int k = ((z & 7) * B + (y & 7)) * B + (x & 7);
        weightOut[0] = wt[k] / WEIGHT_SCALE;
        return sdf[k] / SDF_SCALE;
    }

    /** Result of surface extraction: triangle soup and per-vertex confidence 0..1. */
    static final class Mesh {
        final float[] data, coverage;
        /** extraction stopped at the face limit, so part of the surface is missing */
        final boolean truncated;
        Mesh(float[] d, float[] c) { this(d, c, false); }
        Mesh(float[] d, float[] c, boolean t) { data = d; coverage = c; truncated = t; }
    }

    /** Extracts the whole surface within a face budget. Never truncates spatially: when the
     * budget is exceeded the surface is sampled on a coarser cell (2x, 4x, 8x the voxel), which
     * keeps the full extent with less detail. Sparse scans lower the confidence threshold. */
    Mesh extractWithin(float minWeight, int maxFaces) {
        return extractWithin(minWeight, maxFaces, 1);
    }
    Mesh extractWithin(float minWeight, int maxFaces, int startStride) {
        // every attempt stops at the face budget, so memory stays bounded however large the
        // scan is; a truncated attempt only says "too big", the next one is coarser.
        float w = minWeight;
        int stride = startStride;
        Mesh m = extract(w, maxFaces + 1, stride);
        // sparse scans (little motion): lower the threshold rather than return nothing.
        while (m.data.length == 0 && w > .3f) {
            w *= .5f;
            m = extract(w, maxFaces + 1, stride);
        }
        // coarser cells must stay within the truncation band (trunc = 4 voxels): at most 2x.
        if (m.truncated && stride < 2) {
            stride = 2;
            m = extract(w, maxFaces + 1, stride);
        }
        // still too large: drop the least-observed surface first (never a spatial cut-off).
        for (int attempt = 0; attempt < 6 && m.truncated; attempt++) {
            w *= 1.5f;
            m = extract(w, maxFaces + 1, stride);
        }
        return m;
    }
    /** Extracts the zero level set. minWeight drops voxels seen too rarely (noise). */
    Mesh extract(float minWeight, int maxFaces) {
        return extract(minWeight, maxFaces, 1);
    }
    /** stride: cell size in voxels (1 = full resolution); must divide the block size. */
    Mesh extract(float minWeight, int maxFaces, int stride) {
        // no lock while walking the volume: integration keeps running during a preview build.
        ArrayList<Block> list = new ArrayList<>(blocks.values());
        boolean truncated = false;
        float[] out = new float[4096];
        float[] cov = new float[1024];
        int n = 0, nc = 0;
        float[][] f = new float[6][8];
        float[] wv = new float[8], tmp = new float[1], total = new float[6];
        float[][] grad = new float[6][3];
        boolean[] cand = new boolean[6];
        int[][] corner = {{0,0,0},{1,0,0},{0,1,0},{1,1,0},{0,0,1},{1,0,1},{0,1,1},{1,1,1}};
        float[][] p = new float[8][3];
        outer:
        for (Block b: list) {
            for (int lz = 0; lz < B; lz += stride) for (int ly = 0; ly < B; ly += stride) for (int lx = 0; lx < B; lx += stride) {
                int x = b.bx * B + lx, y = b.by * B + ly, z = b.bz * B + lz;
                int count = 0;
                for (int c = 0; c < 6; c++) {
                    cand[c] = false;
                    if (b.sdf[c] == null) continue;
                    boolean ok = true, pos = false, neg = false;
                    float sum = 0;
                    for (int k = 0; k < 8; k++) {
                        f[c][k] = value(x + corner[k][0] * stride, y + corner[k][1] * stride, z + corner[k][2] * stride, c, tmp);
                        if (tmp[0] < minWeight) { ok = false; break; }
                        sum += tmp[0];
                        if (f[c][k] > 0) pos = true; else neg = true;
                    }
                    if (!ok || !pos || !neg) continue;
                    // a sign change between two strongly positive/negative truncated values is not a surface.
                    float lo = 1, hi = -1;
                    for (int k = 0; k < 8; k++) { lo = Math.min(lo, f[c][k]); hi = Math.max(hi, f[c][k]); }
                    if (hi - lo > 1.6f) continue;
                    // field gradient points to free space: the surface normal of this candidate.
                    float gx = 0, gy = 0, gz = 0;
                    for (int k = 0; k < 8; k++) {
                        gx += corner[k][0] == 1 ? f[c][k]: -f[c][k];
                        gy += corner[k][1] == 1 ? f[c][k]: -f[c][k];
                        gz += corner[k][2] == 1 ? f[c][k]: -f[c][k];
                    }
                    float gl = (float) Math.sqrt(gx * gx + gy * gy + gz * gz);
                    if (gl < 1e-6f) continue;
                    grad[c][0] = gx / gl; grad[c][1] = gy / gl; grad[c][2] = gz / gl;
                    // the field must describe a surface facing its own direction.
                    if (grad[c][0] * AXES[c][0] + grad[c][1] * AXES[c][1] + grad[c][2] * AXES[c][2] < .05f) continue;
                    total[c] = sum;
                    cand[c] = true;
                    count++;
                }
                if (count == 0) continue;
                for (int k = 0; k < 8; k++) {
                    p[k][0] = (x + corner[k][0] * stride + .5f) * voxel;
                    p[k][1] = (y + corner[k][1] * stride + .5f) * voxel;
                    p[k][2] = (z + corner[k][2] * stride + .5f) * voxel;
                }
                for (int c = 0; c < 6; c++) {
                    if (!cand[c]) continue;
                    // among fields describing the same side of a surface, keep the one aligned best
                    // with the normal; fields seeing opposite sides (thin objects) both survive.
                    float score = score(c, grad[c], total[c]);
                    boolean best = true;
                    for (int o = 0; o < 6 && best; o++) {
                        if (o == c || !cand[o]) continue;
                        float agree = grad[c][0] * grad[o][0] + grad[c][1] * grad[o][1] + grad[c][2] * grad[o][2];
                        if (agree <= .3f) continue;
                        float so = score(o, grad[o], total[o]);
                        if (so > score || (so == score && o < c)) best = false;
                    }
                    if (!best) continue;
                    float conf = Math.min(1, total[c] / 8 / 12f);
                    for (int[] tet: TETS) {
                        int before = n;
                        n = tetra(tet, f[c], p, out, n);
                        if (n != before) {
                            int verts = (n - before) / 4;
                            if (cov.length < nc + verts + 8) cov = Arrays.copyOf(cov, cov.length * 2);
                            for (int k = 0; k < verts; k++) cov[nc++] = conf;
                        }
                        if (out.length < n + 64) out = Arrays.copyOf(out, out.length * 2);
                        if (n / 12 >= maxFaces) { truncated = true; break outer; }
                    }
                }
            }
        }
        return new Mesh(Arrays.copyOf(out, n), Arrays.copyOf(cov, nc), truncated);
    }
    /** Removes small disconnected fragments (noise islands) from a triangle soup. */
    static Mesh clean(Mesh m, int minTriangles, float minFraction) {
        int faces = m.data.length / 12;
        if (faces == 0) return m;
        // weld identical vertices without boxing: sort hashed position keys (memory-safe on phones).
        int corners = faces * 3;
        long[] keys = new long[corners];
        for (int i = 0; i < corners; i++) {
            int o = i * 4;
            keys[i] = ((long) Float.floatToIntBits(m.data[o]) * 73856093L) ^ ((long) Float.floatToIntBits(m.data[o + 1]) * 19349663L)
                ^ ((long) Float.floatToIntBits(m.data[o + 2]) * 83492791L);
        }
        long[] sorted = keys.clone();
        Arrays.sort(sorted);
        int unique = 0;
        for (int i = 0; i < corners; i++) if (i == 0 || sorted[i] != sorted[i - 1]) sorted[unique++] = sorted[i];
        int[] corner = new int[corners];
        for (int i = 0; i < corners; i++) corner[i] = Arrays.binarySearch(sorted, 0, unique, keys[i]);
        keys = null;
        int[] parent = new int[unique];
        for (int i = 0; i < parent.length; i++) parent[i] = i;
        for (int f = 0; f < faces; f++) {
            union(parent, corner[f * 3], corner[f * 3 + 1]);
            union(parent, corner[f * 3], corner[f * 3 + 2]);
        }
        int[] size = new int[parent.length];
        for (int f = 0; f < faces; f++) size[find(parent, corner[f * 3])]++;
        int largest = 0;
        for (int v: size) largest = Math.max(largest, v);
        int limit = Math.min(Math.max(minTriangles, (int) (largest * minFraction)), largest);
        float[] data = new float[m.data.length];
        float[] cov = new float[m.coverage.length];
        int n = 0;
        for (int f = 0; f < faces; f++) {
            if (size[find(parent, corner[f * 3])] < limit) continue;
            System.arraycopy(m.data, f * 12, data, n * 12, 12);
            System.arraycopy(m.coverage, f * 3, cov, n * 3, 3);
            n++;
        }
        return new Mesh(Arrays.copyOf(data, n * 12), Arrays.copyOf(cov, n * 3));
    }
    private static int find(int[] p, int a) {
        while (p[a] != a) { p[a] = p[p[a]]; a = p[a]; }
        return a;
    }
    private static void union(int[] p, int a, int b) {
        a = find(p, a); b = find(p, b);
        if (a != b) p[a] = b;
    }
    private static float score(int c, float[] g, float weight) {
        float align = g[0] * AXES[c][0] + g[1] * AXES[c][1] + g[2] * AXES[c][2];
        return align + .25f * Math.min(1, weight / (8 * 12f));
    }
    private static void put(float[] out, int n, float[] a, float[] b, float fa, float fb) {
        // canonical edge direction: shared edges of neighbouring cells yield bit-identical vertices.
        if (a[0] > b[0] || (a[0] == b[0] && (a[1] > b[1] || (a[1] == b[1] && a[2] > b[2])))) {
            float[] tp = a; a = b; b = tp;
            float tf = fa; fa = fb; fb = tf;
        }
        float s = fa / (fa - fb);
        out[n] = a[0] + (b[0] - a[0]) * s;
        out[n + 1] = a[1] + (b[1] - a[1]) * s;
        out[n + 2] = a[2] + (b[2] - a[2]) * s;
        out[n + 3] = 1;
    }
    /** Marching tetrahedra; triangles are oriented with normals pointing to positive (free) space. */
    private static int tetra(int[] t, float[] f, float[][] p, float[] out, int n) {
        int inside = 0;
        for (int i = 0; i < 4; i++) if (f[t[i]] < 0) inside |= 1 << i;
        if (inside == 0 || inside == 15) return n;
        int[] in = new int[4], o = new int[4];
        int ni = 0, no = 0;
        for (int i = 0; i < 4; i++) if ((inside >> i & 1) != 0) in[ni++] = t[i]; else o[no++] = t[i];
        if (ni == 1 || ni == 3) {
            int a = ni == 1 ? in[0]: o[0];
            int[] others = ni == 1 ? o: in;
            float[] q0 = new float[4], q1 = new float[4], q2 = new float[4];
            put(q0, 0, p[a], p[others[0]], f[a], f[others[0]]);
            put(q1, 0, p[a], p[others[1]], f[a], f[others[1]]);
            put(q2, 0, p[a], p[others[2]], f[a], f[others[2]]);
            n = emit(out, n, q0, q1, q2, p, a, ni == 1);
        } else {
            float[] q0 = new float[4], q1 = new float[4], q2 = new float[4], q3 = new float[4];
            put(q0, 0, p[in[0]], p[o[0]], f[in[0]], f[o[0]]);
            put(q1, 0, p[in[0]], p[o[1]], f[in[0]], f[o[1]]);
            put(q2, 0, p[in[1]], p[o[1]], f[in[1]], f[o[1]]);
            put(q3, 0, p[in[1]], p[o[0]], f[in[1]], f[o[0]]);
            n = emit(out, n, q0, q1, q2, p, in[0], true);
            n = emit(out, n, q0, q2, q3, p, in[0], true);
        }
        return n;
    }
    /** Writes a triangle whose normal points away from the given inside corner (if insideRef) or towards it. */
    private static int emit(float[] out, int n, float[] a, float[] b, float[] c, float[][] p, int ref, boolean insideRef) {
        float ux = b[0] - a[0], uy = b[1] - a[1], uz = b[2] - a[2];
        float vx = c[0] - a[0], vy = c[1] - a[1], vz = c[2] - a[2];
        float nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
        float dx = p[ref][0] - a[0], dy = p[ref][1] - a[1], dz = p[ref][2] - a[2];
        float side = nx * dx + ny * dy + nz * dz;
        // normal must point away from inside (negative) space
        boolean flip = insideRef ? side > 0: side < 0;
        float[] second = flip ? c: b, third = flip ? b: c;
        System.arraycopy(a, 0, out, n, 4);
        System.arraycopy(second, 0, out, n + 4, 4);
        System.arraycopy(third, 0, out, n + 8, 4);
        return n + 12;
    }
}
