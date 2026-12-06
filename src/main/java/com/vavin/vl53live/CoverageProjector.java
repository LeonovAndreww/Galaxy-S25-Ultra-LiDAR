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
        float[] result = new float[mesh.length / SurfaceMesh.STRIDE];
        HashMap<Long, Float> memo = new HashMap<> ();
        for (int i = 0; i < result.length; i++) {
            int k = i * SurfaceMesh.STRIDE;
            float x = mesh[k], y = mesh[k + 1], z = mesh[k + 2];
            // нормаль грани позволяет не перепутать две поверхности на общем углу.
            int face = (i / 3) * 3 * SurfaceMesh.STRIDE;
            float[] faceNormal = {
                0, 0, 0
            };
            if (normals != null && face + 3 * SurfaceMesh.STRIDE <= mesh.length) {
                float[] ab = {
                    mesh[face + 4] - mesh[face], mesh[face + 5] - mesh[face + 1], mesh[face + 6] - mesh[face + 2]
                };
                float[] ac = {
                    mesh[face + 8] - mesh[face], mesh[face + 9] - mesh[face + 1], mesh[face + 10] - mesh[face + 2]
                };
                faceNormal = ScanMap.cross(ab, ac);
                ScanMap.normalize(faceNormal);
            }
            int nx = Math.round(Math.abs(faceNormal[0]) * 15), ny = Math.round(Math.abs(faceNormal[1]) * 15),
                nz = Math.round(Math.abs(faceNormal[2]) * 15);
            long cache = key((int) Math.floor(x / .002f),(int) Math.floor(y / .002f),(int) Math.floor(z / .002f));
            cache = cache * 31 + nx * 1024L + ny * 32L + nz;
            Float cached = memo.get(cache);
            if (cached != null) {
                result[i] = cached;
                continue;
            }
            float[] nearest = {
                Float.MAX_VALUE, Float.MAX_VALUE, Float.MAX_VALUE
            };
            float[] grades = new float[3];
            float stable = 0;
            int cx = cell(x), cy = cell(y), cz = cell(z);
            for (int dx = - 2; dx <= 2; dx++) for (int dy = - 2; dy <= 2; dy++) for (int dz = - 2; dz <= 2; dz++) {
                ArrayList<Integer> near = spatial.get(key(cx + dx, cy + dy, cz + dz));
                if (near == null) continue;
                for (int idx: near) {
                    int j = idx * 3;
                    if (normals != null && ScanMap.norm(faceNormal) > .5f) {
                        float agreement = Math.abs(normals[j] * faceNormal[0] + normals[j + 1] * faceNormal[1] + normals[j + 2]
                            * faceNormal[2]);
                        if (agreement < .75f) continue;
                    }
                    float a = source[j] - x, b = source[j + 1] - y, c = source[j + 2] - z;
                    float d2 = a * a + b * b + c * c;
                    if (d2 > MAX_DISTANCE * MAX_DISTANCE) continue;
                    if (normals != null && confidence[idx] >= .95f && d2 <= .030f*.030f
                        && Math.abs(a*normals[j]+b*normals[j+1]+c*normals[j+2])<=.007f) stable=1;
                    for (int t = 0; t < 3; t++) if (d2 < nearest[t]) {
                        for (int q = 2; q > t; q--) {
                            nearest[q] = nearest[q - 1];
                            grades[q] = grades[q - 1];
                        }
                        nearest[t] = d2;
                        grades[t] = confidence[idx];
                        break;
                    }
                }
            }
            float sum = 0, weights = 0;
            for (int j = 0; j < 3; j++) if (nearest[j] != Float.MAX_VALUE) {
                float w = 1f / (.0001f + nearest[j]);
                sum += grades[j] * w;
                weights += w;
            }
            float q = stable > 0 ? stable : weights > 0 ? ScanMap.clamp(sum / weights, 0, 1): 0;
            result[i] = q;
            memo.put(cache, q);
        }
        return result;
    }
}
