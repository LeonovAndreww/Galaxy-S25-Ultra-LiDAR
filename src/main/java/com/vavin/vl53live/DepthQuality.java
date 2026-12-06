package com.vavin.vl53live;

import java.util.Arrays;
/** геометрическая проверка измерений без догадок о значении вендорских флагов. */

// отбраковываем сомнительные измерения до того, как они станут частью модели.
final class DepthQuality {
    static final int MIN = 200, DEFAULT_FAR = 850;
    static final class Result {
        final float[][] points, normals;
        final int valid, center, raw;
        final float residual;
        Result(float[][] p, float[][] n, int v, int c, int raw, float residual) {
            points = p;
            normals = n;
            valid = v;
            center = c;
            this.raw = raw;
            this.residual = residual;
        }
    }
    static Result inspect(DepthFrame f, int near, int far, float fov) {
        float[][] all = new float[64][], points = new float[64][], normals = new float[64][];
        int raw = 0;
        int[] central = new int[16];
        int nc = 0;
        for (int i = 0; i < 64; i++) {
            int d = f.mm[i], x = i % 8, y = i / 8;
            if (d > 0) {
                if (x >= 2 && x <= 5 && y >= 2 && y <= 5) central[nc++] = d;
                if (d >= near && d <= far) {
                    all[i] = ScanMap.ray(x, y, d, fov);
                    raw++;
                }
            }
        }
        Arrays.sort(central, 0, nc);
        int center = nc >= 4 ? central[nc / 2]: 0, valid = 0;
        float error = 0;
        for (int i = 0; i < 64; i++) {
            float[] p = all[i];
            if (p == null) continue;
            int x = i % 8, y = i / 8;
            float range = ScanMap.norm(p), pitch = range * (float) Math.tan(Math.toRadians(fov / 2)) / 4;
            float reach = Math.max(.020f, pitch * 2.35f), tol = Math.max(.008f, range * .035f);
            float[][] neighbours = new float[8][];
            int n = 0;
            for (int dy = - 1; dy <= 1; dy++) for (int dx = - 1; dx <= 1; dx++) {
                if (dx == 0 && dy == 0 || x + dx < 0 || x + dx > 7 || y + dy < 0 || y + dy > 7) continue;
                float[] a = all[(y + dy) * 8 + x + dx];
                if (a != null && ScanMap.distance(p, a) <= reach) neighbours[n++] = a;
            }
            if (n < 2) continue;
            // строим плоскость по соседям, а центральную точку проверяем независимо.
            // разреженные измерения рассматриваем отдельно, не дорисовывая дальность.
            float[] best = null;
            int bestCount = 0;
            float bestErr = Float.MAX_VALUE;
            float[] bestOrigin = null;
            for (int a = 0; a < n; a++) for (int b = a + 1; b < n; b++) for (int c = b + 1; c < n; c++) {
                float[] normal = ScanMap.cross(ScanMap.sub(neighbours[b], neighbours[a]), ScanMap.sub(neighbours[c],
                    neighbours[a]));
                if (ScanMap.norm(normal) < pitch * pitch * .15f || !ScanMap.normalize(normal)) continue;
                int support = 0;
                float err = 0;
                for (int j = 0; j < n; j++) {
                    float r = Math.abs(ScanMap.dot(ScanMap.sub(neighbours[j], neighbours[a]), normal));
                    if (r <= tol) {
                        support++;
                        err += r;
                    }
                }
                if (support > bestCount || support == bestCount && err < bestErr) {
                    best = normal;
                    bestCount = support;
                    bestErr = err;
                    bestOrigin = neighbours[a];
                }
            }
            if (best == null || bestCount <Math.max(3,(n * 2 + 2) / 3)) {
                // от тёмной поверхности иногда приходят только две рабочие соседние зоны.
                // сохраняем реальное измерение центральной зоны только при согласованности
                // с двумя соседними зонами. подтверждение по нескольким кадрам остаётся
                // обязательным: нулевые значения не заменяем выдуманной геометрией.
                if (n != 2) continue;
                float rangeTolerance = Math.max(.012f, range * .055f);
                if (Math.abs(ScanMap.norm(neighbours[0]) - range) > rangeTolerance || Math.abs(ScanMap.norm(neighbours[1])
                    - range) > rangeTolerance || Math.abs(ScanMap.norm(neighbours[0])
                    - ScanMap.norm(neighbours[1])) > rangeTolerance) continue;
                float[] a = ScanMap.sub(neighbours[0], p), b = ScanMap.sub(neighbours[1], p);
                float[] sparseNormal = ScanMap.cross(a, b);
                if (ScanMap.norm(sparseNormal) < pitch * pitch * .12f || !ScanMap.normalize(sparseNormal)) continue;
                if (ScanMap.dot(sparseNormal, p) > 0) for (int j = 0; j < 3; j++) sparseNormal[j] = - sparseNormal[j];
                if (- ScanMap.dot(sparseNormal, p) / range < .5f) continue;
                points[i] = p;
                normals[i] = sparseNormal;
                valid++;
                continue;
            }
            float r = Math.abs(ScanMap.dot(ScanMap.sub(p, bestOrigin), best));
            if (r > tol) {
                // A coherent small foreground feature can disagree with the surrounding table plane.
                // Fit a normal through the actual sample and two nearby, similar-range samples.
                float[] localNormal=null; float bestScore=0;
                for(int a=0;a<n;a++) for(int b=a+1;b<n;b++) {
                    float[] u=ScanMap.sub(neighbours[a],p),v=ScanMap.sub(neighbours[b],p);
                    if(ScanMap.norm(u)>pitch*1.65f || ScanMap.norm(v)>pitch*1.65f
                        || Math.abs(ScanMap.norm(neighbours[a])-range)>Math.max(.018f,range*.06f)
                        || Math.abs(ScanMap.norm(neighbours[b])-range)>Math.max(.018f,range*.06f)) continue;
                    float[] normal=ScanMap.cross(u,v); float area=ScanMap.norm(normal);
                    if(area<pitch*pitch*.15f || !ScanMap.normalize(normal)) continue;
                    if(ScanMap.dot(normal,p)>0) for(int j=0;j<3;j++) normal[j]=-normal[j];
                    float facing=-ScanMap.dot(normal,p)/range;
                    if(facing<.50f) continue;
                    float score=facing*area;
                    if(score>bestScore) {bestScore=score;localNormal=normal;}
                }
                if(localNormal==null) continue;
                points[i]=p;normals[i]=localNormal;valid++;error+=tol;
                continue;
            }
            if (ScanMap.dot(best, p) > 0) for (int j = 0; j < 3; j++) best[j] = - best[j];
            // измерения под скользящим углом слишком ненадёжны для детализации.
            if (- ScanMap.dot(best, p) / range < .38f) continue;
            // ограничиваем поправку плоскости, чтобы не стереть реальные ступени и углы.
            float[] residuals = new float[n];
            int nr = 0;
            for (int j = 0; j < n; j++) {
                float e = ScanMap.dot(ScanMap.sub(neighbours[j], p), best);
                if (Math.abs(e) <= tol * 1.5f) residuals[nr++] = e;
            }
            if (nr >= 3) {
                Arrays.sort(residuals, 0, nr);
                float shift = ScanMap.clamp(residuals[nr / 2], - .003f, .003f);
                p = p.clone();
                for (int j = 0; j < 3; j++) p[j] += best[j] * shift * .65f;
            }
            points[i] = p;
            normals[i] = best;
            valid++;
            error += r;
        }
        return new Result(points, normals, valid, center, raw, valid == 0 ? 1: error / valid);
    }
    static final class Guide {
        private static final int[] BINS = {
            300, 400, 500, 600, 700
        };
        private final float[] quality = new float[BINS.length];
        private final int[] seen = new int[BINS.length];
        private long last;
        private DepthFrame previous;
        synchronized void reset() {
            Arrays.fill(quality, 0);
            Arrays.fill(seen, 0);
            last = 0;
            previous = null;
        }
        private int bin(int mm) {
            return Math.max(0, Math.min(BINS.length - 1, Math.round((mm - 300) / 100f)));
        }
        synchronized void observe(DepthFrame f, Result r, boolean stable) {
            if (!stable || f == null || r.center < 250 || r.center > 749 || f.timeNs - last < 180_000_000L
                || f.sameValues(previous)) return;
            last = f.timeNs;
            previous = f;
            int b = bin(r.center);
            float score = (r.valid / 64f) * Math.max(0, 1 - r.residual / Math.max(.012f, r.center * .00004f));
            quality[b] = seen[b] == 0 ? score: quality[b] * .8f + score * .2f;
            seen[b]++;
        }
        synchronized int target() {
            if (seen[1]< 5) return 400;
            if (seen[3]< 5) return 600;
            int best = 1;
            for (int j = 0; j <BINS.length; j++) if (seen[j] >= 5 && quality[j] - .00012f * (BINS[j] - 300) > quality[best]
                - .00012f * (BINS[best] - 300)) best = j;
            return BINS[best];
        }
        synchronized String hint(Result r) {
            int t = target();
            if (r.center == 0) return"Наведи центр на объект";
            if (r.center <MIN || r.center < t - 65) return"Отодвинь телефон • цель " + t + " мм";
            if (r.center > t + 65) return"Приблизь телефон • цель " + t + " мм";
            if (r.valid < 16) return"Мало надёжных зон • измени угол / добавь текстуру";
            if (seen[bin(r.center)]< 5) return"Удерживай телефон • оцениваю качество";
            return"Дистанция подходит • проход 5–9 см/с";
        }
        synchronized String summary() {
            int b = bin(target());
            return"Цель " + target() + " мм • " + (seen[b] >= 5 ? "качество " + Math.round(quality[b] * 100) + "%":
                "сравнение 40/60 см");
        }
    }
}
