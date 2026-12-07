package com.vavin.vl53live;

import java.util.Arrays;
/** геометрическая проверка измерений без догадок о значении вендорских флагов. */

// отбраковываем сомнительные измерения до того, как они станут частью модели.
final class DepthQuality {
    static final int MIN = 200, DEFAULT_FAR = 850;
    static final class Result {
        final float[][] points, normals;
        final boolean[] tentative;
        final int valid, center, raw;
        final float residual;
        Result(float[][] p, float[][] n, boolean[] tentative, int v, int c, int raw, float residual) {
            points = p;
            normals = n;
            this.tentative=tentative;
            valid = v;
            center = c;
            this.raw = raw;
            this.residual = residual;
        }
    }
    // Find a local normal through the central measurement, not through the dominant background.
    private static float[] centeredNormal(float[] p,float[][] neighbours,int count,float pitch,float range) {
        float[] best=null;
        float bestScore=0;
        float tolerance=ScanMap.clamp(range*.022f,.006f,.014f);
        for(int a=0;a<count;a++) for(int b=a+1;b<count;b++) {
            float[] u=ScanMap.sub(neighbours[a],p),v=ScanMap.sub(neighbours[b],p);
            if(ScanMap.norm(u)>pitch*1.9f || ScanMap.norm(v)>pitch*1.9f) continue;
            float[] n=ScanMap.cross(u,v);
            if(ScanMap.norm(n)<pitch*pitch*.15f || !ScanMap.normalize(n)) continue;
            if(ScanMap.dot(n,p)>0) for(int j=0;j<3;j++) n[j]=-n[j];
            float facing=-ScanMap.dot(n,p)/range;
            if(facing<.50f) continue;
            int support=0;float err=0;
            for(int j=0;j<count;j++) {
                float[] d=ScanMap.sub(neighbours[j],p);
                float e=Math.abs(ScanMap.dot(d,n));
                if(ScanMap.norm(d)<=pitch*1.9f && e<=tolerance) {support++;err+=e;}
            }
            if(support<2) continue;
            float score=support+.4f*facing-.3f*err/(support*tolerance);
            if(score>bestScore) {bestScore=score;best=n;}
        }
        return best;
    }
    static Result inspect(DepthFrame f, int near, int far, float fov) {
        float[][] all = new float[64][], points = new float[64][], normals = new float[64][];
        boolean[] tentative=new boolean[64];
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
            float range=ScanMap.norm(p),pitch=ZoneGeometry.pitch(x,y,f.mm[i],fov);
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
            boolean backgroundFit=best!=null && bestCount>=Math.max(3,(n*2+2)/3);
            float r=backgroundFit?Math.abs(ScanMap.dot(ScanMap.sub(p,bestOrigin),best)):Float.POSITIVE_INFINITY;
            if(backgroundFit && ScanMap.dot(best,p)>0) for(int j=0;j<3;j++) best[j]=-best[j];
            if(!backgroundFit || r>tol || -ScanMap.dot(best,p)/range<.38f) {
                float[][] localNeighbours=neighbours;
                int localCount=n;
                if(backgroundFit && r>tol) {
                    // A normal through one foreground sample and two table samples would
                    // describe a fictitious sloping face. Fit only same-layer neighbours.
                    float signed=ScanMap.dot(ScanMap.sub(p,bestOrigin),best);
                    localNeighbours=new float[n][];
                    localCount=0;
                    for(int j=0;j<n;j++) {
                        float h=ScanMap.dot(ScanMap.sub(neighbours[j],bestOrigin),best);
                        if(h*signed>0 && Math.abs(h)>=Math.max(.004f,Math.abs(signed)*.35f)
                            && Math.abs(h-signed)<=.026f)
                            localNeighbours[localCount++]=neighbours[j];
                    }
                }
                float[] local=centeredNormal(p,localNeighbours,localCount,pitch,range);
                if(local!=null) {
                    points[i]=p;normals[i]=local;valid++;error+=tol*.5f;
                    continue;
                }
                // A small foreground object can occupy just one ToF zone.
                // Keep its actual range as a tentative sample, never the fitted table height.
                // Rear outliers do not get this exception.
                if(backgroundFit && r>tol && r<.080f
                    && ScanMap.dot(ScanMap.sub(p,bestOrigin),best)>tol
                    && -ScanMap.dot(best,p)/range>=.55f) {
                    points[i]=p;normals[i]=best;tentative[i]=true;valid++;error+=tol;
                }
                continue;
            }
            // ограничиваем поправку плоскости, чтобы не стереть реальные ступени и углы.
            float[] residuals = new float[n];
            int nr = 0;
            for (int j = 0; j < n; j++) {
                float e = ScanMap.dot(ScanMap.sub(neighbours[j], p), best);
                if (Math.abs(e) <= tol * .75f) residuals[nr++] = e;
            }
            if (nr >= 3) {
                Arrays.sort(residuals, 0, nr);
                float median=residuals[nr/2],sum=0,weight=0;
                for(int j=0;j<nr;j++) {
                    float w=Math.min(1,.006f/Math.max(.0001f,Math.abs(residuals[j]-median)));
                    sum+=w*residuals[j];weight+=w;
                }
                float shift=ScanMap.clamp(sum/weight,-.012f,.012f);
                p = p.clone();
                for (int j = 0; j < 3; j++) p[j] += best[j] * shift * .85f;
            }
            points[i] = p;
            normals[i] = best;
            valid++;
            error += r;
        }
        // A zone straddling a depth discontinuity is not a reliable planar
        // anchor unless it has same-depth neighbours of its own.
        for(int i=0;i<64;i++){
            if(points[i]==null)continue;
            int x=i%8,y=i/8,d=f.mm[i],same=0,jumps=0;
            for(int dy=-1;dy<=1;dy++)for(int dx=-1;dx<=1;dx++){
                if((dx==0&&dy==0)||x+dx<0||x+dx>=8||y+dy<0||y+dy>=8)continue;
                int j=(y+dy)*8+x+dx;
                if(all[j]==null)continue;
                int diff=Math.abs(f.mm[j]-d);
                if(diff<=Math.max(18,d*.04f))same++;
                if(diff>=Math.max(35,d*.10f))jumps++;
            }
            if(jumps>0&&same<2)tentative[i]=true;
        }
        return new Result(points, normals, tentative, valid, center, raw, valid == 0 ? 1: error / valid);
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
