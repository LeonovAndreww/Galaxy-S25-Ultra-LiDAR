package com.vavin.vl53live;

import java.util.ArrayList;
import java.util.HashMap;
/** покрытие оценивается по независимым проходам, а не по числу callback.
 * неподвижная камера и повторяющиеся пакеты не могут сделать участок зелёным. */

// качество растёт от независимых проходов, а не от количества одинаковых кадров.
final class CoverageMap {
    static final int REQUIRED_PASSES = 5;
    static final float CELL = .035f;
    static final float MIN_TRAVEL_M = .045f;
    static final long MIN_GAP_NS = 500_000_000L;
    static final long MIN_PASS_INTERVAL_NS = 450_000_000L;
    private static final float MAX_ASSOCIATION_M = .034f;
    private static final float MAX_PLANE_ERROR_M = .022f;
    private static final int MAX_PATCHES = 60000;
    static final class Patch {
        final float[] p, n;
        int passes = 0, frames = 0, stableRun=0;
        float meanResidual,meanSquare;
        long lastSeenNs, lastPassNs;
        float lastPassTravel, lastResidual;
        final float[] passCamera;
        Patch(float[] p, float[] n, float[] camera, long ns, float travel) {
            this.p = p.clone();
            this.n = n.clone();
            this.passCamera = camera.clone();
            lastSeenNs=0;lastPassNs=ns;
            lastPassTravel = travel;
        }
        float confidence() {
            float c=passes/(float)REQUIRED_PASSES;
            // геометрически несогласованные измерения не должны притворяться надёжной зелёной областью.
            // Accepted independent observations are cumulative; later noise cannot reset coverage.
            return ScanMap.clamp(c, 0, 1);
        }
        void observe(float[] camera, long ns, float travel, float residual) {
            if (lastSeenNs >= ns || !Float.isFinite(residual) || Math.abs(residual) > MAX_PLANE_ERROR_M) return;
            // несколько зон из одного пакета считаем одним наблюдением.
            long gap = ns - lastSeenNs;
            if (ns > lastSeenNs) {
                frames++;
                lastSeenNs = ns;
            }
            float r=Math.abs(residual);
            meanResidual=frames==1?r:.75f*meanResidual+.25f*r;
            meanSquare=frames==1?r*r:.75f*meanSquare+.25f*r*r;
            lastResidual=r;
            if(r<=.009f) stableRun++;else stableRun=0;
            if(passes>=REQUIRED_PASSES||stableRun<2||Math.sqrt(meanSquare)>.010f)return;
            if(passes==0){passes=1;lastPassNs=ns;lastPassTravel=travel;System.arraycopy(camera,0,passCamera,0,3);stableRun=0;return;}
            if(ns-lastPassNs<MIN_PASS_INTERVAL_NS)return;
            // новый проход требует повторного захода или заметно другого ракурса.
            float[] a = ScanMap.sub(passCamera, p), b = ScanMap.sub(camera, p);
            float la = ScanMap.norm(a), lb = ScanMap.norm(b);
            float cos = (la > .001f && lb > .001f) ? ScanMap.dot(a, b) / (la * lb): 1f;
            boolean newAngle=cos<.9903f;
            boolean moved=ScanMap.distance(camera,passCamera)>=MIN_TRAVEL_M;
            boolean revisit=gap>=MIN_GAP_NS && travel-lastPassTravel>=MIN_TRAVEL_M;
            if(!newAngle && !moved && !revisit) return;
            passes++;stableRun=0;
            lastPassNs = ns;
            lastPassTravel = travel;
            System.arraycopy(camera, 0, passCamera, 0, 3);
        }
    }
    static final class Summary {
        final int patches, green, needingWork;
        Summary(int patches, int green) {
            this.patches = patches;
            this.green = green;
            this.needingWork = patches - green;
        }
        int percentage() {
            return patches == 0 ? 0: Math.round(green * 100f / patches);
        }
        boolean enough() {
            return patches >= 8 && green >= Math.ceil(patches * .80);
        }
    }
    private final HashMap<Long, ArrayList<Patch>> cells = new HashMap<> ();
    private int size;
    void clear() {
        cells.clear();
        size = 0;
    }
    void invalidate(float[] p,float[] n){
        int x=cell(p[0]),y=cell(p[1]),z=cell(p[2]);
        for(int dx=-1;dx<=1;dx++)for(int dy=-1;dy<=1;dy++)for(int dz=-1;dz<=1;dz++){
            long k=key(x+dx,y+dy,z+dz);ArrayList<Patch> list=cells.get(k);if(list==null)continue;
            int before=list.size();
            list.removeIf(a->Math.abs(ScanMap.dot(a.n,n))>.75f&&ScanMap.distance(a.p,p)<.014f);
            size-=before-list.size();if(list.isEmpty())cells.remove(k);
        }
    }
    private static int cell(float x) {
        return (int) Math.floor(x / CELL);
    }
    private static long key(int x, int y, int z) {
        return ((x & 0x1fffffL) << 42) |((y & 0x1fffffL) << 21) |(z & 0x1fffffL);
    }
    private Patch find(float[] p, float[] n) {
        int x = cell(p[0]), y = cell(p[1]), z = cell(p[2]);
        Patch best = null, established=null;
        float bestDistance = MAX_ASSOCIATION_M * MAX_ASSOCIATION_M, establishedScore=Float.POSITIVE_INFINITY;
        for (int dx = - 2; dx <= 2; dx++) for (int dy = - 2; dy <= 2; dy++) for (int dz = - 2; dz <= 2; dz++) {
            ArrayList<Patch> list = cells.get(key(x + dx, y + dy, z + dz));
            if (list == null) continue;
            for (Patch a: list) {
                if (ScanMap.dot(a.n, n) < .72f) continue;
                float[] d = ScanMap.sub(p, a.p);
                float h=ScanMap.dot(d,a.n);
                if (Math.abs(h) > MAX_PLANE_ERROR_M) continue;
                float len = ScanMap.dot(d, d);
                float tangent=Math.max(0,len-h*h);
                if(a.passes>=REQUIRED_PASSES && tangent<=.028f*.028f && Math.abs(h)<=.012f) {
                    float score=tangent+4*h*h;
                    if(score<establishedScore) {established=a;establishedScore=score;}
                }
                if (len < bestDistance) {
                    bestDistance = len;
                    best = a;
                }
            }
        }
        return established!=null?established:best;
    }
    /** обновляем покрытие только для измерений, которые прошли проверку и слияние. */
    void record(float[] p, float[] n, float[] camera, long ns, float travel, float residual) {
        if (!Float.isFinite(p[0] + p[1] + p[2] + n[0] + n[1] + n[2]) || !Float.isFinite(residual) || Math.abs(residual)>MAX_PLANE_ERROR_M) return;
        // Update all overlapping patches, rather than letting an already green patch starve its neighbours.
        int x=cell(p[0]),y=cell(p[1]),z=cell(p[2]);
        boolean matched=false;
        for(int dx=-2;dx<=2;dx++) for(int dy=-2;dy<=2;dy++) for(int dz=-2;dz<=2;dz++) {
            ArrayList<Patch> list=cells.get(key(x+dx,y+dy,z+dz));
            if(list==null) continue;
            for(Patch a:list) {
                if(ScanMap.dot(a.n,n)<.72f) continue;
                float[] d=ScanMap.sub(p,a.p);float h=ScanMap.dot(d,a.n);
                if(Math.abs(h)>.014f || ScanMap.dot(d,d)-h*h>.032f*.032f) continue;
                a.observe(camera,ns,travel,residual);matched=true;
            }
        }
        if (!matched) {
            Patch patch;
            if (size >= MAX_PATCHES) return;
            patch = new Patch(p,n,camera,ns,travel);
            patch.observe(camera,ns,travel,residual);
            cells.computeIfAbsent(key(cell(p[0]), cell(p[1]), cell(p[2])), k -> new ArrayList<> ()).add(patch);
            size++;
        }

    }
    float confidence(float[] p, float[] n) {
        Patch a = find(p, n);
        return a == null ? 0: a.confidence();
    }
    Summary summary() {
        int green = 0;
        for (ArrayList<Patch> list: cells.values()) for (Patch p: list) if (p.confidence() >= .95f) green++;
        return new Summary(size, green);
    }
}
