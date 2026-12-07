package com.vavin.vl53live;

import java.util.*;
import java.io.*;
/** объединение surfel с пространственным поиском, поправкой плоскостей и проверкой повторных наблюдений. */

// склеиваем повторные измерения в одну поверхность, а не в многослойный бутерброд из столешниц.
final class ScanMap {
    static final float VOXEL = .005f, CELL = .025f;
    static final int CONFIRM = 3;
    static final long CONFIRM_NS = 120_000_000L;
    static final int LIMIT = 60000;
    // элемент поверхности хранит положение, нормаль и историю подтверждений.
    static final class Point {
        final float[] p, n;
        float weight;
        int hits, last;
        final long firstNs;
        boolean confirmed, tentative, guardedNovel, novelDiverse;
        float[] novelCamera;
        float[] confirmedOrigin;
        PlaneMap.Plane plane;
        long planeKey;
        float coverageFloor;
        private int projectedRevision=-1;
        private float[] projected;
        float[] position() {
            if(plane==null) return p;
            if(projected==null||projectedRevision!=plane.revision) {projected=plane.project(p);projectedRevision=plane.revision;}
            return projected;
        }
        float[] normal() {return plane==null?n:plane.normal();}
        Point(float[] p, float[] n, int frame, long ns) {
            this.p = p.clone();
            this.n = n.clone();
            weight = 1;
            hits = 1;
            last = frame;
            firstNs = ns;
        }
        // поправку вносим вдоль нормали: иначе повторные проходы начнут таскать поверхность по столу.
        void merge(float[] a, float[] b, int frame, long ns, float w, boolean fastReliable) {
            // поправляем точку вдоль нормали: повторный проход не должен перетаскивать всю поверхность.
            if (last == frame) return;
            // один ключевой кадр считается одним независимым наблюдением.
            if(plane==null) {
            float r = dot(sub(a, p), n);
            w *= Math.min(1, .010f / Math.max(.0001f, Math.abs(r)));
            float alpha=w/(Math.min(weight,confirmed?9f:5f)+w);
            r = clamp(r, -.018f,.018f);
            float normalAlpha=confirmed ? alpha*.30f : alpha;
            for (int j = 0; j < 3; j++) {
                p[j] += n[j] * r * alpha;
                n[j] = n[j] * (1 - normalAlpha) + b[j] * normalAlpha;
            }
            normalize(n);
            if(confirmedOrigin!=null) {
                float[] d=sub(p,confirmedOrigin);float length=norm(d);
                if(length>.012f) for(int j=0;j<3;j++) p[j]=confirmedOrigin[j]+d[j]*.012f/length;
            }
            }
            weight = Math.min(16, weight + w);
            if (last != frame) {
                hits++;
                last = frame;
                if (guardedNovel ? hits>=6 && ns-firstNs>=600_000_000L && novelDiverse :
                    ((hits >= (tentative ? 5 : CONFIRM) && ns - firstNs >= CONFIRM_NS) || (!tentative && fastReliable && hits >= 3 && ns
                    - firstNs >= 125_000_000L))) {
                    if(!confirmed) confirmedOrigin=p.clone();
                    confirmed = true;
                }
            }
        }
    }
    static final class Sample {
        final long ns;
        final float[] t, q;
        Sample(long ns, float[] t, float[] q) {
            this.ns = ns;
            this.t = t.clone();
            this.q = q.clone();
        }
    }
    /** лёгкий статус без копирования тысяч точек и нормалей при каждом обновлении ui. */
    static final class Status {
        final int confirmed, frames, pending, merged, rejected, registered;
        final float travel, correction;
        final Sample latest;
        Status(int confirmed, int frames, int pending, int merged, int rejected, int registered, float travel, float correction,
            Sample latest) {
            this.confirmed = confirmed;
            this.frames = frames;
            this.pending = pending;
            this.merged = merged;
            this.rejected = rejected;
            this.registered = registered;
            this.travel = travel;
            this.correction = correction;
            this.latest = latest;
        }
    }
    static final class Snapshot {
        final float[] xyz, normals, path, bias, coverage;
        final int frames, pending, merged, rejected, registered, confirmed;
        final int planeEpoch;
        int edgeRevision;
        SurfaceAtlas.View[] surfaceAtlas;
        final PlaneMap.View[] planes;
        final float travel, correction;
        final Sample latest;
        Snapshot(float[] xyz, float[] normals, float[] path, float[] coverage, int frames, float travel, Sample latest,
            int pending, int merged, int rejected, int registered, float correction, float[] bias,int confirmed) {
            this(xyz,normals,path,coverage,frames,travel,latest,pending,merged,rejected,registered,correction,bias,confirmed,0,new PlaneMap.View[0]);
        }
        Snapshot(float[] xyz,float[] normals,float[] path,float[] coverage,int frames,float travel,Sample latest,
            int pending,int merged,int rejected,int registered,float correction,float[] bias,int confirmed,int planeEpoch,PlaneMap.View[] planes) {
            this.planeEpoch=planeEpoch;this.planes=planes;
            this.confirmed=confirmed;
            this.coverage = coverage;
            this.bias = bias.clone();
            this.xyz = xyz;
            this.normals = normals;
            this.path = path;
            this.frames = frames;
            this.travel = travel;
            this.latest = latest;
            this.pending = pending;
            this.merged = merged;
            this.rejected = rejected;
            this.registered = registered;
            this.correction = correction;
        }
    }
    private final HashMap<Long, ArrayList<Point>> grid = new HashMap<> ();
    private final CoverageMap coverage = new CoverageMap();
    private final PlaneMap planes=new PlaneMap();
    private SurfaceAtlas surfaceAtlas;
    synchronized void setSurfaceAtlas(boolean enabled){surfaceAtlas=enabled?new SurfaceAtlas():null;}
    private SensorExtrinsics extrinsics=SensorExtrinsics.IDENTITY;
    synchronized void setExtrinsics(SensorExtrinsics value) {extrinsics=value;}
    private final ArrayList<Sample> poses = new ArrayList<> ();
    private Sample latest, lastPath, lastKey;
    private DepthFrame lastDepth;
    private long lastEdgeNs;
    private int edgeRevision;
    private int frames, serial, total, confirmedCount, merged, rejected, registered;
    private float travel, correction;
    private float[] bias = new float[3];
    synchronized void clear() {
        grid.clear();
        coverage.clear();
        planes.clear();
        if(surfaceAtlas!=null)surfaceAtlas.clear();
        poses.clear();
        latest = lastPath = lastKey = null;
        lastDepth = null;lastEdgeNs=0;edgeRevision=0;
        frames = serial = total = confirmedCount = merged = rejected = registered = 0;
        travel = correction = 0;
        conflicts = 0;
        lastAlignment = 0;
        lastConflictNs = 0;
        overlap = 0;
        overlapBad = 0;
        bias = new float[3];
    }
    static long key(float x, float y, float z) {
        return packed((int) Math.floor(x / VOXEL),(int) Math.floor(y / VOXEL),(int) Math.floor(z / VOXEL));
    }
    private static long packed(int a, int b, int c) {
        return ((a & 0x1fffffL) << 42) |((b & 0x1fffffL) << 21) |(c & 0x1fffffL);
    }
    private static int cell(float x) {
        return (int) Math.floor(x / CELL);
    }
    private static long bucket(float[] p) {
        return packed(cell(p[0]), cell(p[1]), cell(p[2]));
    }
    static float[] ray(int x,int y,int mm,float fov) {
        return ZoneGeometry.point(x,y,mm,fov);
    }
    static float[] transform(float[] p, float[] t, float[] q) {
        float x = q[0], y = q[1], z = q[2], w = q[3];
        float a = 2 * (y * p[2] - z * p[1]), b = 2 * (z * p[0] - x * p[2]), c = 2 * (x * p[1] - y * p[0]);
        return new float[] {
            p[0] + w * a + y * c - z * b + t[0], p[1] + w * b + z * a - x * c + t[1], p[2] + w * c + x * b - y * a + t[2]
        };
    }
    static float distance(float[] a, float[] b) {
        return norm(sub(a, b));
    }
    static float[] sub(float[] a, float[] b) {
        return new float[] {
            a[0] - b[0], a[1] - b[1], a[2] - b[2]
        };
    }
    static float[] sum(float[] a, float[] b) {
        return new float[] {
            a[0] + b[0], a[1] + b[1], a[2] + b[2]
        };
    }
    static float dot(float[] a, float[] b) {
        return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    }
    static float norm(float[] a) {
        return (float) Math.sqrt(dot(a, a));
    }
    static float[] cross(float[] a, float[] b) {
        return new float[] {
            a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]
        };
    }
    static boolean normalize(float[] a) {
        float d = norm(a);
        if (d < 1e-7 || !Float.isFinite(d)) return false;
        for (int j = 0; j < 3; j++) a[j] /= d;
        return true;
    }
    static float clamp(float x, float a, float b) {
        return Math.max(a, Math.min(b, x));
    }
    synchronized void pose(long ns, float[] t, float[] q) {
        float[] corrected = sum(t, bias);
        latest = new Sample(ns, corrected, q);
        if (lastPath == null || distance(lastPath.t, corrected) >= .02f) {
            if (lastPath != null) travel += distance(lastPath.t, corrected);
            lastPath = latest;
            if (poses.size() < 30000) poses.add(latest);
        }
    }
    private static float[] normal(float[][] local, int x, int y) {
        float[] p = local[y * 8 + x], nx = null, ny = null;
        float threshold = Math.max(.035f, norm(p) * .18f);
        if (x < 7 && local[y * 8 + x + 1] != null && distance(local[y * 8 + x + 1], p) < threshold) nx = sub(local[y * 8
            + x + 1], p);
        else if (x > 0 && local[y * 8 + x - 1] != null && distance(local[y * 8 + x - 1], p) < threshold) nx = sub(p,
            local[y * 8 + x - 1]);
        if (y < 7 && local[(y + 1) * 8 + x] != null && distance(local[(y + 1) * 8 + x], p) < threshold) ny = sub(local[(y + 1)
            * 8 + x], p);
        else if (y > 0 && local[(y - 1) * 8 + x] != null && distance(local[(y - 1) * 8 + x], p) < threshold) ny = sub(p,
            local[(y - 1) * 8 + x]);
        if (nx == null || ny == null) return null;
        float[] n = cross(nx, ny);
        if (!normalize(n)) return null;
        if (dot(n, p) > 0) for (int j = 0; j < 3; j++) n[j] = - n[j];
        return n;
    }
    private Point find(float[] p, float[] n, float tangent, float plane, boolean confirmedOnly) {
        return find(p,n,tangent,plane,confirmedOnly,false);
    }
    private Point find(float[] p,float[] n,float tangent,float plane,boolean confirmedOnly,boolean pendingOnly) {
        return find(p,n,tangent,plane,confirmedOnly,pendingOnly,false);
    }
    private Point find(float[] p,float[] n,float tangent,float plane,boolean confirmedOnly,boolean pendingOnly,boolean excludePlanar) {
        Point best = null;
        float score = Float.MAX_VALUE;
        int x = cell(p[0]), y = cell(p[1]), z = cell(p[2]);
        int reach=(int)Math.ceil((Math.hypot(tangent,plane)+(planes.epoch()>0&&!excludePlanar?.012:0))/CELL);
        for (int i = - reach; i <= reach; i++) for (int j = - reach; j <= reach; j++) for (int k = - reach; k <= reach; k++) {
            ArrayList<Point> points = grid.get(packed(x + i, y + j, z + k));
            if (points == null) continue;
            for (Point a: points) {
                if ((confirmedOnly&&!a.confirmed)||(pendingOnly&&a.confirmed)||(excludePlanar&&a.plane!=null)) continue;
                float[] normal=a.normal();
                if(dot(normal,n)<(confirmedOnly?.70f:.78f)) continue;
                float[] d=sub(p,a.position());
                float h=dot(d,normal),l=Math.max(0,dot(d,d)-h*h);
                if (Math.abs(h) > plane || l > tangent * tangent) continue;
                float s = l + h * h * 2.0f;
                if (s < score) {
                    score = s;
                    best = a;
                }
            }
        }
        return best;
    }
    // Classify a return behind a supported camera-facing surface.
    // The sign matters: a closer return can be a real object on top of that surface.
    private boolean behindCoveredSurface(float[] p,float[] n,float[] camera,float minDepth) {
        Point front=find(p,n,.028f,.055f,true);
        if(front==null) return false;
        float[] fp=front.position(),fn=front.normal();
        if(dot(sub(p,fp),fn)>=-minDepth) return false;
        float[] view=sub(camera,fp);
        if(dot(view,fn)<.40f*norm(view)) return false;
        if(coverage.confidence(fp,fn)<.50f) return false;
        int x=cell(front.p[0]),y=cell(front.p[1]),z=cell(front.p[2]),support=0;
        for(int dx=-1;dx<=1;dx++) for(int dy=-1;dy<=1;dy++) for(int dz=-1;dz<=1;dz++) {
            ArrayList<Point> list=grid.get(packed(x+dx,y+dy,z+dz));
            if(list==null) continue;
            for(Point a:list) {
                if(!a.confirmed||dot(a.normal(),fn)<.88f) continue;
                float[] d=sub(a.position(),fp);
                if(dot(d,d)>.030f*.030f||Math.abs(dot(d,fn))>.008f) continue;
                if(++support>=3) return true;
            }
        }
        return false;
    }
    private Point establishedSurface(float[] p,float[] n,float plane) {
        Point anchor=find(p,n,.012f,plane,true);
        if(anchor==null) return null;
        int x=cell(anchor.p[0]),y=cell(anchor.p[1]),z=cell(anchor.p[2]);
        int support=0;float sum=0,weights=0;
        float[] offset=sub(p,anchor.p);
        float height=dot(offset,anchor.n);
        float[] tangent=sub(offset,SeamJoin.scale(anchor.n,height));
        float lateral=norm(tangent), forward=0;
        for(int dx=-2;dx<=2;dx++) for(int dy=-2;dy<=2;dy++) for(int dz=-2;dz<=2;dz++) {
            ArrayList<Point> list=grid.get(packed(x+dx,y+dy,z+dz));
            if(list==null) continue;
            for(Point a:list) {
                if(!a.confirmed || dot(a.n,anchor.n)<.85f) continue;
                float[] d=sub(a.p,anchor.p);
                float h=dot(d,anchor.n);
                if(dot(d,d)>.045f*.045f || Math.abs(h)>.009f) continue;
                float w=1/(.0002f+dot(d,d));sum+=h*w;weights+=w;support++;
                if(lateral>.001f) forward=Math.max(forward,dot(d,tangent)/lateral);
            }
        }
        if(support<3 || weights<=0 || (lateral>.025f && forward<lateral-.008f)) return null;
        float residual=dot(sub(p,anchor.p),anchor.n)-sum/weights;
        return Math.abs(residual)<=plane ? anchor : null;
    }
    // The green surface is a geometric prior, not merely a display color.
    // Association here deliberately ignores the noisy new normal.
    private Point stableAnchor(float[] p,float[] camera) {
        if(confirmedCount<6)return null;
        Point best=null;float score=Float.POSITIVE_INFINITY;
        int x=cell(p[0]),y=cell(p[1]),z=cell(p[2]);
        for(int dx=-3;dx<=3;dx++)for(int dy=-3;dy<=3;dy++)for(int dz=-3;dz<=3;dz++){
            ArrayList<Point> list=grid.get(packed(x+dx,y+dy,z+dz));
            if(list==null)continue;
            for(Point a:list){
                if(!a.confirmed||a.coverageFloor<.95f)continue;
                float[] ap=a.position(),n=a.normal(),d=sub(p,ap),view=sub(camera,ap);
                if(dot(n,view)<.30f*norm(view))continue;
                float h=dot(d,n),l=Math.max(0,dot(d,d)-h*h);
                if(Math.abs(h)>.060f||l>.026f*.026f)continue;
                float s=l+.40f*h*h;if(s<score){score=s;best=a;}
            }
        }
        return best;
    }
    private boolean stableSupport(Point anchor,float[] p) {
        float[] ap=anchor.position(),n=anchor.normal();
        int x=cell(ap[0]),y=cell(ap[1]),z=cell(ap[2]),count=0;
        float[] d=sub(p,ap);float height=dot(d,n);
        float[] tangent=sub(d,SeamJoin.scale(n,height));float length=norm(tangent),forward=0;
        for(int dx=-2;dx<=2;dx++)for(int dy=-2;dy<=2;dy++)for(int dz=-2;dz<=2;dz++){
            ArrayList<Point> list=grid.get(packed(x+dx,y+dy,z+dz));if(list==null)continue;
            for(Point a:list){
                if(!a.confirmed||a.coverageFloor<.95f||dot(n,a.normal())<.78f)continue;
                float[] v=sub(a.position(),ap);
                if(dot(v,v)>.040f*.040f||Math.abs(dot(v,n))>.012f)continue;
                count++;
                if(length>.001f)forward=Math.max(forward,dot(v,tangent)/length);
            }
        }
        return count>=3&&(length<=.012f||forward>=length-.012f);
    }
    // A real object newly seen in front of a green surface needs coherent
    // adjacent zones and subsequently independent temporal confirmation.
    private static boolean foregroundCluster(int i,float[][] world,float[][] normals,boolean[] tentative,Point anchor){
        if(tentative[i])return false;
        float[] origin=anchor.position(),n=anchor.normal();
        float h=dot(sub(world[i],origin),n);
        if(h<.028f)return false;
        int x=i%8,y=i/8,support=0;
        for(int dy=-1;dy<=1;dy++)for(int dx=-1;dx<=1;dx++){
            if(x+dx<0||x+dx>7||y+dy<0||y+dy>7)continue;
            int k=(y+dy)*8+x+dx;
            if(world[k]==null||normals[k]==null||tentative[k])continue;
            if(dot(normals[k],normals[i])<.80f)continue;
            float q=dot(sub(world[k],origin),n);
            if(q>=.025f&&Math.abs(q-h)<.012f)support++;
        }
        return support>=4;
    }
    private boolean occupied(float[] p, float radius) {
        int x = cell(p[0]), y = cell(p[1]), z = cell(p[2]);
        float r2 = radius * radius;
        for (int i = - 1; i <= 1; i++) for (int j = - 1; j <= 1; j++) for (int k = - 1; k <= 1; k++) {
            ArrayList<Point> list = grid.get(packed(x + i, y + j, z + k));
            if (list == null) continue;
            for (Point a: list) {
                float dx = p[0] - a.p[0], dy = p[1] - a.p[1], dz = p[2] - a.p[2];
                if (dx * dx + dy * dy + dz * dz < r2) return true;
            }
        }
        return false;
    }
    private void insert(Point a) {
        grid.computeIfAbsent(bucket(a.p), k -> new ArrayList<> ()).add(a);
        total++;
    }
    private void move(Point a, long old) {
        long k = bucket(a.p);
        if (k == old) return;
        ArrayList<Point> list = grid.get(old);
        list.remove(a);
        if (list.isEmpty()) grid.remove(old);
        grid.computeIfAbsent(k, v -> new ArrayList<> ()).add(a);
    }
    private void expire() {
        Iterator<ArrayList<Point>> it = grid.values().iterator();
        while (it.hasNext()) {
            ArrayList<Point> list = it.next();
            int n = list.size();
            list.removeIf(p->{if(!p.confirmed&&serial-p.last>60) {planes.detach(p);return true;}return false;});
            total -= n - list.size();
            if (list.isEmpty()) it.remove();
        }
    }
    // Adopt existing surfels once a persistent plane is confirmed; compact duplicates in the same UV cell.
    private void adoptPlanes() {
        ArrayList<Point> all=new ArrayList<>();
        for(ArrayList<Point> list:grid.values()) all.addAll(list);
        all.sort((a,b)->a.confirmed!=b.confirmed?(a.confirmed?-1:1):Integer.compare(b.hits,a.hits));
        for(Point point:all) {
            if(point.plane!=null||point.tentative) continue;
            PlaneMap.Plane plane=planes.find(point.p,point.n,.012f);
            if(plane==null) continue;
            long key=plane.sampleKey(point.p);
            Point old=plane.cells.get(key);
            if(point.confirmed) point.coverageFloor=Math.max(point.coverageFloor,coverage.confidence(point.p,point.n));
            if(old==null) {point.plane=plane;point.planeKey=key;plane.cells.put(key,point);continue;}
            if(point.confirmed&&!old.confirmed) {
                // Prefer confirmed physical evidence if the existing cell was provisional.
                point.coverageFloor=Math.max(point.coverageFloor,old.coverageFloor);
                removePoint(old);point.plane=plane;point.planeKey=key;plane.cells.put(key,point);
            } else {
                old.hits=Math.max(old.hits,point.hits);old.weight=Math.max(old.weight,point.weight);
                old.coverageFloor=Math.max(old.coverageFloor,point.coverageFloor);
                removePoint(point);
            }
        }
    }
    private Point adoptCell(PlaneMap.Plane plane,long key,float[] position) {
        int x=cell(position[0]),y=cell(position[1]),z=cell(position[2]);
        ArrayList<Point> compatible=new ArrayList<>();
        Point best=null;
        for(int dx=-1;dx<=1;dx++) for(int dy=-1;dy<=1;dy++) for(int dz=-1;dz<=1;dz++) {
            ArrayList<Point> list=grid.get(packed(x+dx,y+dy,z+dz));
            if(list==null) continue;
            for(Point p:list) {
                if(p.plane!=null||p.tentative||plane.sampleKey(p.p)!=key||!plane.compatible(p.p,p.n,.012f)) continue;
                compatible.add(p);
                if(best==null||(p.confirmed&&!best.confirmed)||(p.confirmed==best.confirmed&&p.hits>best.hits)) best=p;
            }
        }
        if(best==null) return null;
        for(Point p:compatible) {
            if(p.confirmed) best.coverageFloor=Math.max(best.coverageFloor,coverage.confidence(p.p,p.n));
            best.coverageFloor=Math.max(best.coverageFloor,p.coverageFloor);
            if(p!=best) removePoint(p);
        }
        best.plane=plane;best.planeKey=key;plane.cells.put(key,best);
        return best;
    }
    private void removePoint(Point p) {
        long k=bucket(p.p);ArrayList<Point> list=grid.get(k);
        if(list==null||!list.remove(p)) return;
        if(list.isEmpty()) grid.remove(k);
        planes.detach(p);total--;if(p.confirmed) confirmedCount--;
    }
    /** отклоняем кадр при явном конфликте перекрывающихся измерений; отсутствие перекрытия не ошибка. */
    private boolean consistent(float[][] world, float[][] normals, int valid, int centerMm) {
        overlap = overlapBad = 0;
        if (total < 12) return true;
        float threshold = clamp(centerMm * .00005f + .008f, .022f, .040f);
        float[] residuals = new float[64];
        int count = 0, bad = 0;
        for (int i = 0; i < 64; i++) {
            if (world[i] == null || normals[i] == null) continue;
            Point p = find(world[i], normals[i], .025f, .060f, true);
            if (p == null) continue;
            float r=Math.abs(dot(sub(world[i],p.position()),p.normal()));
            residuals[count++] = r;
            if (r > threshold) bad++;
        }
        overlap = count;
        overlapBad = bad;
        if (count > 0) {
            Arrays.sort(residuals, 0, count);
            correction = residuals[count / 2];
        }
        // небольшое пересечение или край предмета не должны браковать целый кадр.
        if (count <Math.max(16,(valid + 1) / 2)) return true;
        registered++;
        return !(correction > threshold && bad >= Math.ceil(count * .75));
    }
    /** локальное согласование point-to-plane только для нового наблюдения.
         * якорь и карту не перемещаем, неопределённые касательные направления не трогаем. */
    private float[] alignObservation(float[][] world, float[][] normals, int valid) {
        double[][] a = new double[3][4];
        float[] residual = new float[64];
        float[][] ns = new float[64][];
        int count = 0;
        for (int i = 0; i < 64; i++) {
            if (world[i] == null || normals[i] == null) continue;
            Point old = find(world[i], normals[i], .032f, .032f, true);
            if (old == null) continue;
            float[] on=old.normal();
            float r=dot(sub(world[i],old.position()),on);
            if (Math.abs(r) > .028f) continue;
            float w = Math.min(1, .012f / Math.max(.0001f, Math.abs(r)));
            residual[count] = r;
            ns[count++] = on;
            for (int j = 0; j < 3; j++) {
                for (int k = 0; k < 3; k++) a[j][k] += w * on[j] * on[k];
                a[j][3] -= w * on[j] * r;
            }
        }
        if (count <Math.max(10,(int) Math.ceil(valid * .40))) return new float[3];
        for (int j = 0; j < 3; j++) a[j][j] += count * .08;
        // небольшая поправка относительно позы vio, а не попытка переписать траекторию.
        for (int j = 0; j < 3; j++) {
            int k = j;
            for (int z = j + 1; z < 3; z++) if (Math.abs(a[z][j]) > Math.abs(a[k][j])) k = z;
            double[] row = a[j];
            a[j] = a[k];
            a[k] = row;
            if (Math.abs(a[j][j]) < 1e-10) return new float[3];
            double d = a[j][j];
            for (k = j; k < 4; k++) a[j][k] /= d;
            for (k = 0; k < 3; k++) if (k != j) {
                d = a[k][j];
                for (int z = j; z < 4; z++) a[k][z] -= d * a[j][z];
            }
        }
        float[] delta = {
            (float) a[0][3],(float) a[1][3],(float) a[2][3]
        };
        float len = norm(delta);
        if (!Float.isFinite(len) || len < .001f || len > .030f) return new float[3];
        if (len > .018f) for (int j = 0; j < 3; j++) delta[j] *= .018f / len;
        float before = 0, after = 0;
        for (int i = 0; i < count; i++) {
            before += Math.abs(residual[i]);
            after += Math.abs(residual[i] + dot(delta, ns[i]));
        }
        if (after > before * .85f) return new float[3];
        return delta;
    }
    private volatile int conflicts, overlap, overlapBad;
    private volatile float lastAlignment;
    float alignmentMm() {
        return lastAlignment * 1000;
    }
    private long lastConflictNs;
    boolean trackingConflict() {
        return conflicts >= 4;
    }
    int conflictCount() {
        return conflicts;
    }
    int overlapCount() {
        return overlap;
    }
    int overlapBadCount() {
        return overlapBad;
    }
    synchronized int add(DepthFrame f, float[] t, float[] q, int near, int far, float fov, boolean filterFlags) {
        return add(f, t, q, near, far, fov, filterFlags, true);
    }
    synchronized int add(DepthFrame f, float[] t, float[] q, int near, int far, float fov, boolean filterFlags, boolean fastScan) {
        if (lastKey != null) {
            long dt = f.timeNs - lastKey.ns;
            if (dt < 15_000_000L || (f.sameValues(lastDepth) && distance(t,lastKey.t)<.006f && PoseGate.angle(q,lastKey.q)<1.5f)) return 0;
        }
        if(surfaceAtlas!=null){
            lastKey=new Sample(f.timeNs,t,q);lastDepth=f;
            int accepted=surfaceAtlas.add(f,t,q,near,far,fov,extrinsics);
            if(accepted>0)frames++;
            rejected+=64-accepted;merged+=accepted;
            return accepted;
        }
        DepthQuality.Result quality = DepthQuality.inspect(f, near, far, fov);
        float[][] world = new float[64][], normals = new float[64][];
        int valid = quality.valid;
        float[] camera=extrinsics.origin(t,q);
        rejected += quality.raw - valid;
        for (int i = 0; i < 64; i++) {
            if (quality.points[i] == null) continue;
            world[i]=transform(extrinsics.point(quality.points[i]),t,q);
            normals[i]=transform(extrinsics.direction(quality.normals[i]),new float[3],q);
            normalize(normals[i]);
        }
        if (valid < 6) return 0;
        // при движении матрицы 8x8 повторов в одной физической точке меньше.
        // учитываем движение вдоль поверхности, чтобы связать три независимых
        // наблюдения без необходимости держать телефон над одной точкой.
        float motionSpeed = 0;
        if (fastScan && lastKey != null) {
            float dt = (f.timeNs - lastKey.ns) * 1e-9f;
            if (dt > .001f && dt < .5f) {
                float linear = distance(t, lastKey.t) / dt;
                float angular = (float) Math.toRadians(PoseGate.angle(q, lastKey.q)) / dt;
                motionSpeed = Math.min(.18f, linear + angular * Math.max(.2f, quality.center * .001f));
            }
        }
        // на неподвижной сцене сохраняем радиус объединения 8 мм.
        float tangentRadius=clamp(.0045f+motionSpeed*.065f,.0045f,.012f);
        boolean fastReliable = fastScan && motionSpeed >= .070f && valid >= 24;
        serial++;
        lastKey = new Sample(f.timeNs, t, q);
        lastDepth = f;
        correction = 0;
        lastAlignment = 0;
        // Register the new observations against the existing surface before testing conflicts.
        float[] localAlignment = alignObservation(world,normals,valid);
        float alignmentLength=norm(localAlignment);
        if(alignmentLength>0) for(int i=0;i<64;i++) if(world[i]!=null) world[i]=sum(world[i],localAlignment);
        if (!consistent(world, normals, valid, quality.center)) {
            rejected += valid;
            conflicts = (lastConflictNs > 0 && f.timeNs - lastConflictNs <= 350_000_000L) ? conflicts + 1: 1;
            lastConflictNs = f.timeNs;
            return 0;
        }
        conflicts = 0;
        lastConflictNs = 0;
        lastAlignment=alignmentLength;
        if(alignmentLength>0) camera=sum(camera,localAlignment);
        // Sample only coherent depth steps at <=3 Hz; never carve surfels.
        if(planes.epoch()>0&&f.timeNs-lastEdgeNs>=EdgeRefinement.INTERVAL){
            lastEdgeNs=f.timeNs;
            float[][] raw=new float[64][];boolean[] good=new boolean[64];
            for(int i=0;i<64;i++)if(f.mm[i]>=near&&f.mm[i]<=Math.max(far,1800)){
                raw[i]=transform(extrinsics.point(ray(i%8,i/8,f.mm[i],fov)),t,q);
                if(alignmentLength>0)raw[i]=sum(raw[i],localAlignment);
                good[i]=quality.points[i]!=null&&!quality.tentative[i];
            }
            if(EdgeRefinement.observe(planes,raw,normals,good,f.mm,camera,f.timeNs)){edgeRevision++;frames++;}
        }
        // Protect established surfaces before plane detection, so a noisy
        // repeated observation cannot create a competing fitted plane.
        Point[] reuse=new Point[64];boolean[] novel=new boolean[64],planeTentative=quality.tentative.clone();
        float[][] measured=world.clone();
        for(int i=0;i<64;i++){
            if(measured[i]==null)continue;
            Point anchor=stableAnchor(measured[i],camera);
            if(anchor==null)continue;
            float h=dot(sub(measured[i],anchor.position()),anchor.normal());
            float agreement=dot(normals[i],anchor.normal());
            if(Math.abs(h)<=.012f && (agreement>=.65f||Math.abs(h)<=.007f)){
                float[] d=sub(measured[i],anchor.position());
                float lateral=Math.max(0,dot(d,d)-h*h);
                // A compatible measurement in a new small cell adds measured detail.
                // Keep noisy normals confined to the already confirmed anchor.
                if(lateral<=.006f*.006f||agreement<.82f||quality.tentative[i])reuse[i]=anchor;
                if(agreement<.82f||quality.tentative[i])planeTentative[i]=true;
                continue;
            }
            if(!stableSupport(anchor,measured[i]))continue;
            if(foregroundCluster(i,measured,normals,quality.tentative,anchor)){
                novel[i]=true;planeTentative[i]=true;
            }else{
                world[i]=null;rejected++;
            }
        }
        int epoch=planes.epoch();
        PlaneMap.Plane[] assigned=planes.observe(world,normals,planeTentative,serial);
        if(planes.epoch()!=epoch) adoptPlanes();
        int accepted = 0;
        for (int i = 0; i < 64; i++) {
            if (world[i] == null) continue;
            float[] p = world[i], n = normals[i];
            Point protectedPoint=reuse[i];
            if(protectedPoint!=null){
                // Plane adoption can replace the selected surfel within this frame.
                if(protectedPoint.plane!=null)protectedPoint=protectedPoint.plane.sample(p);
                else {
                    ArrayList<Point> bucketPoints=grid.get(bucket(protectedPoint.p));
                    if(bucketPoints==null||!bucketPoints.contains(protectedPoint))protectedPoint=stableAnchor(p,camera);
                }
                if(protectedPoint!=null&&protectedPoint.confirmed){
                    if(protectedPoint.last!=serial){
                        float residual=Math.abs(dot(sub(p,protectedPoint.position()),protectedPoint.normal()));
                        long bucketBefore=bucket(protectedPoint.p);
                        float agreement=dot(n,protectedPoint.normal());
                        if(agreement>=.82f&&!quality.tentative[i]){
                            protectedPoint.merge(p,n,serial,f.timeNs,.65f,false);
                            move(protectedPoint,bucketBefore);
                            coverage.record(protectedPoint.position(),protectedPoint.normal(),camera,f.timeNs,travel,residual);
                            protectedPoint.coverageFloor=Math.max(protectedPoint.coverageFloor,coverage.confidence(protectedPoint.position(),protectedPoint.normal()));
                        }
                        merged++;accepted++;
                    }
                    continue;
                }
            }
            PlaneMap.Plane plane=assigned[i];
            if(plane!=null) {
                long key=plane.sampleKey(p);
                Point old=plane.sample(p);
                if(old==null) old=adoptCell(plane,key,p);
                float residual=Math.abs(plane.residual(p));
                if(old==null && total<LIMIT) {
                    old=new Point(plane.project(p),plane.normal(),serial,f.timeNs);
                    old.plane=plane;old.planeKey=key;
                    plane.cells.put(key,old);plane.cover(p);insert(old);accepted++;
                } else if(old!=null && old.last!=serial) {
                    boolean confirmed=old.confirmed;
                    old.merge(p,n,serial,f.timeNs,1,fastReliable);
                    if(!confirmed&&old.confirmed) confirmedCount++;
                    if(old.confirmed) {
                        coverage.record(old.position(),old.normal(),camera,f.timeNs,travel,residual);
                        old.coverageFloor=Math.max(old.coverageFloor,coverage.confidence(old.position(),old.normal()));
                    }
                    merged++;accepted++;
                }
                continue;
            }
            if(planes.overlapsConfirmed(p)) {rejected++;continue;}
            float planeTol = clamp(.016f + Math.max(0,f.mm[i]*.001f-.2f)*.020f,.016f,.026f);
            // Merge with an established surface first. Keep the perpendicular gate tighter
            // than the lateral sampling radius so a second depth layer is not averaged in.
            Point old=novel[i]?find(p,n,tangentRadius,.010f,true,false,true):find(p,n,tangentRadius,planeTol,true,false,true);
            if(old==null&&!novel[i]) {old=establishedSurface(p,n,planeTol);if(old!=null&&old.plane!=null) old=null;}
            if(old==null) {
                // Check occlusion before promoting a provisional rear layer.
                if(behindCoveredSurface(p,n,camera,planeTol)) {rejected++;continue;}
                old=find(p,n,tangentRadius,novel[i]?.010f:Math.min(planeTol,.018f),false,true,true);
            }
            // каждая зона tof участвует в физическом кадре только один раз;
            // расширенный поиск не должен склеивать соседние зоны в один surfel.
            if(old!=null && old.last==serial) continue;
            if (old != null) {
                float residual = Math.abs(dot(sub(p, old.p), old.n));
                long previousBucket = bucket(old.p);
                float w = clamp(.3f / (f.mm[i] * .001f), .4f, 1.5f);
                boolean alreadyConfirmed = old.confirmed;
                if(!quality.tentative[i]&&!old.guardedNovel) old.tentative=false;
                if(old.guardedNovel&&old.novelCamera!=null&&distance(camera,old.novelCamera)>=.025f)old.novelDiverse=true;
                old.merge(p,n,serial,f.timeNs,w,fastReliable && !quality.tentative[i]);
                if (!alreadyConfirmed && old.confirmed) confirmedCount++;
                move(old, previousBucket);
                if(old.confirmed&&!quality.tentative[i]) {
                    coverage.record(old.p,old.n,camera,f.timeNs,travel,residual);
                    old.coverageFloor=Math.max(old.coverageFloor,coverage.confidence(old.p,old.n));
                }
                merged++;
                accepted++;
            }
            else if (behindCoveredSurface(p,n,camera,planeTol)) {
                rejected++;
            }
            // повторное измерение противоречит уже подтверждённой поверхности.
            else if (occupied(p, .0035f)) {
                rejected++;
            }
            else if (total <LIMIT) {
                Point candidate=new Point(p,n,serial,f.timeNs);
                candidate.tentative=quality.tentative[i]||novel[i];
                candidate.guardedNovel=novel[i];if(novel[i])candidate.novelCamera=camera.clone();
                insert(candidate);
                accepted++;
            }
        }
        if (serial % 4 == 0) expire();
        if (accepted > 0) frames++;
        return accepted;
    }
    synchronized float[] correctionVector() {
        return bias.clone();
    }
    synchronized int size() {
        return surfaceAtlas!=null?surfaceAtlas.confirmed():confirmedCount;
    }
    synchronized Status status() {
        if(surfaceAtlas!=null)return new Status(surfaceAtlas.confirmed(),frames,surfaceAtlas.cells()-surfaceAtlas.confirmed(),merged,rejected,registered,travel,correction,latest);
        return new Status(confirmedCount, frames, total - confirmedCount, merged, rejected, registered, travel, correction, latest);
    }
    synchronized CoverageMap.Summary coverageSummary() {
        if(surfaceAtlas!=null)return new CoverageMap.Summary(surfaceAtlas.cells(),surfaceAtlas.green());
        return coverage.summary();
    }
    synchronized Snapshot snapshot() {
        return snapshot(false);
    }
    /** в предпросмотре есть черновые красные участки, в экспорте только подтверждённая геометрия. */
    synchronized Snapshot snapshot(boolean provisional) {
        if(surfaceAtlas!=null){
            float[] path=new float[poses.size()*3];int i=0;
            for(Sample sample:poses)for(float v:sample.t)path[i++]=v;
            Snapshot s=new Snapshot(new float[0],new float[0],path,new float[0],frames,travel,latest,
                surfaceAtlas.cells()-surfaceAtlas.confirmed(),merged,rejected,registered,correction,bias,surfaceAtlas.confirmed());
            s.surfaceAtlas=surfaceAtlas.snapshot(provisional);return s;
        }
        int n = provisional ? total: confirmedCount;
        float[] xyz = new float[n * 3], normal = new float[n * 3], grade = new float[n];
        float[] path = new float[poses.size() * 3];
        int i = 0;
        // Confirmed points occupy the first confirmedCount entries of every snapshot.
        for(int pass=0;pass<(provisional?2:1);pass++) for(ArrayList<Point> list:grid.values()) for(Point p:list) {
            if(p.confirmed!=(pass==0)) continue;
            if(!p.confirmed) {
                if(!provisional || p.tentative || (confirmedCount>0 && p.hits<2)) continue;
                Point stable=find(p.p,p.n,.028f,.022f,true);
                if(stable==null) stable=establishedSurface(p.p,p.n,.022f);
                if(stable!=null) continue;
                if(latest!=null && behindCoveredSurface(p.position(),p.normal(),extrinsics.origin(latest.t,latest.q),.012f)) continue;
            }
            if (i >= n) break;
            float[] position=p.position(),direction=p.normal();
            System.arraycopy(position,0,xyz,i*3,3);
            System.arraycopy(direction,0,normal,i*3,3);
            if(p.confirmed) p.coverageFloor=Math.max(p.coverageFloor,coverage.confidence(position,direction));
            grade[i]=p.confirmed?p.coverageFloor:0;
            i++;
        }
        if (i != n) {
            xyz = Arrays.copyOf(xyz, i * 3);
            normal = Arrays.copyOf(normal, i * 3);
            grade = Arrays.copyOf(grade, i);
        }
        int j = 0;
        for (Sample p: poses) for (float v: p.t) path[j++] = v;
        Snapshot snapshot=new Snapshot(xyz, normal, path, grade, frames, travel, latest, total - confirmedCount, merged, rejected, registered,
            correction,bias,confirmedCount,planes.epoch(),planes.snapshot());
        snapshot.edgeRevision=edgeRevision;return snapshot;
    }
    synchronized ArrayList<Sample> samples() {
        return new ArrayList<> (poses);
    }
    static void ply(Writer out, Snapshot s) throws IOException {
        out.write("ply\nformat ascii 1.0\ncomment confirmed surfels in meters\nelement vertex " + s.xyz.length / 3
            + "\nproperty float x\nproperty float y\nproperty float z\nproperty float nx\nproperty float ny\nproperty float nz\nend_header\n")
        ;
        for (int i = 0; i < s.xyz.length; i += 3) out.write(s.xyz[i] + " " + s.xyz[i + 1] + " " + s.xyz[i + 2] + " " + s.normals[i]
            + " " + s.normals[i + 1] + " " + s.normals[i + 2] + "\n");
    }
    static void csv(Writer out, List<Sample> samples) throws IOException {
        out.write("timestamp_ns,x_m,y_m,z_m,qx,qy,qz,qw\n");
        for (Sample s: samples) out.write(s.ns + "," + s.t[0] + "," + s.t[1] + "," + s.t[2] + "," + s.q[0] + "," + s.q[1] + ","
            + s.q[2] + "," + s.q[3] + "\n");
    }
}
