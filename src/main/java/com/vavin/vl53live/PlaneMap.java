package com.vavin.vl53live;

import java.util.*;

/** Persistent finite planes. Geometry is one shared equation and measured UV cells.
 * No per-frame vertex is appended inside a previously sampled cell.
 * A new plane needs three coherent frame fits; distinct relief is kept in ScanMap.
 */
final class PlaneMap {
    static final float STEP=.008f;
    private static final float FOOT=.05f, INLIER=.012f;
    private static final int MIN=8, MAX_PLANES=96;
    private final ArrayList<Plane> planes=new ArrayList<>();
    private int epoch;
    int epoch() { return epoch; }
    void clear() { planes.clear();epoch=0; }

    private static long key(int x,int y) { return ((long)x<<32)|(y&0xffffffffL); }
    private static int cell(float x,float step) { return (int)Math.floor(x/step); }
    private static float[] scale(float[] a,float s) { return new float[]{a[0]*s,a[1]*s,a[2]*s}; }
    private static float[] unit(float[] a) { ScanMap.normalize(a);return a; }
    private static float median(float[] a,int n) { Arrays.sort(a,0,n);return a[n/2]; }

    static final class Plane {
        final float[] origin,n,u,v;
        final HashSet<Long> footprint=new HashSet<>();
        final HashMap<Long,ScanMap.Point> cells=new HashMap<>();
        final EdgeRefinement.Track edges=new EdgeRefinement.Track();
        float a,b,c; // h(u,v)=a*u+b*v+c, stable chart origin
        int frames,last,revision;
        boolean active;
        private float[] currentNormal;
        Plane(Fit fit,int serial) {
            origin=fit.center.clone();n=fit.normal.clone();currentNormal=n.clone();
            float[] axis=Math.abs(n[1])<.9f?new float[]{0,1,0}:new float[]{1,0,0};
            u=unit(ScanMap.cross(axis,n));v=unit(ScanMap.cross(n,u));
            frames=1;last=serial;
        }
        private float coordinate(float[] p,float[] axis) {
            return (p[0]-origin[0])*axis[0]+(p[1]-origin[1])*axis[1]+(p[2]-origin[2])*axis[2];
        }
        float x(float[] p) { return coordinate(p,u); }
        float y(float[] p) { return coordinate(p,v); }
        float residual(float[] p) {return coordinate(p,n)-a*x(p)-b*y(p)-c;}
        float[] normal() { return currentNormal; }
        float[] project(float[] p) { return ScanMap.sub(p,scale(n,residual(p))); }
        long sampleKey(float[] p) { return key(cell(x(p),STEP),cell(y(p),STEP)); }
        // Keep the existing sample when a noisy return crosses a UV cell boundary.
        ScanMap.Point sample(float[] p) {
            float px=x(p),py=y(p);
            int i=cell(px,STEP),j=cell(py,STEP);
            ScanMap.Point exact=cells.get(key(i,j));
            if(exact!=null) return exact;
            ScanMap.Point best=null;
            float limit=.0055f*.0055f;
            for(int dx=-1;dx<=1;dx++) for(int dy=-1;dy<=1;dy++) {
                ScanMap.Point q=cells.get(key(i+dx,j+dy));
                if(q==null) continue;
                float ux=x(q.p)-px,uy=y(q.p)-py,d=ux*ux+uy*uy;
                if(d<limit) {best=q;limit=d;}
            }
            return best;
        }
        boolean near(float[] p,int radius) {
            int x=cell(x(p),FOOT),y=cell(y(p),FOOT);
            for(int i=-radius;i<=radius;i++) for(int j=-radius;j<=radius;j++)
                if(footprint.contains(key(x+i,y+j))) return true;
            return false;
        }
        void cover(float[] p) { footprint.add(key(cell(x(p),FOOT),cell(y(p),FOOT))); }
        boolean compatible(float[] p,float[] normal,float tolerance) {
            return Math.abs(residual(p))<=tolerance && ScanMap.dot(normal(),normal)>=.88f;
        }
        void update(Fit fit,float[][] points,int serial) {
            // Derive orientation from an independently supported frame plane.
            // Use one update per frame, rather than one vote per ToF zone.
            if(last==serial) return;
            float dot=ScanMap.dot(fit.normal,n);
            if(dot<.95f) return;
            float targetA=-ScanMap.dot(fit.normal,u)/dot,targetB=-ScanMap.dot(fit.normal,v)/dot;
            float[] errors=new float[fit.ids.length];int count=0;
            for(int i:fit.ids) {
                float e=residual(points[i]);
                if(Math.abs(e)<=.018f) errors[count++]=e;
            }
            if(count<Math.max(MIN,(int)Math.ceil(fit.ids.length*.75f))) return;
            float med=median(errors,count);int good=0;
            for(int i=0;i<count;i++) if(Math.abs(errors[i]-med)<=.009f) good++;
            if(good<count*.75f) return;
            float gain=active?.10f:.30f;
            float cx=x(fit.center),cy=y(fit.center);
            // Bound angular drift; far-away observations may refine offset but cannot
            // rotate the entire previously measured plane around a remote pivot.
            float da=0,db=0;
            if(cx*cx+cy*cy<.25f*.25f) {
                da=ScanMap.clamp((targetA-a)*gain,-.0015f,.0015f);
                db=ScanMap.clamp((targetB-b)*gain,-.0015f,.0015f);
            }
            float nextA=ScanMap.clamp(a+da,-.035f,.035f),nextB=ScanMap.clamp(b+db,-.035f,.035f);
            float dc=med*gain-(nextA-a)*cx-(nextB-b)*cy;
            c=ScanMap.clamp(c+ScanMap.clamp(dc,-.0015f,.0015f),-.012f,.012f);
            a=nextA;b=nextB;currentNormal=unit(ScanMap.sub(ScanMap.sub(n,scale(u,a)),scale(v,b)));
            revision++;frames++;last=serial;
        }
    }
    private static final class Fit {
        final int[] ids;
        final float[] center,normal;
        Fit(int[] ids,float[] center,float[] normal) { this.ids=ids;this.center=center;this.normal=normal; }
    }
    // A least-squares plane in the tangent chart of the seed normal; reject lines,
    // small clusters and ambiguous fits. Only observed, non-tentative zones vote.
    private static Fit fit(float[][] p,float[][] normals,boolean[] tentative,boolean[] used,int seed) {
        float[] n=normals[seed],o=p[seed];
        int[] ids=new int[p.length];int count=0;
        float[] center=new float[3];
        for(int i=0;i<p.length;i++) {
            if(used[i]||tentative[i]||p[i]==null||normals[i]==null||ScanMap.dot(n,normals[i])<.90f) continue;
            if(Math.abs(ScanMap.dot(ScanMap.sub(p[i],o),n))>.016f) continue;
            ids[count++]=i;
            for(int j=0;j<3;j++) center[j]+=p[i][j];
        }
        if(count<MIN) return null;
        for(int j=0;j<3;j++) center[j]/=count;
        float[] u=unit(ScanMap.cross(Math.abs(n[1])<.9f?new float[]{0,1,0}:new float[]{1,0,0},n));
        float[] v=unit(ScanMap.cross(n,u));
        double xx=0,yy=0,xy=0,xh=0,yh=0;
        for(int k=0;k<count;k++) {
            float[] d=ScanMap.sub(p[ids[k]],center);
            double x=ScanMap.dot(d,u),y=ScanMap.dot(d,v),h=ScanMap.dot(d,n);
            xx+=x*x;yy+=y*y;xy+=x*y;xh+=x*h;yh+=y*h;
        }
        double det=xx*yy-xy*xy,trace=xx+yy;
        double minor=(trace-Math.sqrt(Math.max(0,trace*trace-4*det)))/2;
        if(det<=1e-12||minor/count<.016*.016) return null;
        float a=(float)((xh*yy-yh*xy)/det),b=(float)((yh*xx-xh*xy)/det);
        if(Math.hypot(a,b)>.25) return null;
        float[] normal=unit(ScanMap.sub(ScanMap.sub(n,scale(u,a)),scale(v,b)));
        float[] errors=new float[count];int accepted=0;
        for(int k=0;k<count;k++) {
            int i=ids[k];float e=ScanMap.dot(ScanMap.sub(p[i],center),normal);
            if(Math.abs(e)<=INLIER) {ids[accepted]=i;errors[accepted++]=e;}
        }
        if(accepted<MIN||accepted<count*.80f) return null;
        float shift=median(errors,accepted);
        center=ScanMap.sum(center,scale(normal,shift));
        return new Fit(Arrays.copyOf(ids,accepted),center,normal);
    }
    private Plane match(Fit fit,float[][] points) {
        Plane best=null;float score=Float.POSITIVE_INFINITY;
        for(Plane p:planes) {
            if(ScanMap.dot(p.normal(),fit.normal)<.96f) continue;
            int close=0,near=0;float err=0;
            for(int i:fit.ids) {
                float h=Math.abs(p.residual(points[i]));
                if(h<=.016f) {close++;err+=h;if(p.near(points[i],1)) near++;}
            }
            if(close<fit.ids.length*.80f||near<Math.max(3,fit.ids.length/5)) continue;
            float s=err/close-.001f*(near/(float)fit.ids.length);
            if(s<score) {score=s;best=p;}
        }
        return best;
    }
    /** Returns active plane assignments and reports newly activated models via epoch. */
    Plane[] observe(float[][] points,float[][] normals,boolean[] tentative,int serial) {
        planes.removeIf(p->!p.active&&serial-p.last>45);
        boolean[] used=new boolean[points.length];
        Plane[] result=new Plane[points.length];
        for(int group=0;group<8;group++) {
            Fit best=null;
            for(int i=0;i<points.length;i++) {
                if(points[i]==null||normals[i]==null||tentative[i]||used[i]) continue;
                Fit f=fit(points,normals,tentative,used,i);
                if(f!=null&&(best==null||f.ids.length>best.ids.length)) best=f;
            }
            if(best==null) break;
            Plane plane=match(best,points);
            if(plane==null&&planes.size()<MAX_PLANES) {plane=new Plane(best,serial);planes.add(plane);}
            if(plane!=null) {
                plane.update(best,points,serial);
                for(int i:best.ids) if(plane.compatible(points[i],normals[i],.016f)) plane.cover(points[i]);
                if(!plane.active&&plane.frames>=3) {plane.active=true;epoch++;}
            }
            for(int i:best.ids) {
                used[i]=true;
                if(plane!=null&&plane.active&&plane.compatible(points[i],normals[i],.016f)) result[i]=plane;
            }
        }
        // Sparse returns can refine coverage on an established plane even when
        // there are too few zones in this frame to refit its equation.
        for(int i=0;i<points.length;i++) {
            if(result[i]!=null||points[i]==null||normals[i]==null||tentative[i]) continue;
            result[i]=find(points[i],normals[i],.014f);
        }
        return result;
    }
    Plane find(float[] p,float[] n,float tolerance) {
        Plane best=null;float error=tolerance;
        for(Plane plane:planes) {
            if(!plane.active||!plane.near(p,0)||ScanMap.dot(plane.normal(),n)<.88f) continue;
            float r=Math.abs(plane.residual(p));
            if(r<=error) {error=r;best=plane;}
        }
        return best;
    }
    // Returns whose normal was corrupted at an edge cannot generate a duplicate
    // vertex inside an already confirmed cell of a plane.
    boolean overlapsConfirmed(float[] p) {
        for(Plane plane:planes) {
            if(!plane.active||!plane.near(p,0)||Math.abs(plane.residual(p))>.009f) continue;
            ScanMap.Point q=plane.sample(p);
            if(q!=null&&q.confirmed) return true;
        }
        return false;
    }
    void detach(ScanMap.Point p) {
        if(p.plane!=null) p.plane.cells.remove(p.planeKey,p);
    }

    ArrayList<Plane> activePlanes(){
        ArrayList<Plane> out=new ArrayList<>();
        for(Plane p:planes)if(p.active&&p.cells.size()>=12)out.add(p);
        return out;
    }
    /** Immutable render snapshot. Coverage is limited to measured UV cells. */
    static final class View {
        final float[] origin,u,v,n,normal;
        final float a,b,c;
        final EdgeRefinement.Cut[] cuts;
        final HashSet<Long> cells=new HashSet<>();
        View(Plane p) {
            origin=p.origin.clone();u=p.u.clone();v=p.v.clone();n=p.n.clone();
            normal=p.normal().clone();a=p.a;b=p.b;c=p.c;cuts=p.edges.snapshot();
            for(Map.Entry<Long,ScanMap.Point> e:p.cells.entrySet()) if(e.getValue().confirmed) cells.add(e.getKey());
        }
        float residual(float[] p) {
            float[] d=ScanMap.sub(p,origin);
            return ScanMap.dot(d,n)-a*ScanMap.dot(d,u)-b*ScanMap.dot(d,v)-c;
        }
        boolean surrounded(float[] p) {
            float[] d=ScanMap.sub(p,origin);
            int x=cell(ScanMap.dot(d,u),STEP),y=cell(ScanMap.dot(d,v),STEP),mask=0,count=0;
            for(int i=-3;i<=3;i++)for(int j=-3;j<=3;j++){
                if((i==0&&j==0)||i*i+j*j>10||!cells.contains(key(x+i,y+j)))continue;
                count++;mask|=1<<(((int)Math.floor((Math.atan2(j,i)+Math.PI)*4/Math.PI))&7);
            }
            if(count<4||Integer.bitCount(mask)<4)return false;
            for(int k=0;k<8;k++)if((mask&((1<<k)|(1<<((k+1)&7))|(1<<((k+2)&7))|(1<<((k+3)&7))))==0)return false;
            return true;
        }
        boolean covered(float[] p) {
            float[] d=ScanMap.sub(p,origin);
            int x=cell(ScanMap.dot(d,u),STEP),y=cell(ScanMap.dot(d,v),STEP);
            if(cells.contains(key(x,y))) return true;
            int count=0;
            for(int i=-1;i<=1;i++) for(int j=-1;j<=1;j++) if(cells.contains(key(x+i,y+j))) count++;
            return count>=2;
        }
    }
    View[] snapshot() {
        ArrayList<View> out=new ArrayList<>();
        for(Plane p:planes) if(p.active&&!p.cells.isEmpty()) out.add(new View(p));
        return out.toArray(new View[0]);
    }
    static float[] constrain(float[] mesh,View[] planes) {
        if(mesh.length==0||planes.length==0) return mesh;
        MeshPolish.Topology topology=new MeshPolish.Topology(mesh);topology.normals();
        float[][] next=new float[topology.vertices.size()][];
        for(int i=0;i<next.length;i++) {
            if((i&255)==0&&Thread.currentThread().isInterrupted()) return mesh;
            MeshPolish.Vertex vertex=topology.vertices.get(i);
            next[i]=vertex.p;
            View best=null;float error=Float.POSITIVE_INFINITY,shift=0;
            for(View plane:planes) {
                float r=plane.residual(vertex.p),abs=Math.abs(r);
                if(abs>=error||abs>.045f)continue;
                boolean direct=abs<=.014f&&Math.abs(ScanMap.dot(vertex.n,plane.normal))>=.86f&&plane.covered(vertex.p);
                if(!direct){
                    if(!plane.surrounded(vertex.p))continue;
                    int support=0,relief=0;
                    for(int j:vertex.adjacent){
                        float h=plane.residual(topology.vertices.get(j).p);
                        if(Math.abs(h)<=.012f)support++;
                        else if(h*r>0&&Math.abs(h)>.020f)relief++;
                    }
                    if(support<2||support<vertex.adjacent.size()*.40f||relief>=Math.max(2,vertex.adjacent.size()/2))continue;
                }
                best=plane;error=abs;shift=r;
            }
            if(best!=null) next[i]=ScanMap.sub(vertex.p,scale(best.n,shift));
        }
        SpikeFilter.protectFlatten(topology,next);
        float[] out=mesh.clone();
        for(int i=0;i<topology.index.length;i++) System.arraycopy(next[topology.index[i]],0,out,i*4,3);
        return out;
    }
}
