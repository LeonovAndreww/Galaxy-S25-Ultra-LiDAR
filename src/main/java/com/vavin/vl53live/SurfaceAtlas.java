package com.vavin.vl53live;

import java.util.*;

/** Experimental surface-first reconstruction. A frame's zone centres are
 * transient. Persistent geometry is a finite tangent chart and observed UV cells,
 * not a cloud of XYZ samples. All lengths are in metres. */
final class SurfaceAtlas {
    static final int MAX_CHARTS=512,MAX_CELLS=45000;
    private static final float NORMAL=.94f, LAYER=.018f;
    private static final long PASS_INTERVAL=450_000_000L;
    private final ArrayList<Chart> charts=new ArrayList<>();
    private int cells,confirmed,green;
    int cells(){return cells;}
    int confirmed(){return confirmed;}
    int green(){return green;}
    int charts(){return charts.size();}
    void clear(){charts.clear();cells=confirmed=green=0;}
    private static long key(int x,int y){return ((long)x<<32)|(y&0xffffffffL);}
    private static int x(long k){return (int)(k>>32);}
    private static int y(long k){return (int)k;}
    private static int cell(float a,float step){return (int)Math.floor(a/step);}
    private static float[] unit(float[] a){ScanMap.normalize(a);return a;}
    private static float[] scale(float[] a,float s){return new float[]{a[0]*s,a[1]*s,a[2]*s};}
    private static float coord(float[] p,float[] o,float[] axis){
        return (p[0]-o[0])*axis[0]+(p[1]-o[1])*axis[1]+(p[2]-o[2])*axis[2];
    }
    private static final class Cell {
        long first,last,passTime;
        float[] camera;
        int hits,passes;
        boolean confirmed,measured;
        float grade(){return measured?passes/5f:Math.min(.8f,passes/5f);}
    }
    private static final class Chart {
        final float[] o,u,v,n;
        final float step;
        final HashMap<Long,Cell> cells=new HashMap<>();
        float a,b,c; // h(u,v)=a*u+b*v+c
        float[] normal;
        int minX=Integer.MAX_VALUE,minY=Integer.MAX_VALUE,maxX=Integer.MIN_VALUE,maxY=Integer.MIN_VALUE;
        final ArrayList<float[]> frame=new ArrayList<>(64);
        Chart(float[] p,float[] direction,float pitch){
            o=p.clone();n=direction.clone();normal=n.clone();
            u=unit(ScanMap.cross(Math.abs(n[1])<.9f?new float[]{0,1,0}:new float[]{1,0,0},n));
            v=unit(ScanMap.cross(n,u));
            step=ScanMap.clamp(pitch*.32f,.010f,.025f);
        }
        float x(float[] p){return coord(p,o,u);}
        float y(float[] p){return coord(p,o,v);}
        float residual(float[] p){return coord(p,o,n)-a*x(p)-b*y(p)-c;}
        boolean nearby(float px,float py,float reach){
            if(cells.isEmpty())return Math.hypot(px,py)<=reach;
            int ix=cell(px,step),iy=cell(py,step),r=Math.min(8,Math.max(1,(int)Math.ceil(reach/step)));
            if(ix<minX-r||ix>maxX+r||iy<minY-r||iy>maxY+r)return false;
            if(cells.containsKey(key(ix,iy)))return true;
            for(int i=-r;i<=r;i++)for(int j=-r;j<=r;j++)
                if(i*i+j*j<=r*r&&cells.containsKey(key(ix+i,iy+j)))return true;
            return false;
        }
        // Robust, small equation corrections, once per frame. Never displace
        // individual cells in the normal direction.
        void refine(){
            int count=frame.size();if(count<3)return;
            double mx=0,my=0,mh=0;int used=0;
            for(float[] p:frame){
                float h=residual(p);if(Math.abs(h)>.012f)continue;
                mx+=x(p);my+=y(p);mh+=h;used++;
            }
            if(used<3)return;mx/=used;my/=used;mh/=used;
            double xx=0,xy=0,yy=0,xh=0,yh=0;
            for(float[] p:frame){
                double h=residual(p);if(Math.abs(h)>.012)continue;
                double x=x(p)-mx,y=y(p)-my,z=h-mh;
                xx+=x*x;xy+=x*y;yy+=y*y;xh+=x*z;yh+=y*z;
            }
            double det=xx*yy-xy*xy;
            float da=0,db=0;
            // Do not rotate a large established plane from a tiny local view.
            double spread=Math.sqrt(Math.max(xx,yy)/used);
            if(det>1e-8&&spread>.025&&Math.hypot(mx,my)<.35){
                da=ScanMap.clamp((float)((xh*yy-yh*xy)/det)*.08f,-.0012f,.0012f);
                db=ScanMap.clamp((float)((yh*xx-xh*xy)/det)*.08f,-.0012f,.0012f);
            }
            float na=ScanMap.clamp(a+da,-.10f,.10f),nb=ScanMap.clamp(b+db,-.10f,.10f);
            float dc=ScanMap.clamp((float)(mh*.12-(na-a)*mx-(nb-b)*my),-.0012f,.0012f);
            // Bound correction across the entire measured footprint, not just
            // the part visible in the current camera frame.
            float extentX=Math.max(Math.abs(minX),Math.abs(maxX+1))*step;
            float extentY=Math.max(Math.abs(minY),Math.abs(maxY+1))*step;
            float worst=Math.abs(na-a)*extentX+Math.abs(nb-b)*extentY+Math.abs(dc);
            float gain=worst>.0012f?.0012f/worst:1;
            a+=(na-a)*gain;b+=(nb-b)*gain;
            c=ScanMap.clamp(c+dc*gain,-.020f,.020f);
            normal=unit(ScanMap.sub(n,ScanMap.sum(scale(u,a),scale(v,b))));
        }
    }
    private Chart match(float[] p,float[] n,float pitch){
        Chart best=null;float score=Float.POSITIVE_INFINITY;
        float reach=ScanMap.clamp(pitch*1.35f,.035f,.15f);
        for(Chart c:charts){
            float angle=ScanMap.dot(c.normal,n);
            if(angle<NORMAL)continue;
            float h=Math.abs(c.residual(p));
            if(h>LAYER||!c.nearby(c.x(p),c.y(p),reach))continue;
            float q=h+(1-angle)*.06f;
            if(q<score){score=q;best=c;}
        }
        return best;
    }
    private static boolean compatible(float[] a,float[] b,float[] n,float[] other,float pitch){
        return a!=null&&b!=null&&other!=null&&ScanMap.dot(n,other)>=.92f
            &&ScanMap.distance(a,b)<=Math.max(.022f,pitch*1.85f)
            &&Math.abs(ScanMap.dot(ScanMap.sub(b,a),n))<=LAYER
            &&Math.abs(ScanMap.dot(ScanMap.sub(b,a),other))<=LAYER;
    }
    private void touch(Chart c,int x,int y,long ns,float[] camera,boolean direct){
        long k=key(x,y);Cell q=c.cells.get(k);
        if(q==null){
            if(cells>=MAX_CELLS)return;
            q=new Cell();q.first=ns;c.cells.put(k,q);cells++;
            c.minX=Math.min(c.minX,x);c.maxX=Math.max(c.maxX,x);
            c.minY=Math.min(c.minY,y);c.maxY=Math.max(c.maxY,y);
        }
        boolean wasGreen=q.grade()>=.95f;
        q.measured|=direct;
        if(q.last!=ns||q.hits==0){
            q.last=ns;q.hits++;
            if(!q.confirmed&&q.hits>=2&&ns-q.first>=100_000_000L){q.confirmed=true;confirmed++;}
            if(q.passes==0||(q.passes<5&&ns-q.passTime>=PASS_INTERVAL&&ScanMap.distance(q.camera,camera)>=.035f)){
                q.passes++;q.passTime=ns;q.camera=camera.clone();
            }
        }
        if(!wasGreen&&q.grade()>=.95f)green++;
    }
    private static float cross(float ax,float ay,float bx,float by,float cx,float cy){
        return (bx-ax)*(cy-ay)-(by-ay)*(cx-ax);
    }
    // Rasterize only between coherent neighbouring zones, never extend the
    // infinite equation outside the measured footprint.
    private void raster(Chart c,float[] a,float[] b,float[] d,long ns,float[] camera){
        float ax=c.x(a),ay=c.y(a),bx=c.x(b),by=c.y(b),dx=c.x(d),dy=c.y(d);
        float ar=cross(ax,ay,bx,by,dx,dy);if(Math.abs(ar)<1e-8f)return;
        float s=Math.signum(ar);
        int x0=cell(Math.min(ax,Math.min(bx,dx)),c.step),x1=cell(Math.max(ax,Math.max(bx,dx)),c.step);
        int y0=cell(Math.min(ay,Math.min(by,dy)),c.step),y1=cell(Math.max(ay,Math.max(by,dy)),c.step);
        if(x1-x0>32||y1-y0>32)return;
        for(int x=x0;x<=x1;x++)for(int y=y0;y<=y1;y++){
            float u=(x+.5f)*c.step,v=(y+.5f)*c.step;
            if(s*cross(ax,ay,bx,by,u,v)>=-1e-8f&&s*cross(bx,by,dx,dy,u,v)>=-1e-8f
                &&s*cross(dx,dy,ax,ay,u,v)>=-1e-8f)touch(c,x,y,ns,camera,false);
        }
    }
    private void tri(int i,int j,int k,Chart[] chart,float[][] p,float[][] n,float[] pitch,long ns,float[] camera){
        Chart c=chart[i];if(c==null||c!=chart[j]||c!=chart[k])return;
        if(!compatible(p[i],p[j],n[i],n[j],Math.max(pitch[i],pitch[j]))
            ||!compatible(p[i],p[k],n[i],n[k],Math.max(pitch[i],pitch[k]))
            ||!compatible(p[j],p[k],n[j],n[k],Math.max(pitch[j],pitch[k])))return;
        raster(c,p[i],p[j],p[k],ns,camera);
    }
    int add(DepthFrame f,float[] t,float[] q,int near,int far,float fov,SensorExtrinsics extrinsics){
        DepthQuality.Result quality=DepthQuality.inspect(f,near,far,fov);
        float[][] p=new float[64][],n=new float[64][];float[] pitch=new float[64];
        float[] camera=extrinsics.origin(t,q),zero=new float[3];
        for(int i=0;i<64;i++){
            if(quality.points[i]==null||quality.tentative[i])continue;
            // Keep the raw measured depth. DepthQuality is a gate and normal
            // estimator here, not a second geometry smoothing pass.
            float[] raw=ZoneGeometry.point(i%8,i/8,f.mm[i],fov);
            if(ScanMap.distance(raw,quality.points[i])>.015f)continue;
            p[i]=ScanMap.transform(extrinsics.point(raw),t,q);
            n[i]=unit(ScanMap.transform(extrinsics.direction(quality.normals[i]),zero,q));
            pitch[i]=ZoneGeometry.pitch(i%8,i/8,f.mm[i],fov);
        }
        return observe(p,n,pitch,camera,f.timeNs);
    }
    int observe(float[][] p,float[][] n,float[] pitch,float[] camera,long ns){
        for(Chart c:charts)c.frame.clear();
        Chart[] assigned=new Chart[64];int accepted=0;
        for(int i=0;i<64;i++){
            if(p[i]==null||n[i]==null)continue;
            Chart c=match(p[i],n[i],pitch[i]);
            if(c==null){
                // A new local plane needs at least two non-collinear same-layer
                // neighbours; isolated returns cannot create spiky fragments.
                ArrayList<float[]> neighbours=new ArrayList<>(8);
                int ix=i%8,iy=i/8;
                for(int dy=-1;dy<=1;dy++)for(int dx=-1;dx<=1;dx++){
                    if((dx==0&&dy==0)||ix+dx<0||ix+dx>7||iy+dy<0||iy+dy>7)continue;
                    int j=(iy+dy)*8+ix+dx;
                    if(compatible(p[i],p[j],n[i],n[j],pitch[i]))neighbours.add(ScanMap.sub(p[j],p[i]));
                }
                boolean supported=false;
                for(int a=0;a<neighbours.size();a++)for(int b=a+1;b<neighbours.size();b++)
                    if(ScanMap.norm(ScanMap.cross(neighbours.get(a),neighbours.get(b)))>pitch[i]*pitch[i]*.15f)supported=true;
                if(!supported||charts.size()>=MAX_CHARTS||cells>=MAX_CELLS)continue;
                c=new Chart(p[i],n[i],pitch[i]);charts.add(c);
            }
            assigned[i]=c;c.frame.add(p[i]);accepted++;
            touch(c,cell(c.x(p[i]),c.step),cell(c.y(p[i]),c.step),ns,camera,true);
        }
        for(int y=0;y<7;y++)for(int x=0;x<7;x++){
            int i=y*8+x,a=i+1,b=i+8,d=i+9;
            // Pick the diagonal that joins the most same-chart corners. A
            // triangle never spans two different depth layers.
            if(assigned[a]!=null&&assigned[a]==assigned[b]){
                tri(i,a,b,assigned,p,n,pitch,ns,camera);tri(a,d,b,assigned,p,n,pitch,ns,camera);
            }else{
                tri(i,a,d,assigned,p,n,pitch,ns,camera);tri(i,d,b,assigned,p,n,pitch,ns,camera);
            }
        }
        for(Chart c:charts){c.refine();c.frame.clear();}
        return accepted;
    }
    static final class View {
        final float[] o,u,v,n,normal;
        final float a,b,c,step;
        final long[] keys;final float[] grades;
        View(Chart p,boolean provisional){
            o=p.o.clone();u=p.u.clone();v=p.v.clone();n=p.n.clone();normal=p.normal.clone();
            a=p.a;b=p.b;c=p.c;step=p.step;
            int count=0;for(Cell q:p.cells.values())if(provisional||q.confirmed)count++;
            keys=new long[count];grades=new float[count];int i=0;
            for(Map.Entry<Long,Cell> e:p.cells.entrySet())if(provisional||e.getValue().confirmed){
                keys[i]=e.getKey();grades[i++]=e.getValue().confirmed?e.getValue().grade():0;
            }
        }
        float[] vertex(int x,int y){
            float px=x*step,py=y*step,h=a*px+b*py+c;
            return new float[]{o[0]+u[0]*px+v[0]*py+n[0]*h,o[1]+u[1]*px+v[1]*py+n[1]*h,o[2]+u[2]*px+v[2]*py+n[2]*h,
                .70f+.30f*Math.abs(normal[0]*.36f+normal[1]*.8f+normal[2]*.48f)};
        }
    }
    View[] snapshot(boolean provisional){
        ArrayList<View> out=new ArrayList<>();
        for(Chart p:charts){View v=new View(p,provisional);if(v.keys.length>0)out.add(v);}
        return out.toArray(new View[0]);
    }
    static final class Mesh {
        final float[] data,coverage;
        Mesh(float[] data,float[] coverage){this.data=data;this.coverage=coverage;}
    }
    static Mesh mesh(View[] views,boolean finish){
        int count=0;for(View v:views)count+=v.keys.length;
        float[] data=new float[count*24],grades=new float[count*6];int at=0;
        for(View v:views){
            if(Thread.currentThread().isInterrupted())throw new java.util.concurrent.CancellationException();
            HashMap<Long,Float> cells=new HashMap<>();
            for(int i=0;i<v.keys.length;i++)cells.put(v.keys[i],v.grades[i]);
            // Fill only a one-cell interior hole (four direct neighbours).
            // Synthetic cells stay red and do not enter the persistent atlas.
            ArrayList<Long> missing=new ArrayList<>();
            for(long k:v.keys){
                int x=x(k)+1,y=y(k);
                long m=key(x,y);
                if(!cells.containsKey(m)&&cells.containsKey(key(x+1,y))
                    &&cells.containsKey(key(x,y-1))&&cells.containsKey(key(x,y+1)))missing.add(m);
            }
            for(long k:missing)cells.put(k,0f);
            if(at+cells.size()*24>data.length){
                data=Arrays.copyOf(data,at+cells.size()*24);grades=Arrays.copyOf(grades,data.length/4);
            }
            for(Map.Entry<Long,Float> e:cells.entrySet()){
                int x=x(e.getKey()),y=y(e.getKey());float g=e.getValue();
                float[] a=v.vertex(x,y),b=v.vertex(x+1,y),c=v.vertex(x+1,y+1),d=v.vertex(x,y+1);
                for(float[] p:new float[][]{a,b,c,a,c,d}){
                    System.arraycopy(p,0,data,at,4);grades[at/4]=g;at+=4;
                }
            }
        }
        return new Mesh(Arrays.copyOf(data,at),Arrays.copyOf(grades,at/4));
    }
    // Only one bounded normal-direction smoothing pass on gently curved
    // connected regions. Flat charts, silhouettes and creases stay fixed.
    static float[] polish(float[] mesh){
        if(mesh.length==0)return mesh;
        MeshPolish.Topology t=new MeshPolish.Topology(mesh);t.normals();
        float[][] next=new float[t.vertices.size()][];
        HashMap<Long,Integer> edges=new HashMap<>();
        for(int i=0;i<t.index.length;i+=3)for(int j=0;j<3;j++){
            int a=t.index[i+j],b=t.index[i+(j+1)%3];edges.merge(key(Math.min(a,b),Math.max(a,b)),1,Integer::sum);
        }
        boolean[] boundary=new boolean[next.length];
        for(Map.Entry<Long,Integer> e:edges.entrySet())if(e.getValue()!=2){boundary[x(e.getKey())]=true;boundary[y(e.getKey())]=true;}
        for(int i=0;i<next.length;i++){
            MeshPolish.Vertex v=t.vertices.get(i);next[i]=v.p;
            if(boundary[i]||v.adjacent.size()<3)continue;
            float sum=0;int support=0;boolean crease=false;
            for(int j:v.adjacent){
                MeshPolish.Vertex b=t.vertices.get(j);
                if(Math.abs(ScanMap.dot(v.n,b.n))<.94f){crease=true;break;}
                sum+=ScanMap.dot(ScanMap.sub(b.p,v.p),v.n);support++;
            }
            if(!crease&&support>=3){
                float move=ScanMap.clamp(sum/support*.22f,-.0015f,.0015f);
                if(Math.abs(move)>.0001f)next[i]=ScanMap.sum(v.p,scale(v.n,move));
            }
        }
        MeshPolish.protect(t,next);
        float[] result=mesh.clone();
        for(int i=0;i<t.index.length;i++)System.arraycopy(next[t.index[i]],0,result,i*4,3);
        return result;
    }
}
