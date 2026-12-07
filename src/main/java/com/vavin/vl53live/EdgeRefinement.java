package com.vavin.vl53live;
import java.util.*;

/** Observe coherent exterior depth steps, not free-space cells.
 * No removal of surfels, no changes to plane fits or coverage. */
final class EdgeRefinement {
    static final long INTERVAL=350_000_000L;
    static final class Cut {
        final float x,y,limit,minX,maxX,minY,maxY;
        Cut(float x,float y,float limit,float minX,float maxX,float minY,float maxY){
            this.x=x;this.y=y;this.limit=limit;this.minX=minX;this.maxX=maxX;this.minY=minY;this.maxY=maxY;
        }
    }
    private static final class Candidate {
        final float x,y;
        float limit,lo,hi,far,span;
        int votes,misses;
        long last,firstTime,missTime,checked;
        float[] first,lastCamera,missCamera;
        Cut cut;
        Candidate(float x,float y,float limit){this.x=x;this.y=y;this.limit=limit;}
        void observe(float[] camera,long ns,float bound,float a,float b,float exterior){
            if(cut!=null)return;
            if(votes==0||ns-last>10_000_000_000L){
                votes=1;firstTime=last=ns;first=lastCamera=camera.clone();span=0;
                limit=bound;lo=Math.min(a,b);hi=Math.max(a,b);far=exterior;return;
            }
            if(ns!=last){
                if(ns-last<INTERVAL||ScanMap.distance(camera,lastCamera)<.018f)return;
                votes++;last=ns;lastCamera=camera.clone();span=Math.max(span,ScanMap.distance(camera,first));
            }
            limit=Math.max(limit,bound);
            lo=Math.min(lo,Math.min(a,b));hi=Math.max(hi,Math.max(a,b));far=Math.max(far,exterior);
        }
    }
    static final class Track {
        private final ArrayList<Candidate> candidates=new ArrayList<>();
        private int revision;
        Cut[] snapshot(){
            ArrayList<Cut> out=new ArrayList<>();
            for(Candidate c:candidates)if(c.cut!=null)out.add(c.cut);
            return out.toArray(new Cut[0]);
        }
        void vote(PlaneMap.Plane plane,float[] a,float[] b,float[] c,float[] d,float[] e,float[] f,float[] camera,long ns){
            float ax=plane.x(a),ay=plane.y(a),bx=plane.x(b),by=plane.y(b);
            float cx=plane.x(c),cy=plane.y(c),dx=plane.x(d),dy=plane.y(d);
            float ux=bx-ax,uy=by-ay,len=(float)Math.hypot(ux,uy);
            if(len<.009f||len>.12f)return;
            float nx=-uy/len,ny=ux/len;
            if(nx*(cx+dx-ax-bx)+ny*(cy+dy-ay-by)<0){nx=-nx;ny=-ny;}
            float near=Math.max(nx*ax+ny*ay,nx*bx+ny*by);
            float back=Math.min(nx*cx+ny*cy,nx*dx+ny*dy);
            float gap=back-near;if(gap<.009f||gap>.13f)return;
            float bound=near+gap*.70f;
            Candidate best=null;
            for(Candidate q:candidates)if(q.x*nx+q.y*ny>=.985f&&Math.abs(q.limit-bound)<=.020f){best=q;break;}
            if(best==null){
                if(candidates.size()>=12){
                    candidates.removeIf(q->q.cut==null&&ns-q.last>10_000_000_000L);
                    if(candidates.size()>=12)return;
                }
                best=new Candidate(nx,ny,bound);candidates.add(best);
            }
            nx=best.x;ny=best.y;
            near=Math.max(nx*ax+ny*ay,nx*bx+ny*by);
            back=Math.min(nx*cx+ny*cy,nx*dx+ny*dy);
            if(back-near<.008f)return;
            float exterior=Math.min(nx*plane.x(e)+ny*plane.y(e),nx*plane.x(f)+ny*plane.y(f));
            best.observe(camera,ns,near+(back-near)*.70f,-ny*ax+nx*ay,-ny*bx+nx*by,exterior);
        }
        private void approve(PlaneMap.Plane plane,Candidate c){
            int count=0,outside=0;
            float max=Float.NEGATIVE_INFINITY,lo=Float.POSITIVE_INFINITY,hi=Float.NEGATIVE_INFINITY;
            float minX=lo,minY=lo,maxX=hi,maxY=hi;
            for(ScanMap.Point p:plane.cells.values())if(p.confirmed){
                float x=plane.x(p.p),y=plane.y(p.p),u=c.x*x+c.y*y,v=-c.y*x+c.x*y;
                max=Math.max(max,u);lo=Math.min(lo,v);hi=Math.max(hi,v);count++;
                minX=Math.min(minX,x);maxX=Math.max(maxX,x);minY=Math.min(minY,y);maxY=Math.max(maxY,y);
                if(u>c.limit)outside++;
            }
            // Only a narrow exterior strip, with observed background extending
            // beyond the previous outline. Never punch a hole in the middle.
            if(count<12||outside>count*.30f||max-c.limit>.10f||c.far<max+.006f)return;
            if(c.hi-c.lo<Math.max(.055f,(hi-lo)*.60f))return;
            if(outside==0&&max<c.limit-.025f)return;
            c.cut=new Cut(c.x,c.y,c.limit,minX-.04f,maxX+.04f,minY-.04f,maxY+.04f);revision++;
        }
        void finish(PlaneMap.Plane plane,float[][] raw,boolean[] good,float[] camera,long ns){
            for(Candidate c:candidates){
                if(c.cut==null&&c.votes==0)continue;
                boolean contrary=false;
                for(int y=0;y<7&&!contrary;y++)for(int x=0;x<7&&!contrary;x++){
                    int i=y*8+x,outside=0;boolean valid=true;
                    for(int j:new int[]{i,i+1,i+8,i+9}){
                        if(!good[j]||raw[j]==null||Math.abs(plane.residual(raw[j]))>.010f){valid=false;break;}
                        if(c.x*plane.x(raw[j])+c.y*plane.y(raw[j])>c.limit+.014f)outside++;
                    }
                    if(valid&&outside>=3)contrary=true;
                }
                if(contrary){
                    if(c.cut==null){c.votes=0;continue;}
                    if(c.missCamera==null||ns-c.missTime>10_000_000_000L){
                        c.misses=1;c.missCamera=camera.clone();c.missTime=ns;continue;
                    }
                    if(ns-c.missTime>=INTERVAL&&ScanMap.distance(camera,c.missCamera)>=.018f){
                        c.misses++;c.missCamera=camera.clone();c.missTime=ns;
                        if(c.misses>=3){c.cut=null;c.votes=0;c.misses=0;c.missCamera=null;revision++;}
                    }
                    continue;
                }
                if(c.cut==null&&c.votes>=4&&c.span>=.045f&&ns-c.firstTime>=3*INTERVAL&&c.checked!=c.last){
                    c.checked=c.last;approve(plane,c);
                }
            }
        }
    }
    private static float[] intersect(PlaneMap.Plane p,float[] camera,float[] hit){
        float a=p.residual(camera),b=p.residual(hit);
        if(a<.10f||b>-.065f)return null;
        float t=a/(a-b);
        if(t<=0||t>=1)return null;
        return new float[]{camera[0]+t*(hit[0]-camera[0]),camera[1]+t*(hit[1]-camera[1]),camera[2]+t*(hit[2]-camera[2])};
    }
    static boolean observe(PlaneMap map,float[][] raw,float[][] normals,boolean[] good,int[] mm,float[] camera,long ns){
        ArrayList<PlaneMap.Plane> planes=map.activePlanes();
        if(planes.isEmpty())return false;
        int before=0;for(PlaneMap.Plane p:planes)before+=p.edges.revision;
        for(int y=0;y<8;y++)for(int x=0;x<8;x++)for(int dir=0;dir<4;dir++){
            int dx=dir==0?1:dir==1?-1:0,dy=dir==2?1:dir==3?-1:0;
            int px=dy==0?0:1,py=dx==0?0:1;
            if(x+2*dx<0||x+2*dx>7||y+2*dy<0||y+2*dy>7||x+px>7||y+py>7)continue;
            int i=y*8+x,j=(y+py)*8+x+px,s=dy*8+dx;
            int k=i+s,l=j+s,m=k+s,n=l+s;
            if(!good[i]||!good[j]||raw[k]==null||raw[l]==null||raw[m]==null||raw[n]==null)continue;
            int near=Math.max(mm[i],mm[j]),far=Math.min(Math.min(mm[k],mm[l]),Math.min(mm[m],mm[n]));
            int farMax=Math.max(Math.max(mm[k],mm[l]),Math.max(mm[m],mm[n]));
            if(far-near<Math.max(85,near*.15f)||farMax-far>Math.max(25,far*.045f))continue;
            PlaneMap.Plane plane=map.find(raw[i],normals[i],.010f);
            if(plane==null||Math.abs(plane.residual(raw[j]))>.010f||ScanMap.dot(plane.normal(),normals[j])<.90f)continue;
            float[] a=intersect(plane,camera,raw[k]),b=intersect(plane,camera,raw[l]),c=intersect(plane,camera,raw[m]),d=intersect(plane,camera,raw[n]);
            if(a!=null&&b!=null&&c!=null&&d!=null)plane.edges.vote(plane,raw[i],raw[j],a,b,c,d,camera,ns);
        }
        int after=0;for(PlaneMap.Plane p:planes){p.edges.finish(p,raw,good,camera,ns);after+=p.edges.revision;}
        return after!=before;
    }
    static final class Result {
        final float[] mesh,coverage;
        Result(float[] mesh,float[] coverage){this.mesh=mesh;this.coverage=coverage;}
    }
    private static float coord(PlaneMap.View p,float[] v,float[] axis){
        return (v[0]-p.origin[0])*axis[0]+(v[1]-p.origin[1])*axis[1]+(v[2]-p.origin[2])*axis[2];
    }
    private static float signed(PlaneMap.View p,Cut c,float[] v){return c.x*coord(p,v,p.u)+c.y*coord(p,v,p.v)-c.limit;}
    private static boolean inRegion(PlaneMap.View p,Cut c,float[] v){
        float x=coord(p,v,p.u),y=coord(p,v,p.v);
        return x>=c.minX&&x<=c.maxX&&y>=c.minY&&y<=c.maxY;
    }
    private static float[] intersection(float[] a,float[] b,float da,float db){
        boolean reverse=false;
        for(int i=0;i<3;i++)if(a[i]!=b[i]){reverse=a[i]>b[i];break;}
        if(reverse){float[] t=a;a=b;b=t;float q=da;da=db;db=q;}
        float w=ScanMap.clamp(da/(da-db),0,1);
        float[] p=new float[5];for(int i=0;i<4;i++)p[i]=a[i]+w*(b[i]-a[i]);
        p[4]=Math.min(a[4],b[4]);return p;
    }
    static Result clip(float[] mesh,float[] coverage,PlaneMap.View[] planes){
        ArrayList<PlaneMap.View> active=new ArrayList<>();
        for(PlaneMap.View p:planes)if(p.cuts.length>0)active.add(p);
        if(active.isEmpty()||mesh.length==0)return new Result(mesh,coverage);
        float[] out=new float[mesh.length+24],grade=coverage==null?null:new float[out.length/4];int size=0;
        for(int i=0;i<mesh.length;i+=12){
            if((i%3072)==0&&Thread.currentThread().isInterrupted())return new Result(mesh,coverage);
            float[][] v=new float[3][5];
            for(int j=0;j<3;j++){System.arraycopy(mesh,i+j*4,v[j],0,4);v[j][4]=coverage==null?0:coverage[i/4+j];}
            ArrayList<float[]> poly=null;
            for(PlaneMap.View p:active){
                if(Math.abs(p.residual(v[0]))>.016f||Math.abs(p.residual(v[1]))>.016f||Math.abs(p.residual(v[2]))>.016f)continue;
                for(Cut c:p.cuts){
                    if(!inRegion(p,c,v[0])||!inRegion(p,c,v[1])||!inRegion(p,c,v[2]))continue;
                    if(poly==null)poly=new ArrayList<>(Arrays.asList(v));
                    if(poly.isEmpty())break;
                    boolean outside=false;for(float[] a:poly)if(signed(p,c,a)>.0001f){outside=true;break;}
                    if(!outside)continue;
                    ArrayList<float[]> next=new ArrayList<>();
                    for(int j=0;j<poly.size();j++){
                        float[] a=poly.get(j),b=poly.get((j+1)%poly.size());
                        float da=signed(p,c,a),db=signed(p,c,b);
                        if(da<=0)next.add(a);
                        if((da<0&&db>0)||(da>0&&db<0))next.add(intersection(a,b,da,db));
                    }
                    poly=next;
                }
            }
            // Never remove or normalize unrelated triangles. In particular,
            // tiny existing faces remain byte-for-byte identical.
            if(poly==null||(poly.size()==3&&poly.get(0)==v[0]&&poly.get(1)==v[1]&&poly.get(2)==v[2])){
                if(size+12>out.length){out=Arrays.copyOf(out,out.length*2);if(grade!=null)grade=Arrays.copyOf(grade,out.length/4);}
                System.arraycopy(mesh,i,out,size,12);
                if(grade!=null)System.arraycopy(coverage,i/4,grade,size/4,3);
                size+=12;continue;
            }
            for(int j=1;j+1<poly.size();j++){
                float[] a=poly.get(0),b=poly.get(j),c=poly.get(j+1);
                if(ScanMap.norm(ScanMap.cross(ScanMap.sub(b,a),ScanMap.sub(c,a)))<1e-8f)continue;
                if(size+12>out.length){out=Arrays.copyOf(out,out.length*2);if(grade!=null)grade=Arrays.copyOf(grade,out.length/4);}
                for(float[] q:new float[][]{a,b,c}){System.arraycopy(q,0,out,size,4);if(grade!=null)grade[size/4]=q[4];size+=4;}
            }
        }
        return new Result(Arrays.copyOf(out,size),grade==null?null:Arrays.copyOf(grade,size/4));
    }
}
