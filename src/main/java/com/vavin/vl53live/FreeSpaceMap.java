package com.vavin.vl53live;

import java.util.*;
import java.util.function.Predicate;

/** Negative observations of actual free space. A return at a greater depth is
 * evidence against geometry on the same ray, not against nearby silhouettes.
 * No confidence is gained from interpolated mesh vertices. */
final class FreeSpaceMap {
    static final float STEP=.012f;
    private static final int LIMIT=160000;
    private static final long INTERVAL=140_000_000L, TIMEOUT=12_000_000_000L;
    private static final float BASELINE=.018f, SPREAD=.028f;
    private final HashMap<Long,Evidence> votes=new HashMap<>();
    private final HashSet<Long> cleared=new HashSet<>();
    private long lastFrame;
    private int revision;
    private static final class Evidence {
        int count;
        long last,firstTime;
        float[] first,lastCamera;
        float maxSpan;
        boolean positive;
        Evidence(boolean positive){this.positive=positive;}
        boolean add(float[] camera,long ns){
            if(count==0||ns-last>TIMEOUT){
                count=1;first=lastCamera=camera.clone();firstTime=last=ns;maxSpan=0;return false;
            }
            if(ns-last<INTERVAL||ScanMap.distance(camera,lastCamera)<BASELINE)return false;
            count++;last=ns;lastCamera=camera.clone();maxSpan=Math.max(maxSpan,ScanMap.distance(camera,first));
            return count>=3&&ns-firstTime>=2*INTERVAL&&maxSpan>=SPREAD;
        }
    }
    private static int cell(float x){return (int)Math.floor(x/STEP);}
    private static long key(float x,float y,float z){return SeamJoin.key(cell(x),cell(y),cell(z));}
    private static long key(float[] p){return key(p[0],p[1],p[2]);}
    int revision(){return revision;}
    boolean empty(float[] p){return cleared.contains(key(p));}
    void clear(){votes.clear();cleared.clear();revision=0;lastFrame=0;}
    static boolean reliable(DepthFrame f,DepthQuality.Result q,int i){
        if(q.points[i]==null||q.tentative[i])return false;
        int x=i%8,y=i/8,d=f.mm[i],count=0;
        int tol=Math.max(18,Math.round(d*.04f));
        for(int dy=-1;dy<=1;dy++)for(int dx=-1;dx<=1;dx++){
            if((dx==0&&dy==0)||x+dx<0||x+dx>=8||y+dy<0||y+dy>=8)continue;
            int k=(y+dy)*8+x+dx;
            if(q.points[k]!=null&&!q.tentative[k]&&Math.abs(f.mm[k]-d)<=tol&&ScanMap.dot(q.normals[i],q.normals[k])>=.80f)count++;
        }
        return count>=2;
    }
    static boolean crosses(float[] camera,float[] hit,float[] surface,float tolerance){
        float[] ray=ScanMap.sub(hit,camera),d=ScanMap.sub(surface,camera);
        float length=ScanMap.norm(ray);if(length<.1f)return false;
        float along=ScanMap.dot(d,ray)/length;
        if(along<.1f||along>length-Math.max(.025f,length*.04f))return false;
        return Math.max(0,ScanMap.dot(d,d)-along*along)<=tolerance*tolerance;
    }
    /** Each cell gets at most one vote per frame. Actual surface hits cancel
     * pending negative evidence, or reopen a cleared cell after three views. */
    void observe(float[] camera,float[][] raw,boolean[] reliable,long ns,Predicate<float[]> nearGeometry){
        if(lastFrame!=0&&ns-lastFrame<INTERVAL)return;
        lastFrame=ns;
        HashSet<Long> hits=new HashSet<>(),rays=new HashSet<>();
        for(int i=0;i<raw.length;i++)if(raw[i]!=null&&reliable[i]){
            long k=key(raw[i]);hits.add(k);
            if(cleared.contains(k)){
                Evidence e=votes.get(k);
                if(e==null||!e.positive){e=new Evidence(true);votes.put(k,e);}
                if(e.add(camera,ns)){cleared.remove(k);votes.remove(k);revision++;}
            }else votes.remove(k);
        }
        float[] sample=new float[3];
        for(int i=0;i<raw.length;i++){
            if(raw[i]==null||!reliable[i])continue;
            float[] ray=ScanMap.sub(raw[i],camera);float length=ScanMap.norm(ray);
            if(length<.16f)continue;
            float end=length-Math.max(.025f,length*.04f);
            for(float d=.13f;d<end;d+=STEP*.45f){
                float t=d/length;
                for(int j=0;j<3;j++)sample[j]=camera[j]+ray[j]*t;
                long k=key(sample);
                if(hits.contains(k)||!rays.add(k))continue;
                if(cleared.contains(k)){votes.remove(k);continue;}
                if(!nearGeometry.test(sample))continue;
                Evidence e=votes.get(k);
                if(e==null){
                    if(votes.size()>=LIMIT||cleared.size()>=LIMIT)continue;
                    e=new Evidence(false);votes.put(k,e);
                }
                if(e.add(camera,ns)){cleared.add(k);votes.remove(k);revision++;}
            }
        }
        if(votes.size()>LIMIT/2)votes.entrySet().removeIf(e->ns-e.getValue().last>TIMEOUT);
    }
    View snapshot(){return new View(new HashSet<>(cleared));}
    static final class View {
        static final View EMPTY=new View(Collections.emptySet());
        final Set<Long> cells;
        View(Set<Long> cells){this.cells=cells;}
        boolean empty(float x,float y,float z){return !cells.isEmpty()&&cells.contains(key(x,y,z));}
        boolean empty(float[] p){return empty(p[0],p[1],p[2]);}
        boolean intersects(float[] mesh,int at){
            // Sample the whole triangle, not just its three vertices: false
            // planar bridges can have entirely valid endpoints.
            if(cells.isEmpty())return false;
            float[] a=SeamJoin.v(mesh,at),b=SeamJoin.v(mesh,at+4),c=SeamJoin.v(mesh,at+8);
            float max=Math.max(ScanMap.distance(a,b),Math.max(ScanMap.distance(a,c),ScanMap.distance(b,c)));
            int n=Math.max(2,Math.min(32,(int)Math.ceil(max/(STEP*.55f))));
            int bad=0;
            for(int i=0;i<=n;i++)for(int j=0;j<=n-i;j++){
                float u=i/(float)n,v=j/(float)n,w=1-u-v;
                if(empty(w*a[0]+u*b[0]+v*c[0],w*a[1]+u*b[1]+v*c[1],w*a[2]+u*b[2]+v*c[2])){
                    if(i==0&&j==0||i==n||j==n||++bad>=2)return true;
                }
            }
            return false;
        }
        private static long edge(int a,int b){return ((long)Math.min(a,b)<<32)|(Math.max(a,b)&0xffffffffL);}
        private static float[] midpoint(float[] a,float[] b){
            return new float[]{(a[0]+b[0])*.5f,(a[1]+b[1])*.5f,(a[2]+b[2])*.5f,(a[3]+b[3])*.5f,Math.min(a[4],b[4])};
        }
        // Split shared edges of only the affected faces and their neighbours.
        // This local conforming refinement limits the amount of valid surface
        // removed, without introducing T junctions in the surviving mesh.
        private Trim split(float[] mesh,float[] coverage){
            MeshPolish.Topology t=new MeshPolish.Topology(mesh);
            HashSet<Long> marked=new HashSet<>();
            for(int i=0;i<mesh.length;i+=12){
                if((i&4095)==0&&Thread.currentThread().isInterrupted())return new Trim(mesh,coverage);
                if(!intersects(mesh,i))continue;
                int at=i/4;
                for(int j=0;j<3;j++){
                    int a=t.index[at+j],b=t.index[at+(j+1)%3];
                    if(ScanMap.distance(t.vertices.get(a).p,t.vertices.get(b).p)>STEP*1.30f)marked.add(edge(a,b));
                }
            }
            if(marked.isEmpty())return new Trim(mesh,coverage);
            int faces=mesh.length/12;
            for(int i=0;i<t.index.length;i+=3)for(int j=0;j<3;j++)
                if(marked.contains(edge(t.index[i+j],t.index[i+(j+1)%3])))faces++;
            if(faces>100000)return new Trim(mesh,coverage);
            float[] result=new float[faces*12],grade=coverage==null?null:new float[faces*3];
            int out=0;
            final int[][] patterns={{0,1,2},{0,3,2,3,1,2},{1,4,0,4,2,0},
                {3,1,4,0,3,2,3,4,2},{2,5,1,5,0,1},{5,0,3,2,5,1,5,3,1},
                {4,2,5,1,4,0,4,5,0},{0,3,5,3,1,4,5,4,2,3,4,5}};
            for(int i=0;i<t.index.length;i+=3){
                int a=t.index[i],b=t.index[i+1],c=t.index[i+2];
                int mask=(marked.contains(edge(a,b))?1:0)|(marked.contains(edge(b,c))?2:0)|(marked.contains(edge(c,a))?4:0);
                if(mask==0){
                    System.arraycopy(mesh,i*4,result,out,12);
                    for(int j=0;j<3;j++)System.arraycopy(t.vertices.get(t.index[i+j]).p,0,result,out+j*4,3);
                    if(grade!=null)System.arraycopy(coverage,i,grade,out/4,3);
                    out+=12;continue;
                }
                float[][] v=new float[6][];
                for(int j=0;j<3;j++){
                    float[] p=t.vertices.get(t.index[i+j]).p;
                    v[j]=new float[]{p[0],p[1],p[2],mesh[(i+j)*4+3],coverage==null?0:coverage[i+j]};
                }
                if((mask&1)!=0)v[3]=midpoint(v[0],v[1]);
                if((mask&2)!=0)v[4]=midpoint(v[1],v[2]);
                if((mask&4)!=0)v[5]=midpoint(v[2],v[0]);
                for(int j:patterns[mask]){
                    System.arraycopy(v[j],0,result,out,4);
                    if(grade!=null)grade[out/4]=v[j][4];out+=4;
                }
            }
            return new Trim(result,grade);
        }
        Trim trim(float[] mesh,float[] coverage){
            if(cells.isEmpty()||mesh.length==0)return new Trim(mesh,coverage);
            boolean conflict=false;
            for(int i=0;i<mesh.length;i+=12)if(intersects(mesh,i)){conflict=true;break;}
            if(!conflict)return new Trim(mesh,coverage);
            for(int pass=0;pass<3;pass++){
                Trim refined=split(mesh,coverage);
                if(refined.mesh==mesh)break;
                mesh=refined.mesh;coverage=refined.coverage;
            }
            float[] out=new float[mesh.length],grade=coverage==null?null:new float[coverage.length];int size=0;
            for(int i=0;i<mesh.length;i+=12){
                if((i&4095)==0&&Thread.currentThread().isInterrupted())return new Trim(mesh,coverage);
                if(intersects(mesh,i))continue;
                System.arraycopy(mesh,i,out,size,12);
                if(grade!=null)System.arraycopy(coverage,i/4,grade,size/4,3);
                size+=12;
            }
            if(size==mesh.length)return new Trim(mesh,coverage);
            return new Trim(Arrays.copyOf(out,size),grade==null?null:Arrays.copyOf(grade,size/4));
        }
    }
    static final class Trim {
        final float[] mesh,coverage;
        Trim(float[] mesh,float[] coverage){this.mesh=mesh;this.coverage=coverage;}
    }
}
