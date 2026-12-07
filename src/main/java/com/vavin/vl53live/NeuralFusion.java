package com.vavin.vl53live;

import java.util.*;

/** Multi-view metric depth fusion, independent of ONNX. */
final class NeuralFusion {
    static final int MAX_VIEWS=96,W=128,H=96;
    static int budget(double area,float[] xyz,int available){
        if(available<=0)return 0;
        float[] lo={Float.POSITIVE_INFINITY,Float.POSITIVE_INFINITY,Float.POSITIVE_INFINITY};
        float[] hi={Float.NEGATIVE_INFINITY,Float.NEGATIVE_INFINITY,Float.NEGATIVE_INFINITY};
        for(int i=0;i<xyz.length;i+=3)for(int j=0;j<3;j++){
            lo[j]=Math.min(lo[j],xyz[i+j]);hi[j]=Math.max(hi[j],xyz[i+j]);
        }
        double extent=xyz.length>=3?ScanMap.distance(lo,hi):0;
        int target=(int)Math.ceil(12+60*Math.max(0,area)+28*extent);
        return Math.min(available,Math.min(MAX_VIEWS,Math.max(12,target)));
    }
    static boolean independent(PhotoMesh.Frame a,PhotoMesh.Frame b){
        float baseline=ScanMap.distance(a.t,b.t);
        return baseline>=.020f||(baseline>=.010f&&PoseGate.angle(a.q,b.q)>=5);
    }
    static ArrayList<PhotoMesh.Frame> select(List<PhotoMesh.Frame> source,int count,float[] xyz){
        if(source.size()<=count)return new ArrayList<>(source);
        // Prefer coverage of distinct physical regions before redundant views.
        int n=source.size(),stride=Math.max(1,(xyz.length/3+255)/256);
        int samples=(xyz.length/3+stride-1)/stride;
        if(samples==0)return PhotoMesh.select(source,count);
        BitSet[] visible=new BitSet[n];int[] hits=new int[samples];float[] projection=new float[3];
        float maxSharp=1;
        for(int i=0;i<n;i++){
            PhotoMesh.Frame f=source.get(i);visible[i]=new BitSet(samples);maxSharp=Math.max(maxSharp,f.sharpness);
            for(int j=0,k=0;j<xyz.length;j+=stride*3,k++){
                if(f.project(xyz[j],xyz[j+1],xyz[j+2],projection)&&projection[2]<1.8f)visible[i].set(k);
            }
        }
        boolean[] used=new boolean[n];float[] closest=new float[n];Arrays.fill(closest,.30f);
        ArrayList<PhotoMesh.Frame> out=new ArrayList<>();
        while(out.size()<count){
            int best=-1;float score=-1;
            for(int i=0;i<n;i++)if(!used[i]){
                float gain=0;
                for(int j=visible[i].nextSetBit(0);j>=0;j=visible[i].nextSetBit(j+1))gain+=hits[j]<3?1f/(1+hits[j]):.08f;
                float value=(gain/Math.max(1,samples)+.12f*Math.min(1,closest[i]/.15f))*(.85f+.15f*source.get(i).sharpness/maxSharp);
                if(value>score){best=i;score=value;}
            }
            if(best<0)break;
            PhotoMesh.Frame f=source.get(best);used[best]=true;out.add(f);
            for(int j=visible[best].nextSetBit(0);j>=0;j=visible[best].nextSetBit(j+1))hits[j]++;
            for(int i=0;i<n;i++)if(!used[i])closest[i]=Math.min(closest[i],PhotoMesh.poseDistance(f,source.get(i)));
        }
        out.sort(Comparator.comparingLong(f->f.ts));return out;
    }
    static final class Vote {
        final PhotoMesh.Frame frame;final float value,weight;
        Vote(PhotoMesh.Frame frame,float value,float weight){this.frame=frame;this.value=value;this.weight=weight;}
    }
    static float consensus(ArrayList<Vote> votes,float tolerance,float limit){
        if(votes.size()<3)return Float.NaN;
        votes.sort(Comparator.comparingDouble(v->v.value));
        float total=0;for(Vote v:votes)total+=v.weight;
        if(total<=0)return Float.NaN;
        float acc=0,median=votes.get(0).value;
        for(Vote v:votes){acc+=v.weight;if(acc>=total*.5f){median=v.value;break;}}
        ArrayList<Vote> accepted=new ArrayList<>();float supported=0,sum=0,sw=0;
        for(Vote v:votes)if(Math.abs(v.value-median)<=tolerance){
            supported+=v.weight;
            float e=(v.value-median)/Math.max(.001f,tolerance*.5f),w=v.weight/(1+e*e);
            sum+=w*v.value;sw+=w;accepted.add(v);
        }
        if(supported<total*.66f||sw<.045f)return Float.NaN;
        accepted.sort((a,b)->Float.compare(b.weight,a.weight));
        ArrayList<PhotoMesh.Frame> distinct=new ArrayList<>();
        for(Vote v:accepted){
            boolean unique=true;for(PhotoMesh.Frame a:distinct)if(!independent(a,v.frame)){unique=false;break;}
            if(unique)distinct.add(v.frame);
        }
        return distinct.size()<3?Float.NaN:ScanMap.clamp(sum/sw,-limit,limit);
    }
    static final class Support {
        final float[] xyz,coverage;
        final HashMap<Long,ArrayList<Integer>> grid=new HashMap<>();
        static int cell(float x){return (int)Math.floor(x/.025f);}
        Support(float[] xyz,float[] coverage){
            this.xyz=xyz;this.coverage=coverage;
            for(int i=0;i<xyz.length/3;i++){
                int k=i*3;
                grid.computeIfAbsent(SeamJoin.key(cell(xyz[k]),cell(xyz[k+1]),cell(xyz[k+2])),a->new ArrayList<>()).add(i);
            }
        }
        float[] nearest(float[] p){
            float best=.075f*.075f,grade=0;
            int x=cell(p[0]),y=cell(p[1]),z=cell(p[2]);
            for(int dx=-2;dx<=2;dx++)for(int dy=-2;dy<=2;dy++)for(int dz=-2;dz<=2;dz++){
                ArrayList<Integer> a=grid.get(SeamJoin.key(x+dx,y+dy,z+dz));if(a==null)continue;
                for(int i:a){
                    int k=i*3;float u=xyz[k]-p[0],v=xyz[k+1]-p[1],w=xyz[k+2]-p[2],d=u*u+v*v+w*w;
                    if(d<best){best=d;grade=coverage[i];}
                }
            }
            return new float[]{(float)Math.sqrt(best),grade};
        }
    }
    static final class View {
        final PhotoMesh.Frame frame;final float[] depth,quality,zbuf;
        View(PhotoMesh.Frame f,float[] d,float[] q,float[] z){frame=f;depth=d;quality=q;zbuf=z;}
        static float x(int i){return (i+.5f)*PhotoMesh.W/W-.5f;}
        static float y(int i){return (i+.5f)*PhotoMesh.H/H-.5f;}
        boolean sample(float x,float y,float[] out){
            float u=(x+.5f)*W/PhotoMesh.W-.5f,v=(y+.5f)*H/PhotoMesh.H-.5f;
            int i=(int)Math.floor(u),j=(int)Math.floor(v);
            if(i<0||j<0||i>=W-1||j>=H-1)return false;
            int k=j*W+i;float a=depth[k],b=depth[k+1],c=depth[k+W],d=depth[k+W+1];
            if(!(a>0&&b>0&&c>0&&d>0))return false;
            float min=Math.min(Math.min(a,b),Math.min(c,d)),max=Math.max(Math.max(a,b),Math.max(c,d));
            if(max-min>Math.max(.025f,min*.045f))return false;
            u-=i;v-=j;out[0]=(a*(1-u)+b*u)*(1-v)+(c*(1-u)+d*u)*v;
            out[1]=Math.min(Math.min(quality[k],quality[k+1]),Math.min(quality[k+W],quality[k+W+1]));
            return out[1]>0;
        }
    }
    static long edge(int a,int b){return ((long)Math.min(a,b)<<32)|(Math.max(a,b)&0xffffffffL);}
    static final class Edge {
        final int a,b,c;int count=1;
        Edge(int a,int b,int c){this.a=a;this.b=b;this.c=c;}
    }
    static float[][] inward(MeshPolish.Topology t){
        HashMap<Long,Edge> edges=new HashMap<>();
        for(int i=0;i<t.index.length;i+=3)for(int j=0;j<3;j++){
            int a=t.index[i+j],b=t.index[i+(j+1)%3],c=t.index[i+(j+2)%3];if(a==b)continue;
            long k=edge(a,b);Edge old=edges.get(k);
            if(old==null)edges.put(k,new Edge(a,b,c));else old.count++;
        }
        float[][] out=new float[t.vertices.size()][];
        for(Edge e:edges.values())if(e.count==1){
            float[] a=t.vertices.get(e.a).p,b=t.vertices.get(e.b).p,c=t.vertices.get(e.c).p,d=ScanMap.sub(b,a);
            if(!ScanMap.normalize(d))continue;
            float[] v=ScanMap.sub(c,a);v=ScanMap.sub(v,SeamJoin.scale(d,ScanMap.dot(v,d)));
            if(!ScanMap.normalize(v))continue;
            for(int i:new int[]{e.a,e.b}){
                if(out[i]==null)out[i]=new float[3];
                for(int j=0;j<3;j++)out[i][j]+=v[j];
            }
        }
        for(int i=0;i<out.length;i++)if(out[i]!=null){
            float[] n=t.vertices.get(i).n;
            out[i]=ScanMap.sub(out[i],SeamJoin.scale(n,ScanMap.dot(out[i],n)));
            if(!ScanMap.normalize(out[i]))out[i]=null;
        }
        return out;
    }
    static float[] smooth(MeshPolish.Topology t,float[] raw,float[][] inward,boolean boundary){
        float[] current=raw.clone();
        for(int pass=0;pass<3;pass++){
            float[] next=current.clone();
            for(int i=0;i<raw.length;i++){
                if(!Float.isFinite(raw[i]))continue;
                MeshPolish.Vertex v=t.vertices.get(i);float sum=raw[i]*2,sw=2;
                for(int j:v.adjacent){
                    if(!Float.isFinite(current[j])||ScanMap.distance(v.p,t.vertices.get(j).p)>.045f)continue;
                    float cos=ScanMap.dot(v.n,t.vertices.get(j).n);
                    if(Math.abs(cos)<.75f)continue;
                    if(boundary&&(inward[i]==null||inward[j]==null||ScanMap.dot(inward[i],inward[j])<.65f))continue;
                    float d=current[j]*(boundary||cos>=0?1:-1);
                    if(Math.abs(d-raw[i])>.015f)continue;
                    sum+=d;sw++;
                }
                next[i]=sw>2?sum/sw:raw[i]*.5f;
            }
            current=next;
        }
        return current;
    }
    static final class Result {
        final float[] mesh;final int moved,contour,added,candidates;
        Result(float[] mesh,int moved,int contour,int added,int candidates){this.mesh=mesh;this.moved=moved;this.contour=contour;this.added=added;this.candidates=candidates;}
    }
    static Result refine(float[] mesh,List<View> views,Support support,Runnable afterMove){
        MeshPolish.Topology t=new MeshPolish.Topology(mesh);t.normals();
        int n=t.vertices.size();
        float[][] inward=inward(t);
        float[] depth=new float[n],contour=new float[n],limits=new float[n];Arrays.fill(depth,Float.NaN);Arrays.fill(contour,Float.NaN);
        float[] proj=new float[3],sample=new float[2],p2=new float[3],s2=new float[2];
        ArrayList<Vote> votes=new ArrayList<>(),edges=new ArrayList<>();
        for(int i=0;i<n;i++){
            if((i&127)==0&&Thread.currentThread().isInterrupted())return new Result(mesh,0,0,0,0);
            MeshPolish.Vertex v=t.vertices.get(i);float[] physical=support.nearest(v.p);
            float max=physical[0]<=.009f?(physical[1]>=.75f?.003f:.006f):physical[0]<.022f?.010f:.022f;
            limits[i]=max;
            votes.clear();edges.clear();
            for(View view:views){
                PhotoMesh.Frame fr=view.frame;
                if(!PhotoMesh.visible(fr,view.zbuf,v.p,proj)||!view.sample(proj[0],proj[1],sample))continue;
                float[] ray=ScanMap.sub(v.p,fr.t);
                float cos=Math.abs(ScanMap.dot(ray,v.n))/Math.max(.001f,ScanMap.norm(ray));
                if(cos<.45f)continue;
                float residual=sample[0]-proj[2],weight=sample[1]*cos*cos;
                if(Math.abs(residual)<=.065f)votes.add(new Vote(fr,residual*ScanMap.dot(ray,v.n)/proj[2],weight));
                if(inward[i]==null||physical[0]<.012f||residual<.045f||cos<.65f)continue;
                for(float step=.004f;step<=.0241f;step+=.004f){
                    float[] p=ScanMap.sum(v.p,SeamJoin.scale(inward[i],step));
                    if(!fr.project(p[0],p[1],p[2],p2)||!view.sample(p2[0],p2[1],s2)||Math.abs(s2[0]-p2[2])>.015f)continue;
                    if(support.nearest(p)[0]>.022f)continue;
                    edges.add(new Vote(fr,step,Math.min(weight,s2[1])));break;
                }
            }
            depth[i]=consensus(votes,.012f,max);contour[i]=consensus(edges,.009f,.018f);
            if(Float.isFinite(contour[i])&&contour[i]>.001f)depth[i]=Float.NaN;
        }
        depth=smooth(t,depth,inward,false);contour=smooth(t,contour,inward,true);
        float[][] next=new float[n][];int candidates=0;
        for(int i=0;i<n;i++){
            MeshPolish.Vertex v=t.vertices.get(i);next[i]=v.p;
            if(Float.isFinite(contour[i])&&contour[i]>.001f&&inward[i]!=null)next[i]=ScanMap.sum(v.p,SeamJoin.scale(inward[i],contour[i]));
            else if(Float.isFinite(depth[i])&&Math.abs(depth[i])>.0003f)next[i]=ScanMap.sum(v.p,SeamJoin.scale(v.n,ScanMap.clamp(depth[i],-limits[i],limits[i])));
            if(next[i]!=v.p)candidates++;
        }
        MeshPolish.protect(t,next);
        int moved=0,edgeCount=0;
        for(int i=0;i<n;i++)if(next[i]!=t.vertices.get(i).p){
            moved++;if(Float.isFinite(contour[i])&&contour[i]>.001f)edgeCount++;
            t.vertices.get(i).p=next[i];
        }
        float[] out=mesh;
        if(moved>0){
            t.normals();out=mesh.clone();
            for(int i=0;i<t.index.length;i++){
                MeshPolish.Vertex v=t.vertices.get(t.index[i]);
                System.arraycopy(v.p,0,out,i*4,3);
                out[i*4+3]=.70f+.30f*Math.abs(v.n[0]*.36f+v.n[1]*.8f+v.n[2]*.48f);
            }
        }
        afterMove.run();
        float[] filled=fill(out,views,support);
        return new Result(filled,moved,edgeCount,(filled.length-out.length)/12,candidates);
    }
    // Require measured surface on both sides of both image axes. A silhouette
    // or a gap between foreground and background is not a recoverable hole.
    static boolean bracketed(View v,int x,int y,float z){
        int good=0;
        for(int d=0;d<4;d++){
            int dx=d==0?1:d==1?-1:0,dy=d==2?1:d==3?-1:0;
            for(int r=1;r<=7;r++){
                int a=x+dx*r,b=y+dy*r;if(a<0||a>=W||b<0||b>=H)break;
                float depth=PhotoMesh.depthAt(v.zbuf,View.x(a),View.y(b));
                if(!Float.isFinite(depth))continue;
                if(Math.abs(depth-z)<=Math.max(.018f,z*.035f))good++;
                break;
            }
        }
        return good==4;
    }
    static boolean agrees(float[] p,View origin,List<View> views,float confidence){
        ArrayList<Vote> votes=new ArrayList<>();float[] proj=new float[3],sample=new float[2];
        votes.add(new Vote(origin.frame,0,confidence));
        for(View other:views){
            if(other==origin||!independent(origin.frame,other.frame))continue;
            if(!other.frame.project(p[0],p[1],p[2],proj)||!other.sample(proj[0],proj[1],sample))continue;
            float z=PhotoMesh.depthAt(other.zbuf,proj[0],proj[1]);
            if(Float.isFinite(z)&&z<proj[2]-.018f)continue;
            votes.add(new Vote(other.frame,sample[0]-proj[2],sample[1]));
        }
        float d=consensus(votes,.012f,.065f);return Float.isFinite(d)&&Math.abs(d)<=.010f;
    }
    static long patchKey(float[] p){
        return SeamJoin.key((int)Math.floor(p[0]/.006f),(int)Math.floor(p[1]/.006f),(int)Math.floor(p[2]/.006f));
    }
    static float[] fill(float[] mesh,List<View> views,Support support){
        if(views.size()<3)return mesh;
        double maxArea=SurfaceMesh.area(mesh)*.18,area=0;
        int limit=Math.min(9000,Math.max(64,mesh.length/12)),size=0;
        float[] extra=new float[limit*12];HashSet<Long> used=new HashSet<>();
        for(View v:views){
            if(Thread.currentThread().isInterrupted())return mesh;
            // Recompute visibility after vertex correction and previously added
            // patches, so that later cameras never fill an already covered hole.
            float[] current=Arrays.copyOf(mesh,mesh.length+size);
            System.arraycopy(extra,0,current,mesh.length,size);
            View local=new View(v.frame,v.depth,v.quality,PhotoMesh.depthBuffer(current,v.frame));
            float[][] nodes=new float[W*H][];boolean[] missing=new boolean[W*H];
            for(int y=1;y<H-1;y++)for(int x=1;x<W-1;x++){
                int k=y*W+x;float z=v.depth[k];
                if(z<=0||v.quality[k]<.025f||Float.isFinite(PhotoMesh.depthAt(local.zbuf,View.x(x),View.y(y))))continue;
                if(!bracketed(local,x,y,z))continue;
                float[] p=v.frame.unproject(View.x(x),View.y(y),z);
                if(support.nearest(p)[0]>.035f||!agrees(p,v,views,v.quality[k]))continue;
                missing[k]=true;nodes[k]=p;
            }
            for(int y=1;y<H-1;y++)for(int x=1;x<W-1;x++){
                int k=y*W+x;if(missing[k])continue;
                boolean near=false;for(int dy=-1;dy<=1;dy++)for(int dx=-1;dx<=1;dx++)if(missing[k+dy*W+dx])near=true;
                if(!near)continue;
                float z=PhotoMesh.depthAt(local.zbuf,View.x(x),View.y(y));
                if(Float.isFinite(z)&&v.depth[k]>0&&Math.abs(z-v.depth[k])<.018f)nodes[k]=v.frame.unproject(View.x(x),View.y(y),z);
            }
            HashSet<Long> addedHere=new HashSet<>();
            for(int y=1;y<H-2;y++)for(int x=1;x<W-2;x++){
                int k=y*W+x;
                for(int[] tri:new int[][]{{k,k+1,k+W},{k+1,k+W+1,k+W}}){
                    float[] a=nodes[tri[0]],b=nodes[tri[1]],c=nodes[tri[2]];
                    if(a==null||b==null||c==null||(!missing[tri[0]]&&!missing[tri[1]]&&!missing[tri[2]]))continue;
                    if(Math.max(ScanMap.distance(a,b),Math.max(ScanMap.distance(b,c),ScanMap.distance(c,a)))>.018f)continue;
                    float[] normal=ScanMap.cross(ScanMap.sub(b,a),ScanMap.sub(c,a));double ar=ScanMap.norm(normal)*.5;
                    if(ar<1e-8||area+ar>maxArea||size+12>extra.length)continue;
                    float[] center=SeamJoin.scale(ScanMap.sum(a,ScanMap.sum(b,c)),1f/3);
                    long key=patchKey(center);if(used.contains(key))continue;
                    if(ScanMap.dot(normal,ScanMap.sub(v.frame.t,center))<0){float[] tmp=b;b=c;c=tmp;}
                    for(float[] p:new float[][]{a,b,c}){System.arraycopy(p,0,extra,size,3);extra[size+3]=.85f;size+=4;}
                    addedHere.add(key);area+=ar;
                }
            }
            used.addAll(addedHere);
            if(size+12>extra.length||area>=maxArea*.99)break;
        }
        if(size==0)return mesh;
        float[] out=Arrays.copyOf(mesh,mesh.length+size);System.arraycopy(extra,0,out,mesh.length,size);return out;
    }
}
