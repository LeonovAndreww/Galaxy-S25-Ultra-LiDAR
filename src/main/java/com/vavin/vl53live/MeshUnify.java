package com.vavin.vl53live;
import java.util.*;

/** Final, indexed boundary repair. Never joins distant components merely to
 * make a single connected object; actual gaps in the observations remain. */
final class MeshUnify {
    private static final float WELD=.004f, GAP=.026f, CELL=.045f;
    private static int cell(float x){return (int)Math.floor(x/CELL);}
    private static long key(float[] p){return SeamJoin.key(cell(p[0]),cell(p[1]),cell(p[2]));}
    private static long edge(int a,int b){return ((long)Math.min(a,b)<<32)|(Math.max(a,b)&0xffffffffL);}
    private static final class Edge {
        int a,b,c,count=1;
        Edge(int a,int b,int c){this.a=a;this.b=b;this.c=c;}
    }
    private static ArrayList<Edge> boundary(MeshPolish.Topology t){
        HashMap<Long,Edge> map=new HashMap<>();
        for(int i=0;i<t.index.length;i+=3) for(int j=0;j<3;j++){
            int a=t.index[i+j],b=t.index[i+(j+1)%3],c=t.index[i+(j+2)%3];
            if(a==b||b==c||c==a) continue;
            long k=edge(a,b);Edge old=map.get(k);
            if(old==null)map.put(k,new Edge(a,b,c));else old.count++;
        }
        ArrayList<Edge> out=new ArrayList<>();
        for(Edge e:map.values())if(e.count==1)out.add(e);
        out.sort(Comparator.comparingLong(e->edge(e.a,e.b)));
        return out;
    }
    private static final class Output {
        float[] data;int size;
        final HashSet<String> faces=new HashSet<>();
        final HashMap<Long,Integer> edges=new HashMap<>();
        Output(int n){data=new float[Math.max(12,n)];}
        boolean add(int a,int b,int c,float[][] p,boolean guard){
            if(a==b||a==c||b==c)return false;
            if(ScanMap.norm(ScanMap.cross(ScanMap.sub(p[b],p[a]),ScanMap.sub(p[c],p[a])))<1e-8f)return false;
            int[] sorted={a,b,c};Arrays.sort(sorted);
            String face=sorted[0]+":"+sorted[1]+":"+sorted[2];
            if(faces.contains(face))return false;
            long[] keys={edge(a,b),edge(b,c),edge(c,a)};
            if(guard)for(long k:keys)if(edges.getOrDefault(k,0)>=2)return false;
            faces.add(face);for(long k:keys)edges.merge(k,1,Integer::sum);
            if(size+12>data.length)data=Arrays.copyOf(data,Math.max(size+12,data.length*2));
            for(int i:new int[]{a,b,c}){System.arraycopy(p[i],0,data,size,3);data[size+3]=.85f;size+=4;}
            return true;
        }
        float[] result(){return Arrays.copyOf(data,size);}
    }
    private static float[][] positions(MeshPolish.Topology t){
        float[][] p=new float[t.vertices.size()][];
        for(int i=0;i<p.length;i++)p[i]=t.vertices.get(i).p;
        return p;
    }
    private static HashMap<Long,ArrayList<Integer>> index(float[][] p,boolean[] include){
        HashMap<Long,ArrayList<Integer>> out=new HashMap<>();
        for(int i=0;i<p.length;i++)if(include[i])out.computeIfAbsent(key(p[i]),k->new ArrayList<>()).add(i);
        return out;
    }
    private static ArrayList<Integer> near(HashMap<Long,ArrayList<Integer>> grid,float[] p,int reach){
        ArrayList<Integer> out=new ArrayList<>();
        int x=cell(p[0]),y=cell(p[1]),z=cell(p[2]);
        for(int a=-reach;a<=reach;a++)for(int b=-reach;b<=reach;b++)for(int c=-reach;c<=reach;c++){
            ArrayList<Integer> list=grid.get(SeamJoin.key(x+a,y+b,z+c));if(list!=null)out.addAll(list);
        }
        return out;
    }
    private static boolean[] boundaryVertices(MeshPolish.Topology t,ArrayList<Edge> edges){
        boolean[] b=new boolean[t.vertices.size()];for(Edge e:edges)b[e.a]=b[e.b]=true;return b;
    }
    private static float[] weld(float[] mesh){
        MeshPolish.Topology t=new MeshPolish.Topology(mesh);t.normals();
        float[][] p=positions(t);
        boolean[] boundary=boundaryVertices(t,boundary(t));
        HashMap<Long,ArrayList<Integer>> grid=index(p,boundary);
        int[] remap=new int[p.length];for(int i=0;i<p.length;i++)remap[i]=i;
        for(int i=0;i<p.length;i++){
            if(!boundary[i]||remap[i]!=i)continue;
            int best=-1;float min=WELD;
            MeshPolish.Vertex v=t.vertices.get(i);
            for(int j:near(grid,p[i],1)){
                if(j<=i||remap[j]!=j||v.adjacent.contains(j))continue;
                if(Math.abs(ScanMap.dot(v.n,t.vertices.get(j).n))<.70f)continue;
                float d=ScanMap.distance(p[i],p[j]);if(d<min){min=d;best=j;}
            }
            if(best<0)continue;
            float[] mid=SeamJoin.mix(p[i],p[best],.5f);
            boolean valid=true;
            for(int k:new int[]{i,best})for(int at:t.vertices.get(k).faces){
                float[][] a=new float[3][];
                for(int l=0;l<3;l++){int id=remap[t.index[at+l]];a[l]=(id==i||id==best)?mid:p[id];}
                float[] old=t.faceNormal(at),next=ScanMap.cross(ScanMap.sub(a[1],a[0]),ScanMap.sub(a[2],a[0]));
                if(ScanMap.dot(old,next)<.30f*ScanMap.dot(old,old)){valid=false;break;}
            }
            if(valid){p[i]=mid;remap[best]=i;}
        }
        Output out=new Output(mesh.length);
        for(int i=0;i<t.index.length;i+=3)out.add(remap[t.index[i]],remap[t.index[i+1]],remap[t.index[i+2]],p,false);
        return out.result();
    }
    private static float[] splitJunctions(float[] mesh){
        MeshPolish.Topology t=new MeshPolish.Topology(mesh);t.normals();float[][] p=positions(t);
        ArrayList<Edge> edges=boundary(t);
        HashMap<Long,ArrayList<Integer>> grid=index(p,boundaryVertices(t,edges));
        HashMap<Long,Integer> split=new HashMap<>();
        for(Edge e:edges){
            float[] d=ScanMap.sub(p[e.b],p[e.a]);float len=ScanMap.dot(d,d);
            if(len<.012f*.012f)continue;
            int best=-1;float error=.0035f;
            for(int j:near(grid,SeamJoin.mix(p[e.a],p[e.b],.5f),2)){
                if(j==e.a||j==e.b||j==e.c||t.vertices.get(e.a).adjacent.contains(j)||t.vertices.get(e.b).adjacent.contains(j))continue;
                if(Math.abs(ScanMap.dot(t.vertices.get(e.a).n,t.vertices.get(j).n))<.75f)continue;
                float u=ScanMap.dot(ScanMap.sub(p[j],p[e.a]),d)/len;if(u<.12f||u>.88f)continue;
                float gap=ScanMap.distance(p[j],SeamJoin.mix(p[e.a],p[e.b],u));
                if(gap<error){error=gap;best=j;}
            }
            if(best>=0)split.put(edge(e.a,e.b),best);
        }
        Output out=new Output(mesh.length);
        for(int i=0;i<t.index.length;i+=3){
            boolean done=false;
            for(int j=0;j<3;j++){
                int a=t.index[i+j],b=t.index[i+(j+1)%3],c=t.index[i+(j+2)%3];
                Integer k=split.get(edge(a,b));if(k==null)continue;
                float[] old=t.faceNormal(i);
                float[] n1=ScanMap.cross(ScanMap.sub(p[k],p[a]),ScanMap.sub(p[c],p[a]));
                float[] n2=ScanMap.cross(ScanMap.sub(p[b],p[k]),ScanMap.sub(p[c],p[k]));
                if(ScanMap.dot(n1,old)<=0||ScanMap.dot(n2,old)<=0)continue;
                out.add(a,k,c,p,false);out.add(k,b,c,p,false);done=true;break;
            }
            if(!done)out.add(t.index[i],t.index[i+1],t.index[i+2],p,false);
        }
        return out.result();
    }
    private static float[] outward(Edge e,float[][] p){
        float[] d=ScanMap.sub(p[e.b],p[e.a]);float[] m=SeamJoin.mix(p[e.a],p[e.b],.5f);
        float[] in=ScanMap.sub(p[e.c],m);
        return ScanMap.sub(SeamJoin.scale(d,ScanMap.dot(in,d)/Math.max(1e-10f,ScanMap.dot(d,d))),in);
    }
    private static final class Pair {
        int a,b,c,d;float score;
        Pair(int a,int b,int c,int d,float score){this.a=a;this.b=b;this.c=c;this.d=d;this.score=score;}
    }
    private static Pair candidate(Edge a,Edge b,float[][] p,MeshPolish.Topology t){
        if(a.a==b.a||a.a==b.b||a.b==b.a||a.b==b.b)return null;
        float[] da=ScanMap.sub(p[a.b],p[a.a]),db=ScanMap.sub(p[b.b],p[b.a]);
        float la=ScanMap.norm(da),lb=ScanMap.norm(db);
        if(la<.003f||lb<.003f||Math.min(la,lb)<.55f*Math.max(la,lb)||Math.abs(ScanMap.dot(da,db))<.80f*la*lb)return null;
        boolean rev=ScanMap.distance(p[a.a],p[b.b])+ScanMap.distance(p[a.b],p[b.a])<ScanMap.distance(p[a.a],p[b.a])+ScanMap.distance(p[a.b],p[b.b]);
        int c=rev?b.b:b.a,d=rev?b.a:b.b;
        float dist=Math.max(ScanMap.distance(p[a.a],p[c]),ScanMap.distance(p[a.b],p[d]));
        if(dist>GAP||dist<.001f)return null;
        float[] gap=ScanMap.sub(SeamJoin.mix(p[c],p[d],.5f),SeamJoin.mix(p[a.a],p[a.b],.5f));
        float[] oa=outward(a,p),ob=outward(b,p);
        if(ScanMap.dot(oa,gap)<=.20f*ScanMap.norm(oa)*ScanMap.norm(gap)||ScanMap.dot(ob,gap)>=-.20f*ScanMap.norm(ob)*ScanMap.norm(gap))return null;
        float[] na=t.vertices.get(a.a).n,nb=t.vertices.get(c).n;
        if(Math.abs(ScanMap.dot(na,nb))<.55f)return null;
        if(Math.abs(ScanMap.dot(gap,na))>.012f||Math.abs(ScanMap.dot(gap,nb))>.012f)return null;
        return new Pair(a.a,a.b,c,d,dist);
    }
    private static float[] closeCorners(float[] mesh){
        MeshPolish.Topology t=new MeshPolish.Topology(mesh);t.normals();
        float[][] p=positions(t);ArrayList<Edge> boundary=boundary(t);
        HashMap<Integer,ArrayList<Edge>> links=new HashMap<>();
        for(Edge e:boundary){links.computeIfAbsent(e.a,k->new ArrayList<>()).add(e);links.computeIfAbsent(e.b,k->new ArrayList<>()).add(e);}
        Output out=new Output(mesh.length);
        for(int i=0;i<t.index.length;i+=3)out.add(t.index[i],t.index[i+1],t.index[i+2],p,false);
        for(Map.Entry<Integer,ArrayList<Edge>> entry:links.entrySet()){
            int a=entry.getKey();ArrayList<Edge> es=entry.getValue();
            for(int i=0;i<es.size();i++)for(int j=i+1;j<es.size();j++){
                Edge e=es.get(i),f=es.get(j);int b=e.a==a?e.b:e.a,c=f.a==a?f.b:f.a;
                if(b==c||b==f.c||c==e.c)continue;
                if(out.edges.getOrDefault(edge(a,b),0)!=1||out.edges.getOrDefault(edge(a,c),0)!=1||out.edges.getOrDefault(edge(b,c),0)>=2)continue;
                float ab=ScanMap.distance(p[a],p[b]),ac=ScanMap.distance(p[a],p[c]),bc=ScanMap.distance(p[b],p[c]);
                if(Math.max(ab,Math.max(ac,bc))>.045f||bc>1.3f*Math.max(ab,ac))continue;
                // Both existing faces must lie on the opposite side of their
                // respective edges: never cap a convex exterior corner.
                float[] abv=ScanMap.sub(p[b],p[a]),acv=ScanMap.sub(p[c],p[a]);
                float[] normal=ScanMap.cross(abv,acv);if(!ScanMap.normalize(normal))continue;
                if(Math.abs(ScanMap.dot(normal,t.vertices.get(b).n))<.55f||Math.abs(ScanMap.dot(normal,t.vertices.get(c).n))<.55f)continue;
                float side1=ScanMap.dot(ScanMap.cross(abv,ScanMap.sub(p[e.c],p[a])),normal);
                float side2=ScanMap.dot(ScanMap.cross(acv,ScanMap.sub(p[f.c],p[a])),normal);
                if(side1>=-1e-8f||side2<=1e-8f)continue;
                out.add(a,b,c,p,true);
            }
        }
        return out.result();
    }
    static float[] repair(float[] mesh){return repair(mesh,true);}
    static float[] repairSurface(float[] mesh){return repair(mesh,false);}
    private static float[] repair(float[] mesh,boolean fillLargeContours){
        if(mesh.length==0)return mesh;
        float[] welded=splitJunctions(weld(mesh));
        MeshPolish.Topology t=new MeshPolish.Topology(welded);t.normals();
        float[][] p=positions(t);ArrayList<Edge> boundary=boundary(t);
        float[][] mid=new float[boundary.size()][];boolean[] all=new boolean[mid.length];Arrays.fill(all,true);
        for(int i=0;i<mid.length;i++){Edge e=boundary.get(i);mid[i]=SeamJoin.mix(p[e.a],p[e.b],.5f);}
        HashMap<Long,ArrayList<Integer>> grid=index(mid,all);
        ArrayList<Pair> pairs=new ArrayList<>();
        for(int i=0;i<mid.length;i++){
            if((i&127)==0&&Thread.currentThread().isInterrupted())return mesh;
            Pair best=null;
            for(int j:near(grid,mid[i],1))if(j>i){
                Pair c=candidate(boundary.get(i),boundary.get(j),p,t);
                if(c!=null&&(best==null||c.score<best.score))best=c;
            }
            if(best!=null)pairs.add(best);
        }
        pairs.sort(Comparator.comparingDouble(a->a.score));
        Output out=new Output(welded.length);
        for(int i=0;i<t.index.length;i+=3)out.add(t.index[i],t.index[i+1],t.index[i+2],p,false);
        for(Pair q:pairs){
            if(out.edges.getOrDefault(edge(q.a,q.b),0)!=1||out.edges.getOrDefault(edge(q.c,q.d),0)!=1)continue;
            if(out.edges.getOrDefault(edge(q.a,q.c),0)>=2||out.edges.getOrDefault(edge(q.b,q.d),0)>=2||out.edges.getOrDefault(edge(q.a,q.d),0)!=0)continue;
            float[] n1=ScanMap.cross(ScanMap.sub(p[q.a],p[q.b]),ScanMap.sub(p[q.d],p[q.b]));
            float[] n2=ScanMap.cross(ScanMap.sub(p[q.c],p[q.a]),ScanMap.sub(p[q.d],p[q.a]));
            if(ScanMap.norm(n1)<1e-8f||ScanMap.norm(n2)<1e-8f||ScanMap.dot(n1,n2)<=0)continue;
            out.add(q.b,q.a,q.d,p,true);
            out.add(q.a,q.c,q.d,p,true);
        }
        // Re-index after hole filling to remove duplicate triangles and reject
        // degenerate caps. The measured exterior remains an open boundary.
        float[] corners=closeCorners(closeCorners(out.result()));
        float[] filled=fillLargeContours?HoleFill.fillInterior(corners):corners;
        MeshPolish.Topology finalMesh=new MeshPolish.Topology(filled);
        Output clean=new Output(filled.length);
        float[][] finalPositions=positions(finalMesh);
        for(int i=0;i<finalMesh.index.length;i+=3)clean.add(finalMesh.index[i],finalMesh.index[i+1],finalMesh.index[i+2],finalPositions,false);
        return clean.result();
    }
}
