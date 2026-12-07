package com.vavin.vl53live;
import java.util.*;

/** Coverage-dependent conforming subdivision. New edge vertices are shared;
 * the persistent mesh remains independent of the display resolution. */
final class MeshDetail {
    static final class Result {
        final float[] mesh,coverage;
        Result(float[] mesh,float[] coverage){this.mesh=mesh;this.coverage=coverage;}
    }
    private static final int MAX_FACES=60000;
    private static final class V {
        float[] p;float shade,grade;
        V(float[] p,float shade,float grade){this.p=p;this.shade=shade;this.grade=grade;}
    }
    private static long edge(int a,int b){return ((long)Math.min(a,b)<<32)|(Math.max(a,b)&0xffffffffL);}
    private static float target(float g){return g>=.95f?.013f:g>=.75f?.020f:g>=.50f?.032f:g>=.25f?.048f:.090f;}
    private static boolean split(V a,V b){
        float g=Math.min(a.grade,b.grade);
        return ScanMap.distance(a.p,b.p)>target(g)*1.25f;
    }
    private static int mid(int a,int b,ArrayList<V> v,HashMap<Long,Integer> map){
        long key=edge(a,b);Integer old=map.get(key);if(old!=null)return old;
        V x=v.get(a),y=v.get(b);int id=v.size();
        v.add(new V(SeamJoin.mix(x.p,y.p,.5f),(x.shade+y.shade)*.5f,Math.min(x.grade,y.grade)));
        map.put(key,id);return id;
    }
    private static void tri(ArrayList<Integer> out,int a,int b,int c){out.add(a);out.add(b);out.add(c);}
    static Result apply(float[] mesh,float[] coverage,ScanMap.Snapshot s){
        if(mesh.length==0)return new Result(mesh,coverage);
        MeshPolish.Topology topology=new MeshPolish.Topology(mesh);
        ArrayList<V> v=new ArrayList<>();int n=topology.vertices.size();
        for(MeshPolish.Vertex a:topology.vertices)v.add(new V(a.p,1,1));
        for(int i=0;i<topology.index.length;i++){
            V a=v.get(topology.index[i]);a.shade=mesh[i*4+3];a.grade=Math.min(a.grade,coverage[i]);
        }
        ArrayList<Integer> faces=new ArrayList<>(topology.index.length);for(int i:topology.index)faces.add(i);
        for(int pass=0;pass<3;pass++){
            if(Thread.currentThread().isInterrupted())return new Result(mesh,coverage);
            HashSet<Long> marked=new HashSet<>();
            for(int i=0;i<faces.size();i+=3)for(int j=0;j<3;j++){
                int a=faces.get(i+j),b=faces.get(i+(j+1)%3);if(split(v.get(a),v.get(b)))marked.add(edge(a,b));
            }
            if(marked.isEmpty())break;
            int predicted=faces.size()/3;
            for(int i=0;i<faces.size();i+=3)for(int j=0;j<3;j++)
                if(marked.contains(edge(faces.get(i+j),faces.get(i+(j+1)%3))))predicted++;
            if(predicted>MAX_FACES)break;
            HashMap<Long,Integer> map=new HashMap<>();ArrayList<Integer> next=new ArrayList<>(predicted*3);
            for(int i=0;i<faces.size();i+=3){
                int a=faces.get(i),b=faces.get(i+1),c=faces.get(i+2);
                boolean ab=marked.contains(edge(a,b)),bc=marked.contains(edge(b,c)),ca=marked.contains(edge(c,a));
                int mask=(ab?1:0)|(bc?2:0)|(ca?4:0);
                if(mask==0){tri(next,a,b,c);continue;}
                int x=ab?mid(a,b,v,map):-1,y=bc?mid(b,c,v,map):-1,z=ca?mid(c,a,v,map):-1;
                switch(mask){
                    case 1:tri(next,a,x,c);tri(next,x,b,c);break;
                    case 2:tri(next,b,y,a);tri(next,y,c,a);break;
                    case 4:tri(next,c,z,b);tri(next,z,a,b);break;
                    case 3:tri(next,x,b,y);tri(next,a,x,c);tri(next,x,y,c);break;
                    case 6:tri(next,y,c,z);tri(next,b,y,a);tri(next,y,z,a);break;
                    case 5:tri(next,z,a,x);tri(next,c,z,b);tri(next,z,x,b);break;
                    case 7:tri(next,a,x,z);tri(next,x,b,y);tri(next,z,y,c);tri(next,x,y,z);break;
                }
            }
            faces=next;
        }
        if(v.size()==n)return new Result(mesh,coverage);
        float[] out=new float[faces.size()*4],grade=new float[faces.size()];
        for(int i=0;i<faces.size();i++){
            V a=v.get(faces.get(i));System.arraycopy(a.p,0,out,i*4,3);out[i*4+3]=a.shade;grade[i]=a.grade;
        }
        // Refine inserted vertices from physical measurements, while fixing
        // all original vertices and preserving the outer contour tangentially.
        MeshPolish.Topology t=new MeshPolish.Topology(out);t.normals();
        boolean[] original=new boolean[t.vertices.size()];
        for(int i=0;i<faces.size();i++)if(faces.get(i)<n)original[t.index[i]]=true;
        HashMap<Long,ArrayList<Integer>> grid=new HashMap<>();
        float cell=.025f;
        for(int i=0;i<Math.min(s.confirmed,s.xyz.length/3);i++){
            int k=i*3;
            long key=SeamJoin.key((int)Math.floor(s.xyz[k]/cell),(int)Math.floor(s.xyz[k+1]/cell),(int)Math.floor(s.xyz[k+2]/cell));
            grid.computeIfAbsent(key,j->new ArrayList<>()).add(i);
        }
        float[][] next=new float[t.vertices.size()][];
        float[] values=new float[32],weights=new float[32],dist=new float[32],sorted=new float[32];
        for(int i=0;i<next.length;i++){
            if((i&255)==0&&Thread.currentThread().isInterrupted())return new Result(mesh,coverage);
            MeshPolish.Vertex a=t.vertices.get(i);next[i]=a.p;if(original[i])continue;
            int x=(int)Math.floor(a.p[0]/cell),y=(int)Math.floor(a.p[1]/cell),z=(int)Math.floor(a.p[2]/cell);
            int count=0;
            for(int dx=-1;dx<=1;dx++)for(int dy=-1;dy<=1;dy++)for(int dz=-1;dz<=1;dz++){
                ArrayList<Integer> list=grid.get(SeamJoin.key(x+dx,y+dy,z+dz));if(list==null)continue;
                for(int j:list){
                    int k=j*3;float vx=s.xyz[k]-a.p[0],vy=s.xyz[k+1]-a.p[1],vz=s.xyz[k+2]-a.p[2];
                    float d=vx*vx+vy*vy+vz*vz;if(d>cell*cell)continue;
                    float cos=a.n[0]*s.normals[k]+a.n[1]*s.normals[k+1]+a.n[2]*s.normals[k+2];if(Math.abs(cos)<.85f)continue;
                    float h=(vx*s.normals[k]+vy*s.normals[k+1]+vz*s.normals[k+2])/cos;if(Math.abs(h)>.010f)continue;
                    int at=count;if(count==values.length){at=0;for(int q=1;q<count;q++)if(dist[q]>dist[at])at=q;if(d>=dist[at])continue;}else count++;
                    values[at]=h;weights[at]=1/(.000035f+d);dist[at]=d;
                }
            }
            if(count<3)continue;
            System.arraycopy(values,0,sorted,0,count);Arrays.sort(sorted,0,count);float median=sorted[count/2],sum=0,w=0;int agree=0;
            for(int j=0;j<count;j++)if(Math.abs(values[j]-median)<=.004f){sum+=values[j]*weights[j];w+=weights[j];agree++;}
            if(agree>=Math.max(3,(int)Math.ceil(count*.75f))&&w>0)next[i]=ScanMap.sum(a.p,SeamJoin.scale(a.n,ScanMap.clamp(sum/w*.35f,-.0012f,.0012f)));
        }
        MeshPolish.protect(t,next);
        for(int i=0;i<t.index.length;i++)System.arraycopy(next[t.index[i]],0,out,i*4,3);
        // Keep inherited confidence bounded by the neighbouring measured
        // vertices. Subdivision itself never increments a physical pass.
        return new Result(out,grade);
    }
}
