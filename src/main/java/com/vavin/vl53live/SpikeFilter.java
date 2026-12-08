package com.vavin.vl53live;
import java.util.*;

/** Fit the neighbouring ring without using the suspect vertex or its normal. */
final class SpikeFilter {
    static void apply(MeshPolish.Topology t,int passes){
        for(int pass=0;pass<passes;pass++){
            if(Thread.currentThread().isInterrupted())return;
            float[][] next=new float[t.vertices.size()][];
            for(int i=0;i<next.length;i++){
                MeshPolish.Vertex v=t.vertices.get(i);next[i]=v.p;
                // A closed one-ring has as many faces as neighbours; fewer faces means an open
                // boundary vertex, which must keep the measured outline instead of being pulled inward.
                if(v.adjacent.size()<3||v.faces.size()<v.adjacent.size())continue;
                ArrayList<Integer> ring=new ArrayList<>(v.adjacent);
                ring.sort(Comparator.comparingDouble(j->ScanMap.distance(v.p,t.vertices.get(j).p)));
                if(ring.size()>12)ring.subList(12,ring.size()).clear();
                int count=ring.size(),best=0;float bestError=Float.POSITIVE_INFINITY;
                float[] normal=null,origin=null;
                for(int a=0;a<count-2;a++)for(int b=a+1;b<count-1;b++)for(int c=b+1;c<count;c++){
                    float[] p=t.vertices.get(ring.get(a)).p,q=t.vertices.get(ring.get(b)).p,r=t.vertices.get(ring.get(c)).p;
                    float[] n=ScanMap.cross(ScanMap.sub(q,p),ScanMap.sub(r,p));
                    if(ScanMap.norm(n)<1e-6f||!ScanMap.normalize(n))continue;
                    int hits=0;float ss=0;
                    for(int j:ring){
                        float h=ScanMap.dot(ScanMap.sub(t.vertices.get(j).p,p),n);
                        if(Math.abs(h)<=.005f){hits++;ss+=h*h;}
                    }
                    if(hits>best||(hits==best&&ss<bestError)){best=hits;bestError=ss;normal=n;origin=p;}
                }
                if(normal==null||best<Math.max(3,(int)Math.ceil(count*.75f)))continue;
                float h=ScanMap.dot(ScanMap.sub(v.p,origin),normal);
                if(Math.abs(h)<.003f||Math.abs(h)>.090f)continue;
                // The projected centre must be surrounded by the supporting ring.
                // Boundary corners and coherent ridges therefore are not flattened.
                float[] u=ScanMap.cross(Math.abs(normal[1])<.9f?new float[]{0,1,0}:new float[]{1,0,0},normal);
                if(!ScanMap.normalize(u))continue;
                float[] w=ScanMap.cross(normal,u);
                double[] angles=new double[count];int k=0,same=0;float radius=0;
                for(int j:ring){
                    float[] p=t.vertices.get(j).p,d=ScanMap.sub(p,v.p);
                    float r=ScanMap.dot(ScanMap.sub(p,origin),normal);
                    if(r*h>0&&Math.abs(r)>.45f*Math.abs(h))same++;
                    if(Math.abs(r)>.005f)continue;
                    float x=ScanMap.dot(d,u),y=ScanMap.dot(d,w);
                    float l=(float)Math.hypot(x,y);
                    if(l<.002f||l>.085f)continue;
                    radius=Math.max(radius,l);angles[k++]=Math.atan2(y,x);
                }
                if(k<3||same>=2||radius<.005f)continue;
                Arrays.sort(angles,0,k);
                double gap=angles[0]+2*Math.PI-angles[k-1];
                for(int j=1;j<k;j++)gap=Math.max(gap,angles[j]-angles[j-1]);
                if(gap>Math.PI+.02)continue;
                next[i]=ScanMap.sub(v.p,SeamJoin.scale(normal,ScanMap.clamp(h*.88f,-.045f,.045f)));
            }
            // Allow steep spikes to flatten, but do not reverse or collapse faces.
            protectFlatten(t,next);
            for(int i=0;i<next.length;i++)t.vertices.get(i).p=next[i];
        }
    }
    static void protectFlatten(MeshPolish.Topology t,float[][] next){
        ArrayDeque<Integer> queue=new ArrayDeque<>();boolean[] queued=new boolean[t.index.length/3];
        for(int i=0;i<t.index.length;i+=3)if(!safe(t,next,i)){queue.add(i);queued[i/3]=true;}
        while(!queue.isEmpty()){
            int i=queue.removeFirst();queued[i/3]=false;if(safe(t,next,i))continue;
            for(int j=0;j<3;j++){
                int k=t.index[i+j];MeshPolish.Vertex v=t.vertices.get(k);
                if(next[k]==v.p)continue;next[k]=v.p;
                for(int q:v.faces)if(!queued[q/3]){queue.add(q);queued[q/3]=true;}
            }
        }
    }
    private static boolean safe(MeshPolish.Topology t,float[][] p,int i){
        float[] old=t.faceNormal(i),n=ScanMap.cross(ScanMap.sub(p[t.index[i+1]],p[t.index[i]]),ScanMap.sub(p[t.index[i+2]],p[t.index[i]]));
        float a=ScanMap.norm(old),b=ScanMap.norm(n);
        return a<1e-10f||(b>1e-9f&&ScanMap.dot(old,n)>.005f*a*b);
    }
}
