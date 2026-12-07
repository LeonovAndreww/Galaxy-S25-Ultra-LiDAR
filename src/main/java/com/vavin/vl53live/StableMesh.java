package com.vavin.vl53live;

import java.util.*;

/** Preserve the actual triangles of established regions on expansion. */
final class StableMesh {
    private static final float CELL=.05f;
    private static int cell(float x){return (int)Math.floor(x/CELL);}
    private static final class Face {
        final float[] a,u,v,n;
        final float uu,uv,vv,den;
        Face(float[] m,int at){
            a=SeamJoin.v(m,at);u=ScanMap.sub(SeamJoin.v(m,at+4),a);v=ScanMap.sub(SeamJoin.v(m,at+8),a);
            n=ScanMap.cross(u,v);ScanMap.normalize(n);
            uu=ScanMap.dot(u,u);uv=ScanMap.dot(u,v);vv=ScanMap.dot(v,v);den=uu*vv-uv*uv;
        }
        boolean contains(float[] p,float[] normal,float tolerance,float angle,float margin){
            if(den<=1e-14f||Math.abs(ScanMap.dot(n,normal))<angle)return false;
            float[] d=ScanMap.sub(p,a);
            if(Math.abs(ScanMap.dot(d,n))>tolerance)return false;
            float du=ScanMap.dot(d,u),dv=ScanMap.dot(d,v);
            float b=(du*vv-dv*uv)/den,c=(dv*uu-du*uv)/den;
            return b>=margin&&c>=margin&&1-b-c>=margin;
        }
        float[] point(float b,float c){return ScanMap.sum(a,ScanMap.sum(SeamJoin.scale(u,b),SeamJoin.scale(v,c)));}
    }
    private static final class Index {
        final HashMap<Long,ArrayList<Face>> grid=new HashMap<>();
        final float padding;
        Index(float padding){this.padding=padding;}
        void add(Face f){
            if(f.den<=1e-14f)return;
            int[] lo=new int[3],hi=new int[3];
            for(int j=0;j<3;j++){
                float a=f.a[j],b=a+f.u[j],c=a+f.v[j];
                lo[j]=cell(Math.min(a,Math.min(b,c))-padding);hi[j]=cell(Math.max(a,Math.max(b,c))+padding);
            }
            for(int x=lo[0];x<=hi[0];x++)for(int y=lo[1];y<=hi[1];y++)for(int z=lo[2];z<=hi[2];z++)
                grid.computeIfAbsent(SeamJoin.key(x,y,z),k->new ArrayList<>()).add(f);
        }
        boolean contains(float[] p,float[] n,float angle,float margin){
            ArrayList<Face> list=grid.get(SeamJoin.key(cell(p[0]),cell(p[1]),cell(p[2])));
            if(list==null)return false;
            for(Face f:list)if(f.contains(p,n,padding,angle,margin))return true;
            return false;
        }
    }
    static final class Result {
        final float[] mesh,coverage;
        Result(float[] mesh,float[] coverage){this.mesh=mesh;this.coverage=coverage;}
    }
    // Keep green triangles exactly, except for the bounded in-place refinement
    // already applied to oldMesh. New triangulation only supplies the rest.
    static Result preserve(float[] candidate,float[] oldMesh,float[] oldCoverage){
        if(oldCoverage==null||oldCoverage.length!=oldMesh.length/4)
            return new Result(candidate,new float[candidate.length/4]);
        Index stable=new Index(.024f);
        float[] result=new float[candidate.length+oldMesh.length];
        float[] grade=new float[result.length/4];int out=0;
        for(int i=0;i<oldMesh.length;i+=12){
            int k=i/4;
            if(Math.min(oldCoverage[k],Math.min(oldCoverage[k+1],oldCoverage[k+2]))<.95f)continue;
            Face f=new Face(oldMesh,i);if(f.den<=1e-14f)continue;
            stable.add(f);System.arraycopy(oldMesh,i,result,out,12);System.arraycopy(oldCoverage,k,grade,out/4,3);out+=12;
        }
        if(out==0)return new Result(candidate,new float[candidate.length/4]);
        float[][] probes={{1f/3,1f/3},{.18f,.18f},{.64f,.18f},{.18f,.64f}};
        for(int i=0;i<candidate.length;i+=12){
            if(Thread.currentThread().isInterrupted())return new Result(oldMesh,oldCoverage.clone());
            Face f=new Face(candidate,i);if(f.den<=1e-14f)continue;
            int count=0;
            for(float[] q:probes)if(stable.contains(f.point(q[0],q[1]),f.n,.35f,.002f))count++;
            // Discard replacement faces occupying the same measured surface.
            // A distinct foreground layer outside the depth band survives.
            if(count>=2||stable.contains(f.point(1f/3,1f/3),f.n,.20f,.002f))continue;
            System.arraycopy(candidate,i,result,out,12);out+=12;
        }
        return new Result(Arrays.copyOf(result,out),Arrays.copyOf(grade,out/4));
    }
    // Remove redundant near-coplanar triangles before texturing, including
    // triangles with different tessellation of the same physical patch.
    static float[] removeOverlap(float[] mesh){
        int nf=mesh.length/12;if(nf<2)return mesh;
        Integer[] order=new Integer[nf];float[] area=new float[nf];
        for(int i=0;i<nf;i++){order[i]=i;Face f=new Face(mesh,i*12);area[i]=Math.max(0,f.den);}
        Arrays.sort(order,(a,b)->Float.compare(area[b],area[a]));
        Index seen=new Index(.0035f);boolean[] keep=new boolean[nf];
        float[][] probes={{1f/3,1f/3},{.16f,.16f},{.68f,.16f},{.16f,.68f},{.42f,.42f}};
        int size=0;
        for(int k:order){
            if(Thread.currentThread().isInterrupted())return mesh;
            Face f=new Face(mesh,k*12);if(f.den<=1e-14f)continue;
            int hits=0;
            for(float[] q:probes)if(seen.contains(f.point(q[0],q[1]),f.n,.90f,.001f))hits++;
            if(hits>=4)continue;
            seen.add(f);keep[k]=true;size+=12;
        }
        float[] out=new float[size];int at=0;
        for(int i=0;i<nf;i++)if(keep[i]){System.arraycopy(mesh,i*12,out,at,12);at+=12;}
        return out;
    }
}
