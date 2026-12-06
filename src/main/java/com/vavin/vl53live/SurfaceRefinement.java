package com.vavin.vl53live;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;

/** Updates the existing connected preview using coherent physical surface measurements. */
final class SurfaceRefinement {
    private static final float CELL=.04f;
    private static final float SEARCH=.055f;
    private static final float MAX_STEP=.0015f, MAX_TOTAL=.008f;
    private static final int MAX_SAMPLES=32;

    private static final class Index {
        final float[] xyz,normals;
        final HashMap<Long,ArrayList<Integer>> cells=new HashMap<>();
        Index(float[] xyz,float[] normals,int count) {
            this.xyz=xyz;this.normals=normals;
            for(int i=0;i<Math.min(count,xyz.length/3);i++) {
                int k=i*3;
                cells.computeIfAbsent(key(cell(xyz[k]),cell(xyz[k+1]),cell(xyz[k+2])),v->new ArrayList<>()).add(i);
            }
        }
        boolean contains(float[] p,float[] n) {
            int x=cell(p[0]),y=cell(p[1]),z=cell(p[2]);
            for(int dx=-2;dx<=2;dx++) for(int dy=-2;dy<=2;dy++) for(int dz=-2;dz<=2;dz++) {
                ArrayList<Integer> near=cells.get(key(x+dx,y+dy,z+dz));
                if(near==null) continue;
                for(int i:near) {
                    int j=i*3;
                    float a=xyz[j]-p[0],b=xyz[j+1]-p[1],c=xyz[j+2]-p[2];
                    float h=a*normals[j]+b*normals[j+1]+c*normals[j+2];
                    float d2=a*a+b*b+c*c;
                    float agreement=Math.abs(n[0]*normals[j]+n[1]*normals[j+1]+n[2]*normals[j+2]);
                    if(agreement>=.68f && Math.abs(h)<=.021f && d2-h*h<=.035f*.035f) return true;
                }
            }
            return false;
        }
    }
    private static long key(int x,int y,int z) { return SeamJoin.key(x,y,z); }
    private static int cell(float x) { return (int)Math.floor(x/CELL); }

    /** Rebuild topology only when independently confirmed measurements extend the measured surface. */
    static boolean hasExpansion(float[] oldPoints,float[] oldNormals,ScanMap.Snapshot now) {
        if(oldPoints.length<36 || now.confirmed<12) return true;
        int previous=oldPoints.length/3;
        if(now.confirmed<=previous) return false;
        // A meaningful increase in physical support may also close an existing hole.
        if(now.confirmed-previous>=Math.max(24,previous/5)) return true;
        Index old=new Index(oldPoints,oldNormals,oldPoints.length/3);
        int missing=0;
        for(int i=0;i<now.confirmed;i++) {
            if((i&255)==0 && Thread.currentThread().isInterrupted()) return false;
            int k=i*3;
            float[] p={now.xyz[k],now.xyz[k+1],now.xyz[k+2]};
            float[] n={now.normals[k],now.normals[k+1],now.normals[k+2]};
            if(!old.contains(p,n) && ++missing>=6) return true;
        }
        return false;
    }

    private static float proposal(Index src,MeshPolish.Vertex v,float[] delta,float[] weight,float[] dist,float[] sorted) {
        int count=0,x=cell(v.p[0]),y=cell(v.p[1]),z=cell(v.p[2]);
        for(int dx=-2;dx<=2;dx++) for(int dy=-2;dy<=2;dy++) for(int dz=-2;dz<=2;dz++) {
            ArrayList<Integer> near=src.cells.get(key(x+dx,y+dy,z+dz));
            if(near==null) continue;
            for(int i:near) {
                int k=i*3;
                float a=src.xyz[k]-v.p[0],b=src.xyz[k+1]-v.p[1],c=src.xyz[k+2]-v.p[2];
                float d2=a*a+b*b+c*c;
                if(d2>SEARCH*SEARCH) continue;
                float cos=v.n[0]*src.normals[k]+v.n[1]*src.normals[k+1]+v.n[2]*src.normals[k+2];
                if(Math.abs(cos)<.75f) continue;
                float h=(a*src.normals[k]+b*src.normals[k+1]+c*src.normals[k+2])/cos;
                if(Math.abs(h)>.025f) continue;
                int at=count;
                if(count>=MAX_SAMPLES) {
                    at=0;
                    for(int j=1;j<count;j++) if(dist[j]>dist[at]) at=j;
                    if(d2>=dist[at]) continue;
                } else count++;
                delta[at]=h;dist[at]=d2;weight[at]=cos*cos/(.00025f+d2);
            }
        }
        if(count<3) return Float.NaN;
        System.arraycopy(delta,0,sorted,0,count);
        Arrays.sort(sorted,0,count);
        float median=sorted[count/2],sum=0,w=0;int agree=0;
        for(int i=0;i<count;i++) if(Math.abs(delta[i]-median)<=.008f) {
            float a=weight[i]/(1+Math.abs(delta[i]-median)/.003f);
            sum+=a*delta[i];w+=a;agree++;
        }
        if(agree<Math.max(3,(int)Math.ceil(count*.70)) || w<=0) return Float.NaN;
        return ScanMap.clamp(sum/w,-.012f,.012f);
    }

    private static float[][] referenceNormals(MeshPolish.Topology t,float[][] base) {
        float[][] normals=new float[base.length][];
        for(int i=0;i<base.length;i++) {
            float[] sum=new float[3];
            for(int face:t.vertices.get(i).faces) {
                float[] a=base[t.index[face]],b=base[t.index[face+1]],c=base[t.index[face+2]];
                float[] n=ScanMap.cross(ScanMap.sub(b,a),ScanMap.sub(c,a));
                float sign=ScanMap.dot(sum,n)<0?-1:1;
                for(int j=0;j<3;j++) sum[j]+=sign*n[j];
            }
            if(!ScanMap.normalize(sum)) sum=t.vertices.get(i).n.clone();
            normals[i]=sum;
        }
        return normals;
    }

    // A reference planar region gets a single normal translation. Even a coherent
    // but spatially uneven new depth frame cannot turn it into a corrugated sheet.
    private static void preservePlanes(MeshPolish.Topology t,float[][] base,float[] raw,float[][] next) {
        float[][] normals=referenceNormals(t,base);
        boolean[] visited=new boolean[base.length];
        for(int seed=0;seed<base.length;seed++) {
            if(visited[seed]) continue;
            float[] n=normals[seed],origin=base[seed];
            ArrayList<Integer> group=new ArrayList<>();
            group.add(seed);visited[seed]=true;
            float span=0;
            for(int at=0;at<group.size();at++) {
                int i=group.get(at);
                span=Math.max(span,ScanMap.distance(base[i],origin));
                for(int j:t.vertices.get(i).adjacent) {
                    if(visited[j] || Math.abs(ScanMap.dot(n,normals[j]))<.965f
                        || Math.abs(ScanMap.dot(ScanMap.sub(base[j],origin),n))>.005f
                        || ScanMap.distance(base[j],base[i])>.095f) continue;
                    visited[j]=true;group.add(j);
                }
            }
            if(group.size()<6 || span<.045f) continue;
            float[] current=new float[group.size()],targets=new float[group.size()];
            int k=0,votes=0;
            for(int i:group) {
                MeshPolish.Vertex v=t.vertices.get(i);
                float h=ScanMap.dot(ScanMap.sub(v.p,base[i]),n);
                current[k++]=h;
                if(Float.isFinite(raw[i])) targets[votes++]=h+raw[i]*ScanMap.dot(v.n,n);
            }
            Arrays.sort(current);
            float old=current[current.length/2],target=old;
            if(votes>=Math.max(3,(int)Math.ceil(group.size()*.55))) {
                Arrays.sort(targets,0,votes);
                float median=targets[votes/2];
                int good=0;
                for(int i=0;i<votes;i++) if(Math.abs(targets[i]-median)<=.007f) good++;
                if(good>=votes*.70f) target=median;
            }
            float shift=ScanMap.clamp(old+ScanMap.clamp((target-old)*.22f,-MAX_STEP,MAX_STEP),-MAX_TOTAL,MAX_TOTAL);
            for(int i:group) {
                float[] position=t.vertices.get(i).p;
                float[] candidate=ScanMap.sum(base[i],SeamJoin.scale(n,shift));
                float[] move=ScanMap.sub(candidate,position);float length=ScanMap.norm(move);
                next[i]=length>MAX_STEP?ScanMap.sum(position,SeamJoin.scale(move,MAX_STEP/length)):candidate;
            }
        }
    }

    /** No new faces are generated here. Filter a displacement field along existing mesh normals. */
    static float[] refine(float[] mesh,float[] reference,ScanMap.Snapshot now) {
        if(mesh.length==0 || mesh.length!=reference.length || now.confirmed<3) return mesh;
        Index src=new Index(now.xyz,now.normals,now.confirmed);
        MeshPolish.Topology topology=new MeshPolish.Topology(mesh);
        topology.normals();
        int n=topology.vertices.size();
        float[] raw=new float[n],d=new float[MAX_SAMPLES],w=new float[MAX_SAMPLES],distance=new float[MAX_SAMPLES],sorted=new float[MAX_SAMPLES];
        float[][] base=new float[n][];
        for(int i=0;i<topology.index.length;i++) if(base[topology.index[i]]==null)
            base[topology.index[i]]=Arrays.copyOfRange(reference,i*4,i*4+3);
        for(int i=0;i<n;i++) {
            if((i&255)==0 && Thread.currentThread().isInterrupted()) return mesh;
            raw[i]=proposal(src,topology.vertices.get(i),d,w,distance,sorted);
        }
        // Regularize the displacement field rather than repeatedly smoothing the old geometry.
        for(int pass=0;pass<3;pass++) {
            float[] next=raw.clone();
            for(int i=0;i<n;i++) {
                if(!Float.isFinite(raw[i])) continue;
                MeshPolish.Vertex v=topology.vertices.get(i);
                float sum=raw[i],weight=1;
                for(int j:v.adjacent) {
                    if(!Float.isFinite(raw[j])) continue;
                    MeshPolish.Vertex b=topology.vertices.get(j);
                    float cos=ScanMap.dot(v.n,b.n),sign=cos<0?-1:1;
                    float[] edge=ScanMap.sub(b.p,v.p);
                    if(Math.abs(cos)<.82f || ScanMap.norm(edge)>.065f || Math.abs(ScanMap.dot(edge,v.n))>.014f) continue;
                    float q=Math.abs(cos)*Math.abs(cos);
                    sum+=raw[j]*sign*q;weight+=q;
                }
                next[i]=sum/weight;
            }
            raw=next;
        }
        float[][] next=new float[n][];
        for(int i=0;i<n;i++) {
            MeshPolish.Vertex v=topology.vertices.get(i);
            if(!Float.isFinite(raw[i])) {next[i]=v.p;continue;}
            float move=ScanMap.clamp(raw[i]*.22f,-MAX_STEP,MAX_STEP);
            float[] candidate=ScanMap.sum(v.p,SeamJoin.scale(v.n,move));
            float[] shift=ScanMap.sub(candidate,base[i]);
            float length=ScanMap.norm(shift);
            if(length>MAX_TOTAL) candidate=ScanMap.sum(base[i],SeamJoin.scale(shift,MAX_TOTAL/length));
            next[i]=candidate;
        }
        preservePlanes(topology,base,raw,next);
        MeshPolish.protect(topology,next);
        float[] out=mesh.clone();
        for(int i=0;i<topology.index.length;i++) System.arraycopy(next[topology.index[i]],0,out,i*4,3);
        return out;
    }

    static final class Transfer {
        final float[] mesh,coverage;
        Transfer(float[] mesh,float[] coverage) { this.mesh=mesh;this.coverage=coverage; }
    }
    private static final class Face {
        final float[] a,u,v,n;
        final float uu,uv,vv,den;
        final float ca,cb,cc;
        Face(float[] m,int i,float[] q) {
            a=Arrays.copyOfRange(m,i,i+3);
            float[] b=Arrays.copyOfRange(m,i+4,i+7),c=Arrays.copyOfRange(m,i+8,i+11);
            u=ScanMap.sub(b,a);v=ScanMap.sub(c,a);n=ScanMap.cross(u,v);
            ScanMap.normalize(n);
            uu=ScanMap.dot(u,u);uv=ScanMap.dot(u,v);vv=ScanMap.dot(v,v);den=uu*vv-uv*uv;
            ca=q[i/4];cb=q[i/4+1];cc=q[i/4+2];
        }
    }
    private static final class Match {
        Face face;
        float height,coverage;
        float score=Float.POSITIVE_INFINITY;
        void offer(Face f,MeshPolish.Vertex vertex) {
            if(f.den<=1e-14f || Math.abs(ScanMap.dot(f.n,vertex.n))<.80f) return;
            float[] d=ScanMap.sub(vertex.p,f.a);
            float h=ScanMap.dot(d,f.n);
            if(Math.abs(h)>.016f || Math.abs(h)>=score) return;
            float du=ScanMap.dot(d,f.u),dv=ScanMap.dot(d,f.v);
            float b=(du*f.vv-dv*f.uv)/f.den,c=(dv*f.uu-du*f.uv)/f.den,a=1-b-c;
            if(a<-.001f || b<-.001f || c<-.001f) return;
            face=f;height=h;score=Math.abs(h);
            coverage=ScanMap.clamp(a*f.ca+b*f.cb+c*f.cc,0,1);
        }
    }
    // A genuine expansion can require re-triangulation. Anchor its overlapping portion
    // to the previous connected surface, and carry the measured coverage to new vertices.
    static Transfer preserveExpansion(float[] mesh,float[] oldMesh,float[] oldCoverage) {
        float[] carried=new float[mesh.length/4];
        if(mesh.length==0 || oldMesh.length==0 || oldCoverage==null || oldCoverage.length!=oldMesh.length/4)
            return new Transfer(mesh,carried);
        HashMap<Long,ArrayList<Face>> grid=new HashMap<>();
        for(int i=0;i<oldMesh.length;i+=12) {
            if((i&4095)==0 && Thread.currentThread().isInterrupted()) return new Transfer(mesh,carried);
            Face face=new Face(oldMesh,i,oldCoverage);
            if(face.den<=1e-14f) continue;
            int[] lo=new int[3],hi=new int[3];
            for(int j=0;j<3;j++) {
                float a=oldMesh[i+j],b=oldMesh[i+4+j],c=oldMesh[i+8+j];
                lo[j]=cell(Math.min(a,Math.min(b,c))-.017f);
                hi[j]=cell(Math.max(a,Math.max(b,c))+.017f);
            }
            for(int x=lo[0];x<=hi[0];x++) for(int y=lo[1];y<=hi[1];y++) for(int z=lo[2];z<=hi[2];z++)
                grid.computeIfAbsent(key(x,y,z),k->new ArrayList<>()).add(face);
        }
        MeshPolish.Topology topology=new MeshPolish.Topology(mesh);
        topology.normals();
        int n=topology.vertices.size();
        float[][] next=new float[n][];
        float[] floor=new float[n];
        for(int i=0;i<n;i++) {
            if((i&255)==0 && Thread.currentThread().isInterrupted()) return new Transfer(mesh,carried);
            MeshPolish.Vertex v=topology.vertices.get(i);
            next[i]=v.p;
            ArrayList<Face> candidates=grid.get(key(cell(v.p[0]),cell(v.p[1]),cell(v.p[2])));
            if(candidates==null) continue;
            Match match=new Match();
            for(Face face:candidates) match.offer(face,v);
            if(match.face==null) continue;
            float factor=match.coverage>=.95f?.95f:.65f;
            float shift=ScanMap.clamp(match.height*factor,-.015f,.015f);
            next[i]=ScanMap.sub(v.p,SeamJoin.scale(match.face.n,shift));
            floor[i]=match.coverage;
        }
        MeshPolish.protect(topology,next);
        float[] out=mesh.clone();
        for(int i=0;i<topology.index.length;i++) {
            int k=topology.index[i];
            System.arraycopy(next[k],0,out,i*4,3);
            carried[i]=floor[k];
        }
        return new Transfer(out,carried);
    }
}

