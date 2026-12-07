package com.vavin.vl53live;

import java.util.Arrays;
import java.util.function.IntConsumer;

/** Final volumetric remeshing: close gaps, smooth the implicit field, and extract
 * a new closed triangle mesh. Open observations become a thin solid shell.
 * Only the dominant connected solid survives; no arbitrary distant bridges. */
final class FinalRetopology {
    private static final int MAX_GRID=2_400_000, MAX_FACES=90_000;
    private static final float ISO=.365f;
    private static final int[][] TETS={{0,1,3,7},{0,3,2,7},{0,2,6,7},{0,6,4,7},{0,4,5,7},{0,5,1,7}};
    private static final class Grid {
        final int nx,ny,nz,xy,size;
        final float step;
        final float[] origin;
        Grid(float[] lo,float[] hi,float s){
            step=s;origin=new float[]{lo[0]-6*s,lo[1]-6*s,lo[2]-6*s};
            nx=(int)Math.ceil((hi[0]-lo[0])/s)+13;
            ny=(int)Math.ceil((hi[1]-lo[1])/s)+13;
            nz=(int)Math.ceil((hi[2]-lo[2])/s)+13;
            xy=nx*ny;size=xy*nz;
        }
        int index(int x,int y,int z){return z*xy+y*nx+x;}
        void mark(byte[] a,float x,float y,float z){
            int i=Math.round((x-origin[0])/step),j=Math.round((y-origin[1])/step),k=Math.round((z-origin[2])/step);
            if(i>0&&i<nx-1&&j>0&&j<ny-1&&k>0&&k<nz-1)a[index(i,j,k)]=1;
        }
    }
    private static void check(){if(Thread.currentThread().isInterrupted())throw new java.util.concurrent.CancellationException();}
    private static double distance(float[] m,int a,int b){
        double x=m[a]-m[b],y=m[a+1]-m[b+1],z=m[a+2]-m[b+2];return Math.sqrt(x*x+y*y+z*z);
    }
    private static double area(float[] m){
        double area=0;
        for(int i=0;i<m.length;i+=12){
            double x=m[i+4]-m[i],y=m[i+5]-m[i+1],z=m[i+6]-m[i+2];
            double a=m[i+8]-m[i],b=m[i+9]-m[i+1],c=m[i+10]-m[i+2];
            double u=y*c-z*b,v=z*a-x*c,w=x*b-y*a;area+=.5*Math.sqrt(u*u+v*v+w*w);
        }
        return area;
    }
    static float[] build(float[] mesh,IntConsumer progress){return build(mesh,FreeSpaceMap.View.EMPTY,progress);}
    static float[] build(float[] mesh,FreeSpaceMap.View freeSpace,IntConsumer progress){
        if(mesh.length==0)return mesh;
        float[] lo={Float.POSITIVE_INFINITY,Float.POSITIVE_INFINITY,Float.POSITIVE_INFINITY};
        float[] hi={Float.NEGATIVE_INFINITY,Float.NEGATIVE_INFINITY,Float.NEGATIVE_INFINITY};
        for(int i=0;i<mesh.length;i+=4)for(int j=0;j<3;j++){
            float v=mesh[i+j];if(!Float.isFinite(v))throw new IllegalArgumentException("Invalid mesh coordinate");
            lo[j]=Math.min(lo[j],v);hi[j]=Math.max(hi[j],v);
        }
        float step=(float)Math.max(.0045,Math.sqrt(area(mesh)*10/65000));
        for(int attempt=0;attempt<6;attempt++){
            check();
            while(gridSize(lo,hi,step)>MAX_GRID)step*=1.22f;
            Grid g=new Grid(lo,hi,step);
            float[] result=rebuild(mesh,g,freeSpace,progress);
            if(result!=null&&result.length>0)return result;
            step*=1.30f;
        }
        throw new IllegalStateException("Retopology exceeded surface budget");
    }
    private static double gridSize(float[] lo,float[] hi,float s){
        double size=1;for(int j=0;j<3;j++)size*=Math.ceil((hi[j]-lo[j])/s)+13;return size;
    }
    private static float[] rebuild(float[] mesh,Grid g,FreeSpaceMap.View freeSpace,IntConsumer progress){
        byte[] a=new byte[g.size],b=new byte[g.size];
        // Rasterize each triangle densely enough to avoid gaps between samples.
        for(int i=0;i<mesh.length;i+=12){
            if((i&4095)==0){check();progress.accept(2+(int)(18L*i/mesh.length));}
            double longest=Math.max(distance(mesh,i,i+4),Math.max(distance(mesh,i,i+8),distance(mesh,i+4,i+8)));
            int n=Math.max(1,(int)Math.ceil(longest/(g.step*.42)));
            for(int j=0;j<=n;j++)for(int k=0;k<=n-j;k++){
                float u=j/(float)n,v=k/(float)n,w=1-u-v;
                g.mark(a,w*mesh[i]+u*mesh[i+4]+v*mesh[i+8],
                    w*mesh[i+1]+u*mesh[i+5]+v*mesh[i+9],w*mesh[i+2]+u*mesh[i+6]+v*mesh[i+10]);
            }
        }
        // One voxel of thickness, then a two-voxel morphological closing.
        for(int pass=0;pass<5;pass++){
            check();morph(g,a,b,pass<3);byte[] t=a;a=b;b=t;
            progress.accept(22+pass*5);
        }
        float[] field=new float[g.size],scratch=new float[g.size];
        for(int i=0;i<a.length;i++)field[i]=a[i];
        // Separable binomial blur eliminates voxel steps and high-frequency spikes.
        for(int pass=0;pass<6;pass++){
            check();blur(g,field,scratch,pass%3);float[] t=field;field=scratch;scratch=t;
            progress.accept(48+pass*3);
        }
        carveField(g,field,freeSpace);
        keepLargest(g,field);
        fillCavities(g,field);
        carveField(g,field,freeSpace);
        if(!freeSpace.cells.isEmpty())keepLargest(g,field);
        progress.accept(69);
        return extract(g,field,progress);
    }
    private static void carveField(Grid g,float[] field,FreeSpaceMap.View freeSpace){
        if(freeSpace.cells.isEmpty())return;
        for(int z=1;z<g.nz-1;z++){
            check();
            for(int y=1;y<g.ny-1;y++)for(int x=1;x<g.nx-1;x++){
                int k=g.index(x,y,z);
                if(field[k]>0&&freeSpace.empty(g.origin[0]+x*g.step,g.origin[1]+y*g.step,g.origin[2]+z*g.step))field[k]=0;
            }
        }
    }
    private static void morph(Grid g,byte[] in,byte[] out,boolean dilate){
        Arrays.fill(out,(byte)0);
        for(int z=1;z<g.nz-1;z++){
            check();
            for(int y=1;y<g.ny-1;y++)for(int x=1;x<g.nx-1;x++){
                int k=g.index(x,y,z),v=in[k];
                if(dilate)v|=in[k-1]|in[k+1]|in[k-g.nx]|in[k+g.nx]|in[k-g.xy]|in[k+g.xy];
                else v&=in[k-1]&in[k+1]&in[k-g.nx]&in[k+g.nx]&in[k-g.xy]&in[k+g.xy];
                out[k]=(byte)v;
            }
        }
    }
    private static void blur(Grid g,float[] in,float[] out,int axis){
        Arrays.fill(out,0);
        int d=axis==0?1:axis==1?g.nx:g.xy;
        for(int z=1;z<g.nz-1;z++){
            check();
            for(int y=1;y<g.ny-1;y++)for(int x=1;x<g.nx-1;x++){
                int k=g.index(x,y,z);out[k]=(in[k-d]+2*in[k]+in[k+d])*.25f;
            }
        }
    }
    private static void keepLargest(Grid g,float[] f){
        int[] labels=new int[g.size],queue=new int[g.size];
        int group=0,best=0,bestCount=0;int[] d={-1,1,-g.nx,g.nx,-g.xy,g.xy};
        // Padding is always below the isovalue, so all visited points are interior.
        for(int i=0;i<f.length;i++){
            if((i&65535)==0)check();
            if(f[i]<=ISO||labels[i]!=0)continue;
            int head=0,tail=1;queue[0]=i;labels[i]=++group;
            while(head<tail){
                if((head&65535)==0)check();
                int k=queue[head++];
                for(int offset:d){
                    int j=k+offset;
                    if(j>=0&&j<f.length&&labels[j]==0&&f[j]>ISO){labels[j]=group;queue[tail++]=j;}
                }
            }
            if(tail>bestCount){bestCount=tail;best=group;}
        }
        for(int i=0;i<f.length;i++)if(f[i]>ISO&&labels[i]!=best)f[i]=0;
    }
    // Flood the exterior air, then fill fully enclosed cavities. This removes
    // the redundant inner shell when the original scan surrounds an object.
    private static void fillCavities(Grid g,float[] f){
        byte[] outside=new byte[g.size];
        int[] queue=new int[g.size];int head=0,tail=1;queue[0]=0;outside[0]=1;
        while(head<tail){
            if((head&65535)==0)check();
            int k=queue[head++],x=k%g.nx,y=(k/g.nx)%g.ny,z=k/g.xy;
            for(int d=0;d<6;d++){
                int j=d==0?(x>0?k-1:-1):d==1?(x+1<g.nx?k+1:-1):
                    d==2?(y>0?k-g.nx:-1):d==3?(y+1<g.ny?k+g.nx:-1):
                    d==4?(z>0?k-g.xy:-1):(z+1<g.nz?k+g.xy:-1);
                if(j>=0&&outside[j]==0&&f[j]<=ISO){outside[j]=1;queue[tail++]=j;}
            }
        }
        for(int i=0;i<f.length;i++)if(outside[i]==0&&f[i]<=ISO)f[i]=1;
    }
    private static final class Output {
        float[] data=new float[12000];int size;
        boolean add(float[] a,float[] b,float[] c,float[] outward){
            float ux=b[0]-a[0],uy=b[1]-a[1],uz=b[2]-a[2],vx=c[0]-a[0],vy=c[1]-a[1],vz=c[2]-a[2];
            float nx=uy*vz-uz*vy,ny=uz*vx-ux*vz,nz=ux*vy-uy*vx;
            if(nx*nx+ny*ny+nz*nz<1e-22f)return true;
            if(size/12>=MAX_FACES)return false;
            if(size+12>data.length)data=Arrays.copyOf(data,Math.min(MAX_FACES*12,data.length*2));
            if(nx*outward[0]+ny*outward[1]+nz*outward[2]<0){float[] t=b;b=c;c=t;}
            for(float[] p:new float[][]{a,b,c}){System.arraycopy(p,0,data,size,4);size+=4;}
            return true;
        }
    }
    private static float coordinate(Grid g,int id,int axis){
        int x=id%g.nx,y=(id/g.nx)%g.ny,z=id/g.xy;
        return g.origin[axis]+g.step*(axis==0?x:axis==1?y:z);
    }
    private static float[] intersection(Grid g,float[] f,int a,int b){
        if(a>b){int t=a;a=b;b=t;} // same arithmetic on every shared edge
        float t=(ISO-f[a])/(f[b]-f[a]);
        float[] p=new float[4];
        for(int j=0;j<3;j++)p[j]=coordinate(g,a,j)+t*(coordinate(g,b,j)-coordinate(g,a,j));
        float dx=(1-t)*(f[a+1]-f[a-1])+t*(f[b+1]-f[b-1]);
        float dy=(1-t)*(f[a+g.nx]-f[a-g.nx])+t*(f[b+g.nx]-f[b-g.nx]);
        float dz=(1-t)*(f[a+g.xy]-f[a-g.xy])+t*(f[b+g.xy]-f[b-g.xy]);
        float len=(float)Math.sqrt(dx*dx+dy*dy+dz*dz);
        p[3]=len>1e-8f?.70f+.30f*Math.abs((dx*.36f+dy*.8f+dz*.48f)/len):.85f;
        return p;
    }
    private static boolean tetra(Grid g,float[] f,int[] corners,int[] tet,Output out,int[] in,int[] outside){
        int ni=0,no=0;
        for(int k:tet){int id=corners[k];if(f[id]>ISO)in[ni++]=id;else outside[no++]=id;}
        if(ni==0||no==0)return true;
        float[] direction=new float[3];
        for(int j=0;j<3;j++){
            for(int k=0;k<no;k++)direction[j]+=coordinate(g,outside[k],j)/no;
            for(int k=0;k<ni;k++)direction[j]-=coordinate(g,in[k],j)/ni;
        }
        if(ni==1||no==1){
            int a=ni==1?in[0]:outside[0];int[] b=ni==1?outside:in;
            return out.add(intersection(g,f,a,b[0]),intersection(g,f,a,b[1]),intersection(g,f,a,b[2]),direction);
        }
        float[] a=intersection(g,f,in[0],outside[0]),b=intersection(g,f,in[0],outside[1]);
        float[] c=intersection(g,f,in[1],outside[0]),d=intersection(g,f,in[1],outside[1]);
        return out.add(a,b,d,direction)&&out.add(a,d,c,direction);
    }
    private static float[] extract(Grid g,float[] f,IntConsumer progress){
        Output out=new Output();int[] corners=new int[8],in=new int[4],outside=new int[4];
        for(int z=1;z<g.nz-2;z++){
            check();progress.accept(70+(int)(29L*z/(g.nz-2)));
            for(int y=1;y<g.ny-2;y++)for(int x=1;x<g.nx-2;x++){
                int k=g.index(x,y,z),mask=0;
                for(int j=0;j<8;j++){
                    int id=k+(j&1)+((j>>1)&1)*g.nx+((j>>2)&1)*g.xy;
                    corners[j]=id;if(f[id]>ISO)mask|=1<<j;
                }
                if(mask==0||mask==255)continue;
                for(int[] tet:TETS)if(!tetra(g,f,corners,tet,out,in,outside))return null;
            }
        }
        progress.accept(100);
        return Arrays.copyOf(out.data,out.size);
    }
}
