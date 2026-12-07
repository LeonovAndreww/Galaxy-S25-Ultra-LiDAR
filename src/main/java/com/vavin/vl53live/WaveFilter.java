package com.vavin.vl53live;
import java.util.*;

/** Multi-ring robust regression of height; never uses the suspect vertex in the fit. */
final class WaveFilter {
    private static final float RADIUS=.085f;
    private static final int MAX=48;
    static void apply(MeshPolish.Topology t,int passes){
        int n=t.vertices.size();
        if(n<7)return;
        int[] seen=new int[n],queue=new int[MAX],depth=new int[MAX];
        double[] x=new double[MAX],y=new double[MAX],h=new double[MAX],weight=new double[MAX];
        for(int pass=0;pass<passes;pass++){
            if(Thread.currentThread().isInterrupted())return;
            t.normals();Arrays.fill(seen,0);
            float[][] next=new float[n][];
            for(int i=0;i<n;i++){
                if((i&127)==0&&Thread.currentThread().isInterrupted())return;
                MeshPolish.Vertex center=t.vertices.get(i);next[i]=center.p;
                if(center.adjacent.size()<3)continue;
                int count=1;queue[0]=i;depth[0]=0;seen[i]=i+1;
                for(int at=0;at<count&&count<MAX;at++){
                    if(depth[at]>=3)continue;
                    for(int j:t.vertices.get(queue[at]).adjacent){
                        if(seen[j]==i+1)continue;
                        seen[j]=i+1;
                        if(ScanMap.distance(t.vertices.get(j).p,center.p)>RADIUS)continue;
                        queue[count]=j;depth[count++]=depth[at]+1;
                        if(count==MAX)break;
                    }
                }
                if(count<7)continue;
                float[] normal=new float[3];
                float[] ref=center.n;
                for(int k=1;k<count;k++){
                    MeshPolish.Vertex v=t.vertices.get(queue[k]);
                    float s=ScanMap.dot(ref,v.n)<0?-1:1,w=depth[k]>=2?1f:.45f;
                    for(int j=0;j<3;j++)normal[j]+=s*w*v.n[j];
                }
                if(!ScanMap.normalize(normal))continue;
                float[] u=ScanMap.cross(Math.abs(normal[1])<.9f?new float[]{0,1,0}:new float[]{1,0,0},normal);
                if(!ScanMap.normalize(u))continue;
                float[] v=ScanMap.cross(normal,u);
                int m=0,sectors=0;
                for(int k=1;k<count;k++){
                    float[] d=ScanMap.sub(t.vertices.get(queue[k]).p,center.p);
                    double a=ScanMap.dot(d,u),b=ScanMap.dot(d,v),z=ScanMap.dot(d,normal),r2=a*a+b*b;
                    if(r2<.000009||r2>RADIUS*RADIUS||Math.abs(z)>.075)continue;
                    x[m]=a/.04;y[m]=b/.04;h[m]=z;weight[m]=Math.exp(-r2/(2*.050*.050));
                    sectors|=1<<(((int)Math.floor((Math.atan2(b,a)+Math.PI)*4/Math.PI))&7);m++;
                }
                if(m<6||Integer.bitCount(sectors)<5)continue;
                boolean oneSided=false;
                for(int k=0;k<8;k++)if((sectors&((1<<k)|(1<<((k+1)&7))|(1<<((k+2)&7))|(1<<((k+3)&7))))==0)oneSided=true;
                if(oneSided)continue;
                double[] fit=null;
                for(int k=0;k<3;k++){
                    double[][] a=new double[3][4];
                    for(int j=0;j<m;j++){
                        double w=weight[j];
                        if(fit!=null)w*=Math.min(1,.009/Math.max(.0001,Math.abs(h[j]-fit[0]*x[j]-fit[1]*y[j]-fit[2])));
                        double[] row={x[j],y[j],1};
                        for(int q=0;q<3;q++){
                            for(int l=0;l<3;l++)a[q][l]+=w*row[q]*row[l];
                            a[q][3]+=w*row[q]*h[j];
                        }
                    }
                    fit=solve(a);if(fit==null)break;
                }
                if(fit==null||Math.hypot(fit[0],fit[1])>.026)continue;
                int inliers=0;double sum=0;
                for(int k=0;k<m;k++){
                    double r=h[k]-fit[0]*x[k]-fit[1]*y[k]-fit[2];
                    if(Math.abs(r)<=.018){inliers++;sum+=r*r;}
                }
                if(inliers<Math.ceil(m*.70)||Math.sqrt(sum/Math.max(1,inliers))>.013)continue;
                int different=0,aligned=0;
                for(int k=1;k<count;k++){
                    float cos=Math.abs(ScanMap.dot(t.vertices.get(queue[k]).n,normal));
                    if(cos<.55f)different++;if(cos>.85f)aligned++;
                }
                if(different>=count*.35f&&aligned>=count*.30f)continue;
                float move=ScanMap.clamp((float)fit[2]*.85f,-.024f,.024f);
                if(Math.abs(move)<.0008f)continue;
                float[] fitted=ScanMap.sub(normal,ScanMap.sum(SeamJoin.scale(u,(float)(fit[0]/.04)),SeamJoin.scale(v,(float)(fit[1]/.04))));
                if(!ScanMap.normalize(fitted))continue;
                next[i]=ScanMap.sum(center.p,SeamJoin.scale(fitted,move*ScanMap.dot(normal,fitted)));
            }
            SpikeFilter.protectFlatten(t,next);
            int changed=0;
            for(int i=0;i<n;i++)if(next[i]!=t.vertices.get(i).p){t.vertices.get(i).p=next[i];changed++;}
            if(changed==0)break;
        }
    }
    private static double[] solve(double[][] m){
        for(int i=0;i<3;i++){
            int p=i;for(int j=i+1;j<3;j++)if(Math.abs(m[j][i])>Math.abs(m[p][i]))p=j;
            if(Math.abs(m[p][i])<1e-8)return null;
            double[] r=m[i];m[i]=m[p];m[p]=r;double d=m[i][i];
            for(int k=i;k<4;k++)m[i][k]/=d;
            for(int j=0;j<3;j++)if(j!=i){double w=m[j][i];for(int k=i;k<4;k++)m[j][k]-=w*m[i][k];}
        }
        return new double[]{m[0][3],m[1][3],m[2][3]};
    }
}
