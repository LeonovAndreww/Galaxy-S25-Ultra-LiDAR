package com.vavin.vl53live;

import java.util.*;
import java.io.*;
/** текстурируем по ключевым rgb-кадрам с учётом их собственных временных меток и поз. */

// натягиваем фотографии на геометрию, выбирая ракурсы и пряча швы.
final class PhotoMesh {
    static final int W=512,H=384,MAX=32,AW=3072,AH=3072;
    // кадр содержит позу и параметры проекции, а не просто красивую фотографию.
    static final class Frame {
        final long ts;
        final float[] t, q;
        final float fx, fy, cx, cy;
        final int[] rgb;
        final float sharpness;
        Frame(long ts, float[] t, float[] q, float fx, float fy, float cx, float cy, int[] rgb) {
            this.ts = ts;
            this.t = t.clone();
            this.q = q.clone();
            this.fx = fx;
            this.fy = fy;
            this.cx = cx;
            this.cy = cy;
            this.rgb = rgb;
            this.sharpness=sharpness(rgb);
            int[] band=validRows(rgb);top=band[0];bottom=band[1];
        }
        /** rows [top,bottom) hold real image; outside them the GPU copy repeats the edge row
         *  (the 16:9 camera texture does not cover the 4:3 image frame). */
        final int top,bottom;
        float[] unproject(float x,float y,float depth){return ScanMap.transform(new float[]{(x-cx)*depth/fx,-(y-cy)*depth/fy,-depth},t,q);}
        boolean project(float x,float y,float z,float[] out) {
            return projectUnclipped(x,y,z,out) && out[0]>=0 && out[0]<W-1 && out[1]>=top && out[1]<bottom-1;
        }
        boolean projectUnclipped(float x, float y, float z, float[] out) {
            // переносим точку из координат якоря в камеру и применяем перспективную проекцию.
            float px = x - t[0], py = y - t[1], pz = z - t[2], qx = - q[0], qy = - q[1], qz = - q[2], qw = q[3];
            float a = 2 * (qy * pz - qz * py), b = 2 * (qz * px - qx * pz), c = 2 * (qx * py - qy * px);
            float xx = px + qw * a + qy * c - qz * b, yy = py + qw * b + qz * a - qx * c, zz = - (pz + qw * c + qx * b - qy * a);
            if (zz < .05f) return false;
            out[0] = fx * xx / zz + cx;
            out[1] = - fy * yy / zz + cy;
            out[2] = zz;
            return Float.isFinite(out[0]+out[1]+out[2]);
        }
    }
    /** finds leading and trailing rows that only repeat their neighbour. */
    static int[] validRows(int[] rgb){
        int top=0,bottom=H;
        while(top<H/3&&sameRow(rgb,top,top+1))top++;
        while(bottom>H*2/3&&sameRow(rgb,bottom-1,bottom-2))bottom--;
        // the last repeated row is still a real edge row of the image
        return new int[]{top,bottom};
    }
    private static boolean sameRow(int[] rgb,int a,int b){
        long diff=0;
        for(int x=0;x<W;x++){int p=rgb[a*W+x],q=rgb[b*W+x];
            diff+=Math.abs(((p>>16)&255)-((q>>16)&255))+Math.abs(((p>>8)&255)-((q>>8)&255))+Math.abs((p&255)-(q&255));}
        return diff<=W*3/2;
    }
    private final ArrayList<Frame> frames = new ArrayList<> ();
    private int capacity=MAX;
    private float[][] spacing;
    synchronized void setNeural(boolean enabled){capacity=enabled?NeuralFusion.MAX_VIEWS:MAX;spacing=enabled?new float[capacity][capacity]:null;}
    synchronized void clear() {
        frames.clear();
    }
    synchronized int size() {
        return frames.size();
    }
    synchronized boolean needed(float[] t, float[] q, long ts) {
        if (frames.isEmpty()) return true;
        Frame last = frames.get(frames.size() - 1);
        if (ts - last.ts < 250_000_000L) return false;
        for (Frame f: frames) if (ScanMap.distance(t, f.t) < .025f && PoseGate.angle(q, f.q) < 5) return false;
        return true;
    }
    synchronized void add(Frame f) {
        if(spacing!=null){
            // Distances between old poses are cached, so a larger archive
            // doesn't multiply quaternion calculations in the capture thread.
            int n=frames.size();
            float[] distance=new float[n];
            for(int i=0;i<n;i++)distance[i]=poseDistance(f,frames.get(i));
            if(n>=capacity){
                int drop=0;float best=Float.POSITIVE_INFINITY;
                for(int i=0;i<n;i++){
                    float closest=distance[i];
                    for(int j=0;j<n;j++)if(i!=j)closest=Math.min(closest,spacing[i][j]);
                    if(closest<best||(closest==best&&frames.get(i).sharpness<frames.get(drop).sharpness)){best=closest;drop=i;}
                }
                frames.remove(drop);
                for(int i=0;i<n-1;i++)for(int j=0;j<n-1;j++)spacing[i][j]=spacing[i<drop?i:i+1][j<drop?j:j+1];
                for(int i=drop;i<n-1;i++)distance[i]=distance[i+1];
                n--;
            }
            for(int i=0;i<n;i++)spacing[i][n]=spacing[n][i]=distance[i];
            spacing[n][n]=0;frames.add(f);return;
        }
        if (frames.size() >= capacity) {
            int drop = 0;
            float best = Float.MAX_VALUE;
            for (int i = 0; i < frames.size(); i++) {
                Frame a = frames.get(i);
                float closest = Float.MAX_VALUE;
                for (int j = 0; j < frames.size(); j++) if (i != j) {
                    Frame b = frames.get(j);
                    closest = Math.min(closest, ScanMap.distance(a.t, b.t) + .005f * PoseGate.angle(a.q, b.q));
                }
                if (closest < best) {
                    best = closest;
                    drop = i;
                }
            }
            frames.remove(drop);
        }
        frames.add(f);
    }
    synchronized ArrayList<Frame> snapshot() {
        return new ArrayList<> (frames);
    }
    static float poseDistance(Frame a,Frame b){return ScanMap.distance(a.t,b.t)+.005f*PoseGate.angle(a.q,b.q);}
    static ArrayList<Frame> select(List<Frame> source,int count){
        if(source.size()<=count)return new ArrayList<>(source);
        ArrayList<Frame> out=new ArrayList<>();if(count<=0)return out;
        int n=source.size();boolean[] used=new boolean[n];float[] closest=new float[n];Arrays.fill(closest,Float.POSITIVE_INFINITY);
        float maxSharp=1;int best=0;
        for(int i=0;i<n;i++)if(source.get(i).sharpness>maxSharp){maxSharp=source.get(i).sharpness;best=i;}
        while(out.size()<count){
            Frame a=source.get(best);used[best]=true;out.add(a);
            float score=-1;int next=-1;
            for(int i=0;i<n;i++)if(!used[i]){
                Frame b=source.get(i);
                closest[i]=Math.min(closest[i],ScanMap.distance(a.t,b.t)+.005f*PoseGate.angle(a.q,b.q));
                float value=closest[i]*(.85f+.15f*b.sharpness/maxSharp);
                if(value>score){score=value;next=i;}
            }
            if(next<0)break;best=next;
        }
        out.sort(Comparator.comparingLong(a->a.ts));return out;
    }
    static final class Baked {
        final float[] uv;
        final int[] pixels;
        final int textured,faces,observed;
        Baked(float[] uv,int[] pixels,int textured,int faces){this(uv,pixels,textured,faces,textured);}
        Baked(float[] uv,int[] pixels,int textured,int faces,int observed){
            this.uv=uv;this.pixels=pixels;this.textured=textured;this.faces=faces;this.observed=observed;
        }
    }
    private static final int ZW=256,ZH=192,TOP=4;
    private static int zi(float x,float y) {
        int ix=Math.max(0,Math.min(ZW-1,(int)((x+.5f)*ZW/W)));
        int iy=Math.max(0,Math.min(ZH-1,(int)((y+.5f)*ZH/H)));
        return iy*ZW+ix;
    }
    static float depthAt(float[] z,float x,float y){return z[zi(x,y)];}
    private static int luminance(int c) {
        return (77*((c>>16)&255)+150*((c>>8)&255)+29*(c&255))>>8;
    }
    private static float sharpness(int[] rgb) {
        double sum=0;int n=0;
        for(int y=2;y<H-2;y+=4) for(int x=2;x<W-2;x+=4) {
            int k=y*W+x,c=luminance(rgb[k]);
            int lap=4*c-luminance(rgb[k-1])-luminance(rgb[k+1])-luminance(rgb[k-W])-luminance(rgb[k+W]);
            sum+=Math.min(80,Math.abs(lap));n++;
        }
        return (float)(sum/Math.max(1,n));
    }
    static boolean visible(Frame fr,float[] depth,float[] p,float[] out) {
        if(!fr.project(p[0],p[1],p[2],out)) return false;
        int idx=zi(out[0],out[1]);
        float z=depth[idx],tolerance=Math.max(.006f,out[2]*.012f);
        if(Float.isFinite(z)) return out[2]<=z+tolerance;
        // A tiny triangle may miss a raster sample. Do not treat a hole in the depth
        // buffer as an occluder unless neighbouring samples consistently lie in front.
        int x=idx%ZW,y=idx/ZW,front=0;
        for(int dy=-1;dy<=1;dy++) for(int dx=-1;dx<=1;dx++) {
            if(x+dx<0 || x+dx>=ZW || y+dy<0 || y+dy>=ZH) continue;
            if(depth[(y+dy)*ZW+x+dx]+tolerance<out[2]) front++;
        }
        return front<3;
    }
    private static int sample(Frame f,float x,float y) {
        int ix=Math.min(W-2,Math.max(0,(int)x)),iy=Math.min(H-2,Math.max(0,(int)y));
        float u=ScanMap.clamp(x-ix,0,1),v=ScanMap.clamp(y-iy,0,1);
        int a=f.rgb[iy*W+ix],b=f.rgb[iy*W+ix+1],c=f.rgb[(iy+1)*W+ix],d=f.rgb[(iy+1)*W+ix+1];
        int color=0xff000000;
        for(int shift=0;shift<=16;shift+=8) {
            float k=((a>>shift)&255)*(1-u)*(1-v)+((b>>shift)&255)*u*(1-v)
                +((c>>shift)&255)*(1-u)*v+((d>>shift)&255)*u*v;
            color|=Math.round(k)<<shift;
        }
        return color;
    }
    static float[] depthBuffer(float[] m,Frame frame) {
        float[] depth=new float[ZW*ZH];Arrays.fill(depth,Float.POSITIVE_INFINITY);
        float[] a=new float[3],b=new float[3],c=new float[3];
        for(int i=0;i<m.length;i+=12) {
            if((i&4095)==0 && Thread.currentThread().isInterrupted()) break;
            // Triangles crossing an image boundary still occlude the visible part.
            if(frame.projectUnclipped(m[i],m[i+1],m[i+2],a)
                && frame.projectUnclipped(m[i+4],m[i+5],m[i+6],b)
                && frame.projectUnclipped(m[i+8],m[i+9],m[i+10],c)) raster(depth,a,b,c);
        }
        return depth;
    }
    private static final float[][] SAMPLES={
        {1f/3,1f/3,1f/3},{.80f,.10f,.10f},{.10f,.80f,.10f},{.10f,.10f,.80f},
        {.45f,.45f,.10f},{.45f,.10f,.45f},{.10f,.45f,.45f}
    };
    private static void point(float[] out,float[] a,float[] b,float[] c,float u,float v) {
        for(int j=0;j<3;j++) out[j]=(1-u-v)*a[j]+u*b[j]+v*c[j];
    }
    private static float faceScore(Frame fr,float[] depth,float[] a,float[] b,float[] c,float[] n,
                                   float[] p,float[] proj,float focus) {
        point(p,a,b,c,1f/3,1f/3);
        float[] d=ScanMap.sub(fr.t,p);
        float dist=ScanMap.norm(d),cos=Math.abs(ScanMap.dot(d,n))/Math.max(.001f,dist);
        if(cos<.30f) return 0;
        float sum=0;int seen=0;
        for(float[] w:SAMPLES) {
            point(p,a,b,c,w[1],w[2]);
            if(!visible(fr,depth,p,proj)) continue;
            float edge=Math.min(Math.min(proj[0],W-1-proj[0]),Math.min(proj[1]-fr.top,fr.bottom-1-proj[1]));
            sum+=Math.min(1,edge/24f);seen++;
        }
        if(seen<3) return 0;
        float fraction=seen/(float)SAMPLES.length;
        return fraction*fraction*(sum/seen)*cos*cos*cos*focus
            *(float)Math.sqrt(fr.fx*fr.fy)/Math.max(.08f,dist);
    }
    private static void offer(int[] ids,float[] weights,int id,float score) {
        if(score<=0) return;
        for(int i=0;i<ids.length;i++) if(score>weights[i]) {
            for(int j=ids.length-1;j>i;j--) {ids[j]=ids[j-1];weights[j]=weights[j-1];}
            ids[i]=id;weights[i]=score;return;
        }
    }
    private static float smoothstep(float x) { x=ScanMap.clamp(x,0,1);return x*x*(3-2*x); }
    private static int adjust(int rgb,float gain) {
        int out=0xff000000;
        for(int shift=0;shift<=16;shift+=8) out|=Math.min(255,Math.round(((rgb>>shift)&255)*gain))<<shift;
        return out;
    }
    private static int mixColor(int a,int b,float w) {
        int out=0xff000000;
        for(int shift=0;shift<=16;shift+=8) out|=Math.round(((a>>shift)&255)*(1-w)+((b>>shift)&255)*w)<<shift;
        return out;
    }
    private static boolean comparable(int a,int b) {
        int x=luminance(a),y=luminance(b);
        if(x<28||y<28||x>225||y>225)return false;
        for(int shift=0;shift<=16;shift+=8)
            if(Math.abs(((a>>shift)&255)/(float)x-((b>>shift)&255)/(float)y)>.20f)return false;
        return true;
    }
    // Estimate exposure only from identical visible 3D surface samples. Do not
    // use whole-image means, which change with the scene content.
    private static float[] exposure(float[] m,List<Frame> f,float[][] z) {
        int n=f.size(),nf=m.length/12;
        float[][] sum=new float[n][n];int[][] count=new int[n][n];
        int[] rgb=new int[n];boolean[] seen=new boolean[n];
        float[] p=new float[3],projection=new float[3];
        int step=Math.max(1,nf/1500);
        for(int face=0;face<nf;face+=step) {
            if(Thread.currentThread().isInterrupted())break;
            int k=face*12;
            for(int j=0;j<3;j++)p[j]=(m[k+j]+m[k+4+j]+m[k+8+j])/3;
            float[] a=SeamJoin.v(m,k),b=SeamJoin.v(m,k+4),c=SeamJoin.v(m,k+8);
            float[] normal=ScanMap.cross(ScanMap.sub(b,a),ScanMap.sub(c,a));
            if(!ScanMap.normalize(normal))continue;
            for(int i=0;i<n;i++) {
                float[] view=ScanMap.sub(f.get(i).t,p);
                seen[i]=Math.abs(ScanMap.dot(view,normal))>.55f*ScanMap.norm(view)&&visible(f.get(i),z[i],p,projection);
                if(seen[i])rgb[i]=sample(f.get(i),projection[0],projection[1]);
            }
            for(int i=0;i<n;i++)if(seen[i])for(int j=i+1;j<n;j++)if(seen[j]&&comparable(rgb[i],rgb[j])){
                float d=(float)Math.log(luminance(rgb[i])/(double)luminance(rgb[j]));
                if(Math.abs(d)>.40f)continue;
                sum[i][j]+=d;sum[j][i]-=d;count[i][j]++;count[j][i]++;
            }
        }
        float[] log=new float[n];
        for(int pass=0;pass<24;pass++){
            float[] next=log.clone();
            for(int i=0;i<n;i++){
                double v=0,w=4;
                for(int j=0;j<n;j++)if(count[i][j]>=8){
                    float q=Math.min(100,count[i][j]);
                    v+=q*(log[j]-sum[i][j]/count[i][j]);w+=q;
                }
                next[i]=ScanMap.clamp((log[i]+(float)(v/w))*.5f,-.22f,.22f);
            }
            log=next;
        }
        for(int i=0;i<n;i++)log[i]=(float)Math.exp(log[i]);
        return log;
    }
    private static final class EdgeFaces {
        int a=-1,b=-1;
    }
    private static long edge(int a,int b){return ((long)Math.min(a,b)<<32)|(Math.max(a,b)&0xffffffffL);}
    // Shared view weights on vertices make the two sides of a seam evaluate the
    // same physical point with the same blend, including at three-way junctions.
    private static final class Blend {
        final int[] ids=new int[3];
        final float[] weight=new float[3];
        Blend(){Arrays.fill(ids,-1);}
        void add(int k,float w){
            for(int i=0;i<ids.length;i++)if(ids[i]==k||ids[i]<0){ids[i]=k;weight[i]+=w;return;}
            int min=0;for(int i=1;i<weight.length;i++)if(weight[i]<weight[min])min=i;
            if(w>weight[min]){ids[min]=k;weight[min]=w;}
        }
        void normalize(){float s=0;for(float w:weight)s+=w;if(s>0)for(int i=0;i<weight.length;i++)weight[i]/=s;}
    }
    private static int blendSample(Blend a,Blend b,Blend c,float wa,float wb,float wc,List<Frame> f,float[][] z,float[] gain,float[] p,float[] proj,int[] ids,float[] weights){
        Arrays.fill(ids,-1);Arrays.fill(weights,0);
        for(int i=0;i<3;i++)for(int j=0;j<3;j++){
            Blend blend=i==0?a:i==1?b:c;
            float bary=i==0?wa:i==1?wb:wc;
            int id=blend.ids[j];float w=bary*blend.weight[j];
            if(id<0||w<.001f)continue;
            for(int k=0;k<ids.length;k++)if(ids[k]==id||ids[k]<0){ids[k]=id;weights[k]+=w;break;}
        }
        float red=0,green=0,blue=0,total=0;
        for(int i=0;i<ids.length&&ids[i]>=0;i++){
            int k=ids[i];if(!visible(f.get(k),z[k],p,proj))continue;
            int rgb=adjust(sample(f.get(k),proj[0],proj[1]),gain[k]);
            float w=weights[i];red+=w*((rgb>>16)&255);green+=w*((rgb>>8)&255);blue+=w*(rgb&255);total+=w;
        }
        return total==0?0:0xff000000|(Math.round(red/total)<<16)|(Math.round(green/total)<<8)|Math.round(blue/total);
    }
    private static int rgb(float r,float g,float b){
        return 0xff000000|(Math.round(ScanMap.clamp(r,0,255))<<16)|(Math.round(ScanMap.clamp(g,0,255))<<8)|Math.round(ScanMap.clamp(b,0,255));
    }
    private static int interpolated(int a,int b,int c,float wa,float wb,float wc){
        return rgb(wa*((a>>16)&255)+wb*((b>>16)&255)+wc*((c>>16)&255),
            wa*((a>>8)&255)+wb*((b>>8)&255)+wc*((c>>8)&255),
            wa*(a&255)+wb*(b&255)+wc*(c&255));
    }
    private static int[] vertexColors(MeshPolish.Topology topology,Blend[] shared,List<Frame> f,float[][] z,float[] gain){
        topology.normals();int n=topology.vertices.size();int[] colors=new int[n];
        boolean[] fixed=new boolean[n];int[] ids=new int[9];float[] weights=new float[9],proj=new float[3];
        ArrayDeque<Integer> queue=new ArrayDeque<>();double red=0,green=0,blue=0;int samples=0;
        for(int i=0;i<n;i++){
            if((i&255)==0&&Thread.currentThread().isInterrupted())return colors;
            MeshPolish.Vertex vertex=topology.vertices.get(i);
            int color=blendSample(shared[i],shared[i],shared[i],1,0,0,f,z,gain,vertex.p,proj,ids,weights);
            if(color==0){
                float best=0;
                for(int j=0;j<f.size();j++){
                    Frame fr=f.get(j);if(!visible(fr,z[j],vertex.p,proj))continue;
                    float[] view=ScanMap.sub(fr.t,vertex.p);float distance=ScanMap.norm(view);
                    float cos=Math.abs(ScanMap.dot(vertex.n,view))/Math.max(.001f,distance);
                    float q=cos*cos/Math.max(.08f,distance);
                    if(q>best){best=q;color=adjust(sample(fr,proj[0],proj[1]),gain[j]);}
                }
            }
            if(color!=0){
                colors[i]=color;fixed[i]=true;queue.add(i);samples++;
                red+=(color>>16)&255;green+=(color>>8)&255;blue+=color&255;
            }
        }
        // Multi-source diffusion never invents new photographic detail. It only
        // extends the nearest available surface colors into unobserved areas.
        while(!queue.isEmpty()){
            int i=queue.removeFirst();
            for(int j:topology.vertices.get(i).adjacent)if(colors[j]==0){colors[j]=colors[i];queue.add(j);}
        }
        int fallback=samples>0?rgb((float)(red/samples),(float)(green/samples),(float)(blue/samples)):0xff909090;
        for(int i=0;i<n;i++)if(colors[i]==0)colors[i]=fallback;
        for(int pass=0;pass<6;pass++){
            int[] next=colors.clone();
            for(int i=0;i<n;i++)if(!fixed[i]){
                MeshPolish.Vertex v=topology.vertices.get(i);
                float r=0,g=0,b=0,w=0;
                for(int j:v.adjacent){
                    MeshPolish.Vertex q=topology.vertices.get(j);
                    float weight=1/Math.max(.005f,ScanMap.distance(v.p,q.p));
                    int color=colors[j];r+=weight*((color>>16)&255);g+=weight*((color>>8)&255);b+=weight*(color&255);w+=weight;
                }
                if(w>0)next[i]=rgb(r/w,g/w,b/w);
            }
            colors=next;
        }
        return colors;
    }
    // Fill an entire triangle tile and its filtering gutter. The nearest
    // photograph sample fades into the shared mesh color over missing texels.
    private static void completeTile(int[] pixels,int tx,int ty,int tile,boolean[] valid,int[] queue,int[] distance,int[] seed,int ca,int cb,int cc){
        int size=tile*tile,tail=0,head=0;float span=tile-3;
        Arrays.fill(distance,0,size,-1);
        for(int k=0;k<size;k++)if(valid[k]){queue[tail++]=k;distance[k]=0;seed[k]=k;}
        while(head<tail){
            int k=queue[head++],x=k%tile,y=k/tile;
            for(int d=0;d<4;d++){
                int j=d==0?(x>0?k-1:-1):d==1?(x+1<tile?k+1:-1):d==2?(y>0?k-tile:-1):(y+1<tile?k+tile:-1);
                if(j<0||distance[j]>=0)continue;
                distance[j]=distance[k]+1;seed[j]=seed[k];queue[tail++]=j;
            }
        }
        for(int k=0;k<size;k++)if(!valid[k]){
            int x=k%tile,y=k/tile;
            float u=ScanMap.clamp((x-1)/span,0,1),v=ScanMap.clamp((y-1)/span,0,1);
            if(u+v>1){float t=u+v;u/=t;v/=t;}
            int fill=interpolated(ca,cb,cc,1-u-v,u,v);
            if(distance[k]>=0){
                int s=seed[k],source=pixels[(ty+s/tile)*AW+tx+s%tile];
                fill=mixColor(source,fill,smoothstep(distance[k]/Math.max(3f,tile*.20f)));
            }
            pixels[(ty+y)*AW+tx+x]=fill;
        }
    }
    static Baked bake(float[] m,List<Frame> f){return bake(m,f,value->{});}
    static Baked bake(float[] m,List<Frame> f,java.util.function.IntConsumer progress) {
        int nf=m.length/12;
        float[] uv=new float[nf*6];Arrays.fill(uv,-1);
        int[] pixels=new int[AW*AH];Arrays.fill(pixels,0xff909090);
        if(nf==0||f.isEmpty())return new Baked(uv,pixels,0,nf);
        int views=f.size();
        float[][] z=new float[views][];
        float[] focus=new float[views];float average=0;
        for(Frame fr:f)average+=fr.sharpness;
        average=Math.max(1,average/views);
        for(int k=0;k<views;k++){
            if(Thread.currentThread().isInterrupted())return new Baked(uv,pixels,0,nf);
            progress.accept(2+12*k/views);
            z[k]=depthBuffer(m,f.get(k));
            focus[k]=ScanMap.clamp((f.get(k).sharpness+average)/(2*average),.80f,1.20f);
        }
        progress.accept(16);
        float[] gain=exposure(m,f,z);
        int tile=Math.min(64,AW/(int)Math.ceil(Math.sqrt(nf)));
        if(tile<5)return new Baked(uv,pixels,0,nf);
        int cols=AW/tile,textured=0,observed=0;
        if((long)cols*(AH/tile)<nf)return new Baked(uv,pixels,0,nf);
        MeshPolish.Topology topology=new MeshPolish.Topology(m);
        int[] labels=new int[nf];Arrays.fill(labels,-1);
        int[][] neighbours=new int[nf][3];for(int[] row:neighbours)Arrays.fill(row,-1);
        HashMap<Long,EdgeFaces> edges=new HashMap<>();
        float[][] scores=new float[nf][views];
        float[] a=new float[3],b=new float[3],c=new float[3],p=new float[3],proj=new float[3];
        for(int face=0;face<nf;face++){
            if((face&127)==0){if(Thread.currentThread().isInterrupted())return new Baked(uv,pixels,0,nf);progress.accept(20+(int)(28L*face/nf));}
            int at=face*12;
            System.arraycopy(m,at,a,0,3);System.arraycopy(m,at+4,b,0,3);System.arraycopy(m,at+8,c,0,3);
            float[] n=ScanMap.cross(ScanMap.sub(b,a),ScanMap.sub(c,a));
            if(!ScanMap.normalize(n))continue;
            float max=0;
            for(int k=0;k<views;k++){
                float value=faceScore(f.get(k),z[k],a,b,c,n,p,proj,focus[k]);
                scores[face][k]=value;
                if(value>max){max=value;labels[face]=k;}
            }
            if(max>0)for(int k=0;k<views;k++)scores[face][k]/=max;
            for(int j=0;j<3;j++){
                long key=edge(topology.index[face*3+j],topology.index[face*3+(j+1)%3]);
                EdgeFaces ef=edges.computeIfAbsent(key,k->new EdgeFaces());
                if(ef.a<0){ef.a=face*3+j;}
                else if(ef.b<0){ef.b=face*3+j;neighbours[face][j]=ef.a/3;neighbours[ef.a/3][ef.a%3]=face;}
            }
        }
        // Optimize the frame labels in both directions. A single view should cover
        // a connected region, unless another view has substantially better visibility.
        for(int pass=0;pass<5;pass++)for(int it=0;it<nf;it++){
            int face=(pass%2==0?it:nf-1-it);int best=labels[face];float quality=-1;
            for(int k=0;k<views;k++){
                if(scores[face][k]<.55f)continue;
                float q=scores[face][k];
                for(int nb:neighbours[face])if(nb>=0&&labels[nb]==k)q+=.18f;
                if(q>quality){quality=q;best=k;}
            }
            labels[face]=best;
        }
        Blend[] shared=new Blend[topology.vertices.size()];for(int i=0;i<shared.length;i++)shared[i]=new Blend();
        for(int face=0;face<nf;face++)if(labels[face]>=0)
            for(int j=0;j<3;j++)shared[topology.index[face*3+j]].add(labels[face],scores[face][labels[face]]);
        for(Blend v:shared)v.normalize();
        progress.accept(50);
        int[] surfaceColors=vertexColors(topology,shared,f,z,gain);
        if(Thread.currentThread().isInterrupted())return new Baked(uv,pixels,0,nf,0);
        int[] ids=new int[TOP],blendIds=new int[9];
        int[] queue=new int[tile*tile],distanceMap=new int[tile*tile],seed=new int[tile*tile];
        boolean[] validTile=new boolean[tile*tile];
        float[] ranked=new float[TOP],blendWeights=new float[9];
        for(int face=0;face<nf;face++){
            if((face&127)==0){if(Thread.currentThread().isInterrupted())break;progress.accept(58+(int)(41L*face/nf));}
            int primary=labels[face];
            int at=face*12;
            System.arraycopy(m,at,a,0,3);System.arraycopy(m,at+4,b,0,3);System.arraycopy(m,at+8,c,0,3);
            Arrays.fill(ids,-1);Arrays.fill(ranked,0);
            for(int k=0;k<views;k++)if(k!=primary)offer(ids,ranked,k,scores[face][k]);
            int ia=topology.index[face*3],ib=topology.index[face*3+1],ic=topology.index[face*3+2];
            Blend va=shared[ia],vb=shared[ib],vc=shared[ic];
            float area2=ScanMap.norm(ScanMap.cross(ScanMap.sub(b,a),ScanMap.sub(c,a)));
            float ha=area2/Math.max(.00001f,ScanMap.distance(b,c)),hb=area2/Math.max(.00001f,ScanMap.distance(a,c)),hc=area2/Math.max(.00001f,ScanMap.distance(a,b));
            float band=Math.min(.012f,.28f*Math.min(ha,Math.min(hb,hc)));
            int tx=face%cols*tile,ty=face/cols*tile;float span=tile-3;
            int valid=0,interior=0,insideValid=0;
            Arrays.fill(validTile,false);
            for(int y=0;y<tile;y++)for(int x=0;x<tile;x++){
                float u=ScanMap.clamp((x-1)/span,0,1),v=ScanMap.clamp((y-1)/span,0,1);
                boolean inside=x>=1&&y>=1&&x<=tile-2&&y<=tile-2&&u+v<=1.00001f;
                if(inside)interior++;
                if(u+v>1){float t=u+v;u/=t;v/=t;}
                float w=1-u-v;
                point(p,a,b,c,u,v);
                int color=0;
                for(int j=-1;j<TOP;j++){
                    int k=j<0?primary:ids[j];if(k<0)continue;
                    Frame fr=f.get(k);if(!visible(fr,z[k],p,proj))continue;
                    color=adjust(sample(fr,proj[0],proj[1]),gain[k]);break;
                }
                float distance=Math.min(w*ha,Math.min(u*hb,v*hc));
                float amount=1-smoothstep(distance/Math.max(.0001f,band));
                if(amount>.001f && (va.weight[0]<.999f||vb.weight[0]<.999f||vc.weight[0]<.999f||va.ids[0]!=primary||vb.ids[0]!=primary||vc.ids[0]!=primary)){
                    int seam=blendSample(va,vb,vc,w,u,v,f,z,gain,p,proj,blendIds,blendWeights);
                    if(seam!=0)color=color==0?seam:mixColor(color,seam,amount);
                }
                if(color!=0){pixels[(ty+y)*AW+tx+x]=color;validTile[y*tile+x]=true;valid++;if(inside)insideValid++;}
            }
            if(insideValid>0)observed++;
            completeTile(pixels,tx,ty,tile,validTile,queue,distanceMap,seed,surfaceColors[ia],surfaceColors[ib],surfaceColors[ic]);
            int base=face*6;
            uv[base]=(tx+1.5f)/AW;uv[base+1]=(ty+1.5f)/AH;
            uv[base+2]=(tx+1.5f+span)/AW;uv[base+3]=uv[base+1];
            uv[base+4]=uv[base];uv[base+5]=(ty+1.5f+span)/AH;
            textured++;
        }
        progress.accept(100);
        return new Baked(uv,pixels,textured,nf,observed);
    }
    private static String edgeKey(float[] a,float[] b) {
        String x=SeamJoin.id(a),y=SeamJoin.id(b);
        return x.compareTo(y)<0?x+"/"+y:y+"/"+x;
    }
    private static void raster(float[] z,float[] a,float[] b,float[] c) {
        float ax=(a[0]+.5f)*ZW/W,ay=(a[1]+.5f)*ZH/H,bx=(b[0]+.5f)*ZW/W,by=(b[1]+.5f)*ZH/H,
            cx=(c[0]+.5f)*ZW/W,cy=(c[1]+.5f)*ZH/H;
        float d=(by-cy)*(ax-cx)+(cx-bx)*(ay-cy);
        if(Math.abs(d)<1e-6f || !Float.isFinite(d)) return;
        int l=Math.max(0,(int)Math.floor(Math.min(ax,Math.min(bx,cx)))),
            r=Math.min(ZW-1,(int)Math.ceil(Math.max(ax,Math.max(bx,cx)))),
            t=Math.max(0,(int)Math.floor(Math.min(ay,Math.min(by,cy)))),
            bot=Math.min(ZH-1,(int)Math.ceil(Math.max(ay,Math.max(by,cy))));
        for(int y=t;y<=bot;y++) for(int x=l;x<=r;x++) {
            float u=((by-cy)*(x+.5f-cx)+(cx-bx)*(y+.5f-cy))/d,
                v=((cy-ay)*(x+.5f-cx)+(ax-cx)*(y+.5f-cy))/d,w=1-u-v;
            if(Math.min(u,Math.min(v,w))>=0) {
                float depth=1/(u/a[2]+v/b[2]+w/c[2]);
                z[y*ZW+x]=Math.min(z[y*ZW+x],depth);
            }
        }
    }
    static int color(Baked b, int vertex) {
        float u = b.uv[vertex * 2], v = b.uv[vertex * 2 + 1];
        if (u < 0) return 0xff909090;
        return b.pixels[Math.min(AH - 1,(int)(v * AH)) * AW + Math.min(AW - 1,(int)(u * AW))];
    }
    static void obj(Writer out, float[] mesh, Baked b, String material) throws IOException {
        out.write("# VL53L8 surface, meters\nmtllib " + material + "\n");
        MeshPolish.Topology t=new MeshPolish.Topology(mesh);
        for(MeshPolish.Vertex vertex:t.vertices)out.write("v "+vertex.p[0]+" "+vertex.p[1]+" "+vertex.p[2]+"\n");
        for (int i = 0; i < b.uv.length; i += 2) {
            float u = b.uv[i], v = b.uv[i + 1];
            out.write("vt " + Math.max(0, u) + " " + (1 - Math.max(0, v)) + "\n");
        }
        boolean last = false;
        out.write("usemtl gray\n");
        for (int i = 0; i < mesh.length / 4; i += 3) {
            boolean textured = b.uv[2 * i] >= 0;
            if (textured != last) {
                out.write("usemtl " + (textured ? "photo": "gray") + "\n");
                last = textured;
            }
            int a = i + 1, c = i + 2, d = i + 3;
            out.write("f "+(t.index[i]+1)+"/"+a+" "+(t.index[i+1]+1)+"/"+c+" "+(t.index[i+2]+1)+"/"+d+"\n");
        }
    }
    static void mtl(Writer out, String atlas) throws IOException {
        out.write("newmtl gray\nKa 0.1 0.1 0.1\nKd 0.65 0.65 0.65\nillum 1\n\nnewmtl photo\nKa 0.1 0.1 0.1\nKd 1 1 1\nillum 1\nmap_Kd " + atlas + "\n");
    }
}
