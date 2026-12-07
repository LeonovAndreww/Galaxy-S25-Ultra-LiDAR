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
        }
        boolean project(float x,float y,float z,float[] out) {
            return projectUnclipped(x,y,z,out) && out[0]>=0 && out[0]<W-1 && out[1]>=0 && out[1]<H-1;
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
    private final ArrayList<Frame> frames = new ArrayList<> ();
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
        if (frames.size() >= MAX) {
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
    static final class Baked {
        final float[] uv;
        final int[] pixels;
        final int textured, faces;
        Baked(float[] uv, int[] pixels, int textured, int faces) {
            this.uv = uv;
            this.pixels = pixels;
            this.textured = textured;
            this.faces = faces;
        }
    }
    private static final int ZW=256,ZH=192,TOP=4;
    private static int zi(float x,float y) {
        int ix=Math.max(0,Math.min(ZW-1,(int)((x+.5f)*ZW/W)));
        int iy=Math.max(0,Math.min(ZH-1,(int)((y+.5f)*ZH/H)));
        return iy*ZW+ix;
    }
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
            float edge=Math.min(Math.min(proj[0],W-1-proj[0]),Math.min(proj[1],H-1-proj[1]));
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
    static Baked bake(float[] m,List<Frame> f) {
        int nf=m.length/12;
        float[] uv=new float[nf*6];Arrays.fill(uv,-1);
        int[] pixels=new int[AW*AH];Arrays.fill(pixels,0xff909090);
        if(nf==0 || f.isEmpty()) return new Baked(uv,pixels,0,nf);
        float[][] z=new float[f.size()][];
        float[] focus=new float[f.size()];
        float average=0;
        for(Frame fr:f) average+=fr.sharpness;
        average=Math.max(1,average/f.size());
        for(int k=0;k<f.size();k++) {
            if(Thread.currentThread().isInterrupted()) return new Baked(uv,pixels,0,nf);
            z[k]=depthBuffer(m,f.get(k));
            focus[k]=ScanMap.clamp((f.get(k).sharpness+average)/(2*average),.80f,1.20f);
        }
        int tile=Math.min(64,AW/(int)Math.ceil(Math.sqrt(nf)));
        if(tile<5) return new Baked(uv,pixels,0,nf);
        int cols=AW/tile,textured=0;
        if((long)cols*(AH/tile)<nf) return new Baked(uv,pixels,0,nf);
        int[] ids=new int[TOP];
        float[] scores=new float[TOP],a=new float[3],b=new float[3],c=new float[3],p=new float[3],proj=new float[3];
        // Adjacent faces with comparable view quality prefer the same source image.
        // This is label coherence, not averaging pixels from misaligned photographs.
        HashMap<String,Integer> edgeView=new HashMap<>();
        for(int face=0;face<nf;face++) {
            if((face&127)==0 && Thread.currentThread().isInterrupted()) break;
            int at=face*12;
            System.arraycopy(m,at,a,0,3);System.arraycopy(m,at+4,b,0,3);System.arraycopy(m,at+8,c,0,3);
            float[] n=ScanMap.cross(ScanMap.sub(b,a),ScanMap.sub(c,a));
            if(!ScanMap.normalize(n)) continue;
            Arrays.fill(ids,-1);Arrays.fill(scores,0);
            String[] edges={edgeKey(a,b),edgeKey(b,c),edgeKey(c,a)};
            for(int k=0;k<f.size();k++) {
                float score=faceScore(f.get(k),z[k],a,b,c,n,p,proj,focus[k]);
                if(score<=0) continue;
                int same=0;
                for(String e:edges) if(Objects.equals(edgeView.get(e),k)) same++;
                offer(ids,scores,k,score*(1+.10f*same));
            }
            if(ids[0]<0) continue;
            int tx=face%cols*tile,ty=face/cols*tile;
            // Gutter texels are projected to the nearest point of the same triangle.
            float span=tile-3;
            int valid=0,interior=0,insideValid=0;
            for(int y=0;y<tile;y++) for(int x=0;x<tile;x++) {
                float u=ScanMap.clamp((x-1)/span,0,1),v=ScanMap.clamp((y-1)/span,0,1);
                boolean inside=x>=1 && y>=1 && x<=tile-2 && y<=tile-2 && u+v<=1.00001f;
                if(inside) interior++;
                if(u+v>1) {float s=u+v;u/=s;v/=s;}
                point(p,a,b,c,u,v);
                // The whole triangle has a primary view. Other views are used only
                // for a genuinely invisible texel, never averaged into a ghost image.
                for(int j=0;j<TOP && ids[j]>=0;j++) {
                    int k=ids[j];Frame fr=f.get(k);
                    if(!visible(fr,z[k],p,proj)) continue;
                    pixels[(ty+y)*AW+tx+x]=sample(fr,proj[0],proj[1]);
                    valid++;if(inside) insideValid++;break;
                }
            }
            if(valid==0 || insideValid<Math.max(1,(int)(interior*.60f))) continue;
            for(String edge:edges) edgeView.put(edge,ids[0]);
            int base=face*6;
            uv[base]=(tx+1.5f)/AW;uv[base+1]=(ty+1.5f)/AH;
            uv[base+2]=(tx+1.5f+span)/AW;uv[base+3]=uv[base+1];
            uv[base+4]=uv[base];uv[base+5]=(ty+1.5f+span)/AH;
            textured++;
        }
        return new Baked(uv,pixels,textured,nf);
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
        for (int i = 0; i < mesh.length; i += 4) out.write("v " + mesh[i] + " " + mesh[i + 1] + " " + mesh[i + 2] + "\n");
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
            out.write("f " + a + "/" + a + " " + c + "/" + c + " " + d + "/" + d + "\n");
        }
    }
    static void mtl(Writer out, String atlas) throws IOException {
        out.write("newmtl gray\nKa 0.1 0.1 0.1\nKd 0.65 0.65 0.65\nillum 1\n\nnewmtl photo\nKa 0.1 0.1 0.1\nKd 1 1 1\nillum 1\nmap_Kd " + atlas + "\n");
    }
}
