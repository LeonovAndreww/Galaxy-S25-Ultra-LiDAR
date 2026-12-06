package com.vavin.vl53live;

import android.content.Context;
import ai.onnxruntime.*;
import java.io.*;
import java.nio.*;
import java.util.*;

/** Optional, conservative post-processing. Never feeds predictions into ScanMap or coverage. */
final class NeuralDepthAssist {
    private static final int IW = 280, IH = 210, MAX_VIEWS = 8;
    private static final int GX = 32, GY = 24;
    private static final float MAX_MOVE = .002f;
    private static final String ASSET = "depth_anything_v2_small.onnx";
    interface Progress { void update(int done, int total); }
    static final class Result {
        final float[] mesh;
        final int changed;
        Result(float[] mesh, int changed) { this.mesh = mesh; this.changed = changed; }
    }

    private static final class Prediction {
        final float[][] data;
        Prediction(float[][] data) { this.data = data; }
        float at(float x, float y) {
            if (data.length < 2 || data[0].length < 2) return Float.NaN;
            float u = ScanMap.clamp((x + .5f) * data[0].length / PhotoMesh.W - .5f, 0, data[0].length - 1);
            float v = ScanMap.clamp((y + .5f) * data.length / PhotoMesh.H - .5f, 0, data.length - 1);
            int i = Math.min((int)u, data[0].length - 2), j = Math.min((int)v, data.length - 2);
            float a = u - i, b = v - j;
            return (data[j][i] * (1-a) + data[j][i+1]*a)*(1-b)
                + (data[j+1][i]*(1-a)+data[j+1][i+1]*a)*b;
        }
    }
    private static final class Fit {
        final double a, b;
        Fit(double a, double b) { this.a = a; this.b = b; }
        float depth(float d) {
            double inv = a*d+b;
            return inv > 0 && Double.isFinite(inv) ? (float)(1/inv) : Float.NaN;
        }
    }
    private static Fit regression(float[] d, float[] z, boolean[] use) {
        int n = 0;
        double x = 0, y = 0, xx = 0, xy = 0;
        float min = Float.POSITIVE_INFINITY, max = 0;
        for (int i = 0; i < z.length; i++) {
            if (!use[i] || !Float.isFinite(d[i]) || !(z[i] > 0)) continue;
            double v = d[i], w = 1.0/z[i];
            n++; x += v; y += w; xx += v*v; xy += v*w;
            min = Math.min(min, z[i]); max = Math.max(max, z[i]);
        }
        double den = n*xx-x*x;
        if (n < 24 || max-min < .04f || !(den > 1e-8)) return null;
        double a = (n*xy-x*y)/den, b = (y-a*x)/n;
        return a > 0 && Double.isFinite(a) && Double.isFinite(b) ? new Fit(a,b) : null;
    }
    private static float median(float[] v, int n) {
        Arrays.sort(v,0,n);
        return n > 0 ? v[n/2] : Float.POSITIVE_INFINITY;
    }
    // Fit relative inverse depth to confirmed physical ToF points, not to the prediction itself.
    private static Fit calibrate(float[] anchors, float[] zbuf, PhotoMesh.Frame fr, Prediction pred) {
        float[] z = new float[GX*GY], d = new float[z.length], p = new float[3], proj = new float[3];
        boolean[] use = new boolean[z.length];
        for (int i=0;i<anchors.length;i+=3) {
            p[0]=anchors[i]; p[1]=anchors[i+1]; p[2]=anchors[i+2];
            if (!PhotoMesh.visible(fr,zbuf,p,proj)) continue;
            int k = Math.min(GY-1,(int)(proj[1]*GY/PhotoMesh.H))*GX
                + Math.min(GX-1,(int)(proj[0]*GX/PhotoMesh.W));
            float v = pred.at(proj[0],proj[1]);
            if (Float.isFinite(v) && (!use[k] || proj[2] < z[k])) {
                z[k]=proj[2]; d[k]=v; use[k]=true;
            }
        }
        int original=0;
        for (boolean b: use) if (b) original++;
        Fit fit = regression(d,z,use);
        if (fit == null) return null;
        float[] errors = new float[z.length];
        for (int pass=0;pass<2;pass++) {
            int n=0;
            for (int i=0;i<z.length;i++) if (use[i]) {
                float v=fit.depth(d[i]);
                errors[n++]=Float.isFinite(v)?Math.abs(v-z[i]):Float.POSITIVE_INFINITY;
            }
            float med=median(errors,n);
            if (!Float.isFinite(med)) return null;
            float lim=Math.max(.006f,Math.min(.025f,med*2.5f));
            for (int i=0;i<z.length;i++) if (use[i]) {
                float v=fit.depth(d[i]);
                if (!Float.isFinite(v) || Math.abs(v-z[i])>lim) use[i]=false;
            }
            fit=regression(d,z,use);
            if (fit==null) return null;
        }
        int n=0, good=0;
        for (int i=0;i<z.length;i++) if (z[i]>0) {
            float v=fit.depth(d[i]);
            float e=Float.isFinite(v)?Math.abs(v-z[i]):Float.POSITIVE_INFINITY;
            errors[n++]=e;
            if (e<=.015f) good++;
        }
        return good >= Math.max(24,(int)Math.ceil(original*.65))
            && median(errors,n)<=.008f ? fit:null;
    }

    private static Prediction predict(OrtEnvironment env, OrtSession session, PhotoMesh.Frame fr) throws OrtException {
        FloatBuffer input=FloatBuffer.allocate(3*IW*IH);
        float[] mean={.485f,.456f,.406f}, std={.229f,.224f,.225f};
        int[] shifts={16,8,0};
        for (int c=0;c<3;c++) for (int y=0;y<IH;y++) for (int x=0;x<IW;x++) {
            float sx=ScanMap.clamp((x+.5f)*PhotoMesh.W/IW-.5f,0,PhotoMesh.W-1);
            float sy=ScanMap.clamp((y+.5f)*PhotoMesh.H/IH-.5f,0,PhotoMesh.H-1);
            int ix=Math.min((int)sx,PhotoMesh.W-2), iy=Math.min((int)sy,PhotoMesh.H-2);
            float u=sx-ix,v=sy-iy;
            int i=iy*PhotoMesh.W+ix, shift=shifts[c];
            float a=(fr.rgb[i]>>shift)&255, b=(fr.rgb[i+1]>>shift)&255;
            float k=(fr.rgb[i+PhotoMesh.W]>>shift)&255, l=(fr.rgb[i+PhotoMesh.W+1]>>shift)&255;
            input.put((((a*(1-u)+b*u)*(1-v)+(k*(1-u)+l*u)*v)/255f-mean[c])/std[c]);
        }
        input.rewind();
        try (OnnxTensor tensor=OnnxTensor.createTensor(env,input,new long[]{1,3,IH,IW});
             OrtSession.Result output=session.run(Collections.singletonMap("pixel_values",tensor))) {
            Object value=output.get(0).getValue();
            if (!(value instanceof float[][][]) || ((float[][][])value).length!=1)
                throw new IllegalStateException("Unexpected depth output shape");
            return new Prediction(((float[][][])value)[0]);
        }
    }
    private static File model(Context context) throws IOException {
        File target=new File(context.getCacheDir(), ASSET);
        // versioned asset is copied out because ORT needs a file path; replace stale or partial copies.
        long size=99100000L;
        try (InputStream input=context.getAssets().open(ASSET)) {
            long expected=input.available();
            if (expected>0) size=expected;
            if (target.isFile() && target.length()==size) return target;
            File tmp=File.createTempFile("depth-",".part",context.getCacheDir());
            try {
                try (OutputStream out=new FileOutputStream(tmp)) {
                    byte[] buf=new byte[65536]; int n;
                    while ((n=input.read(buf))!=-1) out.write(buf,0,n);
                }
                if (!tmp.renameTo(target)) {
                    if (target.exists() && !target.delete()) throw new IOException("Cannot replace model");
                    if (!tmp.renameTo(target)) throw new IOException("Cannot install model");
                }
            } finally { tmp.delete(); }
        }
        return target;
    }
    private static OrtSession open(OrtEnvironment env, File model) throws OrtException {
        try (OrtSession.SessionOptions options=new OrtSession.SessionOptions()) {
            options.setIntraOpNumThreads(2);
            // NNAPI is opportunistic; unsupported devices/operators must not disable scanning.
            try {
                options.addNnapi();
                return env.createSession(model.getAbsolutePath(),options);
            } catch (OrtException | RuntimeException e) {
                android.util.Log.w("NeuralDepthAssist","NNAPI unavailable; using CPU",e);
            }
        }
        try (OrtSession.SessionOptions options=new OrtSession.SessionOptions()) {
            options.setIntraOpNumThreads(2);
            return env.createSession(model.getAbsolutePath(),options);
        }
    }

    static Result refine(Context context,float[] mesh,float[] anchors,List<PhotoMesh.Frame> images,Progress progress)
        throws IOException, OrtException {
        if (mesh.length==0 || anchors.length<72 || images.size()<2) return new Result(mesh,0);
        MeshPolish.Topology topology=new MeshPolish.Topology(mesh);
        topology.normals();
        int n=topology.vertices.size(), count=Math.min(MAX_VIEWS,images.size());
        float[] sum=new float[n], low=new float[n], high=new float[n];
        Arrays.fill(low,Float.POSITIVE_INFINITY);
        Arrays.fill(high,Float.NEGATIVE_INFINITY);
        int[] votes=new int[n];
        float[] proj=new float[3];
        OrtEnvironment env=OrtEnvironment.getEnvironment();
        progress.update(0,count);
        try (OrtSession session=open(env,model(context))) {
            for (int k=0;k<count;k++) {
                if (Thread.currentThread().isInterrupted()) return new Result(mesh,0);
                PhotoMesh.Frame fr=images.get(k*(images.size()-1)/(count-1));
                Prediction pred=predict(env,session,fr);
                float[] zbuf=PhotoMesh.depthBuffer(mesh,fr);
                Fit fit=calibrate(anchors,zbuf,fr,pred);
                if (fit!=null) for (int i=0;i<n;i++) {
                    MeshPolish.Vertex vertex=topology.vertices.get(i);
                    if (!PhotoMesh.visible(fr,zbuf,vertex.p,proj)) continue;
                    float[] ray=ScanMap.sub(vertex.p,fr.t);
                    float len=ScanMap.norm(ray), dot=ScanMap.dot(ray,vertex.n);
                    if (len<=0 || Math.abs(dot)/len<.65f) continue;
                    float depth=fit.depth(pred.at(proj[0],proj[1]));
                    if (!Float.isFinite(depth) || Math.abs(depth-proj[2])>.015f) continue;
                    float delta=(depth/proj[2]-1)*dot;
                    // Large discrepancies are not evidence of a small surface detail.
                    if (!Float.isFinite(delta) || Math.abs(delta)>.012f) continue;
                    sum[i]+=delta; low[i]=Math.min(low[i],delta); high[i]=Math.max(high[i],delta); votes[i]++;
                }
                progress.update(k+1,count);
            }
        }
        float[][] next=new float[n][];
        int changed=0;
        for (int i=0;i<n;i++) {
            MeshPolish.Vertex v=topology.vertices.get(i);
            next[i]=v.p;
            if (votes[i]<2 || high[i]-low[i]>.004f || (low[i]<0 && high[i]>0)) continue;
            float delta=ScanMap.clamp(.25f*sum[i]/votes[i],-MAX_MOVE,MAX_MOVE);
            if (Math.abs(delta)<.00025f) continue;
            next[i]=ScanMap.sum(v.p,SeamJoin.scale(v.n,delta));
            changed++;
        }
        if (changed==0) return new Result(mesh,0);
        // Reject any proposal that flips or collapses a triangle. Topology is unchanged.
        for (int i=0;i<topology.index.length;i+=3) {
            float[] old=topology.faceNormal(i);
            float[] a=next[topology.index[i]], b=next[topology.index[i+1]], c=next[topology.index[i+2]];
            float[] now=ScanMap.cross(ScanMap.sub(b,a),ScanMap.sub(c,a));
            float len=ScanMap.norm(old);
            if (len>1e-10f && ScanMap.dot(old,now)<.5f*len*len) return new Result(mesh,0);
        }
        float[] result=mesh.clone();
        for (int i=0;i<topology.index.length;i++) System.arraycopy(next[topology.index[i]],0,result,i*4,3);
        double area=SurfaceMesh.area(mesh), newArea=SurfaceMesh.area(result);
        if (!(area>0) || !Double.isFinite(newArea) || Math.abs(newArea/area-1)>.02) return new Result(mesh,0);
        return new Result(result,changed);
    }
}
