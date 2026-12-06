package com.vavin.vl53live;

import android.content.Context;
import ai.onnxruntime.*;
import java.io.*;
import java.nio.*;
import java.util.*;

/** Optional, conservative post-processing. Never feeds predictions into ScanMap or coverage. */
final class NeuralDepthAssist {
    private static final int IW = 280, IH = 210, MAX_VIEWS = 16;
    private static final int GX = 32, GY = 24;
    private static final float MAX_MOVE = .004f;
    private static final String TAG = "NeuralDepthAssist";
    private static final String ASSET = "depth_anything_v2_small.onnx";
    interface Progress { void update(int done, int total); }
    static final class Result {
        final float[] mesh;
        final int changed, calibrated, candidates, blocked;
        Result(float[] mesh, int changed, int calibrated, int candidates, int blocked) {
            this.mesh = mesh; this.changed = changed; this.calibrated = calibrated;
            this.candidates = candidates; this.blocked = blocked;
        }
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
        float confidence, error, support;
        Fit(double a, double b) { this.a = a; this.b = b; }
        float depth(float d) {
            double inv = a*d+b;
            return inv > 0 && Double.isFinite(inv) ? (float)(1/inv) : Float.NaN;
        }
    }
    private static float median(float[] v, int n) {
        Arrays.sort(v,0,n);
        return n > 0 ? v[n/2] : Float.POSITIVE_INFINITY;
    }
    private static float error(Fit fit, float d, float z) {
        float v=fit.depth(d);
        return Float.isFinite(v) ? Math.abs(v-z) : Float.POSITIVE_INFINITY;
    }
    // Robust inverse-depth fit. Ridge-free scale-only fallback for near-planar views.
    private static Fit regression(float[] d,float[] z,float[] w) {
        double sw=0,x=0,y=0,xx=0,xy=0;
        float min=Float.POSITIVE_INFINITY,max=0;
        for(int i=0;i<z.length;i++) if(w[i]>0) {
            double a=d[i], b=1.0/z[i], q=w[i];
            sw+=q; x+=q*a; y+=q*b; xx+=q*a*a; xy+=q*a*b;
            min=Math.min(min,z[i]); max=Math.max(max,z[i]);
        }
        double den=sw*xx-x*x;
        if(sw<4 || max-min<.012f || den<=1e-10*Math.max(1,sw*xx)) return null;
        double a=(sw*xy-x*y)/den,b=(y-a*x)/sw;
        return a>0 && Double.isFinite(a) && Double.isFinite(b)?new Fit(a,b):null;
    }
    private static void score(Fit fit,float[] d,float[] z,int count) {
        float[] e=new float[count]; int n=0,good=0;
        for(int i=0;i<z.length;i++) if(z[i]>0) {
            float v=error(fit,d[i],z[i]); e[n++]=v;
            if(v<=.035f) good++;
        }
        fit.error=median(e,n);
        fit.support=good/(float)Math.max(1,count);
        fit.confidence=Math.min(1,count/24f)*fit.support/(1+(fit.error/.015f)*(fit.error/.015f));
    }
    private static final class Calibration {
        final Fit fit;
        final float[] z,d,quality;
        Calibration(Fit fit,float[] z,float[] d,float[] quality) {
            this.fit=fit;this.z=z;this.d=d;this.quality=quality;
        }
        // Local agreement with nearby measured surface; no extrapolation into unobserved areas.
        // Return {confidence, physical coverage, signed local bias} or null.
        float[] local(float x,float y,float depth) {
            int cx=cellX(x),cy=cellY(y);
            float sw=0,sq=0,se=0;
            for(int j=Math.max(0,cy-3);j<=Math.min(GY-1,cy+3);j++)
                for(int i=Math.max(0,cx-3);i<=Math.min(GX-1,cx+3);i++) {
                    int k=j*GX+i;
                    if(z[k]<=0 || Math.abs(z[k]-depth)>.060f) continue;
                    float pred=fit.depth(d[k]);
                    if(!Float.isFinite(pred)) continue;
                    float e=pred-z[k];
                    if(Math.abs(e)>.060f) continue;
                    float dx=i+.5f-x*GX/PhotoMesh.W,dy=j+.5f-y*GY/PhotoMesh.H;
                    float w=(.3f+.7f*quality[k])/(1+dx*dx+dy*dy);
                    w/=1+(e/.020f)*(e/.020f);
                    sw+=w;sq+=w*quality[k];se+=w*e;
                }
            if(sw<.015f) return null;
            return new float[]{Math.min(1,sw/.5f),sq/sw,se/sw};
        }
    }
    private static int cellX(float x) { return Math.max(0,Math.min(GX-1,(int)(x*GX/PhotoMesh.W))); }
    private static int cellY(float y) { return Math.max(0,Math.min(GY-1,(int)(y*GY/PhotoMesh.H))); }
    private static Calibration calibrate(float[] anchors,float[] coverage,float[] zbuf,PhotoMesh.Frame fr,Prediction pred,int view) {
        float[] z=new float[GX*GY],d=new float[z.length],quality=new float[z.length];
        float[] p=new float[3],proj=new float[3];
        for(int i=0;i<anchors.length;i+=3) {
            p[0]=anchors[i];p[1]=anchors[i+1];p[2]=anchors[i+2];
            if(!PhotoMesh.visible(fr,zbuf,p,proj)) continue;
            int k=cellY(proj[1])*GX+cellX(proj[0]);
            float v=pred.at(proj[0],proj[1]);
            if(Float.isFinite(v) && v>0 && (z[k]==0 || proj[2]<z[k])) {
                z[k]=proj[2];d[k]=v;
                quality[k]=ScanMap.clamp(coverage[i/3],0,1);
            }
        }
        float[] ratios=new float[z.length],w=new float[z.length];int count=0;
        for(int i=0;i<z.length;i++) if(z[i]>0) {
            ratios[count++]=1/(z[i]*d[i]);w[i]=.4f+.6f*quality[i];
        }
        if(count<8) {
            android.util.Log.i(TAG,"view="+view+" rejected: anchors="+count);
            return null;
        }
        float scale=median(ratios,count);
        Fit scaled=new Fit(scale,0), affine=regression(d,z,w);
        for(int pass=0;pass<3 && affine!=null;pass++) {
            for(int i=0;i<z.length;i++) if(z[i]>0) {
                float e=error(affine,d[i],z[i]);
                w[i]=(.4f+.6f*quality[i])*Math.min(1,.018f/Math.max(.001f,e));
            }
            affine=regression(d,z,w);
        }
        score(scaled,d,z,count);
        if(affine!=null) score(affine,d,z,count);
        Fit fit=affine!=null && affine.confidence>scaled.confidence?affine:scaled;
        boolean accepted=Float.isFinite(fit.error) && fit.error<=.045f && fit.support>=.25f && fit.confidence>=.025f;
        android.util.Log.i(TAG,String.format(Locale.US,"view=%d anchors=%d fit=%s median=%.1fmm support=%.0f%% weight=%.3f %s",
            view,count,fit==affine?"affine":"scale",fit.error*1000,fit.support*100,fit.confidence,accepted?"accepted":"rejected"));
        return accepted?new Calibration(fit,z,d,quality):null;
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

    private static boolean safeFace(MeshPolish.Topology topology,float[][] next,int i) {
        int a=topology.index[i],b=topology.index[i+1],c=topology.index[i+2];
        float[] old=topology.faceNormal(i);
        float len=ScanMap.norm(old);
        if(len<=1e-10f) return true;
        float[] now=ScanMap.cross(ScanMap.sub(next[b],next[a]),ScanMap.sub(next[c],next[a]));
        float ratio=ScanMap.norm(now)/len;
        return Float.isFinite(ratio) && ratio>=.40f && ratio<=2f && ScanMap.dot(old,now)>=.35f*len*len;
    }
    // Revert only vertices involved in invalid triangles. Recheck their neighbours until stable.
    private static int protectTopology(MeshPolish.Topology topology,float[][] next) {
        ArrayDeque<Integer> queue=new ArrayDeque<>();
        boolean[] queued=new boolean[topology.index.length/3];
        for(int i=0;i<topology.index.length;i+=3) if(!safeFace(topology,next,i)) {
            queue.add(i);queued[i/3]=true;
        }
        int blocked=0;
        while(!queue.isEmpty()) {
            int i=queue.removeFirst();queued[i/3]=false;
            if(safeFace(topology,next,i)) continue;
            for(int j=0;j<3;j++) {
                int k=topology.index[i+j];MeshPolish.Vertex v=topology.vertices.get(k);
                if(next[k]==v.p) continue;
                next[k]=v.p;blocked++;
                for(int face:v.faces) if(!queued[face/3]) {queue.add(face);queued[face/3]=true;}
            }
        }
        return blocked;
    }
    static Result refine(Context context,float[] mesh,float[] anchors,float[] coverage,List<PhotoMesh.Frame> images,Progress progress)
        throws IOException, OrtException {
        if(mesh.length==0 || anchors.length<24 || coverage.length!=anchors.length/3 || images.size()<2) {
            android.util.Log.i(TAG,"insufficient scan: anchors="+anchors.length/3+" images="+images.size());
            return new Result(mesh,0,0,0,0);
        }
        MeshPolish.Topology topology=new MeshPolish.Topology(mesh);
        topology.normals();
        int n=topology.vertices.size(),count=Math.min(MAX_VIEWS,images.size()),calibrated=0;
        // Bound memory to at most 16 observations per vertex, rather than retaining depth maps.
        float[][] proposals=new float[count][n],weights=new float[count][n];
        float[] proj=new float[3];
        OrtEnvironment env=OrtEnvironment.getEnvironment();
        progress.update(0,count);
        android.util.Log.i(TAG,"start vertices="+n+" anchors="+anchors.length/3+" views="+count);
        try(OrtSession session=open(env,model(context))) {
            for(int k=0;k<count;k++) {
                if(Thread.currentThread().isInterrupted()) return new Result(mesh,0,calibrated,0,0);
                PhotoMesh.Frame fr=images.get(k*(images.size()-1)/(count-1));
                Prediction pred=predict(env,session,fr);
                float[] zbuf=PhotoMesh.depthBuffer(mesh,fr);
                Calibration cal=calibrate(anchors,coverage,zbuf,fr,pred,k+1);
                int visible=0,supported=0,accepted=0;
                if(cal!=null) {
                    calibrated++;
                    for(int i=0;i<n;i++) {
                        MeshPolish.Vertex vertex=topology.vertices.get(i);
                        if(!PhotoMesh.visible(fr,zbuf,vertex.p,proj)) continue;
                        visible++;
                        float[] ray=ScanMap.sub(vertex.p,fr.t);
                        float len=ScanMap.norm(ray),dot=ScanMap.dot(ray,vertex.n);
                        float cos=Math.abs(dot)/Math.max(.0001f,len);
                        if(cos<.30f) continue;
                        float[] local=cal.local(proj[0],proj[1],proj[2]);
                        if(local==null) continue;
                        supported++;
                        float depth=cal.fit.depth(pred.at(proj[0],proj[1]));
                        if(!Float.isFinite(depth)) continue;
                        // Subtract local systematic disagreement with physical depth.
                        depth-=local[2];
                        float residual=depth-proj[2];
                        if(depth<=0 || Math.abs(residual)>.055f) continue;
                        float delta=residual*dot/proj[2];
                        if(!Float.isFinite(delta)) continue;
                        float w=cal.fit.confidence*cos*cos*local[0]/(1+(residual/.025f)*(residual/.025f));
                        // Strong physical coverage reduces the neural correction, not the ToF weight.
                        proposals[k][i]=ScanMap.clamp(delta,-.018f,.018f)*(.65f-.40f*local[1]);
                        weights[k][i]=w;
                        if(w>0) accepted++;
                    }
                }
                android.util.Log.i(TAG,"view="+(k+1)+" visible="+visible+" localSupport="+supported+" proposals="+accepted);
                progress.update(k+1,count);
            }
        }
        float[][] next=new float[n][];
        int candidates=0,multi=0,weak=0,conflict=0,tiny=0;
        float[] buf=new float[count];
        for(int i=0;i<n;i++) {
            MeshPolish.Vertex v=topology.vertices.get(i);
            next[i]=v.p;
            int votes=0;
            for(int k=0;k<count;k++) if(weights[k][i]>0) buf[votes++]=proposals[k][i];
            if(votes<2) {weak++;continue;}
            multi++;
            float center=median(buf,votes),sw=0,sum=0,spread=0;int agreeing=0;
            for(int k=0;k<count;k++) if(weights[k][i]>0) {
                float e=Math.abs(proposals[k][i]-center);
                if(e>.012f) continue;
                float w=weights[k][i]/(1+(e/.004f)*(e/.004f));
                sw+=w;sum+=w*proposals[k][i];spread+=w*e;agreeing++;
            }
            if(agreeing<2 || sw<.035f) {conflict++;continue;}
            float confidence=Math.min(1,sw/.35f)/(1+spread/(sw*.004f));
            float delta=ScanMap.clamp(confidence*sum/sw,-MAX_MOVE,MAX_MOVE);
            if(Math.abs(delta)<.00015f) {tiny++;continue;}
            next[i]=ScanMap.sum(v.p,SeamJoin.scale(v.n,delta));candidates++;
        }
        int blocked=protectTopology(topology,next),changed=candidates-blocked;
        android.util.Log.i(TAG,"result calibrated="+calibrated+"/"+count+" multiView="+multi+" weak="+weak+
            " conflicting="+conflict+" tiny="+tiny+" candidates="+candidates+" locallyBlocked="+blocked+" applied="+changed);
        if(changed==0) return new Result(mesh,0,calibrated,candidates,blocked);
        for(int i=0;i<n;i++) topology.vertices.get(i).p=next[i];
        topology.normals();
        float[] result=mesh.clone();
        for(int i=0;i<topology.index.length;i++) {
            MeshPolish.Vertex v=topology.vertices.get(topology.index[i]);
            System.arraycopy(v.p,0,result,i*4,3);
            result[i*4+3]=.70f+.30f*Math.abs(v.n[0]*.36f+v.n[1]*.8f+v.n[2]*.48f);
        }
        return new Result(result,changed,calibrated,candidates,blocked);
    }
}
