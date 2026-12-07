package com.vavin.vl53live;

import android.content.Context;
import ai.onnxruntime.*;
import java.io.*;
import java.nio.*;
import java.util.*;

/** Optional, conservative post-processing. Never feeds predictions into ScanMap or coverage. */
final class NeuralDepthAssist {
    private static final int IW=392, IH=294;
    private static final int GX = 32, GY = 24;
    private static final String TAG = "NeuralDepthAssist";
    private static final String ASSET = "depth_anything_v2_small.onnx";
    interface Progress { void update(int done, int total); }
    static final class Result {
        final float[] mesh;
        final int changed,calibrated,candidates,blocked,contour,added,views;
        Result(float[] mesh, int changed, int calibrated, int candidates, int blocked) {
            this(mesh,changed,calibrated,candidates,blocked,0,0,0);
        }
        Result(float[] mesh,int changed,int calibrated,int candidates,int blocked,int contour,int added,int views){
            this.mesh=mesh;this.changed=changed;this.calibrated=calibrated;this.candidates=candidates;this.blocked=blocked;
            this.contour=contour;this.added=added;this.views=views;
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
            float sw=0,sq=0,se=0;int support=0;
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
                    sw+=w;sq+=w*quality[k];se+=w*e;support++;
                }
            if(sw<.025f||support<2)return null;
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

    private static Prediction predict(OrtEnvironment env,OrtSession session,PhotoMesh.Frame fr,int IW,int IH) throws OrtException {
        long[] shape=((TensorInfo)session.getInputInfo().get("pixel_values").getInfo()).getShape();
        if(shape.length!=4)throw new IllegalStateException("Unexpected input shape");
        if(shape[2]>0)IH=(int)shape[2];if(shape[3]>0)IW=(int)shape[3];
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
            if(value instanceof float[][][]&&((float[][][])value).length==1)return new Prediction(((float[][][])value)[0]);
            if(value instanceof float[][][][]&&((float[][][][])value).length==1&&((float[][][][])value)[0].length==1)return new Prediction(((float[][][][])value)[0][0]);
            throw new IllegalStateException("Unexpected depth output shape");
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

    private static OrtSession cpu(OrtEnvironment env,File model)throws OrtException{
        try(OrtSession.SessionOptions options=new OrtSession.SessionOptions()){
            options.setIntraOpNumThreads(4);return env.createSession(model.getAbsolutePath(),options);
        }
    }
    private static final class Runner implements AutoCloseable{
        final OrtEnvironment env;final File file;OrtSession session;int width=IW,height=IH;boolean cpuOnly;
        Runner(OrtEnvironment env,File file)throws OrtException{this.env=env;this.file=file;session=open(env,file);}
        Prediction run(PhotoMesh.Frame fr)throws OrtException{
            try{return predict(env,session,fr,width,height);}
            catch(OrtException|RuntimeException failure){
                if(!cpuOnly){
                    android.util.Log.w(TAG,"Retry inference on CPU",failure);
                    session.close();session=null;session=cpu(env,file);cpuOnly=true;
                    try{return predict(env,session,fr,width,height);}
                    catch(OrtException|RuntimeException ignored){android.util.Log.w(TAG,"Large input failed",ignored);}
                }
                if(width==280)throw failure;
                width=280;height=210;return predict(env,session,fr,width,height);
            }
        }
        public void close()throws OrtException{if(session!=null)session.close();}
    }
    private static NeuralFusion.View metricMap(PhotoMesh.Frame fr,Prediction pred,Calibration cal,float[] zbuf){
        float[] depth=new float[NeuralFusion.W*NeuralFusion.H],quality=new float[depth.length];
        for(int y=0;y<NeuralFusion.H;y++)for(int x=0;x<NeuralFusion.W;x++){
            float u=NeuralFusion.View.x(x),v=NeuralFusion.View.y(y),d=cal.fit.depth(pred.at(u,v));
            if(!Float.isFinite(d)||d<.10f||d>1.8f)continue;
            float z=PhotoMesh.depthAt(zbuf,u,v);
            float[] local=cal.local(u,v,d);
            if(local==null&&Float.isFinite(z)&&Math.abs(z-d)<.045f)local=cal.local(u,v,z);
            if(local==null)continue;
            float metric=d-local[2];if(metric<.10f||metric>1.8f||!Float.isFinite(metric))continue;
            int k=y*NeuralFusion.W+x;depth[k]=metric;quality[k]=cal.fit.confidence*local[0];
        }
        return new NeuralFusion.View(fr,depth,quality,zbuf);
    }
    static Result refine(Context context,float[] mesh,float[] anchors,float[] coverage,List<PhotoMesh.Frame> images,Progress progress)
        throws IOException,OrtException {
        if(mesh.length==0||anchors.length<24||coverage.length!=anchors.length/3||images.size()<3)return new Result(mesh,0,0,0,0);
        int count=NeuralFusion.budget(SurfaceMesh.area(mesh),anchors,images.size());
        ArrayList<PhotoMesh.Frame> selected=NeuralFusion.select(images,count,anchors);
        ArrayList<NeuralFusion.View> views=new ArrayList<>();
        OrtEnvironment env=OrtEnvironment.getEnvironment();
        android.util.Log.i(TAG,"scene area="+SurfaceMesh.area(mesh)+" selected="+count+"/"+images.size());
        int total=count+Math.max(2,count/5),done=0;
        progress.update(0,total);
        try(Runner runner=new Runner(env,model(context))){
            for(PhotoMesh.Frame fr:selected){
                if(Thread.currentThread().isInterrupted())return new Result(mesh,0,views.size(),0,0);
                Prediction pred=runner.run(fr);float[] zbuf=PhotoMesh.depthBuffer(mesh,fr);
                Calibration cal=calibrate(anchors,coverage,zbuf,fr,pred,done+1);
                if(cal!=null)views.add(metricMap(fr,pred,cal,zbuf));
                progress.update(++done,total);
            }
        }
        if(views.size()<3){progress.update(total,total);return new Result(mesh,0,views.size(),0,0,0,0,count);}
        NeuralFusion.Result result=NeuralFusion.refine(mesh,views,new NeuralFusion.Support(anchors,coverage),()->progress.update(count+(total-count)/2,total));
        progress.update(total,total);
        android.util.Log.i(TAG,"result maps="+views.size()+"/"+count+" moved="+result.moved+" edge="+result.contour+" faces="+result.added);
        return new Result(result.mesh,result.moved,views.size(),result.candidates,result.candidates-result.moved,result.contour,result.added,count);
    }
}
