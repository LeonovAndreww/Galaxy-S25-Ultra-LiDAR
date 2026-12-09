package com.vavin.vl53live;

import android.Manifest;
import android.app.Activity;
import android.content.*;
import android.content.pm.PackageManager;
import android.hardware.camera2.*;
import android.graphics.ImageFormat;
import android.media.ImageReader;
import android.media.Image;
import android.util.Size;
import android.net.Uri;
import android.opengl.*;
import android.os.*;
import android.provider.MediaStore;
import android.util.Log;
import android.view.*;
import android.widget.*;
import com.google.ar.core.*;
import java.io.*;
import java.nio.*;
import java.nio.charset.StandardCharsets;
import java.util.*;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.*;
import java.util.concurrent.atomic.AtomicBoolean;
import javax.microedition.khronos.egl.EGLConfig;
import javax.microedition.khronos.opengles.GL10;

// сводим вместе camera2, arcore и отрисовку. да, слишком много забот для одной activity.
public final class MainActivity extends Activity {
    private static final String TAG = "VL53TableScan";
    static final String EXTRA_NEURAL_ASSIST = "neural_assist";
    static final String EXTRA_LEGACY_TOF="legacy_tof";
    static final String EXTRA_SURFACE_ATLAS="surface_atlas";
    static final String EXTRA_DEPTH_FUSION="depth_fusion";
    static final String EXTRA_REPLAY="replay";
    static final int RAW_KEEP=5;
    // raw recording of the current scan and replay of a stored one
    private volatile RawScan.Writer raw;
    private final FullPhotos fullPhotos = new FullPhotos(() -> raw);
    private volatile int captureToken;
    private java.io.File replayFile;
    private volatile boolean replaying;
    private long finishedAt;
    private boolean replayStarted;
    private volatile int replayPercent;
    static final RawScan.PhotoCodec JPEG=new RawScan.PhotoCodec(){
        public byte[] encode(int[] rgb,int w,int h){
            android.graphics.Bitmap b=android.graphics.Bitmap.createBitmap(rgb,w,h,android.graphics.Bitmap.Config.ARGB_8888);
            java.io.ByteArrayOutputStream o=new java.io.ByteArrayOutputStream(64*1024);
            b.compress(android.graphics.Bitmap.CompressFormat.JPEG,92,o);b.recycle();
            return o.toByteArray();
        }
        public int[] decode(byte[] data,int w,int h){
            android.graphics.Bitmap b=android.graphics.BitmapFactory.decodeByteArray(data,0,data.length);
            if(b==null||b.getWidth()!=w||b.getHeight()!=h)return null;
            int[] rgb=new int[w*h];b.getPixels(rgb,0,w,0,0,w,h);b.recycle();
            return rgb;
        }
    };
    // плотная глубина ARCore (160x90 на S25 Ultra) + масштаб по ToF, объёмное слияние TSDF.
    private volatile boolean depthMode;
    private final DepthFusion tsdf=new DepthFusion(.006f);
    private final ExecutorService depthWorker=Executors.newSingleThreadExecutor(r->new Thread(r,"depth-fusion"));
    private final java.util.concurrent.atomic.AtomicBoolean depthBusy=new java.util.concurrent.atomic.AtomicBoolean();
    private static final int DEPTH_MIN_CONFIDENCE=60;
    private static final float DENSE_WEIGHT=.3f;
    private static final class DepthSample{
        final short[] depth,dense;final byte[] conf;final int w,h;final float fx,fy,cx,cy;final float[] t,q;
        DepthSample(short[] d,short[] dense,byte[] c,int w,int h,float fx,float fy,float cx,float cy,float[] t,float[] q){
            depth=d;this.dense=dense;conf=c;this.w=w;this.h=h;this.fx=fx;this.fy=fy;this.cx=cx;this.cy=cy;this.t=t;this.q=q;
        }
    }
    private final TreeMap<Long,DepthSample> depthSamples=new TreeMap<>();
    private long lastDepthTs,lastDepthImageTs;
    private int depthSubmitted,depthSkippedBusy,depthSameImage,calibFrames;
    private DepthFrame lastCalibrationTof;
    // median ToF/ARCore range ratio of the latest fresh ToF frame (raw or dense ARCore depth).
    // Without camera motion ARCore can report several metres for an object 20 cm away.
    private volatile float depthAgreement = Float.NaN;
    private volatile long depthAgreementTs;
    private int depthRejected;
    static final float AGREEMENT_MIN = .75f, AGREEMENT_MAX = 1.33f;
    private volatile int depthPixels,depthIntegrated,depthBuiltVersion=-1;
    private SensorExtrinsics tofExtrinsics=SensorExtrinsics.IDENTITY;
    private boolean neuralAssist,surfaceAtlasMode;
    private TextView neuralLabel;
    private volatile String neuralState = "Нейросеть: после завершения скана";
    private final CaptureResult.Key< int[]> infoKey = new CaptureResult.Key<> ("samsung.android.control.dofMultiInfo", int[].class);
    private final CaptureResult.Key< int[]> dataKey = new CaptureResult.Key<> ("samsung.android.control.dofMultiData", int[].class);
    private final Handler ui = new Handler(Looper.getMainLooper());
    private HandlerThread thread;
    private Handler worker;
    private volatile Session ar;
    private volatile boolean arResumed;
    private volatile boolean arRunning, resumed, requested, scanning, anchorReset;
    private volatile int generation, scanId, far = DepthQuality.DEFAULT_FAR;
    private static final int NEAR = DepthQuality.MIN;
    private volatile float fov = 45;
    private volatile String cameraState = "Ожидание запуска", tracking = "Ожидание ARCore", cameraId = "—";
    private volatile long lastDof;
    private volatile int zones, matched, received;
    private volatile int minMm, maxMm;
    private volatile float metadataHz, changeHz;
    private int packets, changes;
    private long rateStart;
    private DepthFrame previous;
    private ImageReader extraSink;
    private volatile boolean extraEnabled = true;
    private volatile boolean fullEnabled = true;
    private volatile boolean pictureAf = true;
    private volatile long resultCount, arCount, emptyCount, missingCount, rawTimestamp, poseTimestamp, offsetNs;
    private volatile int inRange, approx, accepted, dropped;
    private volatile DepthFrame latestDepth;
    private CaptureRequest.Builder activeBuilder;
    private CameraDevice device;
    private CameraCaptureSession capture;
    private SharedCamera shared;
    private ImuMonitor imu;
    private SceneAdvisor sceneAdvisor;
    private int sensorOrientation = 90;
    private volatile int cameraFps = 30;
    private boolean fpsFallback;
    private Config sessionConfig;
    private long lastPoseCheck;
    private final DepthQuality.Guide distanceGuide = new DepthQuality.Guide();
    private volatile DepthQuality.Result quality;
    private final ScanMap map = new ScanMap();
    private final PoseGate gate = new PoseGate();
    private volatile boolean overlaySafe;
    private volatile String poseQuality = "Стабилизация";
    private TextView trackingHint;
    private volatile boolean afSwitching;
    private volatile boolean warmupStarted;
    private volatile int autoRetries;
    private volatile long cameraStarted;
    private final Object pairing = new Object();
    private final TreeMap<Long, DepthFrame> depths = new TreeMap<> ();
    private final TreeMap<Long, StampedPose> poses = new TreeMap<> ();
    private long lastIntegrated, stableSince;
    private volatile long scanStartCameraTs;
    private Anchor anchor;
    // Последняя достоверная поза якоря. Если ARCore начал новую карту и не склеил её со
    // старой, якорь остаётся PAUSED навсегда, хотя камера отслеживается. Тогда продолжаем
    // скан от замороженной позы якоря: VIO непрерывен, а скачки ловят PoseGate и ScanMap.
    private Pose anchorFrozen;
    private boolean anchorFallback;
    private Pose scanReference() {
        if (anchor == null) return null;
        if (anchor.getTrackingState() == TrackingState.TRACKING) {
            anchorFrozen = anchor.getPose();
            return anchorFrozen;
        }
        return anchor.getTrackingState() == TrackingState.STOPPED ? null: anchorFrozen;
    }
    private long lastArFrame;
    private volatile int anchorScan = - 1;
    private boolean installRequested, glResumed;
    private volatile int tex;
    private volatile boolean openQueued;
    private volatile float orbitYaw = - 30, orbitPitch = 35, orbitZoom = 1;
    private volatile float[] orbitCenter = {
        0, 0, 0
    };
    private volatile float orbitSpan = .45f;
    private float touchX, touchY;
    private TextView reticle;
    private Button viewButton;
    private volatile boolean reviewing;
    private volatile boolean scanComplete;
    private volatile int processingPercent;
    private volatile String processingStage="";
    private volatile boolean processingFailed;
    private LinearLayout processingPanel;
    private ProgressBar processingBar;
    private TextView processingLabel;
    private void progress(int id,int percent,String stage){
        if(scanId!=id)return;
        processingStage=stage;processingPercent=Math.max(processingPercent,percent);
    }
    private final ThreadPoolExecutor fusion = new ThreadPoolExecutor(1, 1, 0L, TimeUnit.MILLISECONDS, new ArrayBlockingQueue<> (3),
        r -> new Thread(r, "surface-fusion"));
    private final ExecutorService meshWorker = Executors.newSingleThreadExecutor(r -> new Thread(r, "surface-render-build"));
    private final PhotoMesh photos = new PhotoMesh();
    private volatile boolean showPhotos = true;
    private volatile MeshData photoAttempt;
    private long lastPhotoTry;
    private volatile int photoCpu, photoGpu, photoMiss;
    private volatile String photoState = "Нет кадров";
    private Button afButton;
    private volatile boolean fastScan = true;
    private final AtomicBoolean photoBusy = new AtomicBoolean();
    private final AtomicBoolean meshBusy = new AtomicBoolean();
    private volatile MeshData meshData;
    private volatile int poseEpoch;
    private long lastMeshBuild;
    private volatile long lastMeshMs;
    private volatile int attemptedScan = - 1, attemptedFrames = - 1;
    private volatile boolean attemptedFinal;
    private static final class MeshData {
        final int scan,frames,count,confirmed,planeEpoch,edgeRevision;
        final boolean finalQuality, rapid;
        final double area;
        final FloatBuffer vertices, coverageValues;
        final float[] correction,data,baseData,baseCoverage,referenceMesh,referencePoints,referenceNormals,coverageArray;
        volatile PhotoMesh.Baked photo;
        private static float[] repairPreview(float[] mesh,PlaneMap.View[] planes){
            float[] smooth=PlaneMap.constrain(MeshPolish.smooth(mesh,3),planes);
            return PlaneMap.constrain(MeshPolish.smooth(MeshUnify.repair(smooth),2),planes);
        }
        // готовая сетка из объёмного слияния глубины.
        MeshData(int scan, int frames, float[] mesh, float[] coverage, boolean finalQuality) {
            this.scan = scan;
            this.frames = frames;
            confirmed = planeEpoch = edgeRevision = 0;
            this.finalQuality = finalQuality;
            rapid = true;
            correction = new float[3];
            data = baseData = referenceMesh = mesh;
            referencePoints = referenceNormals = new float[0];
            baseCoverage = coverage != null ? coverage: new float[mesh.length / 4];
            coverageArray = coverage;
            count = mesh.length / SurfaceMesh.STRIDE;
            area = SurfaceMesh.area(mesh);
            vertices = ByteBuffer.allocateDirect(Math.max(4, mesh.length * 4)).order(ByteOrder.nativeOrder()).asFloatBuffer();
            vertices.put(mesh).flip();
            coverageValues = coverage == null ? null: buffer(coverage);
        }
        MeshData(int scan, ScanMap.Snapshot s, boolean finalQuality, boolean fastScan,MeshData previous,
                java.util.function.UnaryOperator<float[]> assist,java.util.function.BiConsumer<Integer,String> progress) {
            this.scan = scan;
            frames = s.frames;
            confirmed=s.confirmed;planeEpoch=s.planeEpoch;edgeRevision=s.edgeRevision;
            this.finalQuality = finalQuality;
            this.rapid = fastScan;
            correction = s.bias;
            if(s.surfaceAtlas!=null){
                if(finalQuality)progress.accept(8,"Построение сетки поверхностей");
                SurfaceAtlas.Mesh built=SurfaceAtlas.mesh(s.surfaceAtlas,finalQuality);
                if(finalQuality){
                    if(built.data.length==0)throw new IllegalStateException("Нет подтверждённых участков");
                    progress.accept(30,"Соединение границ");
                    // Local stitching, no global volumetric thickening or
                    // largest-component selection: separate objects survive.
                    float[] joined=MeshUnify.repairSurface(built.data);
                    progress.accept(56,"Лёгкое сглаживание");
                    data=SurfaceAtlas.polish(joined);
                }else data=built.data;
                baseData=data;referenceMesh=data;referencePoints=s.xyz;referenceNormals=s.normals;
                baseCoverage=finalQuality?new float[data.length/4]:built.coverage;
                coverageArray=finalQuality?null:baseCoverage;
                count=data.length/SurfaceMesh.STRIDE;area=SurfaceMesh.area(data);
                vertices=ByteBuffer.allocateDirect(Math.max(4,data.length*4)).order(ByteOrder.nativeOrder()).asFloatBuffer();
                vertices.put(data).flip();coverageValues=coverageArray==null?null:buffer(coverageArray);
                if(finalQuality)progress.accept(72,"Геометрия готова");
                return;
            }
            if(finalQuality){
                progress.accept(5,"Подготовка измерений");
                float[] raw=SurfaceMesh.build(s.xyz,s.normals,SurfaceMesh.STEP);
                if(previous!=null&&previous.scan==scan&&previous.baseData.length>0){
                    if(raw.length==0||SurfaceMesh.area(raw)<SurfaceMesh.area(previous.baseData)*.70)raw=previous.baseData;
                    else raw=StableMesh.preserve(raw,previous.baseData,previous.baseCoverage).mesh;
                }
                if(raw.length==0)throw new IllegalStateException("Недостаточно измерений для построения модели");
                progress.accept(12,"Сглаживание и заполнение отверстий");
                raw=PlaneMap.constrain(MeshPolish.smooth(MeshUnify.repair(StableMesh.removeOverlap(raw)),10),s.planes);
                raw=HoleFill.fillInterior(raw);
                if(assist!=null){
                    progress.accept(23,"Уточнение глубины нейросетью");
                    raw=PlaneMap.constrain(assist.apply(raw),s.planes);
                }
                int retopoStart=assist==null?32:52;
                progress.accept(retopoStart,"Объёмная ретопология");
                raw=EdgeRefinement.clip(raw,null,s.planes).mesh;
                data=FinalRetopology.build(raw,value->progress.accept(retopoStart+value*(70-retopoStart)/100,"Объёмная ретопология"));
                if(data.length==0)throw new IllegalStateException("Не удалось построить поверхность");
                baseData=data;referenceMesh=data;referencePoints=s.xyz;referenceNormals=s.normals;
                baseCoverage=new float[data.length/4];coverageArray=null;coverageValues=null;
                count=data.length/SurfaceMesh.STRIDE;area=SurfaceMesh.area(data);
                vertices=ByteBuffer.allocateDirect(Math.max(4,data.length*4)).order(ByteOrder.nativeOrder()).asFloatBuffer();
                vertices.put(data).flip();
                progress.accept(72,"Геометрия готова");
                return;
            }
            boolean refine=previous!=null && previous.scan==scan && !previous.finalQuality
                && previous.count>0 && previous.rapid==fastScan && previous.planeEpoch==planeEpoch && previous.referencePoints.length>=36
                && !SurfaceRefinement.hasExpansion(previous.referencePoints,previous.referenceNormals,s);
            float[] polished,coverageFloor=null;
            if(refine) {
                float[] moved=SurfaceRefinement.refine(previous.baseData,previous.referenceMesh,s);
                moved=PlaneMap.constrain(MeshPolish.smooth(moved,0),s.planes);
                float[] patched=HoleFill.fillInterior(moved);
                if(patched.length!=moved.length){
                    // Local topology repair extends the old surface; it never
                    // replaces the surviving faces or discards their confidence.
                    polished=patched;
                    referenceMesh=patched;
                    coverageFloor=SurfaceRefinement.preserveExpansion(patched,moved,previous.baseCoverage).coverage;
                }else{
                    polished=moved;
                    referenceMesh=previous.referenceMesh;
                }
                referencePoints=previous.referencePoints;
                referenceNormals=previous.referenceNormals;
            } else {
                float step=!fastScan?SurfaceMesh.STEP:MeshUpdatePolicy.previewStep(s.xyz.length/3);
                // After bootstrap, triangulate only confirmed measurements. Pending samples
                // cannot insert a second, red layer into an established surface.
                int points=s.confirmed>=12?s.confirmed:s.xyz.length/3;
                float[] xyz=java.util.Arrays.copyOf(s.xyz,points*3),normals=java.util.Arrays.copyOf(s.normals,points*3);
                polished=MeshPolish.smooth(SurfaceMesh.build(xyz,normals,step),8);
                polished=PlaneMap.constrain(polished,s.planes);
                if(previous!=null && previous.scan==scan && !previous.finalQuality
                    && previous.referencePoints.length>=36 && previous.count>0) {
                    // Expand the stable mesh instead of replacing its green interior.
                    float[] old=SurfaceRefinement.refine(previous.baseData,previous.referenceMesh,s);
                    StableMesh.Result retained=StableMesh.preserve(polished,old,previous.baseCoverage);
                    polished=StableMesh.removeOverlap(retained.mesh);
                    if(!finalQuality){
                        polished=repairPreview(polished,s.planes);
                        coverageFloor=SurfaceRefinement.preserveExpansion(polished,old,previous.baseCoverage).coverage;
                    }
                } else if(!finalQuality){
                    polished=repairPreview(polished,s.planes);
                }
                referenceMesh=polished;
                referencePoints=java.util.Arrays.copyOf(s.xyz,s.confirmed*3);
                referenceNormals=java.util.Arrays.copyOf(s.normals,s.confirmed*3);
            }
            baseData=polished;
            baseCoverage=CoverageProjector.project(baseData,s.xyz,s.normals,s.coverage);
            if(refine&&previous.baseCoverage!=null&&previous.baseCoverage.length==baseCoverage.length)
                for(int i=0;i<baseCoverage.length;i++)baseCoverage[i]=Math.max(baseCoverage[i],previous.baseCoverage[i]);
            if(coverageFloor!=null&&coverageFloor.length==baseCoverage.length)
                for(int i=0;i<baseCoverage.length;i++)baseCoverage[i]=Math.max(baseCoverage[i],coverageFloor[i]);
            MeshDetail.Result detail=MeshDetail.apply(baseData,baseCoverage,s);
            float[] dense=detail.mesh==baseData?baseData:PlaneMap.constrain(MeshPolish.smooth(detail.mesh,2),s.planes);
            EdgeRefinement.Result clipped=EdgeRefinement.clip(dense,detail.coverage,s.planes);
            data=clipped.mesh;coverageArray=clipped.coverage;
            count = data.length / SurfaceMesh.STRIDE;
            area = SurfaceMesh.area(data);
            vertices = ByteBuffer.allocateDirect(Math.max(4, data.length * 4)).order(ByteOrder.nativeOrder()).asFloatBuffer();
            vertices.put(data).flip();
            coverageValues=coverageArray==null?null:buffer(coverageArray);
        }
    }
    private GLSurfaceView gl;
    private Button start, export;
    private TextView qualityLegend;
    private static final class StampedPose {
        final int scan;
        final float[] t, q;
        StampedPose(int scan, Pose p) {
            this(scan, p.getTranslation(), p.getRotationQuaternion());
        }
        StampedPose(int scan, float[] t, float[] q) {
            this.scan = scan;
            this.t = t;
            this.q = q;
        }
    }
    // тяжёлую сборку сетки выносим из ui-потока: интерфейс и без нас найдёт чем заняться.
    private final Runnable refresh = new Runnable() {
        public void run() {
            ScanMap.Status s = map.status();
            int id = scanId;
            MeshData old = meshData;
            boolean highQuality = scanComplete && !scanning;
            boolean rapid = fastScan;
            boolean changed = attemptedScan != id || attemptedFrames != s.frames || (highQuality && !attemptedFinal)
                || (!highQuality && old != null && old.rapid != rapid);
            long now = SystemClock.elapsedRealtime();
            int interval = rapid ? MeshUpdatePolicy.intervalMs(s.confirmed): Math.max(650,
                MeshUpdatePolicy.intervalMs(s.confirmed));
            if (depthMode) depthRefresh(highQuality, id, now);
            else if ((scanning || highQuality) && (highQuality || s.confirmed > 0 || s.pending >= 12) && changed && (highQuality || now
                - lastMeshBuild >= interval) && meshBusy.compareAndSet(false, true)) {
                lastMeshBuild = now;
                meshWorker.execute(() -> {
                    int builtFrames = - 1;
                    try {
                        // массивы для сетки собираем вне ui-потока, не при каждом обновлении состояния.
                        ScanMap.Snapshot snap = map.snapshot(!highQuality);
                        builtFrames = snap.frames;
                        if (scanId != id) return;
                        MeshData made = new MeshData(id,snap,highQuality,rapid,meshData,
                            highQuality && neuralAssist ? mesh -> assistMesh(id, mesh, snap) : null,
                            (percent,stage)->{if(highQuality)progress(id,percent,stage);});
                        if (scanId == id) {
                            MeshData prior = meshData;
                            // красный черновик не должен попасть в итоговый просмотр или экспорт.
                            if(highQuality){meshData=made;ui.post(()->{if(scanId==id&&reviewing)fitReview(made.data,4);});}
                            else if(surfaceAtlasMode)meshData=made;
                            else if(prior!=null&&prior.scan==id&&prior.edgeRevision!=made.edgeRevision&&made.count>0)meshData=made;
                            else if (prior!=null && prior.scan==id && prior.planeEpoch!=made.planeEpoch
                                && SurfaceMesh.usableReplacement(prior.area*.85,made.area)) meshData=made;
                            else if (SurfaceMesh.usableReplacement(prior != null && prior.scan == id ?(highQuality ?
                                prior.area * .85: prior.area): 0, made.area)) meshData = made;
                            else Log.w(TAG, "Empty or shrunken mesh rebuild; retaining previous surface");
                        }
                    }
                    catch (RuntimeException e) {
                        Log.e(TAG, "Mesh rebuild; retaining previous surface", e);
                        if(highQuality&&scanId==id){processingFailed=true;processingStage="Ошибка обработки геометрии: "+e.getMessage();}
                    }
                    finally {
                        if (scanId == id && builtFrames >= 0) {
                            attemptedFrames = builtFrames;
                            attemptedScan = id;
                            if (highQuality) attemptedFinal = true;
                        }
                        meshBusy.set(false);
                    }
                }
                );
            }
            if (scanComplete && old != null && old.scan == id && old.finalQuality && old.count > 0 && photoAttempt != old
                && !meshBusy.get() && photoBusy.compareAndSet(false, true)) {
                photoAttempt = old;
                ArrayList<PhotoMesh.Frame> images=PhotoMesh.select(photos.snapshot(),PhotoMesh.MAX);
                meshWorker.execute(() -> {
                    try {
                        if (!images.isEmpty()) {
                            progress(id,74,"Подготовка текстур");
                            old.photo=PhotoMesh.bake(old.data,images,value->progress(id,74+value*25/100,"Наложение текстур"));
                            photoState="Текстура: "+old.photo.textured+"/"+old.photo.faces+" • по фото: "+old.photo.observed;
                            Log.i(TAG, photoState);
                        }
                        else {
                            photoState = "Нет сохранённых RGB-кадров";
                            Log.w(TAG, photoState);
                        }
                    }
                    catch (RuntimeException e) {
                        photoState = "Ошибка построения текстуры";
                        Log.e(TAG, "Texture bake", e);
                        ui.post(()->{if(scanId==id&&resumed)Toast.makeText(MainActivity.this,"Текстура не построена. Геометрию можно сохранить.",Toast.LENGTH_LONG).show();});
                    }
                    finally {
                        progress(id,100,"Модель готова");
                        photoBusy.set(false);
                    }
                }
                );
            }
            if (neuralLabel != null) neuralLabel.setText(neuralState);
            if (start != null) {
                start.setVisibility(scanComplete || replayFile != null ? View.GONE: View.VISIBLE);
                start.setText(scanning ? "Завершить сканирование": "Начать сканирование");
            }
            if (qualityLegend != null) qualityLegend.setVisibility(scanning ? View.VISIBLE: View.GONE);
            if (trackingHint != null) {
                String hint = scanning ? trackingHintText(): null;
                trackingHint.setVisibility(hint == null ? View.GONE: View.VISIBLE);
                if (hint != null) trackingHint.setText(hint);
            }
            if (afButton != null) {
                afButton.setVisibility(scanComplete || replayFile != null ? View.GONE: View.VISIBLE);
                afButton.setEnabled(!scanning && !afSwitching);
            }
            if(viewButton!=null)viewButton.setVisibility(View.GONE);
            if(processingPanel!=null){
                processingPanel.setVisibility(scanComplete&&(processingFailed||processingPercent<100)?View.VISIBLE:View.GONE);
                processingBar.setProgress(processingPercent);
                processingLabel.setText(processingStage+"  "+processingPercent+"%");
            }
            if (export != null) {
                export.setVisibility(scanComplete ? View.VISIBLE: View.GONE);
                export.setEnabled(scanComplete&&!processingFailed&&processingPercent>=100&&!meshBusy.get()&&!photoBusy.get()&&meshData!=null&&meshData.finalQuality);
            }
            ui.postDelayed(this, 220);
        }
    };
    @Override public void onCreate(Bundle b) {
        super.onCreate(b);
        surfaceAtlasMode=getIntent().getBooleanExtra(EXTRA_SURFACE_ATLAS,false);
        map.setSurfaceAtlas(surfaceAtlasMode);
        neuralAssist=!surfaceAtlasMode&&getIntent().getBooleanExtra(EXTRA_NEURAL_ASSIST,false);
        photos.setNeural(neuralAssist);
        ZoneGeometry.setLegacy(getIntent().getBooleanExtra(EXTRA_LEGACY_TOF,false));
        tofExtrinsics=new SensorExtrinsics(CalibrationSettings.load(this));
        map.setExtrinsics(tofExtrinsics);
        depthMode=!surfaceAtlasMode&&getIntent().getBooleanExtra(EXTRA_DEPTH_FUSION,false);
        String replayPath=getIntent().getStringExtra(EXTRA_REPLAY);
        if(replayPath!=null){
            replayFile=new java.io.File(replayPath);
            try{
                RawScan.Header h=RawScan.header(replayFile);
                surfaceAtlasMode=h.atlas();map.setSurfaceAtlas(surfaceAtlasMode);
                neuralAssist=!surfaceAtlasMode&&getIntent().getBooleanExtra(EXTRA_NEURAL_ASSIST,false);
                photos.setNeural(neuralAssist);
                depthMode=h.depth();fov=h.fov;
            }catch(IOException e){
                Toast.makeText(this,"Не удалось открыть сырой скан: "+e.getMessage(),Toast.LENGTH_LONG).show();
                finish();
                return;
            }
        }
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        getWindow().setStatusBarColor(0xff151515);
        getWindow().setNavigationBarColor(0xff151515);
        thread = new HandlerThread("shared-camera");
        thread.start();
        worker = new Handler(thread.getLooper());
        imu = new ImuMonitor(this);
        sceneAdvisor = new SceneAdvisor();
        FrameLayout root = new FrameLayout(this);
        root.setBackgroundColor(0xff101215);
        setContentView(root);
        gl = new GLSurfaceView(this);
        gl.setEGLContextClientVersion(2);
        gl.setEGLConfigChooser(8, 8, 8, 0, 24, 0);
        gl.setPreserveEGLContextOnPause(true);
        gl.setRenderer(new ArRenderer());
        gl.setRenderMode(GLSurfaceView.RENDERMODE_CONTINUOUSLY);
        root.addView(gl, new FrameLayout.LayoutParams(- 1, - 1));
        ScaleGestureDetector pinch = new ScaleGestureDetector(this, new ScaleGestureDetector.SimpleOnScaleGestureListener() {
            public boolean onScale(ScaleGestureDetector d) {
                orbitZoom = ScanMap.clamp(orbitZoom * d.getScaleFactor(), .2f, 8);
                return true;
            }
        }
        );
        gl.setOnTouchListener((v, e) -> {
            if (!reviewing) return false;
            pinch.onTouchEvent(e);
            switch (e.getActionMasked()) {
                case MotionEvent.ACTION_DOWN:
                touchX = e.getX();
                touchY = e.getY();
                break;
                case MotionEvent.ACTION_MOVE:
                if (e.getPointerCount() == 1 && !pinch.isInProgress()) {
                    orbitYaw -=(e.getX() - touchX) * .3f;
                    orbitPitch = ScanMap.clamp(orbitPitch + (e.getY() - touchY) * .3f, - 89, 89);
                }
                touchX = e.getX();
                touchY = e.getY();
                break;
                case MotionEvent.ACTION_POINTER_UP:
                int i = e.getActionIndex() == 0 ? 1: 0;
                touchX = e.getX(i);
                touchY = e.getY(i);
                break;
                default:
                break;
            }
            return true;
        }
        );
        // компактная подпись вместо монументальной панели состояния.
        TextView brand = label("S25 Ultra LiDAR (c) iatethelogs", 12, 0xffeeeeee);
        brand.setPadding(dp(10), dp(6), dp(10), dp(6));
        brand.setBackgroundColor(0x70000000);
        FrameLayout.LayoutParams bp = new FrameLayout.LayoutParams(- 2, - 2, Gravity.TOP | Gravity.START);
        bp.setMargins(dp(12), dp(10), dp(12), 0);
        root.addView(brand, bp);
        reticle = label("+", 28, 0xffeeeeee);
        reticle.setGravity(Gravity.CENTER);
        root.addView(reticle, new FrameLayout.LayoutParams(dp(36), dp(40), Gravity.CENTER));
        LinearLayout footer = new LinearLayout(this);
        footer.setOrientation(LinearLayout.VERTICAL);
        footer.setPadding(dp(12), dp(8), dp(12), dp(14));
        footer.setBackgroundColor(0x90000000);
        FrameLayout.LayoutParams fp = new FrameLayout.LayoutParams(- 1, - 2, Gravity.BOTTOM);
        root.addView(footer, fp);
        LinearLayout actions = new LinearLayout(this);
        actions.setGravity(Gravity.CENTER_VERTICAL);
        // только легенда качества: счётчики и лишние кнопки здесь ни к чему.
        qualityLegend = label("●   ●   ●   ●   ●    5 проверенных наблюдений", 11, 0xffdddddd);
        android.text.SpannableString dots = new android.text.SpannableString(qualityLegend.getText());
        int[] colors = {
            0xfff04437, 0xffff8c26, 0xffffca22, 0xffa4dc35, 0xff29df62
        };
        for (int i = 0, from = 0; i < 5; i++) {
            int dot = dots.toString().indexOf('●', from);
            if (dot >= 0) {
                dots.setSpan(new android.text.style.ForegroundColorSpan(colors[i]), dot, dot + 1,
                    android.text.Spanned.SPAN_EXCLUSIVE_EXCLUSIVE);
                from = dot + 1;
            }
        }
        qualityLegend.setText(dots);
        qualityLegend.setGravity(Gravity.CENTER);
        qualityLegend.setVisibility(View.GONE);
        trackingHint = label("", 13, 0xffffd54f);
        trackingHint.setGravity(Gravity.CENTER);
        trackingHint.setVisibility(View.GONE);
        footer.addView(trackingHint, new LinearLayout.LayoutParams(-1, -2));
        footer.addView(qualityLegend, new LinearLayout.LayoutParams(- 1, dp(22)));
        if (neuralAssist) {
            neuralLabel = label(neuralState, 12, 0xffdddddd);
            neuralLabel.setGravity(Gravity.CENTER);
            footer.addView(neuralLabel, new LinearLayout.LayoutParams(-1, -2));
        }
        processingPanel=new LinearLayout(this);
        processingPanel.setOrientation(LinearLayout.VERTICAL);
        processingPanel.setPadding(dp(6),dp(8),dp(6),dp(8));
        processingLabel=label("Обработка модели",13,0xffeeeeee);processingLabel.setGravity(Gravity.CENTER);
        processingPanel.addView(processingLabel,new LinearLayout.LayoutParams(-1,-2));
        processingBar=new ProgressBar(this,null,android.R.attr.progressBarStyleHorizontal);
        processingBar.setMax(100);processingPanel.addView(processingBar,new LinearLayout.LayoutParams(-1,dp(8)));
        processingPanel.setVisibility(View.GONE);footer.addView(processingPanel,new LinearLayout.LayoutParams(-1,-2));
        footer.addView(actions, new LinearLayout.LayoutParams(- 1, - 2));
        start = button(actions, "Начать сканирование",() -> {
            if (scanning) {
                requestFinishScan();
                finishedAt = SystemClock.elapsedRealtime();
            }
            // a second tap on "finish" must not start a new scan over the finished one.
            else if (!scanComplete && SystemClock.elapsedRealtime() - finishedAt > 2000) beginScan();
        }
        );
        afButton = button(actions, "AF",() -> retryAf(false));
        viewButton = button(actions, "Просмотр",() -> setReview(true));
        viewButton.setVisibility(View.GONE);
        export = button(actions, "Сохранить модель",() -> save());
        export.setVisibility(View.GONE);
        export.setEnabled(false);
        if (replayFile == null && !permitted()) requestPermissions(new String[] {
            Manifest.permission.CAMERA
        }, 7);
    }
    private float[] assistMesh(int id, float[] mesh, ScanMap.Snapshot snap) {
        if (id != scanId || Thread.currentThread().isInterrupted()) return mesh;
        ArrayList<PhotoMesh.Frame> images = photos.snapshot();
        if (mesh.length == 0 || images.size() < 3) {
            neuralState = "Нейросеть: недостаточно данных, сохранён LiDAR";
            return mesh;
        }
        try {
            NeuralDepthAssist.Result result = NeuralDepthAssist.refine(getApplicationContext(), mesh, snap.xyz, snap.coverage,
                images, (done, total) -> {
                    if (id == scanId) {neuralState="Нейросеть: "+(100*done/Math.max(1,total))+"%";progress(id,23+28*done/Math.max(1,total),"Уточнение глубины нейросетью");}
                });
            if (id != scanId || Thread.currentThread().isInterrupted()) return mesh;
            neuralState="ИИ: карты "+result.calibrated+"/"+result.views+" • вершины "+result.changed+" • край "+result.contour+" • новые грани "+result.added;
            return result.mesh;
        } catch (Exception | LinkageError e) {
            Log.w(TAG, "Neural assistance unavailable; retaining LiDAR mesh", e);
            if (id == scanId) neuralState = "Нейросеть недоступна, сохранён LiDAR";
            return mesh;
        }
    }

    private void setReview(boolean value) {
        reviewing = value;
        reticle.setVisibility(value ? View.GONE: View.VISIBLE);
        if (value) {
            orbitYaw = - 30;
            orbitPitch = 35;
            orbitZoom = 1;
            MeshData m=meshData;
            fitReview(m!=null&&m.scan==scanId?m.data:new float[0],4);
        }
    }
    private void fitReview(float[] p,int stride){
        if(p.length<3){orbitCenter=new float[3];orbitSpan=.3f;return;}
        float[] min={p[0],p[1],p[2]},max=min.clone();
        for(int i=0;i<p.length;i+=stride)for(int j=0;j<3;j++){
            min[j]=Math.min(min[j],p[i+j]);max[j]=Math.max(max[j],p[i+j]);
        }
        orbitCenter=new float[]{(min[0]+max[0])*.5f,(min[1]+max[1])*.5f,(min[2]+max[2])*.5f};
        orbitSpan=Math.max(.10f,Math.max(max[0]-min[0],Math.max(max[1]-min[1],max[2]-min[2]))*.7f);
    }
    // объясняем пользователю, почему сетка скрыта и скан не пополняется.
    private String trackingHintText() {
        if (replaying) return "Пересчёт сохранённого скана: " + replayPercent + "%";
        String t = tracking, q = poseQuality;
        if (!"TRACKING".equals(t))
            return "Трекинг потерян. Наведи камеру на уже отсканированную часть или на детали обстановки и держи телефон спокойно";
        if (q.startsWith("Восстановление")) return "Позиция восстанавливается, держи телефон неподвижно";
        if (q.startsWith("Двигай")) return "Двигай телефон медленнее";
        if (q.startsWith("Скачок") || q.startsWith("Потеря")) return "Трекинг сбился, держи телефон неподвижно";
        if (depthMode && depthIntegrated == 0) return "Плавно поводи телефоном из стороны в сторону: глубина строится по движению";
        return null;
    }
    private TextView label(String t, int size, int color) {
        TextView v = new TextView(this);
        v.setText(t);
        v.setTextSize(size);
        v.setTextColor(color);
        v.setPadding(0, dp(3), 0, dp(3));
        return v;
    }
    private int dp(int n) {
        return Math.round(n * getResources().getDisplayMetrics().density);
    }
    private Button button(LinearLayout row, String name, Runnable r) {
        Button b = new Button(this);
        b.setText(name);
        b.setTextSize(12);
        b.setAllCaps(false);
        b.setOnClickListener(v -> r.run());
        row.addView(b, new LinearLayout.LayoutParams(0, - 2, 1));
        return b;
    }
    private boolean permitted() {
        return checkSelfPermission(Manifest.permission.CAMERA) == PackageManager.PERMISSION_GRANTED;
    }
    // каждый новый скан начинает с чистой карты, очередей и истории поз.
    private void beginScan() {
        if (!arRunning || afSwitching || !tracking.equals("TRACKING") || lastDof == 0 || SystemClock.elapsedRealtime()
            - lastDof > 1500) {
            Toast.makeText(this, "Дождись TRACKING и свежих DOF", Toast.LENGTH_SHORT).show();
            return;
        }
        resetScan();
        setReview(false);
        openRaw();
    }
    private void resetScan() {
        synchronized (pairing) {
            scanId++;
            poseEpoch++;
            fusion.getQueue().clear();
            meshData = null;
            photoAttempt = null;
            attemptedScan = - 1;
            attemptedFrames = - 1;
            attemptedFinal = false;
            lastMeshBuild = 0;
            lastPhotoTry = 0;
            photoCpu = photoGpu = photoMiss = 0;
            fullPhotos.reset();
            photoState = "Нет кадров";
            neuralState = "Нейросеть: после завершения скана";
            showPhotos = true;
            photos.clear();
            map.clear();
            tsdf.clear();
            depthSamples.clear();
            depthBuiltVersion = -1;
            depthIntegrated = 0;
            depthAgreement = Float.NaN;
            depthRejected = 0;
            gate.reset();
            overlaySafe = false;
            poseQuality = "Стабилизация";
            depths.clear();
            poses.clear();
            lastIntegrated = 0;
            stableSince = 0;
            lastPoseCheck = 0;
            scanStartCameraTs = rawTimestamp;
            matched = received = approx = accepted = dropped = 0;
            anchorReset = true;
            scanning = true;
            scanComplete = false;
            processingPercent=0;processingStage="";processingFailed=false;
        }
    }
    private void openRaw() {
        closeRaw();
        java.io.File dir = getExternalFilesDir("raw");
        if (dir == null || !(dir.isDirectory() || dir.mkdirs())) return;
        RawScan.prune(dir, RAW_KEEP - 1);
        String name = "S25_LiDAR_" + new java.text.SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date()) + RawScan.EXT;
        try {
            raw = new RawScan.Writer(new java.io.File(dir, name), (depthMode ? RawScan.FLAG_DEPTH: 0) | (surfaceAtlasMode ? RawScan.FLAG_ATLAS: 0), fov, JPEG);
        }
        catch (IOException e) {
            Log.w(TAG, "Raw scan recording unavailable", e);
            raw = null;
        }
    }
    private void closeRaw() {
        RawScan.Writer w = raw;
        raw = null;
        if (w == null) return;
        new Thread(() -> {
            boolean ok = w.finish();
            Log.i(TAG, "Raw scan " + w.file.getName() + " ok=" + ok + " tof=" + w.tof + " depth=" + w.depth + " photos=" + w.photos
                + " full=" + w.full + " skipped=" + w.skipped + " bytes=" + w.file.length());
        }, "raw-close").start();
    }
    private void startReplay() {
        if (replayStarted) return;
        replayStarted = true;
        resetScan();
        replaying = true;
        replayPercent = 0;
        setReview(true);
        java.io.File file = replayFile;
        new Thread(() -> {
            String error = null;
            try {
                RawScan.read(file, new RawScan.Sink() {
                    public void tof(DepthFrame f, float[] t, float[] q, int near, int limit, float angle, boolean fast) {
                        synchronized (map) {
                            accepted += map.add(f, t, q, near, limit, angle, false, fast);
                            map.pose(f.timeNs, t, q);
                        }
                        matched++;
                    }
                    public void calibration(float[] tof, float[] ar, int n) {
                        tsdf.calibration.addFrame(tof, ar, n);
                    }
                    public void depth(short[] d, byte[] c, short[] dense, int w, int h, float fx, float fy, float cx, float cy, float[] t, float[] q) {
                        int used = tsdf.integrate(d, c, dense, DENSE_WEIGHT, w, h, fx, fy, cx, cy, t, q, DEPTH_MIN_CONFIDENCE, DepthFusion.MAX_DEPTH);
                        if (used > 0) depthIntegrated++;
                    }
                    public void photo(PhotoMesh.Frame f) {
                        photos.add(f);
                        photoState = "RGB: " + photos.size();
                    }
                    public boolean progress(long read, long total) {
                        replayPercent = (int) Math.min(99, 100 * read / total);
                        return !isDestroyed();
                    }
                }, JPEG);
            }
            catch (IOException | RuntimeException e) {
                Log.e(TAG, "Replay", e);
                error = e.getMessage();
            }
            String message = error;
            replayPercent = 100;
            ui.post(() -> {
                replaying = false;
                if (message != null) Toast.makeText(this, "Сырой скан прочитан не полностью: " + message, Toast.LENGTH_LONG).show();
                if (!isDestroyed()) finishScan();
            });
        }, "replay").start();
    }
    private void requestFinishScan() {
        if(scanning)finishScan();
    }
    private void finishScan() {
        closeRaw();
        boolean was = scanning;
        synchronized (pairing) {
            scanning = false;
            poseEpoch++;
            fusion.getQueue().clear();
            dropped += depths.size();
            depths.clear();
            poses.clear();
            anchorReset = true;
        }
        if (was) {
            scanComplete = true;
            processingPercent=0;processingFailed=false;processingStage="Подготовка модели";
            setReview(true);
            processingPanel.setVisibility(View.VISIBLE);processingBar.setProgress(0);processingLabel.setText(processingStage);
            start.setVisibility(View.GONE);afButton.setVisibility(View.GONE);qualityLegend.setVisibility(View.GONE);
            export.setVisibility(View.VISIBLE);export.setEnabled(false);
        }
    }
    @Override protected void onResume() {
        super.onResume();
        resumed = true;
        imu.start(worker);
        ui.removeCallbacks(refresh);
        ui.post(refresh);
        if (replayFile != null) {
            if (!glResumed) {
                gl.onResume();
                glResumed = true;
            }
            startReplay();
        }
        else if (permitted()) setup();
    }
    @Override public void onRequestPermissionsResult(int r, String[] p, int[] g) {
        super.onRequestPermissionsResult(r, p, g);
        if (r == 7 && permitted() && resumed && replayFile == null) setup();
        else cameraState = "Нет разрешения на камеру";
    }
    private void setup() {
        if (!resumed || glResumed) return;
        try {
            if (ar == null) {
                ArCoreApk.InstallStatus st = ArCoreApk.getInstance().requestInstall(this, !installRequested);
                if (st == ArCoreApk.InstallStatus.INSTALL_REQUESTED) {
                    installRequested = true;
                    cameraState = "Установка Google Play Services for AR";
                    return;
                }
                ar = new Session(this, EnumSet.of(Session.Feature.SHARED_CAMERA));
                try {
                    CameraConfig base = ar.getCameraConfig();
                    CameraConfigFilter filter
                        = new CameraConfigFilter(ar).setTargetFps(EnumSet.of(CameraConfig.TargetFps.TARGET_FPS_60));
                    for (CameraConfig opt: ar.getSupportedCameraConfigs(filter)) {
                        if (opt.getCameraId().equals(base.getCameraId()) && opt.getImageSize().equals(base.getImageSize())
                            && opt.getTextureSize().equals(base.getTextureSize())) {
                            ar.setCameraConfig(opt);
                            break;
                        }
                    }
                    cameraFps = ar.getCameraConfig().getFpsRange().getUpper();
                }
                catch (RuntimeException e) {
                    Log.w(TAG, "High FPS unavailable", e);
                }
                Config config = new Config(ar);
                boolean depthAuto=ar.isDepthModeSupported(Config.DepthMode.AUTOMATIC);
                Log.i(TAG,"ARCore depth supported="+depthAuto+" mode="+(depthMode?"depth":"tof"));
                if(depthMode&&!depthAuto){depthMode=false;ui.post(()->Toast.makeText(this,"ARCore Depth недоступен, работает только ToF",Toast.LENGTH_LONG).show());}
                config.setDepthMode(depthMode?Config.DepthMode.AUTOMATIC:Config.DepthMode.DISABLED);
                config.setFocusMode(Config.FocusMode.AUTO);
                config.setPlaneFindingMode(Config.PlaneFindingMode.DISABLED);
                config.setLightEstimationMode(Config.LightEstimationMode.DISABLED);
                config.setUpdateMode(Config.UpdateMode.LATEST_CAMERA_IMAGE);
                ar.configure(config);
                sessionConfig = config;
                shared = ar.getSharedCamera();
                cameraId = ar.getCameraConfig().getCameraId();
            }
            gl.onResume();
            glResumed = true;
            requested = true;
            gl.queueEvent(() -> {
                if (tex != 0) queueOpen();
            }
            );
        }
        catch (Exception e) {
            failure("ARCore", e);
        }
    }
    private void queueOpen() {
        if (!resumed || !requested || openQueued || ar == null || tex == 0) return;
        openQueued = true;
        int token =++generation;
        worker.post(() -> open(token));
    }
    private boolean current(int t) {
        return requested && resumed && t == generation;
    }
    private void open(int token) {
        if (!current(token)) return;
        try {
            Session a = ar;
            a.setCameraTextureName(tex);
            cameraState = "Открытие камеры " + cameraId;
            CameraManager cm = getSystemService(CameraManager.class);
            CameraDevice.StateCallback cb = new CameraDevice.StateCallback() {
                public void onOpened(CameraDevice d) {
                    if (!current(token)) {
                        d.close();
                        return;
                    }
                    device = d;
                    configure(d, token);
                }
                public void onDisconnected(CameraDevice d) {
                    d.close();
                    if (current(token)) {
                        arRunning = false;
                        cameraState = "Камера отключена";
                    }
                }
                public void onError(CameraDevice d, int e) {
                    d.close();
                    if (current(token)) {
                        arRunning = false;
                        cameraState = "Ошибка камеры " + e;
                    }
                }
            };
            cm.openCamera(cameraId, shared.createARDeviceStateCallback(cb, worker), worker);
        }
        catch (Exception e) {
            failure("Открытие камеры", e);
        }
    }
    private void configure(CameraDevice d, int token) {
        try {
            warmupStarted = false;
            pictureAf = true;
            autoRetries = 0;
            cameraStarted = 0;
            captureToken = token;
            List<Surface> surfaces = new ArrayList<> (shared.getArCoreSurfaces());
            if (extraSink != null) {
                extraSink.close();
                extraSink = null;
            }
            fullPhotos.close();
            List<Surface> appSurfaces = new ArrayList<>();
            if (extraEnabled) {
                CameraCharacteristics chars = getSystemService(CameraManager.class).getCameraCharacteristics(d.getId());
                Integer orientation = chars.get(CameraCharacteristics.SENSOR_ORIENTATION);
                if (orientation != null) sensorOrientation = orientation;
                android.hardware.camera2.params.StreamConfigurationMap cfg
                    = chars.get(CameraCharacteristics.SCALER_STREAM_CONFIGURATION_MAP);
                Size[] sizes = cfg.getOutputSizes(ImageFormat.YUV_420_888);
                Size size = sizes[0];
                long best = Long.MAX_VALUE;
                for (Size candidate: sizes) {
                    long err = Math.abs(candidate.getWidth() - 640L) + Math.abs(candidate.getHeight() - 480L);
                    if (err < best) {
                        best = err;
                        size = candidate;
                    }
                }
                extraSink = ImageReader.newInstance(size.getWidth(), size.getHeight(), ImageFormat.YUV_420_888, 3);
                extraSink.setOnImageAvailableListener(reader -> {
                    try (Image image = reader.acquireLatestImage()) {
                        if (image != null && arRunning) sceneAdvisor.observe(image, sensorOrientation);
                    }
                    catch (IllegalStateException ignored) {
                    }
                }, worker);
                appSurfaces.add(extraSink.getSurface());
                surfaces.add(extraSink.getSurface());
            }
            // full-resolution stream: part of the session, but only filled by single requests
            Surface full = null;
            if (fullEnabled) {
                Size fs = fullPhotos.choose(getSystemService(CameraManager.class).getCameraCharacteristics(d.getId())
                    .get(CameraCharacteristics.SCALER_STREAM_CONFIGURATION_MAP));
                if (fs != null) {
                    full = fullPhotos.open(fs);
                    appSurfaces.add(full);
                }
            }
            shared.setAppSurfaces(d.getId(), appSurfaces);
            CaptureRequest.Builder b = d.createCaptureRequest(CameraDevice.TEMPLATE_RECORD);
            activeBuilder = b;
            for (Surface s: surfaces) b.addTarget(s);
            if (full != null) surfaces.add(full);
            try {
                android.util.Range<Integer> target = ar.getCameraConfig().getFpsRange();
                android.util.Range<Integer>[] avail
                    = getSystemService(CameraManager.class).getCameraCharacteristics(d.getId()).get(CameraCharacteristics.CONTROL_AE_AVAILABLE_TARGET_FPS_RANGES);
                if (avail != null) for (android.util.Range<Integer> r: avail) if (r.equals(target)) {
                    b.set(CaptureRequest.CONTROL_AE_TARGET_FPS_RANGE, r);
                    break;
                }
            }
            catch (Exception e) {
                Log.w(TAG, "FPS request", e);
            }
            b.set(CaptureRequest.CONTROL_AF_MODE, pictureAf ? CaptureRequest.CONTROL_AF_MODE_CONTINUOUS_PICTURE:
                CaptureRequest.CONTROL_AF_MODE_CONTINUOUS_VIDEO);
            CameraCaptureSession.StateCallback cb = new CameraCaptureSession.StateCallback() {
                public void onConfigured(CameraCaptureSession s) {
                    if (!current(token)) {
                        s.close();
                        return;
                    }
                    capture = s;
                    try {
                        packets = changes = 0;
                        rateStart = SystemClock.elapsedRealtime();
                        s.setRepeatingRequest(b.build(), callback(token), worker);
                    }
                    catch (Exception e) {
                        failure("Запуск камеры", e);
                    }
                }
                public void onActive(CameraCaptureSession s) {
                    if (!current(token) || arRunning || warmupStarted || afSwitching) return;
                    warmupStarted = true;
                    cameraState = "Прогрев AF фото → видео";
                    worker.postDelayed(() -> {
                        if (!current(token) || capture != s) return;
                        try {
                            pictureAf = false;
                            b.set(CaptureRequest.CONTROL_AF_MODE, CaptureRequest.CONTROL_AF_MODE_CONTINUOUS_VIDEO);
                            s.setRepeatingRequest(b.build(), callback(token), worker);
                            worker.postDelayed(() -> resumeAr(token), 500);
                        }
                        catch (Exception e) {
                            failure("Прогрев AF", e);
                            resumeAr(token);
                        }
                    }, 350);
                }
                public void onConfigureFailed(CameraCaptureSession s) {
                    s.close();
                    if (current(token)) {
                        if (fullEnabled) {
                            fullEnabled = fullPhotos.shrink();
                            Log.w(TAG, "Session refused with full photos, " + (fullEnabled ? "trying a smaller stream": "turning them off"));
                            cameraState = "Полноразмерные фото: повтор";
                            configure(d, token);
                        }
                        else if (extraEnabled) {
                            extraEnabled = false;
                            cameraState = "YUV отклонён, повтор без YUV";
                            configure(d, token);
                        }
                        else if (!fallback30(token)) cameraState = "HAL отклонил совместную сессию";
                    }
                }
            };
            d.createCaptureSession(surfaces, shared.createARSessionStateCallback(cb, worker), worker);
        }
        catch (Exception e) {
            failure("Конфигурация камеры", e);
        }
    }
    private void resumeAr(int token) {
        if (!current(token) || arRunning) return;
        try {
            ar.resume();
            arResumed = true;
            shared.setCaptureCallback(callback(token), worker);
            arRunning = true;
            afSwitching = false;
            cameraStarted = SystemClock.elapsedRealtime();
            cameraState = "Камера " + cameraId + " • ARCore/DOF • AF " + (pictureAf ? "фото": "видео");
        }
        catch (Exception e) {
            afSwitching = false;
            if (!fallback30(token)) failure("Запуск ARCore", e);
        }
    }
    // частоту кадров меняем до скана, не перезапуская сессию под готовой картой.
    private boolean fallback30(int token) {
        if (!current(token) || scanning || map.size() > 0 || fpsFallback || cameraFps <= 30) return false;
        fpsFallback = true;
        arRunning = false;
        afSwitching = true;
        cameraState = "Повтор с камерой 30 FPS";
        gl.queueEvent(() -> {
            if (!current(token)) return;
            try {
                if (arResumed) {
                    ar.pause();
                    arResumed = false;
                }
            }
            catch (Exception e) {
                failure("Пауза 30 FPS", e);
                afSwitching = false;
                return;
            }
            worker.post(() -> {
                if (!current(token)) return;
                try {
                    if (capture != null) {
                        capture.close();
                        capture = null;
                    }
                    if (device != null) {
                        device.close();
                        device = null;
                    }
                    if (extraSink != null) {
                        extraSink.close();
                        extraSink = null;
                    }
                    fullPhotos.close();
                    CameraConfig current = ar.getCameraConfig();
                    CameraConfig chosen = null;
                    for (CameraConfig opt:
                        ar.getSupportedCameraConfigs(new
                        CameraConfigFilter(ar).setTargetFps(EnumSet.of(CameraConfig.TargetFps.TARGET_FPS_30)))) if
                        (opt.getCameraId().equals(current.getCameraId())) {
                        if (chosen == null) chosen = opt;
                        if (opt.getImageSize().equals(current.getImageSize())
                            && opt.getTextureSize().equals(current.getTextureSize())) {
                            chosen = opt;
                            break;
                        }
                    }
                    if (chosen == null) throw new IllegalStateException("No 30 fps config for same camera");
                    ar.setCameraConfig(chosen);
                    ar.configure(sessionConfig);
                    cameraFps = chosen.getFpsRange().getUpper();
                    shared = ar.getSharedCamera();
                    extraEnabled = true;
                    lastDof = 0;
                    lastResultTs = lastArFrame = 0;
                    latestDepth = previous = null;
                    openQueued = false;
                    afSwitching = false;
                    worker.postDelayed(() -> {
                        if (current(token)) queueOpen();
                    }, 700);
                }
                catch (Exception e) {
                    afSwitching = false;
                    failure("Конфигурация 30 FPS", e);
                }
            }
            );
        }
        );
        return true;
    }
    private void retryAf(boolean automatic) {
        if (!arRunning || afSwitching || scanning) return;
        afSwitching = true;
        int token = generation;
        cameraState = "Перезапуск AF (ARCore на паузе)";
        arRunning = false;
        tracking = "Пауза AF";
        gl.queueEvent(() -> {
            if (!current(token)) return;
            try {
                if (arResumed) {
                    ar.pause();
                    arResumed = false;
                }
            }
            catch (Exception e) {
                afSwitching = false;
                failure("Пауза AF", e);
                return;
            }
            worker.post(() -> {
                if (!current(token)) return;
                try {
                    if (capture == null || activeBuilder == null) throw new IllegalStateException("No camera session");
                    pictureAf = !pictureAf;
                    lastDof = 0;
                    latestDepth = null;
                    previous = null;
                    activeBuilder.set(CaptureRequest.CONTROL_AF_MODE, pictureAf ?
                        CaptureRequest.CONTROL_AF_MODE_CONTINUOUS_PICTURE: CaptureRequest.CONTROL_AF_MODE_CONTINUOUS_VIDEO);
                    capture.setRepeatingRequest(activeBuilder.build(), callback(token), worker);
                    worker.postDelayed(() -> resumeAr(token), 650);
                }
                catch (Exception e) {
                    failure("Перезапуск AF", e);
                    resumeAr(token);
                }
            }
            );
        }
        );
    }
    private CameraCaptureSession.CaptureCallback callback(int token) {
        return new CameraCaptureSession.CaptureCallback() {
            @Override public void onCaptureCompleted(CameraCaptureSession s, CaptureRequest q, TotalCaptureResult r) {
                if (current(token)) read(r);
            }
        };
    }
    private void failure(String where, Exception e) {
        cameraState = where + ": " + e.getClass().getSimpleName() + " " + String.valueOf(e.getMessage());
        Log.e(TAG, where, e);
    }
    private int[] array(CaptureResult r, CaptureResult.Key< int[]> key) {
        try {
            int[] v = r.get(key);
            if (v != null) return v;
        }
        catch (RuntimeException ignored) {
        }
        for (CaptureResult.Key<? > k: r.getKeys()) if (k.getName().equals(key.getName())) try {
            Object v = r.get(k);
            if (v instanceof int[]) return (int[]) v;
        }
        catch (RuntimeException ignored) {
        }
        return null;
    }
    private DepthFrame decode(CaptureResult r, long ts) {
        return DepthFrame.decode(array(r, infoKey), array(r, dataKey), ts);
    }
    private long lastResultTs, lastQualityTs;
    private void read(TotalCaptureResult r) {
        Long ts = r.get(CaptureResult.SENSOR_TIMESTAMP);
        if (ts == null || ts == lastResultTs) return;
        lastResultTs = ts;
        resultCount++;
        rawTimestamp = ts;
        DepthFrame f = decode(r, ts);
        if (f == null || f.count == 0) for (CaptureResult p: r.getPhysicalCameraResults().values()) {
            DepthFrame candidate = decode(p, ts);
            if (candidate != null && candidate.count > 0) {
                f = candidate;
                break;
            }
        }
        long now = SystemClock.elapsedRealtime();
        if (arRunning && !scanning && !afSwitching && autoRetries < 2 && cameraStarted > 0 && now - cameraStarted > 3500
            && (lastDof == 0 || now - lastDof > 2500) && (f == null || f.count == 0)) {
            autoRetries++;
            ui.post(() -> retryAf(true));
        }
        if (arRunning && !scanning && !afSwitching && autoRetries >= 2 && cameraStarted > 0 && now - cameraStarted > 3500
            && (lastDof == 0 || now - lastDof > 2500) && (f == null || f.count == 0)) fallback30(generation);
        if (f == null) {
            missingCount++;
        }
        else if (f.count == 0) {
            emptyCount++;
        }
        else {
            lastDof = now;
            latestDepth = f;
            zones = f.count;
            minMm = f.min;
            maxMm = f.max;
            inRange = 0;
            for (int d: f.mm) if (d >= NEAR && d <= far) inRange++;
            packets++;
            boolean changed = !f.sameValues(previous);
            if (changed) changes++;
            previous = f;
            if (ts - lastQualityTs > 180_000_000L) {
                lastQualityTs = ts;
                DepthQuality.Result q = DepthQuality.inspect(f, NEAR, far, fov);
                quality = q;
                distanceGuide.observe(f, q, tracking.equals("TRACKING") && !imu.fast() && !sceneAdvisor.lowTexture());
            }
        }
        long dt = now - rateStart;
        if (dt >= 1000) {
            metadataHz = packets * 1000f / dt;
            changeHz = changes * 1000f / dt;
            rateStart = now;
            packets = changes = 0;
            Log.i(TAG, "camera=" + cameraId + " results=" + resultCount + " missing=" + missingCount + " empty=" + emptyCount
                + " zones=" + zones + " min=" + minMm + " max=" + maxMm + " inRange=" + inRange + " DOFHz=" + metadataHz + " AR="
                + arCount + " matched=" + matched + "/" + received + " accepted=" + accepted + " approx=" + approx + " dropped="
                + dropped + " sensorTs=" + rawTimestamp + " arTs=" + poseTimestamp + " deltaNs=" + offsetNs + " tracking="
                + tracking + " quality=" + poseQuality + " map=" + map.size() + " overlap=" + map.overlapCount() + " badOverlap="
                + map.overlapBadCount() + " conflicts=" + map.conflictCount())
            ;
        }
        synchronized (pairing) {
            if (!scanning || f == null || f.count == 0 || ts <= scanStartCameraTs || ts <= lastIntegrated
                || depths.containsKey(ts)) return;
            received++;
            depths.put(ts, f);
            drain();
            while (depths.size() > 90) {
                depths.pollFirstEntry();
                dropped++;
            }
        }
    }
    private static <T> void trim(TreeMap<Long, T> m) {
        while (m.size() > 90) m.pollFirstEntry();
    }
    private void drain() {
        while (!depths.isEmpty() && !poses.isEmpty()) {
            Map.Entry<Long, DepthFrame> e = depths.firstEntry();
            long ts = e.getKey();
            if (ts <= lastIntegrated || ts < stableSince) {
                depths.pollFirstEntry();
                dropped++;
                continue;
            }
            StampedPose exact = poses.get(ts);
            if (exact != null) {
                depths.pollFirstEntry();
                integrate(e.getValue(), exact, 0);
                continue;
            }
            if (poses.lastKey() < ts) break;
            // ждём следующую подтверждённую позу перед решением.
            Map.Entry<Long, StampedPose> lo = poses.floorEntry(ts), hi = poses.ceilingEntry(ts);
            depths.pollFirstEntry();
            if (lo == null || hi == null || hi.getKey() - lo.getKey() > PoseInterpolation.MAX_GAP
                || lo.getValue().scan != hi.getValue().scan) {
                dropped++;
                continue;
            }
            long span = hi.getKey() - lo.getKey();
            if (span <= 0) {
                dropped++;
                continue;
            }
            float mix = (ts - lo.getKey()) / (float) span;
            StampedPose l = lo.getValue(), h = hi.getValue();
            StampedPose p = new StampedPose(l.scan, PoseInterpolation.position(l.t, h.t, mix), PoseInterpolation.rotation(l.q,
                h.q, mix));
            integrate(e.getValue(), p, Math.min(ts - lo.getKey(), hi.getKey() - ts));
        }
    }
    private void integrate(DepthFrame f, StampedPose p, long delta) {
        if (!scanning || p.scan != scanId || f.timeNs <= lastIntegrated) return;
        if (depthMode) calibrateDepth(f, p);
        if (imu.fastAt(f.timeNs)) {
            dropped++;
            return;
        }
        lastIntegrated = f.timeNs;
        matched++;
        offsetNs = delta;
        if (delta != 0) approx++;
        int epoch = poseEpoch, limit = far;
        float angle = fov;
        Runnable job = () -> {
            synchronized (map) {
                if (!scanning || p.scan != scanId || epoch != poseEpoch) return;
                boolean fast = fastScan;
                int n = map.add(f, p.t, p.q, NEAR, limit, angle, false, fast);
                map.pose(f.timeNs, p.t, p.q);
                RawScan.Writer w = raw;
                if (w != null) w.tof(f, p.t, p.q, NEAR, limit, angle, fast);
                if (scanning && p.scan == scanId) accepted += n;
            }
        };
        try {
            fusion.execute(job);
        }
        catch (RejectedExecutionException e) {
            // при перегрузке очереди выбираем свежий кадр, музей старых нам не нужен.
            if (fusion.getQueue().poll() != null) {
                dropped++;
                try {
                    fusion.execute(job);
                }
                catch (RejectedExecutionException ignored) {
                    dropped++;
                }
            }
            else dropped++;
        }
    }
    // сырая глубина ARCore + карта уверенности; поза камеры в системе скана (ориентация сенсора).
    private void submitDepth(Frame frame, com.google.ar.core.Camera c, Pose reference, long ts) {
        if (ts - lastDepthTs < 90_000_000L) return;
        if (depthBusy.get()) { depthSkippedBusy++; return; }
        DepthSample sample;
        try (Image d = frame.acquireRawDepthImage16Bits(); Image cf = frame.acquireRawDepthConfidenceImage()) {
            if (d.getTimestamp() == lastDepthImageTs) { depthSameImage++; return; }
            lastDepthImageTs = d.getTimestamp();
            int w = d.getWidth(), h = d.getHeight();
            short[] depth = new short[w * h];
            byte[] conf = new byte[w * h];
            Image.Plane dp = d.getPlanes()[0], cp = cf.getPlanes()[0];
            ByteBuffer db = dp.getBuffer().order(ByteOrder.nativeOrder()), cb = cp.getBuffer();
            int drs = dp.getRowStride(), dps = dp.getPixelStride(), crs = cp.getRowStride(), cps = cp.getPixelStride();
            for (int y = 0; y < h; y++) for (int x = 0; x < w; x++) {
                depth[y * w + x] = db.getShort(y * drs + x * dps);
                conf[y * w + x] = cb.get(y * crs + x * cps);
            }
            // глубина ARCore совпадает с полем зрения GPU-текстуры (16:9), не CPU-кадра 640x480.
            CameraIntrinsics in = c.getTextureIntrinsics();
            int[] dim = in.getImageDimensions();
            float[] fl = in.getFocalLength(), pp = in.getPrincipalPoint();
            float sx = w / (float) dim[0], sy = h / (float) dim[1];
            Pose rel = reference.inverse().compose(c.getPose());
            short[] dense = null;
            try (Image full = frame.acquireDepthImage16Bits()) {
                if (full.getWidth() == w && full.getHeight() == h) {
                    Image.Plane fp = full.getPlanes()[0];
                    ByteBuffer fb = fp.getBuffer().order(ByteOrder.nativeOrder());
                    int frs = fp.getRowStride(), fps = fp.getPixelStride();
                    dense = new short[w * h];
                    for (int y = 0; y < h; y++) for (int x = 0; x < w; x++) dense[y * w + x] = fb.getShort(y * frs + x * fps);
                }
            }
            catch (RuntimeException e) {
                dense = null;
            }
            sample = new DepthSample(depth, dense, conf, w, h, fl[0] * sx, fl[1] * sy, (pp[0] + .5f) * sx, (pp[1] + .5f) * sy,
                rel.getTranslation(), rel.getRotationQuaternion());
        }
        catch (com.google.ar.core.exceptions.NotYetAvailableException e) {
            return;
        }
        catch (RuntimeException e) {
            Log.w(TAG, "Depth image", e);
            return;
        }
        lastDepthTs = ts;
        depthSubmitted++;
        depthSamples.put(ts, sample);
        while (depthSamples.size() > 12) depthSamples.pollFirstEntry();
        int id = scanId;
        depthBusy.set(true);
        try {
            depthWorker.execute(() -> {
                try {
                    if (!scanning || scanId != id) return;
                    float agreement = depthAgreement;
                    if (Float.isFinite(agreement) && Math.abs(ts - depthAgreementTs) < 500_000_000L
                        && (agreement < AGREEMENT_MIN || agreement > AGREEMENT_MAX)) {
                        if (depthRejected++ % 20 == 0) Log.i(TAG, "DEPTHDIAG ToF disagrees with ARCore depth: ratio=" + agreement + " rejected=" + depthRejected);
                        return;
                    }
                    RawScan.Writer w = raw;
                    if (w != null) w.depth(ts, sample.depth, sample.conf, sample.dense, sample.w, sample.h, sample.fx, sample.fy, sample.cx, sample.cy, sample.t, sample.q);
                    long t0 = SystemClock.elapsedRealtimeNanos();
                    int used = tsdf.integrate(sample.depth, sample.conf, sample.dense, DENSE_WEIGHT, sample.w, sample.h, sample.fx, sample.fy, sample.cx,
                        sample.cy, sample.t, sample.q, DEPTH_MIN_CONFIDENCE, DepthFusion.MAX_DEPTH);
                    depthPixels = used;
                    if (used > 0) depthIntegrated++;
                    long ms = (SystemClock.elapsedRealtimeNanos() - t0) / 1_000_000;
                    if (used > 0 && depthIntegrated % 10 == 0) Log.i(TAG, "DEPTHDIAG integrate ms=" + ms + " used=" + used + "/" + sample.w * sample.h
                        + " frames=" + tsdf.frames() + " submitted=" + depthSubmitted + " skippedBusy=" + depthSkippedBusy + " sameImage=" + depthSameImage);
                }
                catch (RuntimeException e) {
                    Log.e(TAG, "Depth fusion", e);
                }
                finally {
                    depthBusy.set(false);
                }
            });
        }
        catch (RejectedExecutionException e) {
            depthBusy.set(false);
        }
    }
    // ToF измеряет абсолютную дальность; сравниваем с глубиной ARCore в тех же направлениях.
    private void calibrateDepth(DepthFrame f, StampedPose p) {
        DepthSample s = depthSamples.get(f.timeNs);
        // ToF updates at 15 Hz and repeats each measurement in two camera frames: a repeated
        // (stale) frame describes an older pose and must not be compared with fresh depth.
        boolean fresh = !f.sameValues(lastCalibrationTof);
        lastCalibrationTof = f;
        if (s == null || !fresh) return;
        float[] tofM = new float[64], arM = new float[64];
        float[][] r = DepthFusion.rotation(s.q);
        float[] frameRatios = new float[64], agree = new float[64];
        int nr = 0, na = 0;
        for (int i = 0; i < 64; i++) {
            int mm = f.mm[i];
            if (mm < 150 || mm > 1400) continue;
            float[] world = ScanMap.transform(tofExtrinsics.point(ScanMap.ray(i % 8, i / 8, mm, fov)), p.t, p.q);
            float dx = world[0] - s.t[0], dy = world[1] - s.t[1], dz = world[2] - s.t[2];
            float[] pc = {
                r[0][0] * dx + r[1][0] * dy + r[2][0] * dz,
                r[0][1] * dx + r[1][1] * dy + r[2][1] * dz,
                r[0][2] * dx + r[1][2] * dy + r[2][2] * dz
            };
            float ar = DepthFusion.sampleDepth(s.depth, s.w, s.h, s.fx, s.fy, s.cx, s.cy, pc);
            float any = Float.isFinite(ar) || s.dense == null ? ar: DepthFusion.sampleDepth(s.dense, s.w, s.h, s.fx, s.fy, s.cx, s.cy, pc);
            if (Float.isFinite(any) && any > 0) agree[na++] = -pc[2] / any;
            if (Float.isFinite(ar)) {
                tofM[nr] = -pc[2];
                arM[nr] = ar;
                frameRatios[nr++] = -pc[2] / ar;
            }
        }
        if (na >= 8) {
            Arrays.sort(agree, 0, na);
            depthAgreement = agree[na / 2];
            depthAgreementTs = f.timeNs;
        }
        boolean used = tsdf.calibration.addFrame(tofM, arM, nr);
        RawScan.Writer rw = raw;
        if (rw != null && nr > 0) rw.calibration(tofM, arM, nr);
        if (nr >= 8 && (calibFrames++ % 5) == 0) {
            Arrays.sort(frameRatios, 0, nr);
            Log.i(TAG, "DEPTHDIAG tof/ar used=" + used + " n=" + nr + " p25=" + frameRatios[nr / 4] + " med=" + frameRatios[nr / 2] + " p75=" + frameRatios[nr * 3 / 4]
                + " scale=" + tsdf.calibration.scale());
        }
    }
    private void depthRefresh(boolean highQuality, int id, long now) {
        int version = tsdf.version();
        boolean changed = attemptedScan != id || (highQuality ? !attemptedFinal: version != depthBuiltVersion);
        if (!(scanning || highQuality) || !changed || tsdf.frames() == 0 && !highQuality) return;
        // a large scene takes longer to preview: refresh less often so fusion keeps the CPU.
        if (!highQuality && now - lastMeshBuild < Math.max(1300, 3 * lastMeshMs)) return;
        if (!meshBusy.compareAndSet(false, true)) return;
        lastMeshBuild = now;
        meshWorker.execute(() -> {
            int frames = map.status().frames;
            long started = SystemClock.elapsedRealtime();
            try {
                if (highQuality) {
                    progress(id, 5, "Завершение слияния глубины");
                    try {
                        depthWorker.submit(() -> {}).get();
                    }
                    catch (Exception ignored) {
                    }
                    progress(id, 15, "Извлечение поверхности");
                }
                DepthFusion.Mesh m = tsdf.extractWithin(highQuality ? 2.5f: 1.2f, highQuality ? 200_000: 60_000, highQuality ? 1: 2);
                if (highQuality) progress(id, 50, "Удаление шума");
                m = DepthFusion.clean(m, highQuality ? 300: 40, highQuality ? .03f: 0);
                if (scanId != id) return;
                float[] meshValues = m.data;
                if (highQuality && neuralAssist && meshValues.length > 0) {
                    progress(id, 55, "Уточнение глубины нейросетью");
                    meshValues = assistMesh(id, meshValues, map.snapshot());
                    if (scanId != id) return;
                }
                if (highQuality && m.data.length == 0) throw new IllegalStateException("нет данных глубины. Во время скана плавно двигай телефон вокруг объекта");
                Log.i(TAG, "Depth mesh faces=" + m.data.length / 12 + " blocks=" + tsdf.blocks() + " frames=" + tsdf.frames()
                    + " tofScale=" + tsdf.calibration.scale() + " tofSamples=" + tsdf.calibration.samples() + " final=" + highQuality);
                MeshData made = new MeshData(id, frames, meshValues, highQuality ? null: m.coverage, highQuality);
                if (m.data.length > 0 || highQuality) {
                    meshData = made;
                    if (highQuality) ui.post(() -> {
                        if (scanId == id && reviewing) fitReview(made.data, 4);
                    });
                }
                depthBuiltVersion = version;
                if (highQuality) progress(id, 72, "Геометрия готова");
            }
            catch (RuntimeException e) {
                Log.e(TAG, "Depth mesh", e);
                if (highQuality && scanId == id) {
                    processingFailed = true;
                    processingStage = "Ошибка обработки геометрии: " + e.getMessage();
                }
            }
            finally {
                if (!highQuality) lastMeshMs = SystemClock.elapsedRealtime() - started;
                if (scanId == id) {
                    attemptedFrames = frames;
                    attemptedScan = id;
                    if (highQuality) attemptedFinal = true;
                }
                meshBusy.set(false);
            }
        });
    }
    private void process(Frame frame) {
        long ts = frame.getAndroidCameraTimestamp();
        if (ts <= 0 || ts == lastArFrame) return;
        lastArFrame = ts;
        poseTimestamp = ts;
        arCount++;
        com.google.ar.core.Camera c = frame.getCamera();
        TrackingState tr = c.getTrackingState();
        tracking = tr == TrackingState.TRACKING ? "TRACKING": tr + " / " + c.getTrackingFailureReason();
        synchronized (pairing) {
            if (anchorReset) {
                if (anchor != null) anchor.detach();
                anchor = null;
                anchorFrozen = null;
                anchorFallback = false;
                anchorReset = false;
                anchorScan = - 1;
            }
            if (!scanning) return;
            if (tr != TrackingState.TRACKING) {
                lastPoseCheck = 0;
                gate.loss();
                overlaySafe = false;
                poseQuality = gate.reason;
                poseEpoch++;
                stableSince = 0;
                poses.clear();
                dropped += depths.size();
                depths.clear();
                return;
            }
            // DepthFrame rotates the ToF matrix into portrait display axes.
            Pose cp = c.getDisplayOrientedPose();
            if (anchor == null || anchorScan != scanId) {
                anchor = ar.createAnchor(Pose.makeTranslation(cp.getTranslation()));
                anchorScan = scanId;
                anchorFrozen = null;
                anchorFallback = false;
            }
            Pose reference = scanReference();
            boolean fallback = anchor.getTrackingState() != TrackingState.TRACKING;
            if (reference != null && fallback != anchorFallback) {
                // смена опорной системы: начинаем стабилизацию заново, старые пары отбрасываем.
                anchorFallback = fallback;
                Log.i(TAG, fallback ? "Anchor paused, continuing from frozen anchor pose": "Anchor tracking restored");
                lastPoseCheck = 0;
                gate.loss();
                poseEpoch++;
                stableSince = 0;
                poses.clear();
                dropped += depths.size();
                depths.clear();
            }
            if (reference == null) {
                overlaySafe = false;
                lastPoseCheck = 0;
                tracking = "Ожидание якоря";
                gate.loss();
                poseEpoch++;
                stableSince = 0;
                poses.clear();
                dropped += depths.size();
                depths.clear();
                return;
            }
            StampedPose p = new StampedPose(scanId, reference.inverse().compose(cp));
            float ia = imu.rotationBetween(lastPoseCheck, ts);
            lastPoseCheck = ts;
            if (!gate.accept(ts, p.t, p.q, ia)) {
                overlaySafe = gate.safeForRender();
                poseQuality = gate.reason;
                poseEpoch++;
                stableSince = 0;
                poses.clear();
                dropped += depths.size();
                depths.clear();
                return;
            }
            overlaySafe = true;
            poseQuality = gate.reason;
            if (stableSince == 0) stableSince = ts;
            poses.put(ts, p);
            trim(poses);
            if (depthMode) submitDepth(frame, c, reference, ts);
            requestFullPhoto(c, reference, ts);
            drain();
        }
    }
    private void requestFullPhoto(com.google.ar.core.Camera c, Pose reference, long ts) {
        CameraIntrinsics in = c.getImageIntrinsics();
        int[] dim = in.getImageDimensions();
        if (dim[0] <= 0 || dim[1] <= 0) return;
        Pose rel = reference.inverse().compose(c.getPose());
        float[] t = rel.getTranslation(), q = rel.getRotationQuaternion(), f = in.getFocalLength(), pp = in.getPrincipalPoint();
        if (!fullPhotos.observe(ts, t, q, f[0], f[1], pp[0], pp[1], dim[0], dim[1], !imu.fast())) return;
        int token = captureToken;
        worker.post(() -> {
            boolean ok = false;
            CameraCaptureSession s = capture;
            CaptureRequest.Builder b = activeBuilder;
            Surface full = fullPhotos.surface();
            if (s != null && b != null && full != null && current(token)) try {
                b.addTarget(full);
                // sensor orientation, like the intrinsics; the request settings only affect JPEG output
                b.set(CaptureRequest.JPEG_ORIENTATION, 0);
                b.set(CaptureRequest.JPEG_QUALITY, (byte) 95);
                CaptureRequest r = b.build();
                b.removeTarget(full);
                s.capture(r, callback(token), worker);
                ok = true;
            }
            catch (Exception e) {
                Log.w(TAG, "Full photo request", e);
            }
            fullPhotos.requested(ts, t, q, ok);
        });
    }
    private void capturePhoto(Frame frame, ArRenderer renderer) {
        if (!scanning || !overlaySafe || imu.fast()) return;
        int id = scanId;
        long ts = frame.getAndroidCameraTimestamp();
        if (ts <= 0) return;
        com.google.ar.core.Camera c = frame.getCamera();
        if (c.getTrackingState() != TrackingState.TRACKING) return;
        Pose relative;
        synchronized (pairing) {
            Pose reference = anchorScan == id ? scanReference(): null;
            if (reference == null || !poses.containsKey(ts)) return;
            // RGB intrinsics belong to the unrotated physical image, not display coordinates.
            relative = reference.inverse().compose(c.getPose());
        }
        float[] t = relative.getTranslation(), q = relative.getRotationQuaternion();
        if (!photos.needed(t, q, ts) || ts - lastPhotoTry < 150_000_000L) return;
        lastPhotoTry = ts;
        CameraIntrinsics intr = c.getImageIntrinsics();
        int[] size = intr.getImageDimensions();
        if (size[0] <= 0 || size[1] <= 0) return;
        float[] f = intr.getFocalLength(), pp = intr.getPrincipalPoint();
        float sx = PhotoMesh.W / (float) size[0], sy = PhotoMesh.H / (float) size[1];
        int[] rgb = null;
        boolean cpu = false;
        try (Image im = frame.acquireCameraImage()) {
            if ((im.getTimestamp() == ts || im.getTimestamp() == frame.getTimestamp()) && size[0] == im.getWidth() && size[1]
                == im.getHeight()) {
                rgb = PhotoCapture.rgb(im);
                cpu = rgb != null;
            }
        }
        catch (com.google.ar.core.exceptions.NotYetAvailableException ignored) {
        }
        catch (RuntimeException e) {
            Log.d(TAG, "CPU image unavailable: " + e.getClass().getSimpleName());
        }
        // координаты берём из реального кадра камеры, а не из экранной проекции.
        if (rgb == null) try {
            rgb = renderer.cameraRgb(frame);
        }
        catch (RuntimeException e) {
            Log.w(TAG, "GPU RGB capture", e);
        }
        if (rgb == null) {
            photoMiss++;
            photoState = "Не удалось получить RGB";
            return;
        }
        synchronized (pairing) {
            if (scanning && scanId == id && photos.needed(t, q, ts)) {
                PhotoMesh.Frame shot = new PhotoMesh.Frame(ts, t, q, f[0] * sx, f[1] * sy, (pp[0]+.5f)*sx-.5f, (pp[1]+.5f)*sy-.5f, rgb);
                photos.add(shot);
                RawScan.Writer w = raw;
                if (w != null) w.photo(shot);
                if (cpu) photoCpu++;
                else photoGpu++;
                photoState = "RGB: " + photos.size() + (fullPhotos.count > 0 ? " • полные: " + fullPhotos.count: "");
            }
        }
    }
    private final class ArRenderer implements GLSurfaceView.Renderer {
        private int program, pa, uv, us, colorMode, w = 1, h = 1;
        private int photoFbo, photoTarget;
        private final FloatBuffer imageCorners = buffer(0, 0, 1, 0, 0, 1, 1, 1), imageUv = buffer(0, 0, 1, 0, 0, 1, 1, 1);
        private final ByteBuffer rgbRead = ByteBuffer.allocateDirect(PhotoMesh.W * PhotoMesh.H * 4);
        private long lastAdvisorTry;
        private int meshProgram, mp, ms, mquality, mmvp, malpha, mt, msampler, mtextured, mshowCoverage, atlasId;
        private PhotoMesh.Baked uploadedPhoto, failedPhoto;
        private FloatBuffer photoUv;
        private final float[] projection = new float[16], view = new float[16], model = new float[16], vm = new float[16],
            mvp = new float[16];
        private final FloatBuffer vertices = buffer(- 1, - 1, 1, - 1, - 1, 1, 1, 1), coords = buffer(0, 0, 1, 0, 0, 1, 1, 1);
        private final FloatBuffer source = buffer(- 1, - 1, 1, - 1, - 1, 1, 1, 1);
        public void onSurfaceCreated(GL10 unused, EGLConfig config) {
            int[] ids = new int[1];
            GLES20.glGenTextures(1, ids, 0);
            tex = ids[0];
            GLES20.glBindTexture(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, tex);
            GLES20.glTexParameteri(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, GLES20.GL_TEXTURE_MIN_FILTER, GLES20.GL_LINEAR);
            GLES20.glTexParameteri(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, GLES20.GL_TEXTURE_MAG_FILTER, GLES20.GL_LINEAR);
            GLES20.glTexParameteri(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, GLES20.GL_TEXTURE_WRAP_S, GLES20.GL_CLAMP_TO_EDGE);
            GLES20.glTexParameteri(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, GLES20.GL_TEXTURE_WRAP_T, GLES20.GL_CLAMP_TO_EDGE);
            int v = shader(GLES20.GL_VERTEX_SHADER,
                "attribute vec2 a;attribute vec2 b;varying vec2 t;void main(){gl_Position=vec4(a,0.,1.);t=b;}");
            int f = shader(GLES20.GL_FRAGMENT_SHADER,
                "#extension GL_OES_EGL_image_external : require\n" +
                    "precision mediump float;uniform samplerExternalOES s;" +
                    "uniform float colorMode;varying vec2 t;void main(){vec3 c=texture2D(s,t).rgb;" +
                    "float g=dot(c,vec3(.299,.587,.114));gl_FragColor=vec4(mix(vec3(g*.72),c,colorMode),1.);" +
                    "}")
            ;
            program = GLES20.glCreateProgram();
            GLES20.glAttachShader(program, v);
            GLES20.glAttachShader(program, f);
            GLES20.glLinkProgram(program);
            pa = GLES20.glGetAttribLocation(program, "a");
            uv = GLES20.glGetAttribLocation(program, "b");
            us = GLES20.glGetUniformLocation(program, "s");
            colorMode = GLES20.glGetUniformLocation(program, "colorMode");
            photoFbo = photoTarget = 0;
            meshProgram = GLES20.glCreateProgram();
            GLES20.glAttachShader(meshProgram, shader(GLES20.GL_VERTEX_SHADER,
                "attribute vec3 p;attribute float shade;attribute float quality;" +
                    "attribute vec2 photo;uniform mat4 mvp;varying highp float light;" +
                    "varying highp float confidence;varying highp vec2 tc;" +
                    "void main(){gl_Position=mvp*vec4(p,1.);light=shade;" +
                    "confidence=quality;tc=photo;}"))
            ;
            GLES20.glAttachShader(meshProgram, shader(GLES20.GL_FRAGMENT_SHADER,
                "precision highp float;uniform float alpha;" +
                    "uniform float textured;uniform float showCoverage;" +
                    "uniform sampler2D atlas;varying highp float light;" +
                    "varying highp float confidence;varying highp vec2 tc;" +
                    "void main(){float g=.56+.40*light;vec3 col=vec3(g);" +
                    "if(textured>.5&&tc.x>=0.&&tc.y>=0.)col=texture2D(atlas,tc).rgb;" +
                    "if(showCoverage>.5){vec3 red=vec3(.95,.18,.13),yellow=vec3(1.,.79,.09),green=vec3(.12,.87,.29);" +
                    "float q=clamp(confidence,0.,1.);col=(q<.5?mix(red,yellow,q*2.):mix(yellow,green,(q-.5)*2.))*(.78+.22*light);" +
                    "}gl_FragColor=vec4(col,alpha);}"))
            ;
            GLES20.glLinkProgram(meshProgram);
            mp = GLES20.glGetAttribLocation(meshProgram, "p");
            ms = GLES20.glGetAttribLocation(meshProgram, "shade");
            mquality = GLES20.glGetAttribLocation(meshProgram, "quality");
            mmvp = GLES20.glGetUniformLocation(meshProgram, "mvp");
            malpha = GLES20.glGetUniformLocation(meshProgram, "alpha");
            mt = GLES20.glGetAttribLocation(meshProgram, "photo");
            msampler = GLES20.glGetUniformLocation(meshProgram, "atlas");
            mtextured = GLES20.glGetUniformLocation(meshProgram, "textured");
            mshowCoverage = GLES20.glGetUniformLocation(meshProgram, "showCoverage");
            GLES20.glGenTextures(1, ids, 0);
            atlasId = ids[0];
            uploadedPhoto = failedPhoto = null;
            photoUv = null;
            GLES20.glBindTexture(GLES20.GL_TEXTURE_2D, atlasId);
            GLES20.glTexParameteri(GLES20.GL_TEXTURE_2D, GLES20.GL_TEXTURE_MIN_FILTER, GLES20.GL_LINEAR);
            GLES20.glTexParameteri(GLES20.GL_TEXTURE_2D, GLES20.GL_TEXTURE_MAG_FILTER, GLES20.GL_LINEAR);
            GLES20.glTexParameteri(GLES20.GL_TEXTURE_2D, GLES20.GL_TEXTURE_WRAP_S, GLES20.GL_CLAMP_TO_EDGE);
            GLES20.glTexParameteri(GLES20.GL_TEXTURE_2D, GLES20.GL_TEXTURE_WRAP_T, GLES20.GL_CLAMP_TO_EDGE);
            ByteBuffer blank = ByteBuffer.allocateDirect(4);
            blank.putInt(- 1).position(0);
            GLES20.glTexImage2D(GLES20.GL_TEXTURE_2D, 0, GLES20.GL_RGBA, 1, 1, 0, GLES20.GL_RGBA, GLES20.GL_UNSIGNED_BYTE, blank);
            if (arRunning && ar != null) ar.setCameraTextureName(tex);
            else queueOpen();
        }
        public void onSurfaceChanged(GL10 unused, int width, int height) {
            w = width;
            h = height;
            GLES20.glViewport(0, 0, w, h);
        }
        public void onDrawFrame(GL10 unused) {
            GLES20.glClearColor(.06f, .06f, .06f, 1);
            GLES20.glDisable(GLES20.GL_DEPTH_TEST);
            GLES20.glClear(GLES20.GL_COLOR_BUFFER_BIT | GLES20.GL_DEPTH_BUFFER_BIT);
            if (!arRunning || !requested || ar == null) {
                if (reviewing) drawReview();
                return;
            }
            try {
                ar.setDisplayGeometry(getWindowManager().getDefaultDisplay().getRotation(), w, h);
                Frame frame = ar.update();
                process(frame);
                capturePhoto(frame, this);
                if (!extraEnabled && frame.getTimestamp() != 0 && SystemClock.elapsedRealtime() - lastAdvisorTry > 200) {
                    lastAdvisorTry = SystemClock.elapsedRealtime();
                    try (Image image = frame.acquireCameraImage()) {
                        sceneAdvisor.observe(image, sensorOrientation);
                    }
                    catch (com.google.ar.core.exceptions.NotYetAvailableException ignored) {
                    }
                }
                if (reviewing) {
                    drawReview();
                    return;
                }
                if (frame.getTimestamp() == 0 || pa < 0 || uv < 0) return;
                source.position(0);
                coords.position(0);
                frame.transformCoordinates2d(Coordinates2d.OPENGL_NORMALIZED_DEVICE_COORDINATES, source,
                    Coordinates2d.TEXTURE_NORMALIZED, coords);
                coords.position(0);
                vertices.position(0);
                GLES20.glUseProgram(program);
                GLES20.glActiveTexture(GLES20.GL_TEXTURE0);
                GLES20.glBindTexture(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, tex);
                GLES20.glUniform1i(us, 0);
                GLES20.glUniform1f(colorMode, 0);
                GLES20.glEnableVertexAttribArray(pa);
                GLES20.glEnableVertexAttribArray(uv);
                GLES20.glVertexAttribPointer(pa, 2, GLES20.GL_FLOAT, false, 0, vertices);
                GLES20.glVertexAttribPointer(uv, 2, GLES20.GL_FLOAT, false, 0, coords);
                GLES20.glDrawArrays(GLES20.GL_TRIANGLE_STRIP, 0, 4);
                GLES20.glDisableVertexAttribArray(pa);
                GLES20.glDisableVertexAttribArray(uv);
                drawSurface(frame);
            }
            catch (Exception e) {
                failure("AR frame", e);
            }
        }
        private int[] cameraRgb(Frame frame) {
            if (frame.getTimestamp() == 0 || pa < 0 || uv < 0 || colorMode < 0) return null;
            int[] prior = new int[1];
            GLES20.glGetIntegerv(GLES20.GL_FRAMEBUFFER_BINDING, prior, 0);
            try {
                if (photoFbo == 0) {
                    int[] ids = new int[1];
                    GLES20.glGenTextures(1, ids, 0);
                    photoTarget = ids[0];
                    GLES20.glBindTexture(GLES20.GL_TEXTURE_2D, photoTarget);
                    GLES20.glTexParameteri(GLES20.GL_TEXTURE_2D, GLES20.GL_TEXTURE_MIN_FILTER, GLES20.GL_LINEAR);
                    GLES20.glTexParameteri(GLES20.GL_TEXTURE_2D, GLES20.GL_TEXTURE_MAG_FILTER, GLES20.GL_LINEAR);
                    GLES20.glTexParameteri(GLES20.GL_TEXTURE_2D, GLES20.GL_TEXTURE_WRAP_S, GLES20.GL_CLAMP_TO_EDGE);
                    GLES20.glTexParameteri(GLES20.GL_TEXTURE_2D, GLES20.GL_TEXTURE_WRAP_T, GLES20.GL_CLAMP_TO_EDGE);
                    GLES20.glTexImage2D(GLES20.GL_TEXTURE_2D, 0, GLES20.GL_RGBA, PhotoMesh.W, PhotoMesh.H, 0, GLES20.GL_RGBA,
                        GLES20.GL_UNSIGNED_BYTE, null);
                    GLES20.glGenFramebuffers(1, ids, 0);
                    photoFbo = ids[0];
                    GLES20.glBindFramebuffer(GLES20.GL_FRAMEBUFFER, photoFbo);
                    GLES20.glFramebufferTexture2D(GLES20.GL_FRAMEBUFFER, GLES20.GL_COLOR_ATTACHMENT0, GLES20.GL_TEXTURE_2D,
                        photoTarget, 0);
                }
                GLES20.glBindFramebuffer(GLES20.GL_FRAMEBUFFER, photoFbo);
                if (GLES20.glCheckFramebufferStatus(GLES20.GL_FRAMEBUFFER) != GLES20.GL_FRAMEBUFFER_COMPLETE) return null;
                GLES20.glViewport(0, 0, PhotoMesh.W, PhotoMesh.H);
                GLES20.glDisable(GLES20.GL_DEPTH_TEST);
                GLES20.glDisable(GLES20.GL_BLEND);
                // нижняя строка gl получает верхнюю строку изображения, чтобы чтение шло сверху вниз.
                imageCorners.position(0);
                imageUv.position(0);
                frame.transformCoordinates2d(Coordinates2d.IMAGE_NORMALIZED, imageCorners,
                    Coordinates2d.TEXTURE_NORMALIZED, imageUv);
                imageUv.position(0);
                vertices.position(0);
                GLES20.glUseProgram(program);
                GLES20.glActiveTexture(GLES20.GL_TEXTURE0);
                GLES20.glBindTexture(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, tex);
                GLES20.glUniform1i(us, 0);
                GLES20.glUniform1f(colorMode, 1);
                GLES20.glEnableVertexAttribArray(pa);
                GLES20.glEnableVertexAttribArray(uv);
                GLES20.glVertexAttribPointer(pa, 2, GLES20.GL_FLOAT, false, 0, vertices);
                GLES20.glVertexAttribPointer(uv, 2, GLES20.GL_FLOAT, false, 0, imageUv);
                GLES20.glDrawArrays(GLES20.GL_TRIANGLE_STRIP, 0, 4);
                GLES20.glDisableVertexAttribArray(pa);
                GLES20.glDisableVertexAttribArray(uv);
                rgbRead.clear();
                GLES20.glReadPixels(0, 0, PhotoMesh.W, PhotoMesh.H, GLES20.GL_RGBA, GLES20.GL_UNSIGNED_BYTE, rgbRead);
                int error = GLES20.glGetError();
                if (error != GLES20.GL_NO_ERROR) {
                    Log.w(TAG, "RGB readback GL error " + error);
                    return null;
                }
                rgbRead.position(0);
                int[] out = new int[PhotoMesh.W * PhotoMesh.H];
                for (int i = 0; i < out.length; i++) {
                    int r = rgbRead.get() & 255, g = rgbRead.get() & 255, b = rgbRead.get() & 255;
                    rgbRead.get();
                    out[i] = 0xff000000 |(r << 16) |(g << 8) | b;
                }
                return out;
            }
            finally {
                GLES20.glBindFramebuffer(GLES20.GL_FRAMEBUFFER, prior[0]);
                GLES20.glViewport(0, 0, w, h);
                GLES20.glUniform1f(colorMode, 0);
            }
        }
        private void drawSurface(Frame frame) {
            if (!scanning || !overlaySafe || frame.getCamera().getTrackingState() != TrackingState.TRACKING || mp < 0
                || ms < 0) return;
            MeshData mesh = meshData;
            int id = scanId;
            if (mesh == null || mesh.scan != id || mesh.count == 0) return;
            synchronized (pairing) {
                Pose reference = anchorScan == id ? scanReference(): null;
                if (reference == null) return;
                // модель остаётся неподвижной в системе координат якоря.
                reference.toMatrix(model, 0);
            }
            frame.getCamera().getViewMatrix(view, 0);
            frame.getCamera().getProjectionMatrix(projection, 0, .03f, 8f);
            android.opengl.Matrix.multiplyMM(vm, 0, view, 0, model, 0);
            android.opengl.Matrix.multiplyMM(mvp, 0, projection, 0, vm, 0);
            drawMesh(mesh, .85f);
        }
        private void drawReview() {
            MeshData mesh = meshData;
            if (mesh == null || mesh.scan != scanId || mesh.count == 0 || mp < 0 || ms < 0) return;
            float[] c = orbitCenter;
            float y = (float) Math.toRadians(orbitYaw), p = (float) Math.toRadians(orbitPitch), r = orbitSpan * 2.7f / orbitZoom;
            float ex = c[0] + r * (float)(Math.sin(y) * Math.cos(p)), ey = c[1] + r * (float) Math.sin(p), ez = c[2] + r
                * (float)(Math.cos(y) * Math.cos(p));
            android.opengl.Matrix.setLookAtM(view, 0, ex, ey, ez, c[0], c[1], c[2], 0, 1, 0);
            float near=Math.max(.006f,r-orbitSpan*2.0f),far=Math.max(near+.10f,r+orbitSpan*2.5f);
            android.opengl.Matrix.perspectiveM(projection,0,44,w/(float)Math.max(1,h),near,far);
            android.opengl.Matrix.multiplyMM(mvp, 0, projection, 0, view, 0);
            drawMesh(mesh, 1);
        }
        private void drawMesh(MeshData mesh, float alpha) {
            GLES20.glEnable(GLES20.GL_DEPTH_TEST);
            GLES20.glDepthFunc(GLES20.GL_LESS);
            GLES20.glDepthMask(true);
            GLES20.glUseProgram(meshProgram);
            GLES20.glUniformMatrix4fv(mmvp, 1, false, mvp, 0);
            GLES20.glUniform1f(malpha, alpha);
            boolean heatmap = alpha < 1 && scanning && mesh.coverageValues != null && mquality >= 0;
            GLES20.glUniform1f(mshowCoverage, heatmap ? 1: 0);
            if (heatmap) {
                mesh.coverageValues.position(0);
                GLES20.glEnableVertexAttribArray(mquality);
                GLES20.glVertexAttribPointer(mquality, 1, GLES20.GL_FLOAT, false, 0, mesh.coverageValues);
            }
            else if (mquality >= 0) {
                GLES20.glDisableVertexAttribArray(mquality);
                GLES20.glVertexAttrib1f(mquality, 0);
            }
            PhotoMesh.Baked photo = mesh.photo;
            boolean textured = alpha >= 1 && showPhotos && photo != null && photo.textured > 0 && photo != failedPhoto;
            GLES20.glActiveTexture(GLES20.GL_TEXTURE0);
            GLES20.glBindTexture(GLES20.GL_TEXTURE_2D, atlasId);
            GLES20.glUniform1i(msampler, 0);
            GLES20.glUniform1f(mtextured, textured ? 1: 0);
            if (textured) {
                if (uploadedPhoto != photo) {
                    ByteBuffer rgba = ByteBuffer.allocateDirect(photo.pixels.length * 4);
                    for (int pixel: photo.pixels) {
                        rgba.put((byte)(pixel >> 16));
                        rgba.put((byte)(pixel >> 8));
                        rgba.put((byte) pixel);
                        rgba.put((byte) 255);
                    }
                    rgba.flip();
                    GLES20.glTexImage2D(GLES20.GL_TEXTURE_2D, 0, GLES20.GL_RGBA, PhotoMesh.AW, PhotoMesh.AH, 0, GLES20.GL_RGBA,
                        GLES20.GL_UNSIGNED_BYTE, rgba);
                    int uploadError = GLES20.glGetError();
                    if (uploadError != GLES20.GL_NO_ERROR) {
                        failedPhoto = photo;
                        photoState = "Ошибка загрузки текстуры GL: " + uploadError;
                        Log.e(TAG, photoState);
                        GLES20.glUniform1f(mtextured, 0);
                        GLES20.glDisableVertexAttribArray(mt);
                        GLES20.glVertexAttrib2f(mt, - 1, - 1);
                    }
                    else {
                        photoUv = buffer(photo.uv);
                        uploadedPhoto = photo;
                    }
                }
                if (uploadedPhoto == photo) {
                    photoUv.position(0);
                    GLES20.glEnableVertexAttribArray(mt);
                    GLES20.glVertexAttribPointer(mt, 2, GLES20.GL_FLOAT, false, 0, photoUv);
                }
            }
            else {
                GLES20.glDisableVertexAttribArray(mt);
                GLES20.glVertexAttrib2f(mt, - 1, - 1);
            }
            GLES20.glEnableVertexAttribArray(mp);
            GLES20.glEnableVertexAttribArray(ms);
            mesh.vertices.position(0);
            GLES20.glVertexAttribPointer(mp, 3, GLES20.GL_FLOAT, false, 16, mesh.vertices);
            mesh.vertices.position(3);
            GLES20.glVertexAttribPointer(ms, 1, GLES20.GL_FLOAT, false, 16, mesh.vertices);
            // сначала заполняем буфер глубины, затем окрашиваем ближайшую поверхность один раз.
            if (alpha < 1) {
                GLES20.glColorMask(false, false, false, false);
                GLES20.glDrawArrays(GLES20.GL_TRIANGLES, 0, mesh.count);
                GLES20.glColorMask(true, true, true, true);
                GLES20.glDepthMask(false);
                GLES20.glDepthFunc(GLES20.GL_EQUAL);
                GLES20.glEnable(GLES20.GL_BLEND);
                GLES20.glBlendFunc(GLES20.GL_SRC_ALPHA, GLES20.GL_ONE_MINUS_SRC_ALPHA);
            }
            GLES20.glDrawArrays(GLES20.GL_TRIANGLES, 0, mesh.count);
            GLES20.glDisable(GLES20.GL_BLEND);
            GLES20.glDepthMask(true);
            GLES20.glDisableVertexAttribArray(mp);
            GLES20.glDisableVertexAttribArray(ms);
            GLES20.glDisableVertexAttribArray(mt);
            if (mquality >= 0) GLES20.glDisableVertexAttribArray(mquality);
            GLES20.glDisable(GLES20.GL_DEPTH_TEST);
        }
    }
    private static FloatBuffer buffer(float...v) {
        FloatBuffer f = ByteBuffer.allocateDirect(v.length * 4).order(ByteOrder.nativeOrder()).asFloatBuffer();
        f.put(v).position(0);
        return f;
    }
    private static int shader(int type, String src) {
        int s = GLES20.glCreateShader(type);
        GLES20.glShaderSource(s, src);
        GLES20.glCompileShader(s);
        int[] ok = new int[1];
        GLES20.glGetShaderiv(s, GLES20.GL_COMPILE_STATUS, ok, 0);
        if (ok[0] == 0) Log.e(TAG, "Shader: " + GLES20.glGetShaderInfoLog(s));
        return s;
    }
    @Override protected void onPause() {
        resumed = false;
        imu.stop();
        requested = false;
        generation++;
        // a replay keeps reading in the background; the scan ends when the file is done.
        if (!replaying) finishScan();
        ui.removeCallbacks(refresh);
        if (glResumed) {
            gl.onPause();
            glResumed = false;
        }
        CountDownLatch done = new CountDownLatch(1);
        worker.post(() -> {
            try {
                if (anchor != null) {
                    anchor.detach();
                    anchor = null;
                }
                anchorFrozen = null;
                anchorFallback = false;
                if (arResumed && ar != null) ar.pause();
            }
            catch (Exception e) {
                Log.w(TAG, "Pause", e);
            }
            finally {
                arRunning = false;
                arResumed = false;
                if (capture != null) {
                    capture.close();
                    capture = null;
                }
                if (device != null) {
                    device.close();
                    device = null;
                }
                if (extraSink != null) {
                    extraSink.close();
                    extraSink = null;
                }
                fullPhotos.close();
                activeBuilder = null;
                afSwitching = false;
                warmupStarted = false;
                autoRetries = 0;
                cameraStarted = 0;
                lastResultTs = 0;
                rawTimestamp = 0;
                poseTimestamp = 0;
                tracking = "Ожидание ARCore";
                latestDepth = null;
                previous = null;
                lastDof = 0;
                metadataHz = changeHz = 0;
                lastArFrame = 0;
                openQueued = false;
                cameraState = "Пауза";
                done.countDown();
            }
        }
        );
        try {
            done.await(1800, TimeUnit.MILLISECONDS);
        }
        catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
        super.onPause();
    }
    @Override protected void onDestroy() {
        closeRaw();
        ui.removeCallbacks(refresh);
        fusion.shutdownNow();
        meshWorker.shutdownNow();
        depthWorker.shutdownNow();
        sceneAdvisor.close();
        worker.post(() -> {
            if (ar != null) {
                try {
                    ar.close();
                }
                catch (Exception e) {
                    Log.w(TAG, "Close", e);
                }
                ar = null;
            }
            thread.quitSafely();
        }
        );
        super.onDestroy();
    }
    private interface WriteAction {
        void write(Writer w) throws IOException;
    }
    private void output(String name, String mime, WriteAction writer) throws IOException {
        ContentValues v = new ContentValues();
        v.put(MediaStore.Downloads.DISPLAY_NAME, name);
        v.put(MediaStore.Downloads.MIME_TYPE, mime);
        v.put(MediaStore.Downloads.RELATIVE_PATH, Environment.DIRECTORY_DOWNLOADS);
        v.put(MediaStore.Downloads.IS_PENDING, 1);
        Uri uri = getContentResolver().insert(MediaStore.Downloads.EXTERNAL_CONTENT_URI, v);
        if (uri == null) throw new IOException("MediaStore insert");
        try {
            try (OutputStream os = getContentResolver().openOutputStream(uri);
            Writer w = new BufferedWriter(new OutputStreamWriter(Objects.requireNonNull(os), StandardCharsets.UTF_8))) {
                writer.write(w);
            }
            ContentValues ready = new ContentValues();
            ready.put(MediaStore.Downloads.IS_PENDING, 0);
            getContentResolver().update(uri, ready, null, null);
        }
        catch (Exception e) {
            getContentResolver().delete(uri, null, null);
            throw new IOException(e);
        }
    }
    private void outputPng(String name, int[] pixels) throws IOException {
        ContentValues v = new ContentValues();
        v.put(MediaStore.Downloads.DISPLAY_NAME, name);
        v.put(MediaStore.Downloads.MIME_TYPE, "image/png");
        v.put(MediaStore.Downloads.RELATIVE_PATH, Environment.DIRECTORY_DOWNLOADS);
        v.put(MediaStore.Downloads.IS_PENDING, 1);
        Uri uri = getContentResolver().insert(MediaStore.Downloads.EXTERNAL_CONTENT_URI, v);
        if (uri == null) throw new IOException("MediaStore PNG");
        android.graphics.Bitmap bmp = null;
        try {
            bmp = android.graphics.Bitmap.createBitmap(pixels, PhotoMesh.AW, PhotoMesh.AH,
                android.graphics.Bitmap.Config.ARGB_8888);
            try (OutputStream os = getContentResolver().openOutputStream(uri)) {
                if (os == null || !bmp.compress(android.graphics.Bitmap.CompressFormat.PNG, 100,
                    os)) throw new IOException("PNG encoding");
            }
            ContentValues ready = new ContentValues();
            ready.put(MediaStore.Downloads.IS_PENDING, 0);
            getContentResolver().update(uri, ready, null, null);
        }
        catch (Exception e) {
            getContentResolver().delete(uri, null, null);
            throw new IOException(e);
        }
        finally {
            if (bmp != null) bmp.recycle();
        }
    }
    // экспортируем подтверждённую финальную сетку, а не оптимистичный предпросмотр.
    private void save() {
        if (scanning || !scanComplete) return;
        if (processingFailed||processingPercent<100||photoBusy.get() || meshBusy.get()) {
            Toast.makeText(this, "Модель обрабатывается", Toast.LENGTH_SHORT).show();
            return;
        }
        ScanMap.Snapshot snap = map.snapshot();
        MeshData m = meshData;
        if (m == null || m.scan != scanId || !m.finalQuality || attemptedScan != scanId || attemptedFrames != snap.frames
            || m.count == 0 || photoAttempt != m) {
            Toast.makeText(this, "Модель ещё не готова", Toast.LENGTH_SHORT).show();
            return;
        }
        long id = System.currentTimeMillis();
        new Thread(() -> {
            try {
                String name = "S25_LiDAR_" + id;
                output(name + ".ply", "application/octet-stream", w -> SurfaceMesh.ply(w, m.data));
                PhotoMesh.Baked photo = m.photo;
                boolean color = photo != null && photo.textured > 0;
                if (color) {
                    outputPng(name + ".png", photo.pixels);
                    output(name + ".mtl", "application/octet-stream", w -> PhotoMesh.mtl(w, name + ".png"));
                    output(name + ".obj", "application/octet-stream", w -> PhotoMesh.obj(w, m.data, photo, name + ".mtl"));
                }
                else output(name + ".obj", "application/octet-stream", w -> MeshExport.obj(w, m.data));
                ui.post(() -> Toast.makeText(this, color ? "PLY и текстурированный OBJ сохранены в Загрузки":
                    "PLY и OBJ сохранены в Загрузки", Toast.LENGTH_LONG).show());
            }
            catch (Exception e) {
                ui.post(() -> Toast.makeText(this, "Экспорт: " + e.getMessage(), Toast.LENGTH_LONG).show());
            }
        }, "export").start();
    }
}
