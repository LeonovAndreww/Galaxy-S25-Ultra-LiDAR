package com.vavin.vl53live;

/** Standalone geometry regression checks; run with javac/java, no Android runtime. */
public final class SurfaceRegression {
    private static void require(boolean value,String message) {
        if(!value) throw new AssertionError(message);
    }
    private static DepthFrame frame(long time,int jitter,boolean raised) {
        int[] data=new int[468];
        for(int y=0;y<8;y++) for(int x=0;x<8;x++) {
            int i=DepthFrame.index(x,y),u=i%8,v=i/8;
            int z=raised && u>=3 && u<=4 && v>=3 && v<=4?365:400;
            data[(y*13+x)*4+1]=z+jitter;
        }
        return DepthFrame.decode(new int[]{13,9},data,time);
    }
    private static void foreground() {
        DepthQuality.Result q=DepthQuality.inspect(frame(1,0,true),200,850,45);
        int raised=0;
        for(int y=3;y<=4;y++) for(int x=3;x<=4;x++) {
            float[] p=q.points[y*8+x];
            if(p!=null && p[2]>-.380f) raised++;
        }
        require(raised>=3,"foreground samples must survive the table fit");
        ScanMap map=new ScanMap();
        float[] camera={0,0,0},rotation={0,0,0,1};
        for(int i=0;i<8;i++) map.add(frame((i+1)*200_000_000L,i%2,false),camera,rotation,200,850,45,false,false);
        require(map.size()>20,"reference plane must confirm");
        for(int i=0;i<8;i++) map.add(frame((i+9)*200_000_000L,i%2,true),camera,rotation,200,850,45,false,false);
        ScanMap.Snapshot s=map.snapshot();
        int front=0;
        for(int i=2;i<s.xyz.length;i+=3) if(s.xyz[i]>-.380f) front++;
        require(front>=3,"confirmed table must not reject a real protrusion");
    }
    private static void coverage() {
        CoverageMap map=new CoverageMap();
        float[] n={0,0,1},camera={0,0,.4f},p={0,0,0};
        map.record(new float[]{.040f,0,0},n,camera,1,0,0);
        for(int i=0;i<12;i++) map.record(p,n,new float[]{i*.05f,0,.4f},1_000_000_000L*(i+1),.05f*i,0);
        require(map.confidence(new float[]{.026f,0,0},n)>=.95f,"covered surface must not become red beside a new patch");
        require(map.confidence(new float[]{0,0,.030f},n)<.95f,"coverage must not cross a depth step");
        float[] mesh={0,0,0,1, .010f,0,0,1, 0,.010f,0,1,
                      0,0,0,1, 0,.010f,0,1, 0,.010f,.010f,1};
        float[] confidence=CoverageProjector.project(mesh,new float[]{0,0,0,.010f,0,0,0,.010f,0},
            new float[]{0,0,1,0,0,1,0,0,1},new float[]{1,1,1});
        require(confidence[0]==confidence[3] && confidence[2]==confidence[4],"shared vertices must have identical coverage");
    }
    private static ScanMap.Snapshot snapshot(float[] points,float[] normals) {
        int n=points.length/3;
        return new ScanMap.Snapshot(points,normals,new float[0],new float[n],1,0,null,0,0,0,0,0,new float[3],n);
    }
    private static void incremental() {
        float[] points=new float[9*9*3],normals=new float[points.length];
        int k=0;
        for(int y=-4;y<=4;y++) for(int x=-4;x<=4;x++) {
            points[k]=x*.01f;points[k+1]=y*.01f;points[k+2]=.006f;normals[k+2]=1;k+=3;
        }
        float[] original=points.clone();
        for(int i=2;i<original.length;i+=3) original[i]=0;
        ScanMap.Snapshot current=snapshot(points,normals);
        require(!SurfaceRefinement.hasExpansion(original,normals,current),"small depth shift is refinement, not expansion");
        float[] mesh={-.02f,-.02f,0,1,.02f,-.02f,0,1,.02f,.02f,0,1,
                      -.02f,-.02f,0,1,.02f,.02f,0,1,-.02f,.02f,0,1};
        float[] result=SurfaceRefinement.refine(mesh,mesh,current);
        require(result.length==mesh.length,"topology must be unchanged");
        require(result[2]>0 && result[2]<=.00201f,"bounded correction toward measurements");
        require(Math.abs(result[2]-result[14])<1e-6f,"shared vertex remains welded");
        float[] newPoints=java.util.Arrays.copyOf(points,points.length+18);
        float[] newNormals=java.util.Arrays.copyOf(normals,normals.length+18);
        for(int i=0;i<6;i++) {
            int j=points.length+i*3;
            newPoints[j]=.15f+(i%3)*.015f;newPoints[j+1]=(i/3)*.015f;
            newPoints[j+2]=.006f;newNormals[j+2]=1;
        }
        require(SurfaceRefinement.hasExpansion(original,normals,snapshot(newPoints,newNormals)),"new region requires triangulation");
        float[] shifted=mesh.clone();
        for(int i=2;i<shifted.length;i+=4) shifted[i]=.010f;
        SurfaceRefinement.Transfer transfer=SurfaceRefinement.preserveExpansion(shifted,mesh,new float[]{1,1,1,1,1,1});
        require(transfer.mesh[2]<.002f && transfer.coverage[0]>=.95f,"expansion must preserve established geometry and coverage");
        CoverageMap coverage=new CoverageMap();
        float[] p={0,0,0},n={0,0,1};
        for(int i=0;i<12;i++) coverage.record(p,n,new float[]{i*.05f,0,.4f},1L+i*500_000_000L,i*.05f,.008f);
        require(coverage.confidence(p,n)>=.95f,"five independent stable passes suffice");
        coverage.record(p,n,new float[]{.8f,0,.4f},7_000_000_001L,.8f,.021f);
        require(coverage.confidence(p,n)>=.95f,"green must not regress");
    }
    private static void planarRescan() {
        float[] mesh=new float[4*4*24];
        int at=0;
        for(int y=0;y<4;y++) for(int x=0;x<4;x++) {
            int[][] triangle={{0,0},{1,0},{1,1},{0,0},{1,1},{0,1}};
            for(int[] d:triangle) {
                mesh[at++]=(x+d[0]-2)*.02f;mesh[at++]=(y+d[1]-2)*.02f;
                mesh[at++]=0;mesh[at++]=1;
            }
        }
        float[] points=new float[17*17*3],normals=new float[points.length];
        int k=0;
        for(int y=-8;y<=8;y++) for(int x=-8;x<=8;x++) {
            points[k]=x*.007f;points[k+1]=y*.007f;
            points[k+2]=x<0?-.006f:.006f;normals[k+2]=1;k+=3;
        }
        ScanMap.Snapshot s=snapshot(points,normals);
        float[] current=mesh;
        for(int i=0;i<12;i++) current=SurfaceRefinement.refine(current,mesh,s);
        float min=Float.POSITIVE_INFINITY,max=Float.NEGATIVE_INFINITY;
        for(int i=2;i<current.length;i+=4) {min=Math.min(min,current[i]);max=Math.max(max,current[i]);}
        require(max-min<.0001f,"repeated uneven measurements must not corrugate a planar patch");
    }
    private static void optics() {
        ZoneGeometry.setLegacy(false);
        for(int y=0;y<8;y++) for(int x=0;x<8;x++) {
            float[] p=ScanMap.ray(x,y,400,45),mirror=ScanMap.ray(7-x,y,400,45);
            require(Math.abs(p[2]+.4f)<1e-6f,"axial range must reconstruct a plane");
            require(Math.abs(p[0]+mirror[0])<.0002f && Math.abs(p[1]-mirror[1])<.0002f,"zone mirror symmetry");
        }
        float[] corner=ScanMap.ray(0,0,400,45);
        require(Math.abs(corner[0]+.16995f)<.001f && corner[1]>0,"ST corner direction");
        ZoneGeometry.setLegacy(true);
        require(ScanMap.ray(0,0,400,45)[2]>-.38f,"legacy radial profile");
        ZoneGeometry.setLegacy(false);
    }
    private static void texture() {
        int[] red=new int[PhotoMesh.W*PhotoMesh.H],blue=red.clone();
        java.util.Arrays.fill(red,0xffff0000);java.util.Arrays.fill(blue,0xff0000ff);
        PhotoMesh.Frame a=new PhotoMesh.Frame(1,new float[3],new float[]{0,0,0,1},350,350,255.5f,191.5f,red);
        PhotoMesh.Frame b=new PhotoMesh.Frame(2,new float[3],new float[]{0,0,0,1},350,350,255.5f,191.5f,blue);
        float[] mesh={-.06f,-.06f,-.4f,1,.06f,-.06f,-.4f,1,0,.06f,-.4f,1};
        PhotoMesh.Baked baked=PhotoMesh.bake(mesh,java.util.Arrays.asList(a,b));
        require(baked.textured==1,"visible triangle must be textured");
        require(PhotoMesh.color(baked,0)==0xffff0000,"texture must use one view, not red/blue ghosting");
        float[] blocker={-1,-1,-.3f,1,1,-1,-.3f,1,0,1,-.3f,1};
        float[] z=PhotoMesh.depthBuffer(blocker,a);
        require(!PhotoMesh.visible(a,z,new float[]{0,0,-.4f},new float[3]),"offscreen triangle must still occlude");
    }
    private static void extrinsics() {
        SensorExtrinsics e=new SensorExtrinsics(SensorExtrinsics.S25);
        float[] p=e.point(new float[]{0,0,-.4f});
        require(Math.abs(p[0]+.016f)<1e-6f&&Math.abs(p[1]-.018f)<1e-6f&&Math.abs(p[2]+.4f)<1e-6f,
            "camera-relative offset must be inverted for ToF coordinates");
        float s=(float)Math.sqrt(.5);
        float[] origin=e.origin(new float[]{1,2,3},new float[]{0,0,s,s});
        require(Math.abs(origin[0]-.982f)<1e-5f&&Math.abs(origin[1]-1.984f)<1e-5f,
            "baseline must rotate with the camera pose");
        float[] direction=new SensorExtrinsics(new float[]{16,-18,0,0,0,90}).direction(new float[]{1,0,0});
        require(Math.abs(direction[0])<1e-5f&&Math.abs(direction[1]-1)<1e-5f,"rotation must not translate normals");
    }
    private static void persistentPlane() {
        PlaneMap map=new PlaneMap();
        float[][] points=new float[64][],normals=new float[64][];
        boolean[] tentative=new boolean[64];
        for(int i=0;i<64;i++) {
            points[i]=new float[]{(i%8-3.5f)*.03f,(i/8-3.5f)*.03f,-.4f};
            normals[i]=new float[]{0,0,1};
        }
        PlaneMap.Plane[] assigned=null;
        for(int frame=1;frame<=3;frame++) assigned=map.observe(points,normals,tentative,frame);
        PlaneMap.Plane plane=assigned[0];
        require(plane!=null&&map.epoch()==1,"three coherent observations must activate one plane");
        long[] keys=new long[64];
        for(int i=0;i<64;i++) {
            require(assigned[i]==plane,"all coplanar observations share one equation");
            keys[i]=plane.sampleKey(points[i]);
        }
        for(int frame=4;frame<=24;frame++) {
            for(int i=0;i<64;i++) points[i][2]=-.4f+(i%2==0?.006f:-.006f)+(frame%2)*.001f;
            assigned=map.observe(points,normals,tentative,frame);
            require(map.epoch()==1,"rescan must not create another plane");
            for(int i=0;i<64;i++) {
                require(assigned[i]==plane&&plane.sampleKey(points[i])==keys[i],"same measured footprint retains its cells");
                require(Math.abs(plane.residual(plane.project(points[i])))<1e-6f,"projection lies on shared plane");
            }
        }
        require(map.find(new float[]{0,0,-.365f},new float[]{0,0,1},.014f)==null,
            "a 35 mm protrusion must not be absorbed by the table");
        ScanMap scan=new ScanMap();
        float[] camera={0,0,0},q={0,0,0,1};
        for(int i=0;i<12;i++) scan.add(frame((i+1)*200_000_000L,i%2,false),camera,q,200,850,45,false,false);
        ScanMap.Snapshot first=scan.snapshot();
        require(first.planes.length==1&&first.confirmed>20,"plane map is integrated with physical scan");
        for(int i=12;i<36;i++) scan.add(frame((i+1)*200_000_000L,i%2,false),camera,q,200,850,45,false,false);
        ScanMap.Snapshot after=scan.snapshot();
        require(after.planes.length==1&&after.confirmed<=first.confirmed+8,"repeat scans must not continuously add vertices");
        for(int i=0;i<after.confirmed;i++) {
            float[] v=java.util.Arrays.copyOfRange(after.xyz,i*3,i*3+3);
            require(Math.abs(after.planes[0].residual(v))<.002f,"rescan preserves a single flat physical surface");
        }
        scan.clear();require(scan.snapshot().planes.length==0,"new scan clears the plane map");
    }
    private static void meshUnify() {
        // Two coplanar pieces separated by a 12 mm measured seam.
        float[] mesh={
            -.06f,-.04f,-.4f,1, 0,-.04f,-.4f,1, 0,.04f,-.4f,1,
            -.06f,-.04f,-.4f,1,0,.04f,-.4f,1,-.06f,.04f,-.4f,1,
            .012f,-.04f,-.4f,1,.072f,-.04f,-.4f,1,.072f,.04f,-.4f,1,
            .012f,-.04f,-.4f,1,.072f,.04f,-.4f,1,.012f,.04f,-.4f,1
        };
        float[] united=MeshUnify.repair(mesh);
        MeshPolish.Topology t=new MeshPolish.Topology(united);
        require(united.length>mesh.length,"parallel boundaries must be stitched");
        java.util.HashSet<Integer> seen=new java.util.HashSet<>();
        java.util.ArrayDeque<Integer> queue=new java.util.ArrayDeque<>();
        queue.add(0);seen.add(0);
        while(!queue.isEmpty())for(int j:t.vertices.get(queue.remove()).adjacent)if(seen.add(j))queue.add(j);
        require(seen.size()==t.vertices.size(),"stitched patches share real vertices");
        try {
            java.io.StringWriter writer=new java.io.StringWriter();MeshExport.obj(writer,united);
            int vertices=0;
            for(String line:writer.toString().split("\n"))if(line.startsWith("v "))vertices++;
            require(vertices==t.vertices.size(),"OBJ must share geometry indices");
        } catch(java.io.IOException e){throw new AssertionError(e);}
    }
    private static void coverageQuality(){
        CoverageMap bad=new CoverageMap(),good=new CoverageMap(),stationary=new CoverageMap();
        float[] p={0,0,0},n={0,0,1};
        for(int i=0;i<16;i++){
            long time=1+i*500_000_000L;
            float[] camera={i*.05f,0,.4f};
            bad.record(p,n,camera,time,.05f*i,.018f);
            good.record(p,n,camera,time,.05f*i,.005f);
            stationary.record(p,n,new float[]{0,0,.4f},time,0,.005f);
        }
        require(bad.confidence(p,n)<.95f,"noisy repeated measurements do not certify geometry");
        require(stationary.confidence(p,n)<.95f,"stationary repeated frames do not certify geometry");
        require(good.confidence(p,n)>=.95f,"stable independent observations certify geometry");
    }
    private static void protectedMesh(){
        float[] old={0,0,0,1,.04f,0,0,1,0,.04f,0,1};
        float[] replacement=old.clone();
        for(int i=2;i<replacement.length;i+=4)replacement[i]=.018f;
        StableMesh.Result result=StableMesh.preserve(replacement,old,new float[]{1,1,1});
        require(java.util.Arrays.equals(result.mesh,old),"green geometry must survive a conflicting replacement");
        float[] overlap=java.util.Arrays.copyOf(old,24);
        System.arraycopy(old,0,overlap,12,12);
        for(int i=14;i<24;i+=4)overlap[i]=.001f;
        require(StableMesh.removeOverlap(overlap).length==12,"coincident faces must not z-fight");
        float[] distant=old.clone();for(int i=2;i<distant.length;i+=4)distant[i]=.035f;
        require(StableMesh.preserve(distant,old,new float[]{1,1,1}).mesh.length==24,"separate physical relief is not discarded");
    }
    private static void internalHole(){
        // A 3x3 grid with the middle square missing: fill the inner contour,
        // never the outer boundary of the sheet.
        float[] mesh=new float[8*24];int at=0;
        for(int y=0;y<3;y++)for(int x=0;x<3;x++){
            if(x==1&&y==1)continue;
            int[][] triangle={{0,0},{1,0},{1,1},{0,0},{1,1},{0,1}};
            for(int[] d:triangle){mesh[at++]=(x+d[0])*.04f;mesh[at++]=(y+d[1])*.04f;mesh[at++]=0;mesh[at++]=1;}
        }
        float[] filled=HoleFill.fillInterior(mesh);
        require(filled.length==mesh.length+24,"only the internal square must be filled");
        float[] single={0,0,0,1,.04f,0,0,1,0,.04f,0,1};
        require(HoleFill.fillInterior(single).length==single.length,"exterior boundary remains open");
    }
    private static void textureCompletion(){
        int[] rgb=new int[PhotoMesh.W*PhotoMesh.H];java.util.Arrays.fill(rgb,0xff445566);
        PhotoMesh.Frame f=new PhotoMesh.Frame(1,new float[3],new float[]{0,0,0,1},350,350,255.5f,191.5f,rgb);
        float[] mesh={-.06f,-.06f,-.4f,1,.06f,-.06f,-.4f,1,0,.06f,-.4f,1,
                      .06f,-.06f,-.4f,1,.8f,-.06f,-.4f,1,0,.06f,-.4f,1,
                      .8f,-.06f,-.4f,1,.9f,.06f,-.4f,1,.8f,.06f,-.4f,1};
        PhotoMesh.Baked baked=PhotoMesh.bake(mesh,java.util.Collections.singletonList(f));
        require(baked.textured==3&&baked.uv[12]>=0,"every triangle must have texture coordinates");
        require(PhotoMesh.color(baked,8)==0xff445566,"unobserved tile receives surface color, not grey stripes");
    }
    private static void detailAndSpikes(){
        float[] mesh={0,0,0,1,.08f,0,0,1,0,.08f,0,1,.08f,0,0,1,.08f,.08f,0,1,0,.08f,0,1};
        ScanMap.Snapshot s=snapshot(new float[0],new float[0]);
        float[] red=new float[6],green={1,1,1,1,1,1};
        MeshDetail.Result rough=MeshDetail.apply(mesh,red,s),fine=MeshDetail.apply(mesh,green,s);
        require(fine.mesh.length>rough.mesh.length,"green mesh must be denser");
        require(Math.abs(SurfaceMesh.area(fine.mesh)-SurfaceMesh.area(mesh))<1e-6,"subdivision preserves area");
        for(float g:fine.coverage)require(g==1,"shared coverage remains stable");
        MeshDetail.Result mixed=MeshDetail.apply(mesh,new float[]{1,1,1,1,0,1},s);
        MeshPolish.Topology topology=new MeshPolish.Topology(mixed.mesh);
        java.util.HashMap<Long,Integer> edges=new java.util.HashMap<>();
        for(int i=0;i<topology.index.length;i+=3)for(int j=0;j<3;j++){
            int a=topology.index[i+j],b=topology.index[i+(j+1)%3];
            long k=((long)Math.min(a,b)<<32)|(Math.max(a,b)&0xffffffffL);
            edges.merge(k,1,Integer::sum);
        }
        for(java.util.Map.Entry<Long,Integer> e:edges.entrySet()){
            require(e.getValue()<=2,"subdivision must remain manifold");
            if(e.getValue()!=1)continue;
            float[] a=topology.vertices.get((int)(e.getKey()>>>32)).p,b=topology.vertices.get((int)(long)e.getKey()).p;
            boolean exterior=(Math.abs(a[0])<1e-6&&Math.abs(b[0])<1e-6)||(Math.abs(a[1])<1e-6&&Math.abs(b[1])<1e-6)
                ||(Math.abs(a[0]-.08f)<1e-6&&Math.abs(b[0]-.08f)<1e-6)||(Math.abs(a[1]-.08f)<1e-6&&Math.abs(b[1]-.08f)<1e-6);
            require(exterior,"no T junction or crack on shared diagonal");
        }
        float[] fan={0,0,.05f,1,-.025f,-.025f,0,1,.025f,-.025f,0,1,
            0,0,.05f,1,.025f,-.025f,0,1,.025f,.025f,0,1,
            0,0,.05f,1,.025f,.025f,0,1,-.025f,.025f,0,1,
            0,0,.05f,1,-.025f,.025f,0,1,-.025f,-.025f,0,1};
        MeshPolish.Topology t=new MeshPolish.Topology(fan);SpikeFilter.apply(t,3);
        require(Math.abs(t.vertices.get(t.index[0]).p[2])<.004f,"isolated pyramid must flatten");
    }
    private static void waveRegression(){
        int size=12,at=0;
        float[] mesh=new float[(size-1)*(size-1)*24];
        for(int y=0;y<size-1;y++)for(int x=0;x<size-1;x++){
            int[][] tri={{0,0},{1,0},{1,1},{0,0},{1,1},{0,1}};
            for(int[] d:tri){
                int a=x+d[0],b=y+d[1];
                mesh[at++]=a*.012f;mesh[at++]=b*.012f;
                mesh[at++]=(float)(.009*Math.sin(a*1.1)*Math.cos(b*.8));mesh[at++]=1;
            }
        }
        MeshPolish.Topology t=new MeshPolish.Topology(mesh);
        double before=0,after=0;int samples=0;
        for(MeshPolish.Vertex v:t.vertices)if(v.p[0]>.025f&&v.p[0]<.105f&&v.p[1]>.025f&&v.p[1]<.105f){before+=v.p[2]*v.p[2];samples++;}
        WaveFilter.apply(t,5);
        for(MeshPolish.Vertex v:t.vertices)if(v.original[0]>.025f&&v.original[0]<.105f&&v.original[1]>.025f&&v.original[1]<.105f)after+=v.p[2]*v.p[2];
        require(samples>0&&after<before*.65,"multi-vertex corrugation must decrease");
    }
    private static void branchedHoles(){
        float[] mesh=new float[14*24];int at=0;
        // Two missing cells touch at a single vertex (boundary degree four).
        for(int y=0;y<4;y++)for(int x=0;x<4;x++){
            if((x==1&&y==1)||(x==2&&y==2))continue;
            int[][] tri={{0,0},{1,0},{1,1},{0,0},{1,1},{0,1}};
            for(int[] d:tri){mesh[at++]=(x+d[0])*.025f;mesh[at++]=(y+d[1])*.025f;mesh[at++]=0;mesh[at++]=1;}
        }
        float[] filled=HoleFill.fillInterior(mesh);
        require(filled.length==mesh.length+48,"touching holes must be repaired independently");
        require(Math.abs(SurfaceMesh.area(filled)-.01)<1e-6,"hole repair must not extend beyond the outer square");
        require(HoleFill.fillInterior(filled).length==filled.length,"hole repair is idempotent");
    }
    private static void retopology(){
        float[] mesh=new float[8*24];int at=0;
        for(int y=0;y<3;y++)for(int x=0;x<3;x++){
            if(x==1&&y==1)continue;
            int[][] tri={{0,0},{1,0},{1,1},{0,0},{1,1},{0,1}};
            for(int[] d:tri){mesh[at++]=(x+d[0])*.012f;mesh[at++]=(y+d[1])*.012f;mesh[at++]=0;mesh[at++]=1;}
        }
        float[] out=FinalRetopology.build(mesh,value->{});
        require(out.length>0,"retopology must generate a new mesh");
        java.util.HashMap<String,Integer> edges=new java.util.HashMap<>();
        for(int i=0;i<out.length;i+=12)for(int j=0;j<3;j++){
            String a=SeamJoin.id(SeamJoin.v(out,i+j*4)),b=SeamJoin.id(SeamJoin.v(out,i+(j+1)%3*4));
            String key=a.compareTo(b)<0?a+"/"+b:b+"/"+a;edges.merge(key,1,Integer::sum);
        }
        for(int n:edges.values())require(n==2,"volume reconstruction must produce a closed mesh");
    }
    private static void edgeRefinement(){
        PlaneMap map=new PlaneMap();float[][] p=new float[64][],n=new float[64][];boolean[] tentative=new boolean[64],good=new boolean[64];
        for(int i=0;i<64;i++){p[i]=new float[]{(i%8)*.015f,(i/8)*.015f,-.4f};n[i]=new float[]{0,0,1};}
        PlaneMap.Plane plane=null;
        for(int i=1;i<=3;i++)plane=map.observe(p,n,tentative,i)[0];
        require(plane!=null,"plane ready for silhouette");
        for(int i=0;i<64;i++){ScanMap.Point a=new ScanMap.Point(p[i],n[i],3,1);a.confirmed=true;plane.cells.put(plane.sampleKey(p[i]),a);}
        float[] a={.075f,0,-.4f},b={.075f,.105f,-.4f},c={.090f,0,-.4f},d={.090f,.105f,-.4f},e={.13f,0,-.4f},f={.13f,.105f,-.4f};
        for(int i=0;i<4;i++){
            float[] camera={i*.022f,0,0};long ns=1L+i*400_000_000L;
            plane.edges.vote(plane,a,b,c,d,e,f,camera,ns);
            plane.edges.finish(plane,p,good,camera,ns);
            if(i<3)require(plane.edges.snapshot().length==0,"one noisy observation must not clip");
        }
        require(plane.edges.snapshot().length==1,"repeated outer edge clips");
        float[] mesh={.075f,0,-.4f,1,.105f,0,-.4f,1,.075f,.03f,-.4f,1};
        EdgeRefinement.Result result=EdgeRefinement.clip(mesh,new float[]{1,1,1},map.snapshot());
        require(result.mesh.length>0&&SurfaceMesh.area(result.mesh)<SurfaceMesh.area(mesh),"partial edge retained");
        require(plane.cells.size()==64,"edge correction never deletes plane samples");
        float[] interior={.015f,.015f,-.4f,1,.045f,.015f,-.4f,1,.015f,.045f,-.4f,1};
        require(java.util.Arrays.equals(EdgeRefinement.clip(interior,null,map.snapshot()).mesh,interior),"interior remains untouched");
    }
    private static void neuralFusion(){
        require(NeuralFusion.budget(.015,new float[]{0,0,0,.1f,.1f,0},96)<NeuralFusion.budget(.45,new float[]{0,0,0,.8f,.6f,0},96),"large scene gets more views");
        require(NeuralFusion.budget(5,new float[]{0,0,0,3,2,1},200)==96,"bounded frame archive");
        require(NeuralFusion.budget(2,new float[]{0,0,0,1,1,1},7)==7,"never use unavailable photos");
        int[] rgb=new int[PhotoMesh.W*PhotoMesh.H];
        java.util.ArrayList<NeuralFusion.Vote> votes=new java.util.ArrayList<>();
        java.util.ArrayList<PhotoMesh.Frame> images=new java.util.ArrayList<>();
        for(int i=0;i<5;i++){
            PhotoMesh.Frame fr=new PhotoMesh.Frame(i,new float[]{i*.03f,0,0},new float[]{0,0,0,1},350,350,255.5f,191.5f,rgb);
            images.add(fr);votes.add(new NeuralFusion.Vote(fr,i==4?.05f:.010f,.1f));
            float[] world=fr.unproject(123,234,.4f),proj=new float[3];
            require(fr.project(world[0],world[1],world[2],proj)&&Math.abs(proj[0]-123)<.001f&&Math.abs(proj[1]-234)<.001f,"unprojection round trip");
        }
        require(Math.abs(NeuralFusion.consensus(votes,.012f,.022f)-.010f)<.001f,"reject inconsistent prediction");
        votes.clear();for(int i=0;i<5;i++)votes.add(new NeuralFusion.Vote(images.get(0),.01f,.1f));
        require(Float.isNaN(NeuralFusion.consensus(votes,.012f,.022f)),"same pose is not independent");
        require(PhotoMesh.select(images,3).size()==3,"bounded texture keyframes");
        float[] d=new float[NeuralFusion.W*NeuralFusion.H],q=d.clone(),z=new float[256*192];
        java.util.Arrays.fill(d,.4f);java.util.Arrays.fill(q,.2f);java.util.Arrays.fill(z,.4f);
        NeuralFusion.View view=new NeuralFusion.View(images.get(0),d,q,z);float[] sample=new float[2];
        require(view.sample(100,100,sample)&&Math.abs(sample[0]-.4f)<1e-6,"metric map sampling");
        for(int i=0;i<d.length;i++)if(i%NeuralFusion.W>=64)d[i]=.6f;
        require(!view.sample(255.5f,100,sample),"do not interpolate across depth edges");
    }
    private static void surfaceAtlas(){
        SurfaceAtlas atlas=new SurfaceAtlas();
        float[][] p=new float[64][],n=new float[64][];float[] pitch=new float[64];
        for(int i=0;i<64;i++){
            p[i]=new float[]{(i%8)*.025f,(i/8)*.025f,-.4f};
            n[i]=new float[]{0,0,1};pitch[i]=.025f;
        }
        for(int k=0;k<6;k++)atlas.observe(p,n,pitch,new float[]{k*.04f,0,0},1L+k*500_000_000L);
        require(atlas.charts()==1,"flat observations share one equation");
        require(atlas.confirmed()>0&&atlas.green()>0,"independent observations confirm cells");
        int cells=atlas.cells();
        SurfaceAtlas.Mesh flat=SurfaceAtlas.mesh(atlas.snapshot(false),true);
        require(flat.data.length>0&&flat.data.length/4==flat.coverage.length,"direct chart tessellation");
        for(int i=2;i<flat.data.length;i+=4)require(Math.abs(flat.data[i]+.4f)<1e-5,"flat chart stays planar");
        atlas.observe(p,n,pitch,new float[]{.24f,0,0},3_000_000_001L);
        require(atlas.cells()==cells,"repeated scan does not append vertices");
        atlas.clear();
        for(int i=0;i<64;i++)if(i%8>=4)p[i][2]=-.65f;
        for(int k=0;k<3;k++)atlas.observe(p,n,pitch,new float[]{k*.04f,0,0},1L+k*500_000_000L);
        require(atlas.charts()==2,"distinct depth layers remain separate");
        SurfaceAtlas.Mesh layers=SurfaceAtlas.mesh(atlas.snapshot(false),true);
        atlas.clear();
        for(int i=0;i<64;i++)p[i][2]=-.4f;
        for(int k=0;k<15;k++)atlas.observe(p,n,pitch,new float[]{0,0,0},1L+k*500_000_000L);
        require(atlas.confirmed()>0&&atlas.green()==0,"stationary repetitions must not become green");
        for(int i=0;i<layers.data.length;i+=12)
            require(Math.abs(layers.data[i+2]-layers.data[i+6])<.001f&&Math.abs(layers.data[i+2]-layers.data[i+10])<.001f,"no triangles across depth step");
    }
    private static void poseRelocalization(){
        PoseGate g=new PoseGate();
        float[] q={0,0,0,1};long ts=0,step=33_000_000L;
        for(int i=0;i<10;i++)g.accept(ts+=step,new float[]{i*.001f,0,0},q);
        require(g.accept(ts+=step,new float[]{.011f,0,0},q),"steady motion is accepted");
        g.loss();
        // ARCore relocalized half a metre away: the gate must not wait for a return forever.
        float[] far={.5f,0,.3f};boolean accepted=false;int frames=0;
        for(;frames<90&&!accepted;frames++)accepted=g.accept(ts+=step,far,q);
        require(accepted,"relocalized stable pose must be accepted eventually");
        require(frames*step>=PoseGate.RELOCALIZE_NS,"relocalized pose needs a sustained stable streak");
        g.loss();
        boolean early=false;
        for(int i=0;i<6;i++)early|=g.accept(ts+=step,new float[]{-.5f,0,0},q);
        require(!early,"a brief stable streak after loss is not enough");
    }
    // signed distance to a 20x15x3 cm box standing on a table plane (z=0), metres.
    private static float sceneSdf(float x,float y,float z){
        float qx=Math.abs(x)-.10f,qy=Math.abs(y)-.075f,qz=Math.abs(z-.015f)-.015f;
        float ox=Math.max(qx,0),oy=Math.max(qy,0),oz=Math.max(qz,0);
        float box=(float)Math.sqrt(ox*ox+oy*oy+oz*oz)+Math.min(Math.max(qx,Math.max(qy,qz)),0);
        return Math.min(box,z);
    }
    private static float[] lookAt(float[] eye,float[] target){
        float[] f=ScanMap.sub(target,eye);ScanMap.normalize(f);
        float[] up={0,0,1};
        float[] x=ScanMap.cross(f,up);ScanMap.normalize(x);
        float[] y=ScanMap.cross(x,f);
        // columns: X right, Y up, Z back
        float m00=x[0],m01=y[0],m02=-f[0],m10=x[1],m11=y[1],m12=-f[1],m20=x[2],m21=y[2],m22=-f[2];
        float tr=m00+m11+m22;float qw,qx,qy,qz;
        if(tr>0){float s=(float)Math.sqrt(tr+1)*2;qw=.25f*s;qx=(m21-m12)/s;qy=(m02-m20)/s;qz=(m10-m01)/s;}
        else if(m00>m11&&m00>m22){float s=(float)Math.sqrt(1+m00-m11-m22)*2;qw=(m21-m12)/s;qx=.25f*s;qy=(m01+m10)/s;qz=(m02+m20)/s;}
        else if(m11>m22){float s=(float)Math.sqrt(1+m11-m00-m22)*2;qw=(m02-m20)/s;qx=(m01+m10)/s;qy=.25f*s;qz=(m12+m21)/s;}
        else{float s=(float)Math.sqrt(1+m22-m00-m11)*2;qw=(m10-m01)/s;qx=(m02+m20)/s;qy=(m12+m21)/s;qz=.25f*s;}
        return new float[]{qx,qy,qz,qw};
    }
    private static float[] bounds(float[] m){
        float[] b={1e9f,1e9f,1e9f,-1e9f,-1e9f,-1e9f};
        for(int i=0;i<m.length;i+=4)for(int k=0;k<3;k++){b[k]=Math.min(b[k],m[i+k]);b[k+3]=Math.max(b[k+3],m[i+k]);}
        return b;
    }
    private static void depthFusion(){
        int w=160,h=90;float fx=125,fy=125,cx=80,cy=45;
        DepthFusion fusion=new DepthFusion(.006f);
        java.util.Random rnd=new java.util.Random(3);
        for(int k=0;k<24;k++){
            double a=k*2*Math.PI/24;
            float[] eye={(float)(.42*Math.cos(a)),(float)(.42*Math.sin(a)),.30f};
            float[] q=lookAt(eye,new float[]{0,0,.02f});
            float[][] r=DepthFusion.rotation(q);
            short[] depth=new short[w*h];
            for(int v=0;v<h;v++)for(int u=0;u<w;u++){
                float xc=(u+.5f-cx)/fx,yc=-(v+.5f-cy)/fy,len=(float)Math.sqrt(xc*xc+yc*yc+1);
                float rx=xc/len,ry=yc/len,rz=-1/len;
                float dx=r[0][0]*rx+r[0][1]*ry+r[0][2]*rz,dy=r[1][0]*rx+r[1][1]*ry+r[1][2]*rz,dz=r[2][0]*rx+r[2][1]*ry+r[2][2]*rz;
                float t=0;boolean hit=false;
                for(int i=0;i<400&&t<1.5f;i++){float d=sceneSdf(eye[0]+dx*t,eye[1]+dy*t,eye[2]+dz*t);if(d<.0005f){hit=true;break;}t+=Math.max(d,.001f);}
                if(!hit)continue;
                float z=t/len+(float)rnd.nextGaussian()*.003f; // 3 mm noise
                depth[v*w+u]=(short)Math.round(z*1000);
            }
            fusion.integrate(depth,null,w,h,fx,fy,cx,cy,eye,q,0,1.2f);
        }
        DepthFusion.Mesh capped=fusion.extractWithin(2,20_000);
        require(capped.data.length/12<=20_000&&capped.data.length>0,"face budget respected: "+capped.data.length/12);
        // the budgeted mesh must span the scene in both axes (no spatial truncation stripes).
        float[] cb=bounds(capped.data);
        require(cb[0]<-.15f&&cb[3]>.15f&&cb[1]<-.15f&&cb[4]>.15f,"budgeted mesh covers the scene: "+java.util.Arrays.toString(cb));
        require(!capped.truncated&&fusion.extract(2,100).truncated,"truncation is reported");
        DepthFusion.Mesh coarse=fusion.extract(2,Integer.MAX_VALUE/16,2),fine=fusion.extract(2,Integer.MAX_VALUE/16,1);
        require(coarse.data.length*2<fine.data.length,"stride 2 is much lighter: "+coarse.data.length/12+" vs "+fine.data.length/12);
        float[] c2=bounds(coarse.data),f1=bounds(fine.data);
        for(int i=0;i<2;i++)require(c2[i+3]-c2[i]>.6f*(f1[i+3]-f1[i]),"stride 2 keeps most of the extent: "+java.util.Arrays.toString(c2)+" vs "+java.util.Arrays.toString(f1));
        DepthFusion.Mesh m=fusion.extract(2,200_000);
        require(m.data.length>12*500,"dense surface extracted: "+m.data.length/12);
        require(m.coverage.length==m.data.length/4,"coverage per vertex");
        float[] err=new float[m.data.length/4];int n=0,top=0,side=0;
        for(int i=0;i<m.data.length;i+=4){
            float x=m.data[i],y=m.data[i+1],z=m.data[i+2];
            if(Math.hypot(x,y)>.25f)continue; // table area actually observed
            err[n++]=Math.abs(sceneSdf(x,y,z));
            if(Math.abs(z-.03f)<.004f&&Math.abs(x)<.08f&&Math.abs(y)<.06f)top++;
            if(Math.abs(Math.abs(x)-.10f)<.004f&&z>.005f&&z<.025f)side++;
        }
        float[] e=java.util.Arrays.copyOf(err,n);java.util.Arrays.sort(e);
        float median=e[n/2],p90=e[(int)(n*.9)];
        System.out.println("depthFusion: vertices="+n+" median="+median*1000+"mm p90="+p90*1000+"mm top="+top+" side="+side+" blocks="+fusion.blocks()+" channels="+fusion.channels());
        require(median<.0025f,"median surface error below 2.5 mm, got "+median);
        require(p90<.006f,"90% of surface within 6 mm, got "+p90);
        require(top>100&&side>20,"box top and sides reconstructed");
        int up=0,down=0;
        for(int i=0;i<m.data.length;i+=12){
            float cxm=(m.data[i]+m.data[i+4]+m.data[i+8])/3,cym=(m.data[i+1]+m.data[i+5]+m.data[i+9])/3,czm=(m.data[i+2]+m.data[i+6]+m.data[i+10])/3;
            if(Math.abs(czm-.03f)>.003f||Math.abs(cxm)>.08f||Math.abs(cym)>.06f)continue;
            float ux=m.data[i+4]-m.data[i],uy=m.data[i+5]-m.data[i+1],vx=m.data[i+8]-m.data[i],vy=m.data[i+9]-m.data[i+1];
            if(ux*vy-uy*vx>0)up++;else down++;
        }
        require(up>20*Math.max(1,down),"top face normals point out of the solid: up="+up+" down="+down);
        // seamless cells: a closed component; a far noise island is removed by clean().
        float[] island={.5f,.5f,.5f,1, .51f,.5f,.5f,1, .5f,.51f,.5f,1};
        float[] withIsland=java.util.Arrays.copyOf(m.data,m.data.length+12);
        System.arraycopy(island,0,withIsland,m.data.length,12);
        float[] cov=java.util.Arrays.copyOf(m.coverage,m.coverage.length+3);
        DepthFusion.Mesh cleaned=DepthFusion.clean(new DepthFusion.Mesh(withIsland,cov),50,.02f);
        DepthFusion.Mesh base=DepthFusion.clean(m,50,.02f);
        require(cleaned.data.length==base.data.length,"noise island removed: "+cleaned.data.length/12+" vs "+base.data.length/12);
        require(base.data.length>m.data.length*9/10,"main surface is one connected component: "+base.data.length/12+" of "+m.data.length/12);
        // ToF calibration: consistent 5% underestimate in ARCore depth is corrected.
        DepthFusion.Calibration c=new DepthFusion.Calibration();
        for(int i=0;i<400;i++)c.add(.50f*(1+(float)rnd.nextGaussian()*.01f),.50f/1.05f);
        require(Math.abs(c.scale()-1.05f)<.01f,"ToF scale estimate, got "+c.scale());
        // inconsistent frames (stale ToF while moving) are rejected; correction is clamped to 7%.
        DepthFusion.Calibration g=new DepthFusion.Calibration();
        float[] tof=new float[20],ar=new float[20];
        for(int i=0;i<20;i++){tof[i]=.5f;ar[i]=.5f*(i%2==0?.7f:1.2f);}
        require(!g.addFrame(tof,ar,20),"scattered frame rejected");
        for(int i=0;i<20;i++)ar[i]=.5f/1.3f;
        for(int k=0;k<30;k++)require(g.addFrame(tof,ar,20),"consistent frame accepted");
        require(Math.abs(g.scale()-1.07f)<1e-4f,"scale clamped, got "+g.scale());
        // dense depth fills where raw is missing, but raw measurements dominate where present.
        DepthFusion both=new DepthFusion(.006f);
        short[] raw=new short[16*9],dense=new short[16*9];byte[] conf=new byte[16*9];
        java.util.Arrays.fill(dense,(short)500);
        for(int i=0;i<raw.length;i+=2){raw[i]=(short)480;conf[i]=(byte)200;}
        float[] eye={0,0,0},q0={0,0,0,1};
        int used=both.integrate(raw,conf,dense,.3f,16,9,14,14,8,4.5f,eye,q0,60,1.2f);
        require(used==raw.length,"raw and dense pixels used: "+used);
        DepthFusion sparse=new DepthFusion(.006f);
        short[] wall=new short[160*90],empty=new short[160*90];java.util.Arrays.fill(wall,(short)400);
        sparse.integrate(empty,null,wall,.3f,160,90,125,125,80,45,eye,q0,60,1.2f);
        require(sparse.extract(2.5f,10_000).data.length==0,"single weak frame is below the final threshold");
        require(sparse.extractWithin(2.5f,10_000).data.length>0,"sparse scan still yields a surface");
        int none=new DepthFusion(.006f).integrate(raw,conf,null,0,16,9,14,14,8,4.5f,eye,q0,60,1.2f);
        require(none==raw.length/2,"without dense only raw pixels: "+none);
    }
    // renders depth of an SDF scene for a camera at eye looking at target (ARCore camera axes).
    interface Scene{float sdf(float x,float y,float z);}
    private static short[] render(Scene sc,float[] eye,float[] q,int w,int h,float fx,float cx,float cy,java.util.Random rnd,float noise){
        float[][] r=DepthFusion.rotation(q);short[] depth=new short[w*h];
        for(int v=0;v<h;v++)for(int u=0;u<w;u++){
            float xc=(u+.5f-cx)/fx,yc=-(v+.5f-cy)/fx,len=(float)Math.sqrt(xc*xc+yc*yc+1);
            float rx=xc/len,ry=yc/len,rz=-1/len;
            float dx=r[0][0]*rx+r[0][1]*ry+r[0][2]*rz,dy=r[1][0]*rx+r[1][1]*ry+r[1][2]*rz,dz=r[2][0]*rx+r[2][1]*ry+r[2][2]*rz;
            float t=0;boolean hit=false;
            for(int i=0;i<600&&t<1.5f;i++){float d=sc.sdf(eye[0]+dx*t,eye[1]+dy*t,eye[2]+dz*t);if(d<.0003f){hit=true;break;}t+=Math.max(d,.0008f);}
            if(hit)depth[v*w+u]=(short)Math.round((t/len+(float)rnd.nextGaussian()*noise)*1000);
        }
        return depth;
    }
    private static void thinPlate(){
        // 5 mm plate, 20x20 cm, seen from above and from below: both faces must survive.
        Scene plate=(x,y,z)->{float qx=Math.abs(x)-.10f,qy=Math.abs(y)-.10f,qz=Math.abs(z)-.0025f;
            float ox=Math.max(qx,0),oy=Math.max(qy,0),oz=Math.max(qz,0);
            return (float)Math.sqrt(ox*ox+oy*oy+oz*oz)+Math.min(Math.max(qx,Math.max(qy,qz)),0);};
        DepthFusion fusion=new DepthFusion(.006f);java.util.Random rnd=new java.util.Random(5);
        for(int k=0;k<24;k++){
            double a=k*2*Math.PI/12;boolean below=k>=12;
            float[] eye={(float)(.30*Math.cos(a)),(float)(.30*Math.sin(a)),below?-.28f:.28f};
            float[] q=lookAt(eye,new float[]{0,0,0});
            fusion.integrate(render(plate,eye,q,160,90,125,80,45,rnd,.002f),null,160,90,125,125,80,45,eye,q,0,1.2f);
        }
        DepthFusion.Mesh m=fusion.extract(2,Integer.MAX_VALUE/16);
        int top=0,bottom=0,wrongTop=0,wrongBottom=0;
        for(int i=0;i<m.data.length;i+=12){
            float cxm=(m.data[i]+m.data[i+4]+m.data[i+8])/3,cym=(m.data[i+1]+m.data[i+5]+m.data[i+9])/3,czm=(m.data[i+2]+m.data[i+6]+m.data[i+10])/3;
            if(Math.abs(cxm)>.08f||Math.abs(cym)>.08f)continue;
            float ux=m.data[i+4]-m.data[i],uy=m.data[i+5]-m.data[i+1],vx=m.data[i+8]-m.data[i],vy=m.data[i+9]-m.data[i+1];
            boolean up=ux*vy-uy*vx>0;
            if(Math.abs(czm-.0025f)<.002f){if(up)top++;else wrongTop++;}
            if(Math.abs(czm+.0025f)<.002f){if(!up)bottom++;else wrongBottom++;}
        }
        System.out.println("thinPlate: top="+top+" bottom="+bottom+" wrongTop="+wrongTop+" wrongBottom="+wrongBottom);
        require(top>200&&bottom>200,"both faces of a 5 mm plate are reconstructed: top="+top+" bottom="+bottom);
        require(wrongTop<top/10&&wrongBottom<bottom/10,"faces point outwards");
    }
    private static void rawScanRoundTrip() throws Exception {
        java.io.File file=java.io.File.createTempFile("scan",RawScan.EXT);file.deleteOnExit();
        RawScan.PhotoCodec codec=new RawScan.PhotoCodec(){
            public byte[] encode(int[] rgb,int w,int h){java.nio.ByteBuffer b=java.nio.ByteBuffer.allocate(rgb.length*4);b.asIntBuffer().put(rgb);return b.array();}
            public int[] decode(byte[] d,int w,int h){int[] v=new int[w*h];java.nio.ByteBuffer.wrap(d).asIntBuffer().get(v);return v;}
        };
        RawScan.Writer w=new RawScan.Writer(file,RawScan.FLAG_DEPTH,44.5f,codec);
        int[] info={13,9};int[] data=new int[468];
        for(int y=0;y<8;y++)for(int x=0;x<8;x++)data[(y*13+x)*4+1]=(x==3&&y==4)?0:(400+x*10+y)|((x&1)<<13);
        DepthFrame f=DepthFrame.decode(info,data,123456789L);
        w.tof(f,new float[]{.1f,.2f,.3f},new float[]{0,0,0,1},120,1400,44.5f,true);
        w.calibration(new float[]{1,2,3},new float[]{1.1f,2.1f,3.1f},3);
        short[] depth=new short[16*9];byte[] conf=new byte[16*9];
        for(int i=0;i<depth.length;i++){depth[i]=(short)(300+i);conf[i]=(byte)(i*7);}
        depth[5]=(short)40000;
        w.depth(5L,depth,conf,null,16,9,10,11,8,4.5f,new float[]{1,2,3},new float[]{0,.6f,0,.8f});
        int[] rgb=new int[PhotoMesh.W*PhotoMesh.H];for(int i=0;i<rgb.length;i++)rgb[i]=0xff000000|i;
        w.photo(new PhotoMesh.Frame(77L,new float[]{0,0,0},new float[]{0,0,0,1},400,400,256,192,rgb));
        byte[] jpeg=new byte[100];for(int i=0;i<jpeg.length;i++)jpeg[i]=(byte)(i*3);
        w.fullPhoto(88L,new float[]{.5f,0,0},new float[]{0,0,0,1},3000,3001,2040,1530,4080,3060,jpeg);
        require(w.finish(),"raw scan written");
        int[] seen=new int[5];
        RawScan.Header h=RawScan.read(file,new RawScan.Sink(){
            public void tof(DepthFrame g,float[] t,float[] q,int near,int limit,float angle,boolean fast){
                seen[0]++;
                require(g.timeNs==f.timeNs&&java.util.Arrays.equals(g.mm,f.mm)&&java.util.Arrays.equals(g.flags,f.flags),"ToF zones survive");
                require(g.count==f.count&&g.min==f.min&&g.max==f.max&&g.sameValues(f),"ToF stats rebuilt");
                require(t[2]==.3f&&q[3]==1&&near==120&&limit==1400&&angle==44.5f&&fast,"ToF pose and limits survive");
            }
            public void calibration(float[] a,float[] b,int n){seen[1]++;require(n==3&&a[2]==3&&b[0]==1.1f,"calibration pairs survive");}
            public void depth(short[] d,byte[] c,short[] dense,int ww,int hh,float fx,float fy,float cx,float cy,float[] t,float[] q){
                seen[2]++;
                require(java.util.Arrays.equals(d,depth)&&java.util.Arrays.equals(c,conf)&&dense==null,"depth and confidence survive");
                require(ww==16&&hh==9&&fy==11&&cy==4.5f&&q[1]==.6f,"intrinsics and pose survive");
            }
            public void photo(PhotoMesh.Frame p){seen[3]++;require(p.ts==77&&p.cx==256&&java.util.Arrays.equals(p.rgb,rgb),"photo survives");}
            public void fullPhoto(long ts,float[] t,float[] q,float fx,float fy,float cx,float cy,int ww,int hh,byte[] j){
                seen[4]++;require(ts==88&&t[0]==.5f&&fy==3001&&cy==1530&&ww==4080&&hh==3060&&java.util.Arrays.equals(j,jpeg),"full photo survives");
            }
            public boolean progress(long read,long total){return true;}
        },codec);
        require(h.depth()&&!h.atlas()&&h.fov==44.5f,"raw header");
        require(seen[0]==1&&seen[1]==1&&seen[2]==1&&seen[3]==1&&seen[4]==1,"all records replayed: "+java.util.Arrays.toString(seen));
        // an interrupted recording (app killed) still replays what was written
        byte[] all=java.nio.file.Files.readAllBytes(file.toPath());
        java.io.ByteArrayOutputStream plain=new java.io.ByteArrayOutputStream();
        try(java.util.zip.GZIPInputStream in=new java.util.zip.GZIPInputStream(new java.io.ByteArrayInputStream(all))){in.transferTo(plain);}
        byte[] body=plain.toByteArray();
        java.io.File cut=java.io.File.createTempFile("cut",RawScan.EXT);cut.deleteOnExit();
        try(java.util.zip.GZIPOutputStream out=new java.util.zip.GZIPOutputStream(new java.io.FileOutputStream(cut))){out.write(body,0,body.length-40);}
        int[] partial=new int[1];
        RawScan.read(cut,new RawScan.Sink(){
            public void tof(DepthFrame g,float[] t,float[] q,int near,int limit,float angle,boolean fast){partial[0]++;}
            public void calibration(float[] a,float[] b,int n){partial[0]++;}
            public void depth(short[] d,byte[] c,short[] dense,int ww,int hh,float fx,float fy,float cx,float cy,float[] t,float[] q){partial[0]++;}
            public void photo(PhotoMesh.Frame p){partial[0]++;}
            public boolean progress(long read,long total){return true;}
        },codec);
        require(partial[0]==4,"truncated file keeps complete records: "+partial[0]);
        for (int tag : new int[]{'C','D'}) {
            try (java.io.DataOutputStream invalid = new java.io.DataOutputStream(
                    new java.util.zip.GZIPOutputStream(new java.io.FileOutputStream(cut)))) {
                invalid.write(body, 0, 28);
                invalid.writeByte(tag);
                if (tag == 'C') invalid.writeInt(65);
                else {
                    invalid.writeLong(0);
                    invalid.writeInt(65536);
                    invalid.writeInt(65536);
                }
            }
            try {
                RawScan.read(cut,new RawScan.Sink(){
                    public void tof(DepthFrame f,float[] t,float[] q,int near,int limit,float angle,boolean fast){}
                    public void calibration(float[] tof,float[] ar,int n){}
                    public void depth(short[] d,byte[] c,short[] dense,int ww,int hh,float fx,float fy,float cx,float cy,float[] t,float[] q){}
                    public void photo(PhotoMesh.Frame photo){}
                    public boolean progress(long read,long total){return true;}
                },codec);
                throw new AssertionError("invalid record accepted: " + tag);
            } catch (java.io.IOException expected) {
                require(expected.getMessage().equals(tag == 'C' ? "bad calibration size" : "bad depth size"),
                        "invalid record diagnosed before payload read: " + expected);
            }
        }
    }
    private static void photoBands(){
        int W=PhotoMesh.W,H=PhotoMesh.H;int[] rgb=new int[W*H];java.util.Random r=new java.util.Random(3);
        for(int y=48;y<336;y++)for(int x=0;x<W;x++)rgb[y*W+x]=0xff000000|r.nextInt(0xffffff);
        for(int y=0;y<48;y++)System.arraycopy(rgb,48*W,rgb,y*W,W);
        for(int y=336;y<H;y++)System.arraycopy(rgb,335*W,rgb,y*W,W);
        int[] b=PhotoMesh.validRows(rgb);
        require(b[0]==48&&b[1]==336,"smeared letterbox rows found: "+b[0]+".."+b[1]);
        java.util.Arrays.fill(rgb,0xff808080);
        b=PhotoMesh.validRows(rgb);
        require(b[0]<=H/3&&b[1]>=H*2/3,"a flat photo keeps at least its middle third");
        PhotoMesh.Frame f=new PhotoMesh.Frame(1,new float[]{0,0,0},new float[]{0,0,0,1},300,300,256,192,rgb);
        require(f.top==b[0]&&f.bottom==b[1],"frame stores the band");
    }
    // the live preview extracts while depth frames are integrated on another thread
    static void concurrentPreview(){
        int w=160,h=90;float fx=120,fy=120,cx=80,cy=45;
        DepthFusion fusion=new DepthFusion(.006f);
        short[] depth=new short[w*h];java.util.Arrays.fill(depth,(short)600);
        Throwable[] fail={null};
        Thread writer=new Thread(()->{
            try{
                for(int k=0;k<300;k++){
                    float[] eye={(k%30)*.03f-.45f,(k/30)*.03f-.15f,0};
                    fusion.integrate(depth,null,w,h,fx,fy,cx,cy,eye,new float[]{0,0,0,1},0,1.2f);
                }
            }catch(Throwable e){fail[0]=e;}
        });
        writer.start();
        int built=0;
        while(writer.isAlive()){fusion.extractWithin(1.2f,5_000,2);built++;}
        try{writer.join();}catch(InterruptedException e){throw new AssertionError(e);}
        require(fail[0]==null,"integration alongside preview: "+fail[0]);
        require(built>0,"preview ran during integration");
        DepthFusion.Mesh m=fusion.extractWithin(2,200_000);
        require(m.data.length>0&&!m.truncated,"surface after concurrent build: "+m.data.length/12);
        for(int i=0;i<m.data.length;i+=4)require(Math.abs(m.data[i+2]+.6f)<.02f,"plane stays at 0.6 m: "+m.data[i+2]);
    }
    public static void main(String[] args) {
        optics();extrinsics();persistentPlane();foreground();coverage();incremental();planarRescan();texture();meshUnify();coverageQuality();protectedMesh();internalHole();textureCompletion();detailAndSpikes();waveRegression();branchedHoles();retopology();edgeRefinement();neuralFusion();surfaceAtlas();poseRelocalization();depthFusion();concurrentPreview();thinPlate();photoBands();
        try{rawScanRoundTrip();}catch(Exception e){throw new AssertionError("raw scan",e);}
        System.out.println("Surface regression checks passed");
    }
}
