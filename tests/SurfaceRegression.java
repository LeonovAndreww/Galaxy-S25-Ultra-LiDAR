package com.vavin.vl53live;

/** Standalone geometry regression checks; run with javac/java, no Android runtime. */
public final class SurfaceRegression {
    private static void require(boolean value,String message) {
        if(!value) throw new AssertionError(message);
    }
    private static DepthFrame frame(long time,int jitter,boolean raised) {
        int[] data=new int[468];
        float t=(float)Math.tan(Math.toRadians(22.5));
        for(int y=0;y<8;y++) for(int x=0;x<8;x++) {
            int i=DepthFrame.index(x,y),u=i%8,v=i/8;
            double a=((u+.5)/4-1)*t,b=((v+.5)/4-1)*t;
            int z=raised && u>=3 && u<=4 && v>=3 && v<=4?365:400;
            data[(y*13+x)*4+1]=(int)Math.round((z+jitter)*Math.sqrt(1+a*a+b*b));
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
        for(int i=0;i<5;i++) map.record(p,n,camera,1_000_000_000L*(i+1),.15f*i,0);
        require(map.confidence(new float[]{.026f,0,0},n)>=.95f,"covered surface must not become red beside a new patch");
        require(map.confidence(new float[]{0,0,.030f},n)<.95f,"coverage must not cross a depth step");
        float[] mesh={0,0,0,1, .010f,0,0,1, 0,.010f,0,1,
                      0,0,0,1, 0,.010f,0,1, 0,.010f,.010f,1};
        float[] confidence=CoverageProjector.project(mesh,new float[]{0,0,0,.010f,0,0,0,.010f,0},
            new float[]{0,0,1,0,0,1,0,0,1},new float[]{1,1,1});
        require(confidence[0]==confidence[3] && confidence[2]==confidence[4],"shared vertices must have identical coverage");
    }
    public static void main(String[] args) {
        foreground();coverage();
        System.out.println("Surface regression checks passed");
    }
}
