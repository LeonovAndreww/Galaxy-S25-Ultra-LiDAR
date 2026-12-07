package com.vavin.vl53live;

/** Rigid transform from the portrait-oriented ToF grid to the RGB display camera.
 * X right, Y up, Z toward the display viewer (camera looks along -Z).
 * The input translation is the CAMERA centre relative to the ToF centre,
 * expressed in these axes, NOT the ToF centre relative to the camera.
 * P_rgb = R * P_tof - cameraOffset.
 */
final class SensorExtrinsics {
    // S25 Ultra initial estimate from rear module layout and 77.6 mm phone width.
    // Looking from the screen, RGB is to the right and below the ToF.
    static final float[] S25={16,-18,0,0,0,0};
    static final SensorExtrinsics IDENTITY=new SensorExtrinsics(new float[6]);
    private final float[] offset;
    private final float[][] r;
    SensorExtrinsics(float[] values) {
        if(values.length!=6) throw new IllegalArgumentException("extrinsics");
        for(float v:values) if(!Float.isFinite(v)) throw new IllegalArgumentException("extrinsics");
        offset=new float[]{values[0]*.001f,values[1]*.001f,values[2]*.001f};
        double x=Math.toRadians(values[3]),y=Math.toRadians(values[4]),z=Math.toRadians(values[5]);
        double a=Math.cos(x),b=Math.sin(x),c=Math.cos(y),d=Math.sin(y),e=Math.cos(z),g=Math.sin(z);
        // Rz * Ry * Rx; right-handed rotations about the display axes.
        r=new float[][]{
            {(float)(e*c),(float)(e*d*b-g*a),(float)(e*d*a+g*b)},
            {(float)(g*c),(float)(g*d*b+e*a),(float)(g*d*a-e*b)},
            {(float)-d,(float)(c*b),(float)(c*a)}
        };
    }
    float[] direction(float[] n) {
        return new float[]{ScanMap.dot(r[0],n),ScanMap.dot(r[1],n),ScanMap.dot(r[2],n)};
    }
    float[] point(float[] p) { return ScanMap.sub(direction(p),offset); }
    float[] origin(float[] t,float[] q) {
        return ScanMap.transform(new float[]{-offset[0],-offset[1],-offset[2]},t,q);
    }
}
