package com.vavin.vl53live;

/** Zone-centre optical model in the decoded, portrait-oriented 8x8 grid.
 * ST employee John E Kvam, 2021-10-11, VL53L5CX Multi-Zone Sensor get x,y,z:
 * https://community.st.com/imaging-sensors-49/vl53l5cx-multi-zone-sensor-get-x-y-z-of-points-relative-to-origin-29010
 * The L8 uses the same nominal 45x45 degree system FoV. The ST reference model
 * treats distance_mm as axial Z; Samsung vendor metadata is assumed to retain it.
 * The legacy radial pinhole profile remains selectable for comparison.
 */
final class ZoneGeometry {
    // Radial elevation from the sensor plane, symmetric in both axes.
    private static final double[][] PITCH={
        {59,64,67.5,70,70,67.5,64,59},
        {64,70,72.9,74.9,74.9,72.9,70,64},
        {67.5,72.9,77.4,80.5,80.5,77.4,72.9,67.5},
        {70,74.9,80.5,85.75,85.75,80.5,74.9,70},
        {70,74.9,80.5,85.75,85.75,80.5,74.9,70},
        {67.5,72.9,77.4,80.5,80.5,77.4,72.9,67.5},
        {64,70,72.9,74.9,74.9,72.9,70,64},
        {59,64,67.5,70,70,67.5,64,59}
    };
    private static final double[][] YAW={
        {135,125.40,113.20,98.13,81.87,66.80,54.60,45},
        {144.60,135,120.96,101.31,78.69,59.04,45,35.40},
        {156.80,149.04,135,108.45,71.55,45,30.96,23.20},
        {171.87,168.69,161.55,135,45,18.45,11.31,8.13},
        {188.13,191.31,198.45,225,315,341.55,348.69,351.87},
        {203.20,210.96,225,251.55,288.45,315,329.04,336.80},
        {215.40,225,239.04,258.69,281.31,300.96,315,324.60},
        {225,234.60,246.80,261.87,278.13,293.20,305.40,315}
    };
    // Row 6, column 0 corrects the documented copy error (203.20 -> 215.40).
    private static final float[][] SLOPES=new float[64][2];
    static {
        for(int y=0;y<8;y++) for(int x=0;x<8;x++) {
            double p=Math.toRadians(PITCH[y][x]),a=Math.toRadians(YAW[y][x]);
            double rho=1/Math.tan(p);
            SLOPES[y*8+x][0]=(float)(rho*Math.cos(a));
            SLOPES[y*8+x][1]=(float)(rho*Math.sin(a));
        }
    }
    private static volatile boolean legacy;
    static void setLegacy(boolean enabled) { legacy=enabled; }
    static boolean legacy() { return legacy; }
    static float[] point(int x,int y,int mm,float fov) {
        float z=mm*.001f;
        if(legacy) {
            float t=(float)Math.tan(Math.toRadians(fov*.5));
            float u=((x+.5f)/4-1)*t,v=((y+.5f)/4-1)*t;
            float s=z/(float)Math.sqrt(1+u*u+v*v);
            return new float[]{u*s,-v*s,-s};
        }
        float[] r=SLOPES[y*8+x];
        float scale=(float)(Math.tan(Math.toRadians(fov*.5))/Math.tan(Math.toRadians(22.5)));
        return new float[]{z*r[0]*scale,z*r[1]*scale,-z};
    }
    static float pitch(int x,int y,int mm,float fov) {
        float[] p=point(x,y,mm,fov);
        float[] a=point(x==7?6:x+1,y,mm,fov);
        float[] b=point(x,y==7?6:y+1,mm,fov);
        return (ScanMap.distance(p,a)+ScanMap.distance(p,b))*.5f;
    }
}
