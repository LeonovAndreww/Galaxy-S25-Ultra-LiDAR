package com.vavin.vl53live;
/** уверенность передаётся вершинам отдельно от геометрии и экспортируемых данных. */
public class CoverageProjectorTest {
    public static void main(String[] args) {
        float[] xyz = {
            0, 0, - .4f, .02f, 0, - .4f, .30f, 0, - .4f
        };
        float[] q = {
            1, 1, 0
        };
        float[] mesh = {
            0, 0, - .4f, .9f, .01f, 0, - .4f, .9f, .30f, 0, - .4f, .9f
        };
        float[] projected = CoverageProjector.project(mesh, xyz, q);
        if (projected.length != 3 || projected[0]< .95f || projected[1]< .95f
            || projected[2]> .05f) throw new AssertionError("local confidence mapping " + java.util.Arrays.toString(projected));
        System.out.println("CoverageProjector passed: ready and unscanned surfaces remain independent");
    }
}
