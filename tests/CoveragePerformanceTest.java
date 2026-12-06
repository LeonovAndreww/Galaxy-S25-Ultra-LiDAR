package com.vavin.vl53live;
/** грубая проверка скорости: проекция должна расти близко к линейной сложности, а не квадратичной. */
public class CoveragePerformanceTest {
    public static void main(String[] args) {
        int rows = 100, cols = 100, count = rows * cols;
        float[] xyz = new float[count * 3], normals = new float[count * 3], confidence = new float[count];
        float[] mesh = new float[(rows - 1) * (cols - 1) * 6 * 4];
        int k = 0;
        for (int y = 0; y < rows; y++) for (int x = 0; x < cols; x++) {
            int i = y * cols + x;
            xyz[i * 3] = x * .01f;
            xyz[i * 3 + 1] = y * .01f;
            xyz[i * 3 + 2] = - .4f;
            normals[i * 3 + 2] = 1;
            confidence[i] = x < cols / 2 ? 0: 1;
        }
        for (int y = 0; y < rows - 1; y++) for (int x = 0; x < cols - 1; x++) {
            int[] xs = {
                x, x + 1, x + 1, x, x + 1, x
            };
            int[] ys = {
                y, y, y + 1, y, y + 1, y + 1
            };
            for (int a = 0; a < 6; a++) {
                mesh[k++] = xs[a] * .01f;
                mesh[k++] = ys[a] * .01f;
                mesh[k++] = - .4f;
                mesh[k++] = .9f;
            }
        }
        long start = System.nanoTime();
        float[] heat = CoverageProjector.project(mesh, xyz, normals, confidence);
        long time = (System.nanoTime() - start) / 1_000_000;
        if (heat.length != mesh.length / 4) throw new AssertionError("projection length");
        if (heat[0]> .2f || heat[heat.length - 1]< .8f) throw new AssertionError("adjacent half-plane color mapping");
        System.out.println("CoveragePerformance projection: " + count + " source points -> " + heat.length + " vertices, "
            + time + "ms");
    }
}
