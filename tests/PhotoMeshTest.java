package com.vavin.vl53live;

import java.util.*;
public class PhotoMeshTest {
    public static void main(String[] args) {
        int[] img = new int[PhotoMesh.W * PhotoMesh.H];
        for (int y = 0; y <PhotoMesh.H; y++) for (int x = 0; x <PhotoMesh.W; x++) img[y * PhotoMesh.W + x]
            = 0xff000000 |(x << 16) |(y << 8) | 42;
        PhotoMesh.Frame f = new PhotoMesh.Frame(100, new float[3], new float[] {
            0, 0, 0, 1
        }, 160, 160, 128, 96, img);
        float[] p = new float[3];
        if (!f.project(0, 0, - .4f, p) || p[0] != 128 || p[1] != 96) throw new AssertionError("projection");
        float[] mesh = {
            - .06f, - .06f, - .4f, 1, .06f, - .06f, - .4f, 1, 0, .06f, - .4f, 1, - .12f, - .12f, - .8f, 1, .12f, - .12f,
                - .8f, 1, 0, .12f, - .8f, 1
        };
        PhotoMesh.Baked b = PhotoMesh.bake(mesh, Collections.singletonList(f));
        if (b.textured != 1 || b.uv[0]< 0 || b.uv[6] >= 0) throw new AssertionError("occlusion or UV assignment " + b.textured);
        if ((PhotoMesh.color(b, 0) & 255) != 42) throw new AssertionError("atlas pixel");
        PhotoMesh.Baked none = PhotoMesh.bake(mesh, Collections.emptyList());
        if (none.textured != 0 || none.uv[0] >= 0) throw new AssertionError("missing image fallback");
        System.out.println("PhotoMesh passed: physical pose projection, atlas color, hidden triangle rejected, gray fallback");
    }
}
