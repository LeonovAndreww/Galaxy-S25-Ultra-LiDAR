package com.vavin.vl53live;

import java.util.*;
public class TextureBlendTest {
    static int tex(PhotoMesh.Baked b, float u, float v) {
        return b.pixels[(int)(v * PhotoMesh.AH) * PhotoMesh.AW + (int)(u * PhotoMesh.AW)];
    }
    public static void main(String[] args) {
        int[] im = new int[PhotoMesh.W * PhotoMesh.H], im2 = im.clone();
        Arrays.fill(im, 0xff963c28);
        Arrays.fill(im2, 0xff3c9628);
        float[] q = {
            0, 0, 0, 1
        };
        PhotoMesh.Frame a = new PhotoMesh.Frame(1, new float[] {
            - .045f, 0, 0
        }, q, 160, 160, 128, 96, im), b = new PhotoMesh.Frame(2, new float[] {
            .045f, 0, 0
        }, q, 160, 160, 128, 96, im2);
        float[] mesh = {
            - .06f, - .06f, - .4f, 1, .06f, - .06f, - .4f, 1, - .06f, .06f, - .4f, 1, .06f, - .06f, - .4f, 1, .06f, .06f, - .4f, 1,
                - .06f, .06f, - .4f, 1
        };
        PhotoMesh.Baked p = PhotoMesh.bake(mesh, Arrays.asList(a, b));
        if (p.textured != 2) throw new AssertionError("coverage " + p.textured);
        if (PhotoMesh.color(p, 1) != PhotoMesh.color(p, 3) || PhotoMesh.color(p, 2) != PhotoMesh.color(p,
            5)) throw new AssertionError("shared vertices disagree");
        int c = PhotoMesh.color(p, 1);
        if (c == im[0] || c == im2[0] || (c & 255) != 40) throw new AssertionError("not blended");
        int e = tex(p,(p.uv[2] + p.uv[4]) * .5f,(p.uv[3] + p.uv[5]) * .5f), f = tex(p,(p.uv[6] + p.uv[10]) * .5f,(p.uv[7]
            + p.uv[11]) * .5f);
        if (Math.abs(((e >> 16) & 255) - ((f >> 16) & 255)) > 2) throw new AssertionError("shared edge seam");
        System.out.println("TextureBlend: both faces textured; shared vertex and edge colors consistent, two views blended");
    }
}
