package com.vavin.vl53live;

import android.media.Image;
import java.nio.ByteBuffer;

// храним rgb-кадр вместе с положением камеры для последующего текстурирования.
final class PhotoCapture {
    private static int val(Image.Plane p, ByteBuffer b, int x, int y) {
        int i = b.position() + y * p.getRowStride() + x * p.getPixelStride();
        return i >= b.limit() ? 128: b.get(i) & 255;
    }
    private static int clip(int v) {
        return Math.max(0, Math.min(255, v));
    }
    static int[] rgb(Image im) {
        Image.Plane[] p = im.getPlanes();
        if (p.length != 3) return null;
        ByteBuffer y = p[0].getBuffer(), u = p[1].getBuffer(), v = p[2].getBuffer();
        int[] out = new int[PhotoMesh.W * PhotoMesh.H];
        for (int j = 0; j <PhotoMesh.H; j++) for (int i = 0; i <PhotoMesh.W; i++) {
            int x=Math.min(im.getWidth()-1,(int)((i+.5f)*im.getWidth()/PhotoMesh.W)),
                yy=Math.min(im.getHeight()-1,(int)((j+.5f)*im.getHeight()/PhotoMesh.H));
            int l = val(p[0], y, x, yy), cb = val(p[1], u, x / 2, yy / 2) - 128, cr = val(p[2], v, x / 2, yy / 2) - 128,
                lum = Math.max(0, l - 16) * 298;
            out[j * PhotoMesh.W + i] = 0xff000000 | clip((lum + 409 * cr + 128) >> 8) << 16 | clip((lum - 100 * cb - 208 * cr
                + 128) >> 8) << 8 | clip((lum + 516 * cb + 128) >> 8);
        }
        return out;
    }
}
