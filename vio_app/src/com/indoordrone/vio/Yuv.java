package com.indoordrone.vio;

import android.graphics.ImageFormat;
import android.graphics.Rect;
import android.graphics.YuvImage;
import android.media.Image;

import java.io.ByteArrayOutputStream;
import java.nio.ByteBuffer;

/** YUV_420_888 -> NV21 copy (handles row/pixel strides) and NV21 -> JPEG. */
public final class Yuv {
    private Yuv() { }

    public static byte[] toNv21(Image img, byte[] out) {
        int w = img.getWidth(), h = img.getHeight();
        int need = w * h * 3 / 2;
        if (out == null || out.length != need) out = new byte[need];
        Image.Plane[] p = img.getPlanes();
        copyPlane(p[0].getBuffer(), p[0].getRowStride(), 1, w, h, out, 0, 1);
        // NV21 = Y then interleaved V,U
        copyPlane(p[2].getBuffer(), p[2].getRowStride(), p[2].getPixelStride(), w / 2, h / 2, out, w * h, 2);
        copyPlane(p[1].getBuffer(), p[1].getRowStride(), p[1].getPixelStride(), w / 2, h / 2, out, w * h + 1, 2);
        return out;
    }

    private static void copyPlane(ByteBuffer b, int rowStride, int pixStride, int w, int h, byte[] out, int off, int outStep) {
        b = b.duplicate();
        int o = off;
        for (int y = 0; y < h; y++) {
            int base = y * rowStride;
            for (int x = 0; x < w; x++) {
                out[o] = b.get(base + x * pixStride);
                o += outStep;
            }
        }
    }

    public static byte[] jpeg(byte[] nv21, int w, int h, int quality) {
        ByteArrayOutputStream bos = new ByteArrayOutputStream(w * h / 4);
        new YuvImage(nv21, ImageFormat.NV21, w, h, null).compressToJpeg(new Rect(0, 0, w, h), quality, bos);
        return bos.toByteArray();
    }
}
