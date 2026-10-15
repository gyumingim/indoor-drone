package com.indoordrone.vio;

import android.content.Context;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.view.View;

/** Top-down view (X right, Z down on screen) of the tracked path, 0.5 m grid, auto zoom. */
public class TrailView extends View {
    private static final int MAX = 20000;
    private final float[] xs = new float[MAX], zs = new float[MAX];
    private int n;
    private float yaw;
    private final Paint grid = new Paint(), path = new Paint(), dot = new Paint(), txt = new Paint();

    public TrailView(Context c) {
        super(c);
        setBackgroundColor(0x66000000);
        grid.setColor(0x55FFFFFF);
        grid.setStrokeWidth(1);
        path.setColor(0xFF4FC3F7);
        path.setStrokeWidth(5);
        dot.setColor(0xFFFF7043);
        dot.setStrokeWidth(6);
        txt.setColor(Color.WHITE);
        txt.setTextSize(30);
    }

    public synchronized void add(float x, float z, float yawDeg) {
        if (n > 0 && Math.abs(xs[n - 1] - x) < 0.002f && Math.abs(zs[n - 1] - z) < 0.002f) { yaw = yawDeg; return; }
        if (n == MAX) { System.arraycopy(xs, MAX / 2, xs, 0, MAX / 2); System.arraycopy(zs, MAX / 2, zs, 0, MAX / 2); n = MAX / 2; }
        xs[n] = x; zs[n] = z; n++; yaw = yawDeg;
    }

    public synchronized void clear() { n = 0; postInvalidate(); }

    @Override protected synchronized void onDraw(Canvas c) {
        float w = getWidth(), h = getHeight(), cx = w / 2, cy = h / 2;
        float r = 1f;                                             // metres visible from centre (half-span)
        for (int i = 0; i < n; i++) r = Math.max(r, Math.max(Math.abs(xs[i]), Math.abs(zs[i])) * 1.2f);
        float s = Math.min(w, h) / 2 / r;                          // px per metre
        for (float g = -((int) (r / 0.5f) + 1) * 0.5f; g <= r + 0.5f; g += 0.5f) {
            c.drawLine(cx + g * s, 0, cx + g * s, h, grid);
            c.drawLine(0, cy + g * s, w, cy + g * s, grid);
        }
        c.drawText(String.format(java.util.Locale.US, "격자 0.5 m   보이는 범위 ±%.1f m", r), 16, 36, txt);
        for (int i = 1; i < n; i++) c.drawLine(cx + xs[i - 1] * s, cy + zs[i - 1] * s, cx + xs[i] * s, cy + zs[i] * s, path);
        if (n > 0) {
            float px = cx + xs[n - 1] * s, pz = cy + zs[n - 1] * s;
            c.drawCircle(px, pz, 12, dot);
            double a = Math.toRadians(yaw);
            c.drawLine(px, pz, px - (float) Math.sin(a) * 50, pz - (float) Math.cos(a) * 50, dot);
        }
        c.drawCircle(cx, cy, 6, txt);
    }
}
