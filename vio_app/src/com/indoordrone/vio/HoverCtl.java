package com.indoordrone.vio;

import android.os.SystemClock;

/**
 * Level hover at the altitude held when switched on: computes the 4 motor thrusts on the phone (nothing is sent to
 * motors) and measures how long that takes. Runs on the IMU sensor thread, once per game-rotation-vector sample.
 * Frame: device axes (x right, y = top edge = nose, z out of the screen = up when the phone lies flat, screen up).
 * Quad X, PX4 numbering: M1 front-right CCW, M2 rear-left CCW, M3 front-left CW, M4 rear-right CW.
 * Airframe numbers are placeholders until the real drone is measured.
 */
public class HoverCtl {
    // airframe (placeholder)
    static final double MASS = 1.0, G = 9.80665;          // kg, m/s^2
    static final double ARM = 0.12;                        // centre -> motor, m
    static final double KM = 0.016;                        // yaw reaction torque per newton of thrust, m
    static final double FMAX = 8.0;                        // max thrust per motor, N
    static final double IXX = 0.01, IYY = 0.01, IZZ = 0.018;   // kg m^2
    // gains (torque = I * (kp * err - kd * rate), thrust = m * (g + alt PID) / cos(tilt))
    static final double KP_ATT = 36, KD_ATT = 8.4;         // wn 6 rad/s, zeta 0.7
    static final double KP_YAW = 4, KD_YAW = 4;
    static final double KP_ALT = 4, KD_ALT = 4, KI_ALT = 1, I_ALT_MAX = 2;
    static final long ALT_STALE_NS = 500_000_000L;         // altitude older than this = not used (hold hover thrust)

    private static final double D = ARM / Math.sqrt(2);
    private static final double[] MX = {D, -D, -D, D}, MY = {D, -D, D, -D}, MS = {-1, -1, 1, 1};   // motor x, y, spin sign

    public volatile boolean on;
    private boolean armed, altArmed;                       // yaw / altitude targets captured since the last switch-on
    private double altTgt, yawTgt, iAlt;
    private long prevTickNs;

    // latest altitude from the pose loop (floor frame, Y up)
    private double alt, vAlt;
    private long altPoseNs = 0, altFrameNs = 0;            // when the pose was computed / camera frame time of that pose

    // last outputs
    public final double[] motor = new double[4];
    public volatile double thrust, rollErr, pitchErr, yawErr, altNow, altTarget;
    public volatile boolean altOk;
    public volatile int sat;                               // motors clipped at 0 or FMAX in the last tick

    // timing, 1 s windows: published values are from the last finished window
    private long winStart, winN, winCompSum, winCompMax, winLatSum, winLatMax, winGapMax, winAltAgeSum, winPipeSum;
    private long winPipeN, winAltN;
    public volatile double hz, compUsMean, compUsMax, latMsMean, latMsMax, gapMsMax, altAgeMs, pipeMs = -1;

    public synchronized void setAlt(double y, double vy, long frameNs, long poseNs) {
        alt = y; vAlt = vy; altFrameNs = frameNs; altPoseNs = poseNs;
    }

    /** R = world(Z up) <- device, row-major; gyro = device rad/s; sensorNs = timestamp of the attitude sample. */
    public void tick(float[] R, float[] gyro, long sensorNs) {
        if (!on) {
            if (armed) {
                armed = altArmed = false; prevTickNs = 0;
                winStart = winN = winCompSum = winCompMax = winLatSum = winLatMax = winGapMax = winAltAgeSum = winPipeSum = winPipeN = winAltN = 0;
                hz = compUsMean = compUsMax = latMsMean = latMsMax = gapMsMax = 0; altAgeMs = pipeMs = -1;   // viewer shows "measuring" again
            }
            return;
        }
        if (R == null) return;                             // switched on between the copy and this call
        long t0 = System.nanoTime();
        long nowRt = SystemClock.elapsedRealtimeNanos();
        double a, va; long poseNs, frameNs;
        synchronized (this) { a = alt; va = vAlt; poseNs = altPoseNs; frameNs = altFrameNs; }
        boolean aOk = poseNs > 0 && nowRt - poseNs < ALT_STALE_NS;

        double yaw = Math.atan2(R[4], R[1]);               // nose (device +y) heading in the gravity-aligned world
        if (!armed) { armed = true; yawTgt = yaw; }
        if (!altArmed && aOk) { altArmed = true; altTgt = a; iAlt = 0; }   // target = first fresh altitude after switch-on
        double dt = prevTickNs > 0 ? (sensorNs - prevTickNs) * 1e-9 : 0;
        long gap = prevTickNs > 0 ? sensorNs - prevTickNs : 0;
        prevTickNs = sensorNs;

        // attitude: rotate the body z axis onto world up. World up in body = row 2 of R; error = e_z x up_b.
        double ex = -R[7], ey = R[6];
        double ez = Math.atan2(Math.sin(yawTgt - yaw), Math.cos(yawTgt - yaw));
        double tx = IXX * (KP_ATT * ex - KD_ATT * gyro[0]);
        double ty = IYY * (KP_ATT * ey - KD_ATT * gyro[1]);
        double tz = IZZ * (KP_YAW * ez - KD_YAW * gyro[2]);

        // altitude
        double cosT = Math.max(0.5, R[8]);                 // tilt compensation, limited to 60 deg
        double acc = 0;
        if (aOk && altArmed) {
            double e = altTgt - a;
            if (dt > 0 && dt < 0.1) iAlt = Math.max(-I_ALT_MAX, Math.min(I_ALT_MAX, iAlt + KI_ALT * e * dt));
            acc = KP_ALT * e - KD_ALT * va + iAlt;
        }
        double T = MASS * (G + acc) / cosT;

        // mixer
        int s = 0;
        for (int i = 0; i < 4; i++) {
            double f = T / 4 + (tx * MY[i] - ty * MX[i]) / (4 * D * D) + tz * MS[i] / (4 * KM);
            if (f < 0) { f = 0; s++; } else if (f > FMAX) { f = FMAX; s++; }
            motor[i] = f;
        }
        long t1 = System.nanoTime();
        long outRt = SystemClock.elapsedRealtimeNanos();

        thrust = T; sat = s; altOk = aOk; altNow = a; altTarget = altTgt;
        rollErr = Math.toDegrees(ey); pitchErr = Math.toDegrees(ex); yawErr = Math.toDegrees(ez);

        // timing
        long comp = t1 - t0, lat = outRt - sensorNs;
        if (winStart == 0) winStart = outRt;
        winN++; winCompSum += comp; winCompMax = Math.max(winCompMax, comp);
        winLatSum += lat; winLatMax = Math.max(winLatMax, lat); winGapMax = Math.max(winGapMax, gap);
        if (aOk) {
            winAltAgeSum += outRt - poseNs; winAltN++;
            long pipe = poseNs - frameNs;
            if (pipe > 0 && pipe < 1_000_000_000L) { winPipeSum += pipe; winPipeN++; }
        }
        if (outRt - winStart >= 1_000_000_000L) {
            double sec = (outRt - winStart) * 1e-9;
            hz = winN / sec;
            compUsMean = winCompSum / 1e3 / winN; compUsMax = winCompMax / 1e3;
            latMsMean = winLatSum / 1e6 / winN; latMsMax = winLatMax / 1e6; gapMsMax = winGapMax / 1e6;
            altAgeMs = winAltN > 0 ? winAltAgeSum / 1e6 / winAltN : -1;
            pipeMs = winPipeN > 0 ? winPipeSum / 1e6 / winPipeN : -1;
            winStart = outRt; winN = winCompSum = winCompMax = winLatSum = winLatMax = winGapMax = winAltAgeSum = winPipeSum = winPipeN = winAltN = 0;
        }
    }
}
