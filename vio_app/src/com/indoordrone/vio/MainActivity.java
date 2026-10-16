package com.indoordrone.vio;

import android.Manifest;
import android.app.Activity;
import android.content.pm.PackageManager;
import android.graphics.Color;
import android.media.Image;
import android.net.Uri;
import android.opengl.GLES11Ext;
import android.opengl.GLES20;
import android.opengl.GLSurfaceView;
import android.os.Bundle;
import android.os.SystemClock;
import android.view.WindowManager;
import android.widget.Button;
import android.widget.FrameLayout;
import android.widget.LinearLayout;
import android.widget.TextView;

import com.google.ar.core.ArCoreApk;
import com.google.ar.core.Camera;
import com.google.ar.core.CameraIntrinsics;
import com.google.ar.core.Config;
import com.google.ar.core.Coordinates2d;
import com.google.ar.core.Frame;
import com.google.ar.core.Pose;
import com.google.ar.core.RecordingConfig;
import com.google.ar.core.RecordingStatus;
import com.google.ar.core.Session;
import com.google.ar.core.TrackingState;
import com.google.ar.core.exceptions.NotYetAvailableException;

import java.io.File;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.FloatBuffer;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;

import javax.microedition.khronos.egl.EGLConfig;
import javax.microedition.khronos.opengles.GL10;

/**
 * Indoor pose: floor ArUco grid (absolute, metres, origin = tag 0) fused with ARCore VIO (camera + IMU).
 * Tags visible -> ArUco corrects the VIO frame (yaw + translation, low-passed); tags lost -> VIO carries on.
 * Shows the pose on screen, streams it over TCP 127.0.0.1:8767, and records an ARCore MP4 dataset on demand.
 */
public class MainActivity extends Activity implements GLSurfaceView.Renderer {
    static { System.loadLibrary("opencv_java4"); }

    private static final float ALPHA = 0.3f;     // correction low-pass per ArUco frame

    private GLSurfaceView glView;
    private TextView info;
    private TrailView trail;
    private Button recBtn;
    private Session session;
    private boolean installRequested;
    private final PoseServer server = new PoseServer(8767);
    private final ArucoTracker aruco = new ArucoTracker();
    private final FrameServer frameServer = new FrameServer(8768);
    private FrontCam front;
    private final java.util.concurrent.ExecutorService jpgExec = java.util.concurrent.Executors.newSingleThreadExecutor();
    private volatile boolean jpgBusy;
    private byte[] backNv21;
    private long lastBackJpg;

    // velocity (floor frame, m/s, low-passed) and front-camera VO
    private float[] prevPos;
    private long prevTs;
    private final float[] vel = new float[3];
    private final float[] frontVel = new float[3];
    private double yawOff;                // floor <- GRV(Y-up) yaw offset
    private boolean haveYawOff;
    private double sNum, sDen;            // (old scalar scale, kept for reference)
    private int sUpdates;
    // front-flow (floor axes, px) -> floor displacement (m): full 2x2 map learned while ARCore tracks.
    // A free 2x2 absorbs a wrong sign, swapped/mirrored axes and the scale (focal length / ceiling distance) at once.
    private final double[] Sff = new double[4], Sdf = new double[4];   // row-major 2x2 normal-equation sums
    private final double[] A = new double[4];
    private boolean aLearned;
    private double winDx, winDz, winVx, winVz, winT;   // 0.3 s windows for scale learning
    private final float[] drPos = new float[3];
    private float[] lastQ = {0, 0, 0, 1};
    // ArUco gate: reject jumps that disagree with the VIO prediction unless they persist
    private static final double GATE_M = 0.25;
    private int gateRejects;
    private double lastInnov;
    private String gateState = "";
    private java.io.BufferedWriter log;
    private String logPath = "";
    private long lastFlush;
    // scanner mode: learn unseen tags into the map
    private volatile boolean scanner;
    private volatile boolean saveMapReq;
    private String mapMsg = "";
    private long lastMapSend, lastArAccept;
    private File mapFile;
    // source toggles for comparing VO performance; ArUco (when not used for correction) is the reference
    private volatile boolean useVio = true, useFront = true, useAruco = true, useImu = false;
    private final float[] imuVel = new float[3];
    private final float[] rawVel = new float[3];
    private final float[] pureVel = new float[3];   // IMU-only integration that always runs (display / comparison)
    private final float[] pureAcc = new float[3];   // mean corrected accel (floor axes) over the samples integrated since the last send   // unfiltered camera velocity (for the IMU hand-off)   // IMU-only dead reckoning velocity (floor frame)
    private volatile boolean resetEval = true;
    private double errNow = -1, errSq, errMax, dist;
    private int errN;
    private float[] distPrev;

    // VIO-only fallback origin (used until the first ArUco fix)
    private volatile float[] origin = null;
    private volatile boolean resetOrigin = true;
    // floor <- ARCore-world correction: yaw about Y + translation
    private boolean haveCorr;
    private double corrYaw;
    private final float[] corrT = new float[3];
    private long lastTagMs;
    private volatile boolean wantRec, recording;
    private String recPath = "";

    private long lastUi;
    private int frames;
    private long fpsT0;
    private float fps;

    // camera background
    private int camTex, prog, aPos, aTex, uTex;
    private final FloatBuffer quad = fb(new float[]{-1, -1, 1, -1, -1, 1, 1, 1});
    private final FloatBuffer quadUv = fb(new float[8]);

    private static FloatBuffer fb(float[] a) {
        FloatBuffer b = ByteBuffer.allocateDirect(a.length * 4).order(ByteOrder.nativeOrder()).asFloatBuffer();
        b.put(a).position(0);
        return b;
    }

    @Override protected void onCreate(Bundle b) {
        super.onCreate(b);
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        FrameLayout root = new FrameLayout(this);
        glView = new GLSurfaceView(this);
        glView.setPreserveEGLContextOnPause(true);
        glView.setEGLContextClientVersion(2);
        glView.setRenderer(this);
        glView.setRenderMode(GLSurfaceView.RENDERMODE_CONTINUOUSLY);
        root.addView(glView);

        LinearLayout col = new LinearLayout(this);
        col.setOrientation(LinearLayout.VERTICAL);
        info = new TextView(this);
        info.setTextColor(Color.WHITE);
        info.setTextSize(15);
        info.setTypeface(android.graphics.Typeface.MONOSPACE);
        info.setBackgroundColor(0xAA000000);
        info.setPadding(24, 24, 24, 24);
        info.setText("starting…");
        col.addView(info);
        trail = new TrailView(this);
        col.addView(trail, new LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, 0, 1f));
        LinearLayout row = new LinearLayout(this), row2 = new LinearLayout(this);
        bClear = btn(row, v -> command("clear", ""));
        recBtn = btn(row, v -> command("rec", wantRec ? "0" : "1"));
        bMode = btn(row, v -> command("scanner", scanner ? "0" : "1"));
        bSave = btn(row, v -> command("savemap", ""));
        bBack = btn(row2, v -> command("back", wantBack ? "0" : "1"));
        bVio = btn(row2, v -> command("vio", useVio ? "0" : "1"));
        bFront = btn(row2, v -> command("front", useFront ? "0" : "1"));
        bAr = btn(row2, v -> command("aruco", useAruco ? "0" : "1"));
        bEval = btn(row2, v -> command("reset", ""));
        col.addView(row);
        col.addView(row2);
        refreshButtons();
        root.addView(col);
        setContentView(root);
        server.setListener(this::command);
        server.start();
        frameServer.start();
        front = new FrontCam(this, frameServer);
        mapFile = new File(getExternalFilesDir(null), "tagmap.json");
        aruco.load(mapFile);
        mapMsg = aruco.hasFile() ? "tagmap.json 사용" : "지도 없음 → 바닥 격자 규칙 (0~11번)";
    }

    @Override protected void onResume() {
        super.onResume();
        if (checkSelfPermission(Manifest.permission.CAMERA) != PackageManager.PERMISSION_GRANTED) {
            requestPermissions(new String[]{Manifest.permission.CAMERA}, 1);
            return;
        }
        try {
            if (session == null) {
                if (ArCoreApk.getInstance().requestInstall(this, !installRequested) == ArCoreApk.InstallStatus.INSTALL_REQUESTED) {
                    installRequested = true;
                    return;
                }
                session = new Session(this);
                Config c = new Config(session);
                c.setUpdateMode(Config.UpdateMode.LATEST_CAMERA_IMAGE);
                c.setFocusMode(Config.FocusMode.FIXED);          // autofocus would shift fx and bias ArUco distance
                c.setPlaneFindingMode(Config.PlaneFindingMode.DISABLED);
                c.setLightEstimationMode(Config.LightEstimationMode.DISABLED);
                session.configure(c);
            }
            if (backOn) session.resume();                       // back camera stays off until the PC turns it on
        } catch (Exception e) {
            info.setText("ARCore 시작 실패: " + e);
            session = null;
            return;
        }
        glView.onResume();
        front.start();
        openLog();
    }

    @Override protected void onPause() {
        super.onPause();
        if (session != null) {
            glView.onPause();
            front.stop();
            closeLog();
            stopRec();
            session.pause();
        }
    }

    @Override protected void onDestroy() {
        server.stop();
        frameServer.stop();
        jpgExec.shutdownNow();
        if (session != null) session.close();
        super.onDestroy();
    }

    @Override public void onRequestPermissionsResult(int rc, String[] p, int[] r) {
        if (r.length > 0 && r[0] == PackageManager.PERMISSION_GRANTED) recreate();
        else info.setText("카메라 권한이 필요합니다");
    }

    /** IMU-only position: integrate gravity-free acceleration twice (drifts fast; kept for comparison). */
    private int seenCalibGen, seenCalibGenPure;

    /** Always-on IMU velocity = integral of the corrected accel (floor axes); an axis whose accel is 0 has velocity 0 at once (never overwritten by the camera). */
    private void integratePure(float[][] q, boolean movePos) {
        if (front.calibGen != seenCalibGenPure) { seenCalibGenPure = front.calibGen; pureVel[0] = pureVel[1] = pureVel[2] = 0; }
        double c = Math.cos(yawOff), sn = Math.sin(yawOff);
        double sx = 0, sy = 0, sz = 0, st = 0;
        for (float[] a : q) {
            double fx = a[0], fy = a[2], fz = -a[1];
            double ax = fx * c + fz * sn, az = -fx * sn + fz * c;
            if (Math.abs(ax) <= 0.1) ax = 0;   // |accel| <= 0.1 m/s^2 counts as 0
            if (Math.abs(fy) <= 0.1) fy = 0;
            if (Math.abs(az) <= 0.1) az = 0;
            sx += ax * a[3]; sy += fy * a[3]; sz += az * a[3]; st += a[3];
            pureVel[0] = ax == 0 ? 0 : pureVel[0] + (float) (ax * a[3]);
            pureVel[1] = fy == 0 ? 0 : pureVel[1] + (float) (fy * a[3]);
            pureVel[2] = az == 0 ? 0 : pureVel[2] + (float) (az * a[3]);
            if (movePos) { drPos[0] += pureVel[0] * a[3]; drPos[1] += pureVel[1] * a[3]; drPos[2] += pureVel[2] * a[3]; }
        }
        if (st > 0) { pureAcc[0] = (float) (sx / st); pureAcc[1] = (float) (sy / st); pureAcc[2] = (float) (sz / st); }
    }

    private boolean imuStep(float[][] q) {
        if (front.calibGen != seenCalibGen) { seenCalibGen = front.calibGen; imuVel[0] = imuVel[1] = imuVel[2] = 0; }
        double c = Math.cos(yawOff), sn = Math.sin(yawOff);
        for (float[] a : q) {
            double fx = a[0], fy = a[2], fz = -a[1];                      // GRV Z-up -> Y-up
            double ax = fx * c + fz * sn, az = -fx * sn + fz * c;
            if (a.length > 4 && a[4] > 0) { imuVel[0] = imuVel[1] = imuVel[2] = 0; continue; }   // zero-velocity update
            imuVel[0] += ax * a[3]; imuVel[1] += fy * a[3]; imuVel[2] += az * a[3];
            drPos[0] += imuVel[0] * a[3]; drPos[1] += imuVel[1] * a[3]; drPos[2] += imuVel[2] * a[3];
        }
        return q.length > 0;
    }

    /** One "IMU;" line per frame for the PC viewer: raw accel, gyro, gravity-free accel (device), same in floor axes, IMU velocity. */
    private void sendImu() {
        float[] a = front.rawAcc, g = front.rawGyro, l = front.rawLin, R = front.worldFromDevice();
        double fx = 0, fy = 0, fz = 0;
        if (R != null) {
            double wx = R[0] * l[0] + R[1] * l[1] + R[2] * l[2], wy = R[3] * l[0] + R[4] * l[1] + R[5] * l[2], wz = R[6] * l[0] + R[7] * l[1] + R[8] * l[2];
            double c = Math.cos(yawOff), sn = Math.sin(yawOff), ux = wx, uz = -wy;   // GRV Z-up -> Y-up, then yaw into the floor frame
            fx = ux * c + uz * sn; fy = wz; fz = -ux * sn + uz * c;
        }
        float[] th = front.thresh;
        server.send(String.format(Locale.US, "IMU;%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.4f,%.4f,%.4f,%.1f,%d,%.4f,%.4f,%.4f,%d,%d,%.3f,%.3f,%.3f,%d,%d,%.1f",
                a[0], a[1], a[2], g[0], g[1], g[2], l[0], l[1], l[2], fx, fy, fz, pureVel[0], pureVel[1], pureVel[2],
                th[0], th[1], th[2], front.calibRemaining(), front.dband ? 1 : 0,
                front.bias[0], front.bias[1], front.bias[2], front.useBias ? 1 : 0, front.calibPhase,
                pureAcc[0], pureAcc[1], pureAcc[2], front.zupt ? 1 : 0, front.ownGravity ? 1 : 0,
                front.lastAccTs > 0 ? (SystemClock.elapsedRealtimeNanos() - front.lastAccTs) * 1e-6 : -1)
                + hoverFields() + "\n");
    }

    /** Hover controller readout appended to the IMU line (fields 31..51): on, timing, errors, thrust, 4 motors. */
    private String hoverFields() {
        HoverCtl h = front.ctl;
        return String.format(Locale.US, ",%d,%.1f,%.1f,%.1f,%.2f,%.2f,%.2f,%.1f,%.1f,%d,%.3f,%.3f,%.2f,%.2f,%.2f,%.3f,%.3f,%.3f,%.3f,%.3f,%d",
                h.on ? 1 : 0, h.hz, h.compUsMean, h.compUsMax, h.latMsMean, h.latMsMax, h.gapMsMax, h.altAgeMs, h.pipeMs,
                h.altOk ? 1 : 0, h.altNow, h.altTarget, h.rollErr, h.pitchErr, h.yawErr, h.thrust,
                h.motor[0], h.motor[1], h.motor[2], h.motor[3], h.sat);
    }

    /** metres per pixel of front flow: learned from ARCore motion, else assumed ceiling distance / focal length. */
    private static final double ASSUMED_CEILING_M = 2.0;
    private double frontScale() {        // metres per pixel (display): sqrt|det A|, or the assumed ceiling / focal
        updateA();
        return aLearned ? Math.sqrt(Math.abs(A[0] * A[3] - A[1] * A[2])) : ASSUMED_CEILING_M / front.fx();
    }

    /** "A" = assumed; learned: "L:<rotation deg>:<M if mirrored>" — shows what the fixed axis model got wrong. */
    private String scaleMode() {
        if (!aLearned) return "A";
        double det = A[0] * A[3] - A[1] * A[2];
        double ang = det >= 0 ? Math.toDegrees(Math.atan2(A[2] - A[1], A[0] + A[3])) : Math.toDegrees(Math.atan2(A[2] + A[1], A[0] - A[3]));
        return String.format(Locale.US, "L:%+.0f:%s", ang, det < 0 ? "M" : "");
    }

    private void addWindow(double fx, double fz, double dx, double dz) {
        double k = 0.97;                                   // forget old windows slowly
        for (int i = 0; i < 4; i++) { Sff[i] *= k; Sdf[i] *= k; }
        Sff[0] += fx * fx; Sff[1] += fx * fz; Sff[2] += fz * fx; Sff[3] += fz * fz;
        Sdf[0] += dx * fx; Sdf[1] += dx * fz; Sdf[2] += dz * fx; Sdf[3] += dz * fz;
        sUpdates++;
    }

    /** A = (Sdf + lam*A0) (Sff + lam*I)^-1, A0 = assumed scale * I: well-defined even if motion was mostly along one axis. */
    private void updateA() {
        if (sUpdates < 6) { aLearned = false; return; }
        double s0 = ASSUMED_CEILING_M / front.fx();
        double lam = 0.02 * (Sff[0] + Sff[3]) + 1e-6;
        double m0 = Sff[0] + lam, m1 = Sff[1], m2 = Sff[2], m3 = Sff[3] + lam;
        double det = m0 * m3 - m1 * m2;
        if (Math.abs(det) < 1e-12) { aLearned = false; return; }
        double i0 = m3 / det, i1 = -m1 / det, i2 = -m2 / det, i3 = m0 / det;
        double n0 = Sdf[0] + lam * s0, n1 = Sdf[1], n2 = Sdf[2], n3 = Sdf[3] + lam * s0;
        A[0] = n0 * i0 + n1 * i2; A[1] = n0 * i1 + n1 * i3;
        A[2] = n2 * i0 + n3 * i2; A[3] = n2 * i1 + n3 * i3;
        aLearned = true;
    }

    /** floor displacement (m) for a front flow (vx, vz) in px. */
    private double mapX(double vx, double vz) { return aLearned ? A[0] * vx + A[1] * vz : frontScale() * vx; }
    private double mapZ(double vx, double vz) { return aLearned ? A[2] * vx + A[3] * vz : frontScale() * vz; }

    // ---------------- controls (phone buttons and PC commands share this) ----------------
    private Button bClear, bMode, bSave, bBack, bVio, bFront, bAr, bEval;
    private volatile boolean backOn = false;     // applied state (GL thread). Cameras start OFF: turned on from the PC (heat)
    private volatile boolean wantBack = false;   // requested state (UI / PC)

    private Button btn(LinearLayout row, android.view.View.OnClickListener l) {
        Button b = new Button(this);
        b.setTextSize(11);
        b.setOnClickListener(l);
        row.addView(b, new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f));
        return b;
    }

    private void refreshButtons() {
        bClear.setText("경로 지우기");
        recBtn.setText(wantRec ? "녹화 정지" : "녹화 시작");
        bMode.setText(scanner ? "모드: 스캐너" : "모드: 드론");
        bSave.setText("지도 저장");
        bBack.setText(wantBack ? "후면카메라 켬" : "후면카메라 끔");
        bVio.setText(useVio ? "후면VIO 켬" : "후면VIO 끔");
        bFront.setText(useFront ? "전면VO 켬" : "전면VO 끔");
        bAr.setText(useAruco ? "ArUco 켬" : "ArUco 끔");
        bEval.setText("측정 리셋");
    }

    /** Commands from the phone buttons or the PC viewer ("CMD name value" over TCP 8767). */
    private void command(String name, String val) {
        boolean on = val.equals("1");
        runOnUiThread(() -> {
            switch (name) {
                case "vio": useVio = on; resetEval = true; break;
                case "front": useFront = on; resetEval = true; break;
                case "imu": useImu = on; resetEval = true; break;
                case "calib": { double sec = 3; try { sec = Double.parseDouble(val); } catch (Exception ignored) { } front.startCalib(Math.max(0.5, Math.min(60, sec))); break; }
                case "dband": front.dband = on; break;
                case "bias": front.useBias = on; break;
                case "zupt": front.zupt = on; break;
                case "owngrav": front.ownGravity = on; break;
                case "hover": front.ctl.on = on; break;
                case "aruco": useAruco = on; resetEval = true; break;
                case "back": setBack(on); resetEval = true; break;
                case "frontcam": if (on) front.openCamera(); else front.closeCamera(); resetEval = true; break;
                case "cams": setBack(on); if (on) front.openCamera(); else front.closeCamera(); resetEval = true; break;
                case "reset": resetEval = true; pureVel[0] = pureVel[1] = pureVel[2] = 0; break;
                case "clear": resetOrigin = true; trail.clear(); break;
                case "scanner": scanner = on; break;
                case "savemap": saveMapReq = true; break;
                case "rec": if (wantBack) wantRec = on; break;
                default: return;
            }
            refreshButtons();
        });
    }

    /** Back camera on/off = ARCore session resume/pause, applied on the GL thread between frames (no lock, no UI blocking). */
    private void setBack(boolean on) { wantBack = on; }

    private void applyBack(Session s) {
        if (wantBack == backOn) return;
        try {
            if (!wantBack) { stopRec(); s.pause(); }
            else s.resume();
            backOn = wantBack;
        } catch (Exception e) {
            wantBack = backOn;
            final String msg = e.toString();
            runOnUiThread(() -> info.setText("후면 카메라 전환 실패: " + msg));
        }
    }

    // ---------------- recording (ARCore MP4 dataset: camera video + IMU, replayable) ----------------
    private void syncRec(Session s) {
        if (wantRec == recording) return;
        try {
            if (wantRec) {
                File dir = getExternalFilesDir(null);
                File f = new File(dir, "rec_" + new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date()) + ".mp4");
                RecordingConfig rc = new RecordingConfig(s).setMp4DatasetUri(Uri.fromFile(f)).setAutoStopOnPause(true);
                s.startRecording(rc);
                recPath = f.getAbsolutePath();
                recording = true;
            } else stopRec();
        } catch (Exception e) {
            wantRec = recording;
            recPath = "녹화 실패: " + e.getMessage();
        }
        runOnUiThread(this::refreshButtons);
    }

    private void stopRec() {
        if (!recording || session == null) return;
        try { session.stopRecording(); } catch (Exception ignored) { }
        recording = false;
        wantRec = false;
    }

    // ---------------- per-frame CSV log (/sdcard/Android/data/com.indoordrone.vio/files/log_*.csv) ----------------
    private void openLog() {
        try {
            File f = new File(getExternalFilesDir(null), "log_" + new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date()) + ".csv");
            log = new java.io.BufferedWriter(new java.io.FileWriter(f));
            log.write("ts_ns,vio_state,x,y,z,qx,qy,qz,qw,yaw_deg,src,tags,reproj_px,rec,vx,vy,vz,fvx,fvy,fvz,front_inliers,scale_m_per_px,"
                    + "ar_ok,ar_x,ar_y,ar_z,ar_ids,innov_m,gate,cam_x,cam_y,cam_z,err_m,rmse_m,flags" + "\n");
            logPath = f.getAbsolutePath();
        } catch (Exception e) { log = null; logPath = "로그 실패 " + e.getMessage(); }
    }

    private void closeLog() {
        try { if (log != null) log.close(); } catch (Exception ignored) { }
        log = null;
    }

    // ---------------- GL ----------------
    @Override public void onSurfaceCreated(GL10 gl, EGLConfig cfg) {
        GLES20.glClearColor(0, 0, 0, 1);
        int[] t = new int[1];
        GLES20.glGenTextures(1, t, 0);
        camTex = t[0];
        GLES20.glBindTexture(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, camTex);
        GLES20.glTexParameteri(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, GLES20.GL_TEXTURE_MIN_FILTER, GLES20.GL_LINEAR);
        GLES20.glTexParameteri(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, GLES20.GL_TEXTURE_MAG_FILTER, GLES20.GL_LINEAR);
        GLES20.glTexParameteri(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, GLES20.GL_TEXTURE_WRAP_S, GLES20.GL_CLAMP_TO_EDGE);
        GLES20.glTexParameteri(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, GLES20.GL_TEXTURE_WRAP_T, GLES20.GL_CLAMP_TO_EDGE);
        prog = link(
                "attribute vec2 p; attribute vec2 uv; varying vec2 v; void main(){ v=uv; gl_Position=vec4(p,0.,1.); }",
                "#extension GL_OES_EGL_image_external : require\nprecision mediump float; varying vec2 v; uniform samplerExternalOES t; void main(){ gl_FragColor=texture2D(t,v); }");
        aPos = GLES20.glGetAttribLocation(prog, "p");
        aTex = GLES20.glGetAttribLocation(prog, "uv");
        uTex = GLES20.glGetUniformLocation(prog, "t");
    }

    @Override public void onSurfaceChanged(GL10 gl, int w, int h) {
        GLES20.glViewport(0, 0, w, h);
        if (session != null) session.setDisplayGeometry(getWindowManager().getDefaultDisplay().getRotation(), w, h);
    }

    @Override public void onDrawFrame(GL10 gl) {
        GLES20.glClear(GLES20.GL_COLOR_BUFFER_BIT);
        Session s = session;
        if (s == null) return;
        applyBack(s);
        if (!backOn) {
            try { frontOnlyStep(); }
            catch (Exception e) { final String msg = e.toString(); runOnUiThread(() -> info.setText("후면 끔 처리 오류: " + msg)); }
            return;
        }
        try {
            s.setCameraTextureName(camTex);
            syncRec(s);
            Frame f = s.update();
            if (f.hasDisplayGeometryChanged())
                f.transformCoordinates2d(Coordinates2d.OPENGL_NORMALIZED_DEVICE_COORDINATES, quad,
                        Coordinates2d.TEXTURE_NORMALIZED, quadUv);
            drawBackground();
            onPose(f);
        } catch (Exception e) {
            final String msg = e.toString();
            runOnUiThread(() -> info.setText("오류: " + msg));
        }
    }

    /** Back camera off: attitude from the gyro (game rotation vector), horizontal position from the front-camera VO only. */
    private void frontOnlyStep() {
        long now = SystemClock.elapsedRealtime();
        long tns = SystemClock.elapsedRealtimeNanos();
        double[] fd = front.drain();
        float[] Rwd = front.worldFromDevice();
        if (!haveYawOff && Rwd != null) { yawOff = 0; haveYawOff = true; }   // never saw the floor frame: use the gyro frame as is
        double cy = Math.cos(yawOff), sy = Math.sin(yawOff);
        double[] vpx = {fd[0], fd[2], -fd[1]};
        double vx = vpx[0] * cy + vpx[2] * sy, vz = -vpx[0] * sy + vpx[2] * cy;
        double scale = frontScale();
        String src = "LOST";
        float[] q = lastQ;
        if (Rwd != null && haveYawOff) {
            double[][] conv = {{Rwd[0], Rwd[1], Rwd[2]}, {Rwd[6], Rwd[7], Rwd[8]}, {-Rwd[3], -Rwd[4], -Rwd[5]}};   // GRV Z-up -> Y-up
            double[][] ry = {{cy, 0, sy}, {0, 1, 0}, {-sy, 0, cy}};
            double[][] m = {{0, 1, 0}, {-1, 0, 0}, {0, 0, 1}};                                                  // device <- camGL
            double[] qq = ArucoTracker.matToQuat(FrontCam.mul(FrontCam.mul(ry, conv), m));
            q = new float[]{(float) qq[0], (float) qq[1], (float) qq[2], (float) qq[3]};
            src = "ATT_ONLY";
        }
        boolean fOk = useFront && fd[3] > 0 && haveYawOff && scale > 0 && Math.hypot(mapX(vx, vz), mapZ(vx, vz)) < 0.5;   // > 0.5 m in one frame = bad
        float[][] imuQ = front.drainImu();
        boolean imuPos = !fOk && useImu && haveYawOff;           // IMU position = integral of the IMU velocity (= integral of corrected accel)
        integratePure(imuQ, imuPos);
        if (fOk) {
            drPos[0] += mapX(vx, vz);
            drPos[2] += mapZ(vx, vz);
            src = "FRONT_VO";
        } else if (imuPos && imuQ.length > 0) {
            src = "IMU_ONLY";
        }
        if (fOk && fd[4] > 0) {
            frontVel[0] += 0.3f * ((float) (mapX(vx, vz) / fd[4]) - frontVel[0]);
            frontVel[1] = 0;
            frontVel[2] += 0.3f * ((float) (mapZ(vx, vz) / fd[4]) - frontVel[2]);
        }
        if (resetEval) { resetEval = false; errSq = errMax = dist = 0; errN = 0; errNow = -1; distPrev = null; }
        float x = drPos[0], yy = drPos[1], z = drPos[2];
        if (distPrev != null) dist += Math.sqrt((x - distPrev[0]) * (x - distPrev[0]) + (yy - distPrev[1]) * (yy - distPrev[1]) + (z - distPrev[2]) * (z - distPrev[2]));
        distPrev = new float[]{x, yy, z};
        Pose out = new Pose(new float[]{x, yy, z}, q);
        float[] nose = out.rotateVector(new float[]{-1, 0, 0});
        double yaw = Math.toDegrees(Math.atan2(-nose[0], -nose[2]));
        trail.add(x, z, (float) yaw);
        String flags = (useVio ? "V" : "v") + (useFront ? "F" : "f") + (useAruco ? "A" : "a") + "b" + (scanner ? "S" : "s") + "r" + (useImu ? "I" : "i") + (front.camOn ? "C" : "c");
        server.send(String.format(Locale.US, "%d,%s,%.4f,%.4f,%.4f,%.5f,%.5f,%.5f,%.5f,%.1f,%s,%d,%.2f,%d,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%d,%.5f,%.4f,%.4f,%.4f,%.3f,%s,%.1f,%.1f,%s,%s,%s\n",
                tns, "BACK_OFF", x, yy, z, q[0], q[1], q[2], q[3], yaw, src, 0, 0.0, 0,
                ("IMU_ONLY".equals(src) ? pureVel : frontVel)[0], ("IMU_ONLY".equals(src) ? pureVel : frontVel)[1], ("IMU_ONLY".equals(src) ? pureVel : frontVel)[2],
                frontVel[0], frontVel[1], frontVel[2], front.inliers, scale,
                -1.0, -1.0, -1.0, dist, flags, front.fps, 0.0f, "off", scaleMode(), front.status.replace(',', ' ').replace(' ', '_')));
        if (now - lastMapSend > 2000) { lastMapSend = now; server.send("MAP;" + aruco.mapString() + "\n"); }
        sendImu();
        if (now - lastUi < 66) return;
        lastUi = now;
        final String txt = String.format(Locale.US, "후면 카메라 끔 — 전면 VO만\n출처 %s  전면 %s  특징점 %d  %.0f fps  스케일 %.2f mm/px\nX %+7.3f  Z %+7.3f m  기수 %+6.1f°\n이동 %.2f m",
                src, front.status, front.inliers, front.fps, scale * 1000, x, z, yaw, dist);
        runOnUiThread(() -> info.setText(txt));   // phone screen is not watched: trail is not redrawn (PC viewer shows it)
    }

    private void drawBackground() {
        GLES20.glUseProgram(prog);
        GLES20.glActiveTexture(GLES20.GL_TEXTURE0);
        GLES20.glBindTexture(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, camTex);
        GLES20.glUniform1i(uTex, 0);
        quad.position(0);
        quadUv.position(0);
        GLES20.glVertexAttribPointer(aPos, 2, GLES20.GL_FLOAT, false, 0, quad);
        GLES20.glVertexAttribPointer(aTex, 2, GLES20.GL_FLOAT, false, 0, quadUv);
        GLES20.glEnableVertexAttribArray(aPos);
        GLES20.glEnableVertexAttribArray(aTex);
        GLES20.glDrawArrays(GLES20.GL_TRIANGLE_STRIP, 0, 4);
    }

    private static int link(String vs, String fs) {
        int p = GLES20.glCreateProgram();
        GLES20.glAttachShader(p, shader(GLES20.GL_VERTEX_SHADER, vs));
        GLES20.glAttachShader(p, shader(GLES20.GL_FRAGMENT_SHADER, fs));
        GLES20.glLinkProgram(p);
        return p;
    }

    private static int shader(int type, String src) {
        int s = GLES20.glCreateShader(type);
        GLES20.glShaderSource(s, src);
        GLES20.glCompileShader(s);
        return s;
    }

    // ---------------- pose math ----------------
    private static Pose poseFromMatrix(float[] m) {          // column-major rotation+translation -> Pose
        float r00 = m[0], r10 = m[1], r20 = m[2], r01 = m[4], r11 = m[5], r21 = m[6], r02 = m[8], r12 = m[9], r22 = m[10];
        float tr = r00 + r11 + r22, qw, qx, qy, qz;
        if (tr > 0) {
            float s = (float) Math.sqrt(tr + 1) * 2;
            qw = 0.25f * s; qx = (r21 - r12) / s; qy = (r02 - r20) / s; qz = (r10 - r01) / s;
        } else if (r00 > r11 && r00 > r22) {
            float s = (float) Math.sqrt(1 + r00 - r11 - r22) * 2;
            qw = (r21 - r12) / s; qx = 0.25f * s; qy = (r01 + r10) / s; qz = (r02 + r20) / s;
        } else if (r11 > r22) {
            float s = (float) Math.sqrt(1 + r11 - r00 - r22) * 2;
            qw = (r02 - r20) / s; qx = (r01 + r10) / s; qy = 0.25f * s; qz = (r12 + r21) / s;
        } else {
            float s = (float) Math.sqrt(1 + r22 - r00 - r11) * 2;
            qw = (r10 - r01) / s; qx = (r02 + r20) / s; qy = (r12 + r21) / s; qz = 0.25f * s;
        }
        return new Pose(new float[]{m[12], m[13], m[14]}, new float[]{qx, qy, qz, qw});
    }

    private static double yawOf(Pose p) {                   // rotation about Y
        float[] m = new float[16];
        p.toMatrix(m, 0);
        return Math.atan2(m[8] - m[2], m[0] + m[10]);
    }

    private static Pose yawPose(double yaw, float[] t) {
        return new Pose(t, new float[]{0, (float) Math.sin(yaw / 2), 0, (float) Math.cos(yaw / 2)});
    }

    // ---------------- per frame ----------------
    private void onPose(Frame f) {
        Camera cam = f.getCamera();
        TrackingState ts = cam.getTrackingState();
        boolean vio = ts == TrackingState.TRACKING && useVio;
        long now = SystemClock.elapsedRealtime();
        frames++;
        if (now - fpsT0 >= 1000) { fps = frames * 1000f / (now - fpsT0); frames = 0; fpsT0 = now; }

        Pose camPose = cam.getPose();                       // ARCore world, OpenGL camera axes (relative to CPU image)
        ArucoTracker.Result ar = null;
        try (Image img = f.acquireCameraImage()) {
            CameraIntrinsics ci = cam.getImageIntrinsics();
            float[] fl = ci.getFocalLength(), pp = ci.getPrincipalPoint();
            ar = aruco.detect(img, fl[0], fl[1], pp[0], pp[1]);
            if (frameServer.hasClients() && !jpgBusy && now - lastBackJpg > 90) {
                lastBackJpg = now;
                backNv21 = Yuv.toNv21(img, backNv21);
                final byte[] nv = backNv21.clone();
                final int w = img.getWidth(), h = img.getHeight();
                jpgBusy = true;
                jpgExec.execute(() -> { try { frameServer.send('B', Yuv.jpeg(nv, w, h, 60)); } finally { jpgBusy = false; } });
            }
        } catch (NotYetAvailableException ignored) {
        } catch (Exception e) {
            ar = null;
        }

        Pose arPose = ar != null && ar.ok ? poseFromMatrix(ar.floorFromCamGl) : null;
        Pose arRaw = arPose != null && !ar.grazing ? arPose : null;   // reference for the evaluation
        if (!useAruco) arPose = null;
        lastInnov = -1;
        gateState = !useAruco ? "off" : (arPose == null ? "none" : "ok");
        if (arPose != null && vio && haveCorr) {
            float[] pr = yawPose(corrYaw, corrT).compose(camPose).getTranslation();
            float[] at = arPose.getTranslation();
            lastInnov = Math.sqrt((at[0] - pr[0]) * (at[0] - pr[0]) + (at[1] - pr[1]) * (at[1] - pr[1]) + (at[2] - pr[2]) * (at[2] - pr[2]));
            boolean grazing = ar.grazing;                         // single tag seen > 60 deg off its normal
            if (lastInnov > GATE_M || grazing) {
                gateRejects++;
                if (gateRejects < 8 || grazing) { arPose = null; gateState = grazing ? "grazing" : "jump"; }
                else gateState = "reinit";              // 8 frames in a row disagree -> trust the tags
            } else gateRejects = 0;
        }
        if (arPose != null) {
            lastTagMs = now;
            if (vio) {
                Pose corr = arPose.compose(camPose.inverse());  // floor <- ARCore world
                double y = yawOf(corr);
                float[] t = corr.getTranslation();
                if (!haveCorr) { corrYaw = y; System.arraycopy(t, 0, corrT, 0, 3); haveCorr = true; }
                else {
                    double d = Math.atan2(Math.sin(y - corrYaw), Math.cos(y - corrYaw));
                    corrYaw += ALPHA * d;
                    for (int i = 0; i < 3; i++) corrT[i] += ALPHA * (t[i] - corrT[i]);
                }
            }
        }

        Pose out;
        String src;
        if (vio && haveCorr) { out = yawPose(corrYaw, corrT).compose(camPose); src = arPose != null ? "ARUCO+VIO" : "VIO"; }
        else if (arPose != null) { out = arPose; src = "ARUCO"; }
        else if (vio) {                                      // no tag yet: VIO relative to where tracking started
            float[] t = camPose.getTranslation();
            if (resetOrigin || origin == null) { origin = t.clone(); resetOrigin = false; }
            out = new Pose(new float[]{t[0] - origin[0], t[1] - origin[1], t[2] - origin[2]}, camPose.getRotationQuaternion());
            src = "VIO_LOCAL";
        } else { out = null; src = "LOST"; }

        // ---- front camera VO: yaw offset, scale learning, fallback dead-reckoning ----
        double[] fd = front.drain();                     // GRV world (Z up), pixel units
        float[] Rwd = front.worldFromDevice();
        double[] vpx = {fd[0], fd[2], -fd[1]};          // -> Y-up
        if (out != null && Rwd != null) {
            float[] devY = out.rotateVector(new float[]{-1, 0, 0});   // phone top edge (= drone nose) in floor frame
            double yF = Math.atan2(devY[0], devY[2]);
            double yG = Math.atan2(Rwd[1], -Rwd[4]);                 // device +Y in GRV world, Y-up: (R01, R21, -R11)
            double d = Math.atan2(Math.sin(yF - yG - yawOff), Math.cos(yF - yG - yawOff));
            if (!haveYawOff) { yawOff = yF - yG; haveYawOff = true; } else yawOff += 0.05 * d;
        }
        double cy = Math.cos(yawOff), sy = Math.sin(yawOff);
        double vx = vpx[0] * cy + vpx[2] * sy, vz = -vpx[0] * sy + vpx[2] * cy;   // floor frame, pixels (horizontal)
        long tns = f.getTimestamp();
        float dt = prevTs > 0 ? (tns - prevTs) * 1e-9f : 0;
        boolean frontOk = useFront && fd[3] > 0 && haveYawOff;
        if (vio && out != null && prevPos != null && dt > 0 && dt < 0.5) {
            float[] t = out.getTranslation();
            winDx += t[0] - prevPos[0]; winDz += t[2] - prevPos[2];
            winVx += vx; winVz += vz; winT += dt;
            if (winT >= 0.3) {                               // compare ARCore motion and front flow over the same ~0.3 s
                double vv = winVx * winVx + winVz * winVz;
                if (vv > 25 && winDx * winDx + winDz * winDz > 1e-4) addWindow(winVx, winVz, winDx, winDz);
                winDx = winDz = winVx = winVz = winT = 0;
            }
        } else { winDx = winDz = winVx = winVz = winT = 0; }
        double scale = frontScale();   // 0 = not learned yet
        double fdt = fd[4];                                  // front-camera time covered (its own timestamps)
        if (fdt > 0) {
            float a = 0.3f;
            frontVel[0] += a * ((float) (mapX(vx, vz) / fdt) - frontVel[0]);
            frontVel[1] = 0;
            frontVel[2] += a * ((float) (mapZ(vx, vz) / fdt) - frontVel[2]);
        }
        float[][] imuQ = front.drainImu();
        boolean frontPos = out == null && frontOk && scale > 0 && (haveCorr || !useVio);
        boolean imuPos = out == null && !frontPos && useImu && haveYawOff;
        integratePure(imuQ, imuPos);
        if (out != null) { System.arraycopy(out.getTranslation(), 0, drPos, 0, 3); lastQ = out.getRotationQuaternion(); }
        else if (frontPos) {
            drPos[0] += mapX(vx, vz); drPos[2] += mapZ(vx, vz);
            out = new Pose(drPos.clone(), lastQ);
            src = "FRONT_VO";
        } else if (imuPos && imuQ.length > 0) {
            out = new Pose(drPos.clone(), lastQ);
            src = "IMU_ONLY";
        }

        float x = 0, yy = 0, z = 0;
        double yaw = 0, tilt = 0;
        float[] q = {0, 0, 0, 1};
        if (out != null) {
            float[] t = out.getTranslation();
            x = t[0]; yy = t[1]; z = t[2];
            q = out.getRotationQuaternion();
            float[] nose = out.rotateVector(new float[]{-1, 0, 0});   // phone top edge = drone nose
            yaw = Math.toDegrees(Math.atan2(-nose[0], -nose[2]));     // 0 = facing forward (-Z, tag rows), + = left
            float[] up = out.rotateVector(new float[]{0, 0, 1});       // screen normal (front camera axis)
            tilt = Math.toDegrees(Math.acos(Math.max(-1, Math.min(1, up[1]))));
            trail.add(x, z, (float) yaw);
            if (prevPos != null && dt > 0 && dt < 0.5 && !"IMU_ONLY".equals(src) && !"FRONT_VO".equals(src)) {
                rawVel[0] = (x - prevPos[0]) / dt; rawVel[1] = (yy - prevPos[1]) / dt; rawVel[2] = (z - prevPos[2]) / dt;
            }
            if ("IMU_ONLY".equals(src)) System.arraycopy(pureVel, 0, vel, 0, 3);   // IMU mode: show the IMU velocity itself
            else if (prevPos != null && dt > 0 && dt < 0.5) {
                float a = 0.3f;
                vel[0] += a * ((x - prevPos[0]) / dt - vel[0]);
                vel[1] += a * ((yy - prevPos[1]) / dt - vel[1]);
                vel[2] += a * ((z - prevPos[2]) / dt - vel[2]);
            }
            prevPos = new float[]{x, yy, z};
            if (tns != prevTs && !"IMU_ONLY".equals(src) && !"FRONT_VO".equals(src)) {   // measured altitude, new camera frame only
                long boot = SystemClock.elapsedRealtimeNanos(), fT = tns;
                if (Math.abs(boot - fT) > 1_000_000_000L) fT += boot - System.nanoTime();   // ARCore time may be CLOCK_MONOTONIC
                front.ctl.setAlt(yy, vel[1], fT, boot);
            }
        }
        // ---- evaluation: estimate (without ArUco correction) vs raw ArUco pose ----
        if (resetEval) { resetEval = false; errSq = errMax = dist = 0; errN = 0; errNow = -1; distPrev = null; }
        if (out != null) {
            if (distPrev != null) dist += Math.sqrt((x - distPrev[0]) * (x - distPrev[0]) + (yy - distPrev[1]) * (yy - distPrev[1]) + (z - distPrev[2]) * (z - distPrev[2]));
            distPrev = new float[]{x, yy, z};
        }
        errNow = -1;
        if (!useAruco && arRaw != null && out != null) {
            float[] at = arRaw.getTranslation();
            errNow = Math.sqrt((x - at[0]) * (x - at[0]) + (yy - at[1]) * (yy - at[1]) + (z - at[2]) * (z - at[2]));
            errSq += errNow * errNow; errN++; errMax = Math.max(errMax, errNow);
        }
        double rmse = errN > 0 ? Math.sqrt(errSq / errN) : -1;
        String flags = (useVio ? "V" : "v") + (useFront ? "F" : "f") + (useAruco ? "A" : "a") + "B" + (scanner ? "S" : "s") + (recording ? "R" : "r") + (useImu ? "I" : "i") + (front.camOn ? "C" : "c");
        prevTs = tns;
        if (arPose != null) lastArAccept = now;
        // scanner mode: add tags that are not in the map yet (only while the pose is tag-corrected recently)
        if (scanner && out != null && vio && haveCorr && now - lastArAccept < 2000) {
            float[] m = new float[16];
            out.toMatrix(m, 0);
            String added = aruco.observeUnknown(m);
            if (!added.isEmpty()) mapMsg = "지도에 추가: " + added;
        }
        if (saveMapReq) {
            saveMapReq = false;
            try { aruco.save(mapFile); mapMsg = "저장함: " + mapFile.getAbsolutePath(); }
            catch (Exception e) { mapMsg = "저장 실패: " + e.getMessage(); }
        }
        if (now - lastMapSend > 2000) { lastMapSend = now; server.send("MAP;" + aruco.mapString() + "\n"); }
        sendImu();
        if (out == null) prevPos = null;
        int tags = ar != null ? ar.tags : 0;
        double rep = ar != null ? ar.reprojPx : 0;
        server.send(String.format(Locale.US, "%d,%s,%.4f,%.4f,%.4f,%.5f,%.5f,%.5f,%.5f,%.1f,%s,%d,%.2f,%d,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%d,%.5f,%.4f,%.4f,%.4f,%.3f,%s,%.1f,%.1f,%s,%s,%s\n",
                tns, ts.name(), x, yy, z, q[0], q[1], q[2], q[3], yaw, src, tags, rep, recording ? 1 : 0,
                vel[0], vel[1], vel[2], frontVel[0], frontVel[1], frontVel[2], front.features, scale,
                errNow, rmse, errN > 0 ? errMax : -1, dist, flags, front.fps, fps, gateState, scaleMode(), front.status.replace(',', ' ').replace(' ', '_')));
        if (log != null) {
            try {
                float[] at = arRaw != null ? arRaw.getTranslation() : new float[3];
                float[] ct = camPose.getTranslation();
                log.write(String.format(Locale.US, "%d,%s,%.4f,%.4f,%.4f,%.5f,%.5f,%.5f,%.5f,%.1f,%s,%d,%.2f,%d,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%d,%.6f,%d,%.4f,%.4f,%.4f,%s,%.3f,%s,%.4f,%.4f,%.4f,%.4f,%.4f,%s\n",
                        tns, ts.name(), x, yy, z, q[0], q[1], q[2], q[3], yaw, src, tags, rep, recording ? 1 : 0,
                        vel[0], vel[1], vel[2], frontVel[0], frontVel[1], frontVel[2], front.inliers, scale,
                        arRaw != null ? 1 : 0, at[0], at[1], at[2], ar != null && ar.ok ? ar.ids.replace(' ', ';') : "",
                        lastInnov, gateState, ct[0], ct[1], ct[2], errNow, rmse, flags));
                if (now - lastFlush > 1000) { log.flush(); lastFlush = now; }
            } catch (Exception ignored) { }
        }

        if (now - lastUi < 66) return;
        lastUi = now;
        final String txt = String.format(Locale.US,
                "출처  %s   VIO %s%s\n전면 %s  특징점 %d  %.0f fps  스케일 %.2f mm/px\n태그  %d개 [%s]  재투영 %.2f px  게이트 %s\nX  %+7.3f m  (오른쪽 +)\n고도 %+6.3f m  (태그면 기준)\nZ  %+7.3f m  (뒤 +, 앞 = -)\n기수 %+6.1f° (폰 윗변, 0=앞)  화면 기울기 %.0f°   %.0f fps\n평가 [%s] %s\n%s",
                src, ts.name(), vio ? "" : " (" + cam.getTrackingFailureReason().name() + ")",
                front.status, front.inliers, front.fps, scale * 1000,
                tags, ar != null && ar.ok ? ar.ids : "-", rep, gateState, x, yy, z, yaw, tilt, fps,
                flags, useAruco ? "ArUco 보정을 끄면 태그 대비 오차를 잽니다"
                        : (errN > 0 ? String.format(Locale.US, "오차 %s  RMSE %.1f cm  최대 %.1f cm  (%d회)  이동 %.2f m  RMSE/이동 %.1f%%",
                                errNow >= 0 ? String.format(Locale.US, "%.1f cm", errNow * 100) : "-", rmse * 100, errMax * 100, errN, dist,
                                dist > 0.05 ? rmse / dist * 100 : 0) : "태그가 보일 때 오차를 잽니다  이동 " + String.format(Locale.US, "%.2f m", dist)),
                (recording ? "● 녹화 중 " + recPath : (recPath.startsWith("녹화 실패") ? recPath : ""))
                        + "\n" + (scanner ? "[스캐너] " : "[드론] ") + mapMsg
                        + (scanner && !aruco.pendingString().isEmpty() ? "\n학습 중: " + aruco.pendingString() : ""));
        runOnUiThread(() -> info.setText(txt));   // phone screen is not watched: trail is not redrawn (PC viewer shows it)
    }
}
