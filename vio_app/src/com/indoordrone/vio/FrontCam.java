package com.indoordrone.vio;

import android.content.Context;
import android.graphics.ImageFormat;
import android.graphics.Rect;
import android.hardware.Sensor;
import android.hardware.SensorEvent;
import android.hardware.SensorEventListener;
import android.hardware.SensorManager;
import android.hardware.camera2.CameraCaptureSession;
import android.hardware.camera2.CameraCharacteristics;
import android.hardware.camera2.CameraDevice;
import android.hardware.camera2.CameraManager;
import android.hardware.camera2.CaptureRequest;
import android.media.Image;
import android.media.ImageReader;
import android.os.Handler;
import android.os.HandlerThread;
import android.util.Range;

import org.opencv.core.CvType;
import org.opencv.core.Mat;
import org.opencv.core.MatOfByte;
import org.opencv.core.MatOfFloat;
import org.opencv.core.MatOfPoint;
import org.opencv.core.MatOfPoint2f;
import org.opencv.core.Point;
import org.opencv.imgproc.Imgproc;
import org.opencv.video.Video;

import java.nio.ByteBuffer;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;

/**
 * Front (screen-side) camera, opened with Camera2 next to ARCore's back camera.
 * Visual odometry on the ceiling: KLT feature flow, rotation removed with the game-rotation-vector (gyro),
 * the remaining (translational) flow is turned into a direction in the gravity-aligned GRV world frame.
 * Units are pixels; MainActivity learns the pixel->metre scale (ceiling distance / focal) from ARCore while it tracks.
 * Also sends JPEG previews ('F') to the FrameServer.
 */
public class FrontCam implements SensorEventListener {
    public static final int W = 640, H = 480;

    private final Context ctx;
    private final FrameServer frames;
    private HandlerThread thread, sensThread;
    public volatile long lastAccTs;     // timestamp of the newest accel sample (for the delay readout)
    public final HoverCtl ctl = new HoverCtl();   // hover motor-thrust computation, ticked on every attitude sample
    private Handler handler;
    private CameraDevice dev;
    private CameraCaptureSession sess;
    private ImageReader reader;
    private SensorManager sm;

    public volatile String status = "꺼짐";
    public volatile int features;
    public volatile int inliers;
    public volatile float fps;

    // intrinsics (scaled to W x H) and camera<-device rotation (OpenCV camera axes)
    private double fx = 500, fy = 500, cx = W / 2.0, cy = H / 2.0;

    public double fx() { return fx; }
    private double[][] Rcd = {{0, 1, 0}, {1, 0, 0}, {0, 0, 1}};   // fallback guess, replaced by LENS_POSE_ROTATION
    private boolean poseFromHal;

    // gravity-aligned world <- device rotation (game rotation vector, no magnetometer), timestamped ring buffer
    private final float[] Rwd = new float[9];
    private boolean haveRot;
    private static final int RB = 256;
    private final long[] rotT = new long[RB];
    private final float[][] rotM = new float[RB][9];
    private int rotN;

    // accumulated translational flow direction in GRV world (pixel units), consumed by the GL thread
    private final double[] acc = new double[3];
    private int accN;
    private double accDt;                 // seconds of front-camera time covered by acc
    private long prevImgT;

    private Mat prev;
    private MatOfPoint2f prevPts;
    private double[][] prevRwd;
    private byte[] nv21;
    private int frameNo;
    private long fpsT0;
    private int fpsN;

    public FrontCam(Context ctx, FrameServer frames) { this.ctx = ctx; this.frames = frames; }

    /** Returns sum of flow-direction vectors (GRV world, Z up, pixel units) since the last call, and the count. */
    public synchronized double[] drain() {
        double[] r = {acc[0], acc[1], acc[2], accN, accDt};
        acc[0] = acc[1] = acc[2] = 0;
        accN = 0;
        accDt = 0;
        return r;
    }

    public synchronized float[] worldFromDevice() { return haveRot ? Rwd.clone() : null; }

    public boolean poseFromHal() { return poseFromHal; }

    public void start() {
        sm = (SensorManager) ctx.getSystemService(Context.SENSOR_SERVICE);
        Sensor grv = sm.getDefaultSensor(Sensor.TYPE_GAME_ROTATION_VECTOR);
        thread = new HandlerThread("front-cam");
        thread.start();
        handler = new Handler(thread.getLooper());
        // sensors get their own thread: on the camera thread they queued up behind the KLT image work (= delay)
        sensThread = new HandlerThread("imu-sensors", android.os.Process.THREAD_PRIORITY_URGENT_AUDIO);
        sensThread.start();
        Handler sh = new Handler(sensThread.getLooper());
        if (grv != null) sm.registerListener(this, grv, SensorManager.SENSOR_DELAY_FASTEST, sh);
        Sensor lin = sm.getDefaultSensor(Sensor.TYPE_LINEAR_ACCELERATION);
        if (lin != null) sm.registerListener(this, lin, SensorManager.SENSOR_DELAY_FASTEST, sh);
        Sensor acc = sm.getDefaultSensor(Sensor.TYPE_ACCELEROMETER), gyr = sm.getDefaultSensor(Sensor.TYPE_GYROSCOPE);
        if (acc != null) sm.registerListener(this, acc, SensorManager.SENSOR_DELAY_FASTEST, sh);
        if (gyr != null) sm.registerListener(this, gyr, SensorManager.SENSOR_DELAY_FASTEST, sh);   // fast: rate damping of the hover controller
        status = "꺼짐 (PC에서 켜기)";
    }

    /** Camera is opened only on request (PC "전면 카메라" on): it heats the phone. Sensors run regardless. */
    public volatile boolean camOn;

    public synchronized void openCamera() {
        if (camOn || handler == null) return;
        camOn = true;
        try {
            CameraManager cm = (CameraManager) ctx.getSystemService(Context.CAMERA_SERVICE);
            String id = null;
            for (String c : cm.getCameraIdList()) {
                Integer f = cm.getCameraCharacteristics(c).get(CameraCharacteristics.LENS_FACING);
                if (f != null && f == CameraCharacteristics.LENS_FACING_FRONT) { id = c; break; }
            }
            if (id == null) { status = "전면 카메라 없음"; return; }
            CameraCharacteristics ch = cm.getCameraCharacteristics(id);
            readCalibration(ch);
            reader = ImageReader.newInstance(W, H, ImageFormat.YUV_420_888, 3);
            reader.setOnImageAvailableListener(this::onImage, handler);
            final String camId = id;
            cm.openCamera(camId, new CameraDevice.StateCallback() {
                @Override public void onOpened(CameraDevice d) { dev = d; startSession(); }
                @Override public void onDisconnected(CameraDevice d) { status = "끊김 (다른 앱이 사용?)"; d.close(); }
                @Override public void onError(CameraDevice d, int e) { status = "열기 실패 " + e + " (동시 사용 미지원일 수 있음)"; d.close(); }
            }, handler);
            status = "여는 중";
        } catch (SecurityException e) {
            status = "권한 없음";
        } catch (Exception e) {
            status = "오류 " + e.getMessage();
        }
    }

    private void readCalibration(CameraCharacteristics ch) {
        Rect aa = ch.get(CameraCharacteristics.SENSOR_INFO_ACTIVE_ARRAY_SIZE);
        float[] k = ch.get(CameraCharacteristics.LENS_INTRINSIC_CALIBRATION);
        if (k != null && aa != null && k[0] > 0) {
            double sx = (double) W / aa.width(), sy = (double) H / aa.height();
            fx = k[0] * sx; fy = k[1] * sy; cx = k[2] * sx; cy = k[3] * sy;
        } else {
            float[] fl = ch.get(CameraCharacteristics.LENS_INFO_AVAILABLE_FOCAL_LENGTHS);
            android.util.SizeF ss = ch.get(CameraCharacteristics.SENSOR_INFO_PHYSICAL_SIZE);
            if (fl != null && ss != null) { fx = fy = fl[0] / ss.getWidth() * W; }
        }
        if (fx < 150 || fx > 3000 || fy < 150 || fy > 3000) {         // bogus HAL intrinsics -> physical focal length
            float[] fl = ch.get(CameraCharacteristics.LENS_INFO_AVAILABLE_FOCAL_LENGTHS);
            android.util.SizeF ss = ch.get(CameraCharacteristics.SENSOR_INFO_PHYSICAL_SIZE);
            fx = fy = (fl != null && ss != null && ss.getWidth() > 0) ? fl[0] / ss.getWidth() * W : 0.8 * W;
            if (fx < 150 || fx > 3000) fx = fy = 0.8 * W;
            cx = W / 2.0; cy = H / 2.0;
        }
        float[] q = ch.get(CameraCharacteristics.LENS_POSE_ROTATION);   // x, y, z, w : device(sensor) -> camera
        if (q != null && q.length == 4) {
            Rcd = quatToMat(q[0], q[1], q[2], q[3]);
            poseFromHal = true;
        }
    }

    static double[][] quatToMat(double x, double y, double z, double w) {
        return new double[][]{
                {1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)},
                {2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)},
                {2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)}};
    }

    @SuppressWarnings("deprecation")
    private void startSession() {
        try {
            dev.createCaptureSession(Collections.singletonList(reader.getSurface()), new CameraCaptureSession.StateCallback() {
                @Override public void onConfigured(CameraCaptureSession s) {
                    sess = s;
                    try {
                        CaptureRequest.Builder b = dev.createCaptureRequest(CameraDevice.TEMPLATE_PREVIEW);
                        b.addTarget(reader.getSurface());
                        b.set(CaptureRequest.CONTROL_AE_TARGET_FPS_RANGE, new Range<>(30, 30));
                        s.setRepeatingRequest(b.build(), null, handler);
                        status = "동작 중";
                    } catch (Exception e) { status = "요청 실패 " + e.getMessage(); }
                }
                @Override public void onConfigureFailed(CameraCaptureSession s) { status = "세션 실패 (동시 사용 미지원일 수 있음)"; }
            }, handler);
        } catch (Exception e) { status = "세션 오류 " + e.getMessage(); }
    }

    public synchronized void closeCamera() {
        try { if (sess != null) sess.close(); } catch (Exception ignored) { }
        try { if (dev != null) dev.close(); } catch (Exception ignored) { }
        try { if (reader != null) reader.close(); } catch (Exception ignored) { }
        sess = null; dev = null; reader = null;
        prev = null; prevPts = null; prevRwd = null; prevImgT = 0;
        camOn = false;
        features = inliers = 0;
        fps = 0;
        status = "꺼짐 (PC에서 켜기)";
    }

    public void stop() {
        closeCamera();
        if (sm != null) sm.unregisterListener(this);
        if (thread != null) thread.quitSafely();
        if (sensThread != null) sensThread.quitSafely();
        sess = null; dev = null; reader = null;
        status = "꺼짐";
    }

    // ---------------- rotation vector ----------------
    // linear acceleration (gravity removed) rotated into the GRV world: {ax, ay, az, dt}
    private final java.util.ArrayList<float[]> imuQ = new java.util.ArrayList<>();
    private long lastAccT;

    public synchronized float[][] drainImu() {
        float[][] r = imuQ.toArray(new float[0][]);
        imuQ.clear();
        return r;
    }

    // latest raw values for the PC viewer (device axes: x right, y up/top edge, z out of the screen)
    public final float[] rawAcc = new float[3], rawGyro = new float[3], rawLin = new float[3];

    // stillness calibration: hold the phone still for N s, the largest |accel| seen per axis becomes the deadband
    // and the velocity integrated while still, divided by the time (= mean acceleration), becomes a bias that is subtracted
    public final float[] thresh = new float[3], bias = new float[3];
    private final float[] calibMax = new float[3];
    private final double[] calibVel = new double[3];
    private double calibT;
    private long calibPrevT;
    private volatile long calibEnd;
    private long calibLen;
    public volatile int calibPhase;        // 0 idle, 1 = measuring bias, 2 = measuring +-max after bias removal
    public volatile boolean dband = true, useBias = true, zupt = true;
    public volatile int calibGen;          // +1 each time a calibration finishes (the phone was still: velocity = 0)
    public final float[] corrLin = new float[3];   // accel after bias + deadband (device axes)
    private double stillT;                 // how long all axes have stayed inside the deadband

    /** Phase 1 (N s still): bias = integrated velocity / N. Phase 2 (next N s still): thresh = max |accel - bias|. */
    public synchronized void startCalib(double seconds) {
        for (int k = 0; k < 3; k++) { calibMax[k] = 0; calibVel[k] = 0; }
        calibT = 0;
        calibPrevT = 0;
        calibLen = (long) (seconds * 1e9);
        calibPhase = 1;
        calibEnd = android.os.SystemClock.elapsedRealtimeNanos() + calibLen;
    }

    public double calibRemaining() {      // seconds left in the current phase
        long e = calibEnd;
        return e > 0 ? Math.max(0, (e - android.os.SystemClock.elapsedRealtimeNanos()) * 1e-9) : 0;
    }

    // gravity-free acceleration source: own = raw accelerometer minus gravity from the gyro attitude (no filter lag),
    // otherwise Android's TYPE_LINEAR_ACCELERATION (a fused virtual sensor that lags)
    public volatile boolean ownGravity = true;
    private static final float G = SensorManager.GRAVITY_EARTH;

    @Override public void onSensorChanged(SensorEvent e) {
        int type = e.sensor.getType();
        if (type == Sensor.TYPE_ACCELEROMETER) {
            System.arraycopy(e.values, 0, rawAcc, 0, 3);
            lastAccTs = e.timestamp;
            if (ownGravity) {
                float[] l;
                synchronized (this) {
                    if (!haveRot) return;
                    l = new float[]{e.values[0] - Rwd[6] * G, e.values[1] - Rwd[7] * G, e.values[2] - Rwd[8] * G};   // a - R^T g
                }
                System.arraycopy(l, 0, rawLin, 0, 3);
                processLin(l, e.timestamp);
            }
            return;
        }
        if (type == Sensor.TYPE_GYROSCOPE) { System.arraycopy(e.values, 0, rawGyro, 0, 3); return; }
        if (type == Sensor.TYPE_LINEAR_ACCELERATION) {
            if (!ownGravity) { System.arraycopy(e.values, 0, rawLin, 0, 3); processLin(e.values, e.timestamp); }
            return;
        }
        float[] rc = null;
        synchronized (this) {
            SensorManager.getRotationMatrixFromVector(Rwd, e.values);
            haveRot = true;
            int k = rotN % RB;
            rotT[k] = e.timestamp;
            System.arraycopy(Rwd, 0, rotM[k], 0, 9);
            rotN++;
            if (ctl.on) rc = Rwd.clone();
        }
        ctl.tick(rc, rawGyro.clone(), e.timestamp);
    }

    private synchronized void processLin(float[] v, long ts) {
        if (calibEnd > 0) {
            if (ts < calibEnd) {
                if (calibPhase == 1) {
                    float cdt = calibPrevT > 0 ? (ts - calibPrevT) * 1e-9f : 0;
                    calibPrevT = ts;
                    for (int k = 0; k < 3; k++) calibVel[k] += v[k] * cdt;   // velocity piling up while still
                    calibT += cdt;
                } else {
                    for (int k = 0; k < 3; k++) calibMax[k] = Math.max(calibMax[k], Math.abs(v[k] - bias[k]));
                }
            } else if (calibPhase == 1) {
                for (int k = 0; k < 3; k++) bias[k] = calibT > 0 ? (float) (calibVel[k] / calibT) : 0;
                calibPhase = 2;
                calibEnd = ts + calibLen;
            } else {
                System.arraycopy(calibMax, 0, thresh, 0, 3);
                calibGen++;
                calibPhase = 0;
                calibEnd = 0;
            }
        }
        float dt = lastAccT > 0 ? (ts - lastAccT) * 1e-9f : 0;
        lastAccT = ts;
        if (!haveRot || dt <= 0 || dt > 0.1f) return;
        float ax = v[0], ay = v[1], az = v[2];
        if (useBias) { ax -= bias[0]; ay -= bias[1]; az -= bias[2]; }
        if (dband) {                                   // below the stillness maximum = noise -> 0
            if (Math.abs(ax) <= thresh[0]) ax = 0;
            if (Math.abs(ay) <= thresh[1]) ay = 0;
            if (Math.abs(az) <= thresh[2]) az = 0;
        }
        corrLin[0] = ax; corrLin[1] = ay; corrLin[2] = az;
        boolean calibrated = thresh[0] + thresh[1] + thresh[2] > 0;
        stillT = (calibrated && ax == 0 && ay == 0 && az == 0) ? stillT + dt : 0;
        float still = (zupt && stillT >= 0.3) ? 1 : 0;      // 0.3 s inside the deadband -> standing still
        imuQ.add(new float[]{Rwd[0] * ax + Rwd[1] * ay + Rwd[2] * az, Rwd[3] * ax + Rwd[4] * ay + Rwd[5] * az,
                Rwd[6] * ax + Rwd[7] * ay + Rwd[8] * az, dt, still});
        if (imuQ.size() > 4000) imuQ.subList(0, 2000).clear();
    }

    @Override public void onAccuracyChanged(Sensor s, int a) { }

    // ---------------- frames ----------------
    private void onImage(ImageReader r) {
        Image img = r.acquireLatestImage();
        if (img == null) return;
        try {
            long now = android.os.SystemClock.elapsedRealtime();
            fpsN++;
            if (now - fpsT0 >= 1000) { fps = fpsN * 1000f / (now - fpsT0); fpsN = 0; fpsT0 = now; }
            if (frames.hasClients() && (frameNo++ % 3) == 0) {
                nv21 = Yuv.toNv21(img, nv21);
                frames.send('F', Yuv.jpeg(nv21, W, H, 60));
            }
            Image.Plane p = img.getPlanes()[0];
            Mat gray = new Mat(H, W, CvType.CV_8UC1);
            ByteBuffer bb = p.getBuffer();
            int rs = p.getRowStride();
            byte[] row = new byte[W];
            for (int y = 0; y < H; y++) { bb.position(y * rs); bb.get(row, 0, W); gray.put(y, 0, row); }
            track(gray, img.getTimestamp());
        } catch (Exception e) {
            status = "처리 오류 " + e.getMessage();
        } finally {
            img.close();
        }
    }

    /** Rotation sample closest to t (same clock as the camera timestamp: elapsedRealtimeNanos). */
    private double[][] rwdAt(long t) {
        synchronized (this) {
            if (!haveRot) return null;
            int n = Math.min(rotN, RB), best = (rotN - 1) % RB;
            long bd = Long.MAX_VALUE;
            for (int i = 0; i < n; i++) {
                long d = Math.abs(rotT[i] - t);
                if (d < bd) { bd = d; best = i; }
            }
            if (bd > 50_000_000L) return null;   // no sample within 50 ms -> skip this frame
            float[] m = rotM[best];
            return new double[][]{{m[0], m[1], m[2]}, {m[3], m[4], m[5]}, {m[6], m[7], m[8]}};
        }
    }

    private void track(Mat gray, long imgT) {
        // camera timestamps may be CLOCK_MONOTONIC (timestamp source UNKNOWN) while sensor events use elapsedRealtimeNanos
        long boot = android.os.SystemClock.elapsedRealtimeNanos();
        if (Math.abs(boot - imgT) > 1_000_000_000L) imgT += boot - System.nanoTime();
        double[][] Rw = rwdAt(imgT);
        double frameDt = prevImgT > 0 ? (imgT - prevImgT) * 1e-9 : 0;
        prevImgT = imgT;
        if (prev == null || prevPts == null || prevPts.rows() < 40 || Rw == null || prevRwd == null) {
            reseed(gray, Rw);
            return;
        }
        MatOfPoint2f next = new MatOfPoint2f();
        MatOfByte st = new MatOfByte();
        MatOfFloat err = new MatOfFloat();
        Video.calcOpticalFlowPyrLK(prev, gray, prevPts, next, st, err);
        Point[] a = prevPts.toArray(), b = next.toArray();
        byte[] ok = st.toArray();

        // rotation between frames in camera axes: x_k = Rcd * Rwd_k^T * Rwd_{k-1} * Rcd^T * x_{k-1}
        double[][] Rrel = mul(mul(Rcd, mul(transpose(Rw), prevRwd)), transpose(Rcd));
        List<Double> du = new ArrayList<>(), dv = new ArrayList<>();
        List<Point> keep = new ArrayList<>();
        for (int i = 0; i < a.length; i++) {
            if (ok[i] == 0) continue;
            double[] ray = {(a[i].x - cx) / fx, (a[i].y - cy) / fy, 1};
            double[] q = mulv(Rrel, ray);
            if (q[2] <= 1e-6) continue;
            double pu = fx * q[0] / q[2] + cx, pv = fy * q[1] / q[2] + cy;
            du.add(b[i].x - pu);
            dv.add(b[i].y - pv);
            if (b[i].x >= 0 && b[i].y >= 0 && b[i].x < W && b[i].y < H) keep.add(b[i]);
        }
        features = keep.size();
        if (du.size() >= 15 && frameDt > 0 && frameDt < 0.2) {
            double mu0 = median(du), mv0 = median(dv);
            List<Double> dev = new ArrayList<>();
            for (int i = 0; i < du.size(); i++) dev.add(Math.hypot(du.get(i) - mu0, dv.get(i) - mv0));
            double gate = 3 * 1.4826 * median(dev) + 0.5;           // robust: drop points beyond 3 MAD
            double su = 0, sv = 0;
            int ni = 0;
            for (int i = 0; i < du.size(); i++) {
                if (dev.get(i) <= gate) { su += du.get(i); sv += dv.get(i); ni++; }
            }
            if (ni < 12) { prev = gray; prevRwd = Rw; prevPts = null; return; }
            double mu = su / ni, mv = sv / ni;
            inliers = ni;
            // static ceiling point moves opposite to the camera: t_cam ~ -flow (scale = depth / focal, learned later)
            double[] tCam = {-mu, -mv, 0};
            double[] tDev = mulv(transpose(Rcd), tCam);
            double[] tW = mulv(Rw, tDev);
            synchronized (this) { acc[0] += tW[0]; acc[1] += tW[1]; acc[2] += tW[2]; accN++; accDt += frameDt; }
        }
        prev = gray;
        prevRwd = Rw;
        if (keep.size() < 40) reseed(gray, Rw);
        else { prevPts = new MatOfPoint2f(); prevPts.fromList(keep); }
    }

    private void reseed(Mat gray, double[][] Rw) {
        MatOfPoint c = new MatOfPoint();
        Imgproc.goodFeaturesToTrack(gray, c, 200, 0.01, 12);
        prevPts = new MatOfPoint2f(c.toArray());
        prev = gray;
        prevRwd = Rw;
        features = prevPts.rows();
    }

    private static double median(List<Double> v) {
        Double[] a = v.toArray(new Double[0]);
        Arrays.sort(a);
        return a[a.length / 2];
    }

    static double[][] transpose(double[][] m) {
        double[][] t = new double[3][3];
        for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) t[i][j] = m[j][i];
        return t;
    }

    static double[][] mul(double[][] a, double[][] b) {
        double[][] c = new double[3][3];
        for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) for (int k = 0; k < 3; k++) c[i][j] += a[i][k] * b[k][j];
        return c;
    }

    static double[] mulv(double[][] a, double[] v) {
        return new double[]{a[0][0] * v[0] + a[0][1] * v[1] + a[0][2] * v[2],
                a[1][0] * v[0] + a[1][1] * v[1] + a[1][2] * v[2],
                a[2][0] * v[0] + a[2][1] * v[1] + a[2][2] * v[2]};
    }
}
