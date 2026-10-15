package com.indoordrone.vio;

import android.media.Image;

import org.json.JSONArray;
import org.json.JSONObject;
import org.opencv.calib3d.Calib3d;
import org.opencv.core.CvType;
import org.opencv.core.Mat;
import org.opencv.core.MatOfDouble;
import org.opencv.core.MatOfPoint2f;
import org.opencv.core.MatOfPoint3f;
import org.opencv.core.Point;
import org.opencv.core.Point3;
import org.opencv.objdetect.ArucoDetector;
import org.opencv.objdetect.Objdetect;

import java.io.File;
import java.io.FileWriter;
import java.nio.ByteBuffer;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.TreeMap;

/**
 * ArUco tags -> camera pose in the floor frame (X right, Y up, Z toward the viewer; same axes as ARCore world).
 *
 * Tag placement comes from a tag map (tagmap.json: per id centre + rotation floor<-tag, tag frame = OpenCV marker frame:
 * x right, y up on the printed image, z out of the printed face). Tags can lie on the floor, walls or anything.
 * Without a map file the old floor-grid rule is used: id i at column i % COLS, row i / COLS, 0.5 m apart, printed side up,
 * top edge toward -Z, ids 0..GRID_COUNT-1.
 *
 * Mapping (scanner mode): tags that are seen but not in the map get their pose estimated from the current fused camera
 * pose; after MAP_MIN_OBS consistent views they join the map and can anchor the pose themselves.
 */
public class ArucoTracker {
    public static final int DICT = Objdetect.DICT_4X4_50;
    public static final double DEFAULT_TAG_SIZE = 0.15;
    public static final double SPACING = 0.50;
    public static final int COLS = 6;
    public static final int GRID_COUNT = 12;
    public static final double MIN_SIDE_PX = 24;
    public static final double GRAZING_COS = 0.5;   // view direction more than 60 deg off the tag normal = grazing
    public static final int MAP_MIN_OBS = 15;
    public static final double MAP_MIN_SIDE_PX = 40;

    /** floor <- tag rotation (row-major 3x3) and centre. */
    public static class TagPose {
        public final double[][] R;
        public final double[] c;
        TagPose(double[][] R, double[] c) { this.R = R; this.c = c; }
    }

    public static class Result {
        public boolean ok;
        public int tags;
        public boolean grazing;
        public double reprojPx;
        public float[] floorFromCamGl = new float[16];   // column-major 4x4
        public String ids = "";
        public String unknownIds = "";
    }

    private final ArucoDetector det;
    private final Map<Integer, TagPose> map = new TreeMap<>();
    private boolean fromFile;
    public double tagSize = DEFAULT_TAG_SIZE;

    // last frame's detections (for mapping)
    private final List<Integer> lastIds = new ArrayList<>();
    private final List<double[]> lastCorners = new ArrayList<>();   // 8 numbers: u0,v0..u3,v3
    private double lfx, lfy, lcx, lcy;

    // mapping accumulators: id -> {sum cx, cy, cz, sum q (4), n}
    private final Map<Integer, double[]> acc = new HashMap<>();

    private byte[] buf;
    private Mat gray;

    public ArucoTracker() {
        org.opencv.objdetect.DetectorParameters dp = new org.opencv.objdetect.DetectorParameters();
        dp.set_cornerRefinementMethod(Objdetect.CORNER_REFINE_SUBPIX);
        det = new ArucoDetector(Objdetect.getPredefinedDictionary(DICT), dp);
    }

    // ---------------- map ----------------
    private static final double[][] FLOOR_R = {{1, 0, 0}, {0, 0, 1}, {0, -1, 0}};   // tag (x, y, z) -> floor (x, z, -y)

    public synchronized int mapSize() { return fromFile ? map.size() : GRID_COUNT + countLearned(); }

    private int countLearned() { return fromFile ? 0 : map.size(); }

    public synchronized boolean hasFile() { return fromFile; }

    private TagPose poseOf(int id) {
        TagPose p = map.get(id);
        if (p != null) return p;
        if (!fromFile && id >= 0 && id < GRID_COUNT)
            return new TagPose(FLOOR_R, new double[]{(id % COLS) * SPACING, 0, -(id / COLS) * SPACING});
        return null;
    }

    public synchronized void load(File f) {
        map.clear();
        fromFile = false;
        if (!f.exists()) return;
        try {
            JSONObject o = new JSONObject(new String(Files.readAllBytes(f.toPath()), StandardCharsets.UTF_8));
            tagSize = o.optDouble("tag_size", DEFAULT_TAG_SIZE);
            JSONObject tags = o.getJSONObject("tags");
            for (java.util.Iterator<String> it = tags.keys(); it.hasNext(); ) {
                String k = it.next();
                JSONObject t = tags.getJSONObject(k);
                JSONArray c = t.getJSONArray("c"), q = t.getJSONArray("q");
                map.put(Integer.parseInt(k), new TagPose(
                        FrontCam.quatToMat(q.getDouble(0), q.getDouble(1), q.getDouble(2), q.getDouble(3)),
                        new double[]{c.getDouble(0), c.getDouble(1), c.getDouble(2)}));
            }
            fromFile = true;
        } catch (Exception e) {
            map.clear();
            fromFile = false;
        }
    }

    /** Writes the full map (grid tags made explicit + learned tags). */
    public synchronized void save(File f) throws Exception {
        JSONObject tags = new JSONObject();
        List<Integer> ids = new ArrayList<>();
        if (!fromFile) for (int i = 0; i < GRID_COUNT; i++) ids.add(i);
        for (int id : map.keySet()) if (!ids.contains(id)) ids.add(id);
        for (int id : ids) {
            TagPose p = poseOf(id);
            double[] q = matToQuat(p.R);
            JSONObject t = new JSONObject();
            t.put("c", new JSONArray(new double[]{p.c[0], p.c[1], p.c[2]}));
            t.put("q", new JSONArray(q));
            tags.put(String.valueOf(id), t);
        }
        JSONObject o = new JSONObject();
        o.put("tag_size", tagSize);
        o.put("frame", "X right, Y up, Z toward viewer; tag frame = OpenCV marker frame; q = floor<-tag (x,y,z,w)");
        o.put("tags", tags);
        try (FileWriter w = new FileWriter(f)) { w.write(o.toString(2)); }
        load(f);
    }

    /** Map lines for the PC viewer: id,cx,cy,cz,qx,qy,qz,qw;... */
    public synchronized String mapString() {
        StringBuilder sb = new StringBuilder();
        List<Integer> ids = new ArrayList<>();
        if (!fromFile) for (int i = 0; i < GRID_COUNT; i++) ids.add(i);
        for (int id : map.keySet()) if (!ids.contains(id)) ids.add(id);
        for (int id : ids) {
            TagPose p = poseOf(id);
            double[] q = matToQuat(p.R);
            sb.append(String.format(java.util.Locale.US, "%d,%.4f,%.4f,%.4f,%.5f,%.5f,%.5f,%.5f;", id, p.c[0], p.c[1], p.c[2], q[0], q[1], q[2], q[3]));
        }
        return sb.toString();
    }

    // ---------------- detection + pose ----------------
    public synchronized Result detect(Image img, float fx, float fy, float cx, float cy) {
        Result r = new Result();
        lastIds.clear();
        lastCorners.clear();
        lfx = fx; lfy = fy; lcx = cx; lcy = cy;
        int w = img.getWidth(), h = img.getHeight();
        Image.Plane p = img.getPlanes()[0];
        ByteBuffer bb = p.getBuffer();
        int rs = p.getRowStride();
        if (buf == null || buf.length != w * h) { buf = new byte[w * h]; gray = new Mat(h, w, CvType.CV_8UC1); }
        if (rs == w) bb.get(buf, 0, w * h);
        else for (int y = 0; y < h; y++) { bb.position(y * rs); bb.get(buf, y * w, w); }
        gray.put(0, 0, buf);

        List<Mat> corners = new ArrayList<>();
        Mat ids = new Mat();
        det.detectMarkers(gray, corners, ids);
        if (ids.empty()) return r;

        List<Point3> obj = new ArrayList<>();
        List<Point> imgPts = new ArrayList<>();
        List<TagPose> used = new ArrayList<>();
        StringBuilder sb = new StringBuilder(), ub = new StringBuilder();
        double hs = tagSize / 2;
        double[][] local = {{-hs, hs}, {hs, hs}, {hs, -hs}, {-hs, -hs}};   // TL, TR, BR, BL (tag x right, y up)
        for (int i = 0; i < ids.rows(); i++) {
            int id = (int) ids.get(i, 0)[0];
            Mat c = corners.get(i);
            double[] uv = new double[8];
            for (int k = 0; k < 4; k++) { double[] a = c.get(0, k); uv[2 * k] = a[0]; uv[2 * k + 1] = a[1]; }
            if (Math.hypot(uv[0] - uv[4], uv[1] - uv[5]) < MIN_SIDE_PX * 1.41) continue;
            lastIds.add(id);
            lastCorners.add(uv);
            TagPose tp = poseOf(id);
            if (tp == null) { ub.append(ub.length() > 0 ? " " : "").append(id); continue; }
            for (int k = 0; k < 4; k++) {
                double[] wv = add(tp.c, mulv(tp.R, new double[]{local[k][0], local[k][1], 0}));
                obj.add(new Point3(wv[0], wv[1], wv[2]));
                imgPts.add(new Point(uv[2 * k], uv[2 * k + 1]));
            }
            used.add(tp);
            sb.append(sb.length() > 0 ? " " : "").append(id);
        }
        r.unknownIds = ub.toString();
        if (obj.isEmpty()) return r;

        MatOfPoint3f o = new MatOfPoint3f(); o.fromList(obj);
        MatOfPoint2f ip = new MatOfPoint2f(); ip.fromList(imgPts);
        Mat K = kMat(fx, fy, cx, cy);
        MatOfDouble dist = new MatOfDouble(0, 0, 0, 0, 0);
        Mat rvec = new Mat(), tvec = new Mat();
        if (!Calib3d.solvePnP(o, ip, K, dist, rvec, tvec, false, Calib3d.SOLVEPNP_SQPNP)) return r;

        MatOfPoint2f proj = new MatOfPoint2f();
        Calib3d.projectPoints(o, rvec, tvec, K, dist, proj);
        Point[] a = proj.toArray(), b = ip.toArray();
        double e = 0;
        for (int i = 0; i < a.length; i++) e += Math.hypot(a[i].x - b[i].x, a[i].y - b[i].y);
        r.reprojPx = e / a.length;
        if (r.reprojPx > 3.0) return r;

        double[][] Rcf = rmat(rvec);                       // X_cam = Rcf X_floor + t
        double[] t = {tvec.get(0, 0)[0], tvec.get(1, 0)[0], tvec.get(2, 0)[0]};
        double[][] Rfc = transpose(Rcf);
        double[] pos = mulv(Rfc, t);
        for (int i = 0; i < 3; i++) pos[i] = -pos[i];
        toGl(Rfc, pos, r.floorFromCamGl);
        r.tags = used.size();
        // grazing: with one tag, the camera must look at it from within 60 deg of its normal
        if (r.tags == 1) {
            TagPose tp = used.get(0);
            double[] n = {tp.R[0][2], tp.R[1][2], tp.R[2][2]};
            double[] d = {pos[0] - tp.c[0], pos[1] - tp.c[1], pos[2] - tp.c[2]};
            double dl = Math.sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
            r.grazing = dl > 0 && (n[0] * d[0] + n[1] * d[1] + n[2] * d[2]) / dl < GRAZING_COS;
        }
        r.ok = true;
        r.ids = sb.toString();
        return r;
    }

    /** Scanner mode: estimate unknown tags from the given camera pose (floor <- camGL, column-major). Returns ids newly added. */
    public synchronized String observeUnknown(float[] floorFromCamGl) {
        StringBuilder added = new StringBuilder();
        double[][] Rfgl = new double[3][3];
        for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) Rfgl[i][j] = floorFromCamGl[j * 4 + i];
        double[] pc = {floorFromCamGl[12], floorFromCamGl[13], floorFromCamGl[14]};
        double[][] Rfcv = new double[3][3];               // camCV = camGL * diag(1,-1,-1)
        for (int i = 0; i < 3; i++) { Rfcv[i][0] = Rfgl[i][0]; Rfcv[i][1] = -Rfgl[i][1]; Rfcv[i][2] = -Rfgl[i][2]; }
        double hs = tagSize / 2;
        MatOfPoint3f o = new MatOfPoint3f(new Point3(-hs, hs, 0), new Point3(hs, hs, 0), new Point3(hs, -hs, 0), new Point3(-hs, -hs, 0));
        Mat K = kMat(lfx, lfy, lcx, lcy);
        for (int i = 0; i < lastIds.size(); i++) {
            int id = lastIds.get(i);
            if (poseOf(id) != null) continue;
            double[] uv = lastCorners.get(i);
            if (Math.hypot(uv[0] - uv[4], uv[1] - uv[5]) < MAP_MIN_SIDE_PX * 1.41) continue;
            MatOfPoint2f ip = new MatOfPoint2f(new Point(uv[0], uv[1]), new Point(uv[2], uv[3]), new Point(uv[4], uv[5]), new Point(uv[6], uv[7]));
            Mat rvec = new Mat(), tvec = new Mat();
            if (!Calib3d.solvePnP(o, ip, K, new MatOfDouble(0, 0, 0, 0, 0), rvec, tvec, false, Calib3d.SOLVEPNP_IPPE_SQUARE)) continue;
            double[][] Rct = rmat(rvec);                    // camCV <- tag
            double[] tct = {tvec.get(0, 0)[0], tvec.get(1, 0)[0], tvec.get(2, 0)[0]};
            // grazing check in camera frame: tag normal vs ray to the tag
            double[] nz = {Rct[0][2], Rct[1][2], Rct[2][2]};
            double tl = Math.sqrt(tct[0] * tct[0] + tct[1] * tct[1] + tct[2] * tct[2]);
            if (-(nz[0] * tct[0] + nz[1] * tct[1] + nz[2] * tct[2]) / tl < GRAZING_COS) continue;
            double[][] Rft = mul(Rfcv, Rct);
            double[] ct = add(pc, mulv(Rfcv, tct));
            double[] q = matToQuat(Rft);
            double[] s = acc.get(id);
            if (s == null) { s = new double[8]; acc.put(id, s); }
            if (s[7] > 0 && q[0] * s[3] + q[1] * s[4] + q[2] * s[5] + q[3] * s[6] < 0) for (int k = 0; k < 4; k++) q[k] = -q[k];
            s[0] += ct[0]; s[1] += ct[1]; s[2] += ct[2];
            for (int k = 0; k < 4; k++) s[3 + k] += q[k];
            s[7]++;
            if (s[7] >= MAP_MIN_OBS) {
                double n = s[7];
                double[] qa = {s[3], s[4], s[5], s[6]};
                double ql = Math.sqrt(qa[0] * qa[0] + qa[1] * qa[1] + qa[2] * qa[2] + qa[3] * qa[3]);
                map.put(id, new TagPose(FrontCam.quatToMat(qa[0] / ql, qa[1] / ql, qa[2] / ql, qa[3] / ql),
                        new double[]{s[0] / n, s[1] / n, s[2] / n}));
                acc.remove(id);
                added.append(added.length() > 0 ? " " : "").append(id);
            }
        }
        return added.toString();
    }

    public synchronized String pendingString() {
        StringBuilder sb = new StringBuilder();
        for (Map.Entry<Integer, double[]> e : acc.entrySet())
            sb.append(sb.length() > 0 ? " " : "").append(e.getKey()).append('(').append((int) e.getValue()[7]).append('/').append(MAP_MIN_OBS).append(')');
        return sb.toString();
    }

    // ---------------- math ----------------
    private static Mat kMat(double fx, double fy, double cx, double cy) {
        Mat K = Mat.zeros(3, 3, CvType.CV_64F);
        K.put(0, 0, fx); K.put(1, 1, fy); K.put(0, 2, cx); K.put(1, 2, cy); K.put(2, 2, 1);
        return K;
    }

    private static double[][] rmat(Mat rvec) {
        Mat R = new Mat();
        Calib3d.Rodrigues(rvec, R);
        double[][] m = new double[3][3];
        for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) m[i][j] = R.get(i, j)[0];
        return m;
    }

    private static void toGl(double[][] Rfcv, double[] pos, float[] m) {   // camGL = camCV * diag(1,-1,-1)
        for (int i = 0; i < 3; i++) {
            m[i] = (float) Rfcv[i][0];
            m[4 + i] = (float) -Rfcv[i][1];
            m[8 + i] = (float) -Rfcv[i][2];
            m[12 + i] = (float) pos[i];
        }
        m[3] = m[7] = m[11] = 0;
        m[15] = 1;
    }

    static double[] matToQuat(double[][] r) {
        double tr = r[0][0] + r[1][1] + r[2][2], qw, qx, qy, qz;
        if (tr > 0) {
            double s = Math.sqrt(tr + 1) * 2;
            qw = 0.25 * s; qx = (r[2][1] - r[1][2]) / s; qy = (r[0][2] - r[2][0]) / s; qz = (r[1][0] - r[0][1]) / s;
        } else if (r[0][0] > r[1][1] && r[0][0] > r[2][2]) {
            double s = Math.sqrt(1 + r[0][0] - r[1][1] - r[2][2]) * 2;
            qw = (r[2][1] - r[1][2]) / s; qx = 0.25 * s; qy = (r[0][1] + r[1][0]) / s; qz = (r[0][2] + r[2][0]) / s;
        } else if (r[1][1] > r[2][2]) {
            double s = Math.sqrt(1 + r[1][1] - r[0][0] - r[2][2]) * 2;
            qw = (r[0][2] - r[2][0]) / s; qx = (r[0][1] + r[1][0]) / s; qy = 0.25 * s; qz = (r[1][2] + r[2][1]) / s;
        } else {
            double s = Math.sqrt(1 + r[2][2] - r[0][0] - r[1][1]) * 2;
            qw = (r[1][0] - r[0][1]) / s; qx = (r[0][2] + r[2][0]) / s; qy = (r[1][2] + r[2][1]) / s; qz = 0.25 * s;
        }
        return new double[]{qx, qy, qz, qw};
    }

    private static double[] add(double[] a, double[] b) { return new double[]{a[0] + b[0], a[1] + b[1], a[2] + b[2]}; }

    private static double[] mulv(double[][] a, double[] v) { return FrontCam.mulv(a, v); }

    private static double[][] mul(double[][] a, double[][] b) { return FrontCam.mul(a, b); }

    private static double[][] transpose(double[][] m) { return FrontCam.transpose(m); }
}
