package org.firstinspires.ftc.teamcode.CowsColorDetector;

import android.content.SharedPreferences;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.util.Size;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.opencv.core.Core;
import org.opencv.core.CvType;
import org.opencv.core.Mat;
import org.opencv.core.MatOfPoint;
import org.opencv.core.Rect;
import org.opencv.core.Scalar;
import org.opencv.imgproc.Imgproc;

import java.util.ArrayList;
import java.util.Collections;
import java.util.EnumSet;
import java.util.List;
import java.util.Locale;

@TeleOp(name = "Cows RGB Calibration", group = "Vision")
public class CowsColorCalibration extends LinearOpMode {

    @Override
    public void runOpMode() {
        SharedPreferences prefs = hardwareMap.appContext
                .getSharedPreferences("cows-ball-colors", 0);
        BallProcessor detector = new BallProcessor(prefs);

        VisionPortal portal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .setCameraResolution(new Size(640, 480))
                .addProcessor(detector)
                .build();

        boolean oldX = false;
        boolean oldY = false;
        boolean oldB = false;

        try {
            while (!isStopRequested()) {
                Snapshot frame = detector.latest;
                boolean fresh = frame != null
                        && System.nanoTime() - frame.timeNanos < 250_000_000L;

                if (fresh) {
                    if (gamepad1.x && !oldX) {
                        detector.save(BallColor.BLUE, frame);
                    }
                    if (gamepad1.y && !oldY) {
                        detector.save(BallColor.YELLOW, frame);
                    }
                    if (gamepad1.b && !oldB) {
                        detector.save(BallColor.RED, frame);
                    }
                }

                oldX = gamepad1.x;
                oldY = gamepad1.y;
                oldB = gamepad1.b;

                if (fresh) {
                    EnumSet<BallColor> colorsSeen = EnumSet.noneOf(BallColor.class);
                    for (Detection ball : frame.detections) {
                        colorsSeen.add(ball.color);
                    }

                    telemetry.addLine("==========================");
                    for (BallColor color : BallColor.values()) {
                        telemetry.addLine(colorsSeen.contains(color)
                                ? ">>> " + color + " BALL DETECTED <<<"
                                : color + " - not detected");
                    }
                    telemetry.addLine("==========================");
                } else {
                    telemetry.addLine("Waiting for a fresh camera frame");
                }

                telemetry.addData("Camera", portal.getCameraState());
                telemetry.addLine("To recalibrate, fill the center box with one ball.");
                telemetry.addLine("Gamepad 1: X = blue, Y = yellow, B = red");

                if (fresh) {
                    telemetry.addData("Center RGB", "%.0f, %.0f, %.0f",
                            frame.rgb[0], frame.rgb[1], frame.rgb[2]);
                    telemetry.addData("Center HSV", "%.0f, %.0f, %.0f",
                            frame.hsv[0], frame.hsv[1], frame.hsv[2]);

                    for (Detection ball : frame.detections) {
                        telemetry.addData(ball.color + " candidate",
                                "x=%.0f y=%.0f offset=%.2f area=%.0f",
                                ball.x, ball.y, ball.offsetX, ball.area);
                    }
                }

                for (BallColor color : BallColor.values()) {
                    telemetry.addData(color.name(), detector.profileLabel(color));
                }

                telemetry.addData("Sample status", detector.status);
                telemetry.update();
                sleep(40);
            }
        } finally {
            portal.close();
        }
    }

    public enum BallColor {
        BLUE, YELLOW, RED
    }

    public static final class Detection {
        public final BallColor color;
        public final double x, y, offsetX, area;
        public final int width, height;

        Detection(BallColor color, Rect bounds, double area, int frameWidth) {
            this.color = color;
            this.area = area;
            width = bounds.width;
            height = bounds.height;
            x = bounds.x + width / 2.0;
            y = bounds.y + height / 2.0;
            offsetX = (x - frameWidth / 2.0) / (frameWidth / 2.0);
        }
    }

    public static final class Snapshot {
        public final long timeNanos;
        public final double[] rgb, hsv;
        public final List<Detection> detections;

        Snapshot(long timeNanos, double[] rgb, double[] hsv,
                 List<Detection> detections) {
            this.timeNanos = timeNanos;
            this.rgb = rgb.clone();
            this.hsv = hsv.clone();
            this.detections = Collections.unmodifiableList(
                    new ArrayList<>(detections));
        }
    }

    public static final class BallProcessor implements VisionProcessor {
        public static final double HUE_RADIUS = 12;
        public static final double MIN_AREA_FRACTION = 0.0008;

        public volatile Snapshot latest;
        public volatile String status = "No sample saved this run";

        private final SharedPreferences prefs;
        private final double[][] profiles = new double[BallColor.values().length][];
        private final Mat hsv = new Mat();
        private final Mat mask = new Mat();
        private final Mat second = new Mat();
        private final Mat hierarchy = new Mat();
        private final Paint paint = new Paint();

        private int width, height;

        public BallProcessor(SharedPreferences prefs) {
            this.prefs = prefs;
            for (BallColor color : BallColor.values()) {
                String key = color.name();
                if (prefs.contains(key + "H")) {
                    profiles[color.ordinal()] = new double[]{
                            prefs.getFloat(key + "H", 0),
                            prefs.getFloat(key + "S", 0),
                            prefs.getFloat(key + "V", 0)
                    };
                }
            }
        }

        public synchronized String profileLabel(BallColor color) {
            double[] profile = profiles[color.ordinal()];
            if (profile == null) {
                return "UNCALIBRATED (default range)";
            }
            return String.format(Locale.US, "saved HSV %.0f %.0f %.0f",
                    profile[0], profile[1], profile[2]);
        }

        public synchronized void save(BallColor color, Snapshot frame) {
            if (frame.hsv[1] < 60 || frame.hsv[2] < 35) {
                status = "Rejected: center box too dark or unsaturated";
                return;
            }

            profiles[color.ordinal()] = frame.hsv.clone();
            String key = color.name();
            SharedPreferences.Editor editor = prefs.edit()
                    .putFloat(key + "H", (float) frame.hsv[0])
                    .putFloat(key + "S", (float) frame.hsv[1])
                    .putFloat(key + "V", (float) frame.hsv[2]);

            for (int i = 0; i < 3; i++) {
                editor.putFloat(key + "RGB" + i, (float) frame.rgb[i]);
            }
            editor.apply();

            status = String.format(Locale.US, "Saved %s RGB %.0f, %.0f, %.0f",
                    color, frame.rgb[0], frame.rgb[1], frame.rgb[2]);
        }

        @Override
        public void init(int width, int height, CameraCalibration calibration) {
            this.width = width;
            this.height = height;
        }

        private Rect sampleBox() {
            return new Rect(width / 2 - 12, height / 2 - 12, 24, 24);
        }

        @Override
        public Object processFrame(Mat frame, long captureTimeNanos) {
            Imgproc.cvtColor(frame, hsv, Imgproc.COLOR_RGB2HSV);

            Mat region = frame.submat(sampleBox());
            Scalar mean = Core.mean(region);
            region.release();

            // Convert mean RGB to HSV without averaging across red's hue wrap.
            Mat sample = new Mat(1, 1, CvType.CV_8UC3);
            Mat converted = new Mat();
            sample.put(0, 0, new byte[]{
                    (byte) Math.round(mean.val[0]),
                    (byte) Math.round(mean.val[1]),
                    (byte) Math.round(mean.val[2])
            });
            Imgproc.cvtColor(sample, converted, Imgproc.COLOR_RGB2HSV);
            double[] sampleHsv = converted.get(0, 0);
            sample.release();
            converted.release();

            List<Detection> found = new ArrayList<>();

            for (BallColor color : BallColor.values()) {
                double[] profile;
                synchronized (this) {
                    profile = profiles[color.ordinal()];
                }

                double defaultHue = color == BallColor.BLUE ? 110
                        : color == BallColor.YELLOW ? 30 : 0;
                double hue = profile == null ? defaultHue : profile[0];
                double minSat = profile == null ? 90 : Math.max(60, profile[1] * 0.45);
                double minValue = profile == null ? 45 : Math.max(35, profile[2] * 0.30);
                double low = hue - HUE_RADIUS;
                double high = hue + HUE_RADIUS;

                Core.inRange(hsv,
                        new Scalar(Math.max(0, low), minSat, minValue),
                        new Scalar(Math.min(179, high), 255, 255), mask);

                if (low < 0 || high > 179) {
                    Core.inRange(hsv,
                            new Scalar(low < 0 ? 180 + low : 0, minSat, minValue),
                            new Scalar(low < 0 ? 179 : high - 180, 255, 255), second);
                    Core.bitwise_or(mask, second, mask);
                }

                List<MatOfPoint> contours = new ArrayList<>();
                Imgproc.findContours(mask, contours, hierarchy,
                        Imgproc.RETR_EXTERNAL, Imgproc.CHAIN_APPROX_SIMPLE);

                for (MatOfPoint contour : contours) {
                    double area = Imgproc.contourArea(contour);
                    Rect bounds = Imgproc.boundingRect(contour);
                    double aspect = bounds.width / (double) bounds.height;
                    double fill = area / (bounds.width * (double) bounds.height);

                    if (area >= width * height * MIN_AREA_FRACTION
                            && aspect >= 0.55 && aspect <= 1.8 && fill >= 0.45) {
                        found.add(new Detection(color, bounds, area, width));
                    }
                    contour.release();
                }
            }

            found.sort((a, b) -> Double.compare(b.area, a.area));
            Snapshot result = new Snapshot(captureTimeNanos,
                    new double[]{mean.val[0], mean.val[1], mean.val[2]},
                    sampleHsv, found);
            latest = result;
            return result;
        }

        @Override
        public void onDrawFrame(Canvas canvas, int onscreenWidth, int onscreenHeight,
                                float scaleBmpPxToCanvasPx, float scaleCanvasDensity,
                                Object userContext) {
            float scale = scaleBmpPxToCanvasPx;
            paint.setStyle(Paint.Style.STROKE);
            paint.setStrokeWidth(2 * scaleCanvasDensity);
            paint.setColor(Color.WHITE);

            Rect box = sampleBox();
            canvas.drawRect(box.x * scale, box.y * scale,
                    (box.x + box.width) * scale, (box.y + box.height) * scale, paint);

            if (!(userContext instanceof Snapshot)) {
                return;
            }

            for (Detection ball : ((Snapshot) userContext).detections) {
                paint.setColor(ball.color == BallColor.BLUE ? Color.BLUE
                        : ball.color == BallColor.YELLOW ? Color.YELLOW : Color.RED);
                canvas.drawRect(
                        (float) (ball.x - ball.width / 2.0) * scale,
                        (float) (ball.y - ball.height / 2.0) * scale,
                        (float) (ball.x + ball.width / 2.0) * scale,
                        (float) (ball.y + ball.height / 2.0) * scale,
                        paint);
            }
        }
    }
}