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
import org.opencv.core.*;
import org.opencv.imgproc.Imgproc;
import java.util.*;

/** Standalone calibration OpMode; does not command any motors. */
@TeleOp(name="Cows RGB Calibration", group="Vision")
public class CowsColorCalibration extends LinearOpMode {
    @Override public void runOpMode() {
        SharedPreferences prefs = hardwareMap.appContext.getSharedPreferences("cows-ball-colors", 0);
        BallProcessor detector = new BallProcessor(prefs);
        VisionPortal portal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .setCameraResolution(new Size(640,480)).addProcessor(detector).build();
        boolean oldX=false, oldY=false, oldB=false;
        try {
            while (!isStopRequested()) {
                Snapshot s=detector.latest;
                boolean fresh=s!=null && System.nanoTime()-s.timeNanos < 250_000_000L;
                if (fresh) {
                    if(gamepad1.x && !oldX) detector.save(BallColor.BLUE,s);
                    if(gamepad1.y && !oldY) detector.save(BallColor.YELLOW,s);
                    if(gamepad1.b && !oldB) detector.save(BallColor.RED,s);
                }
                oldX=gamepad1.x; oldY=gamepad1.y; oldB=gamepad1.b;
                telemetry.addData("Camera",portal.getCameraState());
                telemetry.addLine("Fill center box with ONE ball. X=blue Y=yellow B=red");
                telemetry.addLine("Calibration works in INIT and after START. Samples persist.");
                if(s!=null) {
                    telemetry.addData("Fresh",fresh);
                    telemetry.addData("Center RGB (0..255)","%.0f, %.0f, %.0f",s.rgb[0],s.rgb[1],s.rgb[2]);
                    telemetry.addData("Center HSV (OpenCV)","%.0f, %.0f, %.0f",s.hsv[0],s.hsv[1],s.hsv[2]);
                    for(Detection d:s.detections) telemetry.addData(d.color+" candidate",
                            "x=%.0f y=%.0f offset=%.2f area=%.0f",d.x,d.y,d.offsetX,d.area);
                }
                for(BallColor c:BallColor.values()) telemetry.addData(c.name(),detector.profileLabel(c));
                telemetry.addData("Sample status",detector.status);
                telemetry.update(); sleep(40);
            }
        } finally { portal.close(); }
    }

    public enum BallColor { BLUE, YELLOW, RED }
    public static final class Detection {
        public final BallColor color;
        public final double x,y,offsetX,area;
        public final int width,height;
        Detection(BallColor c, Rect r,double a,int frameWidth) {
            color=c; x=r.x+r.width/2.0; y=r.y+r.height/2.0;
            offsetX=(x-frameWidth/2.0)/(frameWidth/2.0); area=a;
            width=r.width; height=r.height;
        }
    }
    public static final class Snapshot {
        public final long timeNanos;
        public final double[] rgb,hsv;
        public final List<Detection> detections;
        Snapshot(long t,double[] r,double[] h,List<Detection> d) {
            timeNanos=t; rgb=r.clone(); hsv=h.clone();
            detections=Collections.unmodifiableList(new ArrayList<>(d));
        }
    }
    /** Reuse this processor inside auton; read latest once per loop. */
    public static final class BallProcessor implements VisionProcessor {
        public volatile Snapshot latest;
        public volatile String status="No sample saved this run";
        private final SharedPreferences prefs;
        private final double[][] profiles=new double[3][];
        private final Mat hsv=new Mat(), mask=new Mat(), second=new Mat(), hierarchy=new Mat();
        private final Paint paint=new Paint();
        private int w,h;
        // Starting values only: validate against balls AND distracting field objects.
        public static final double HUE_RADIUS=12, MIN_AREA_FRACTION=0.0008;
        public BallProcessor(SharedPreferences p) {
            prefs=p;
            for(BallColor c:BallColor.values()) {
                String k=c.name();
                if(p.contains(k+"H")) profiles[c.ordinal()]=new double[]{p.getFloat(k+"H",0),p.getFloat(k+"S",0),p.getFloat(k+"V",0)};
            }
        }
        public synchronized String profileLabel(BallColor c) {
            double[] p=profiles[c.ordinal()];
            return p==null?"UNCALIBRATED (default range)":String.format(Locale.US,"saved HSV %.0f %.0f %.0f",p[0],p[1],p[2]);
        }
        public synchronized void save(BallColor c,Snapshot s) {
            if(s.hsv[1]<60 || s.hsv[2]<35) {status="Rejected: box too dark or unsaturated"; return;}
            profiles[c.ordinal()]=s.hsv.clone();
            SharedPreferences.Editor e=prefs.edit(); String k=c.name();
            e.putFloat(k+"H",(float)s.hsv[0]).putFloat(k+"S",(float)s.hsv[1]).putFloat(k+"V",(float)s.hsv[2]);
            for(int i=0;i<3;i++) e.putFloat(k+"RGB"+i,(float)s.rgb[i]);
            e.apply(); status="Saved "+c+" RGB "+Arrays.toString(s.rgb);
        }
        @Override public void init(int width,int height,CameraCalibration calibration) {w=width;h=height;}
        private Rect sampleBox() {return new Rect(w/2-12,h/2-12,24,24);}
        @Override public Object processFrame(Mat frame,long captureTimeNanos) {
            Imgproc.cvtColor(frame,hsv,Imgproc.COLOR_RGB2HSV);
            Mat roi=frame.submat(sampleBox()); Scalar mean=Core.mean(roi); roi.release();
            // Convert mean RGB to HSV; avoids arithmetic averaging across red's hue wrap.
            Mat sample=new Mat(1,1,CvType.CV_8UC3); Mat converted=new Mat();
            sample.put(0,0,new byte[]{(byte)Math.round(mean.val[0]),(byte)Math.round(mean.val[1]),(byte)Math.round(mean.val[2])});
            Imgproc.cvtColor(sample,converted,Imgproc.COLOR_RGB2HSV);
            double[] sampleHsv=converted.get(0,0); sample.release(); converted.release();
            List<Detection> found=new ArrayList<>();
            for(BallColor color:BallColor.values()) {
                double[] p;
                synchronized(this) {p=profiles[color.ordinal()]; if(p!=null)p=p.clone();}
                double center=p==null?(color==BallColor.BLUE?110:color==BallColor.YELLOW?30:0):p[0];
                double sat=p==null?90:Math.max(60,p[1]*0.45);
                double value=p==null?45:Math.max(35,p[2]*0.30);
                double lo=center-HUE_RADIUS, hi=center+HUE_RADIUS;
                Core.inRange(hsv,new Scalar(Math.max(0,lo),sat,value),new Scalar(Math.min(179,hi),255,255),mask);
                if(lo<0 || hi>179) {
                    Core.inRange(hsv,new Scalar(lo<0?180+lo:0,sat,value),new Scalar(lo<0?179:hi-180,255,255),second);
                    Core.bitwise_or(mask,second,mask);
                }
                List<MatOfPoint> contours=new ArrayList<>();
                Imgproc.findContours(mask,contours,hierarchy,Imgproc.RETR_EXTERNAL,Imgproc.CHAIN_APPROX_SIMPLE);
                for(MatOfPoint contour:contours) {
                    double area=Imgproc.contourArea(contour); Rect r=Imgproc.boundingRect(contour);
                    double aspect=r.width/(double)Math.max(1,r.height);
                    // Candidate filtering, not proof an object is a ball.
                    if(area>=w*h*MIN_AREA_FRACTION && aspect>=0.55 && aspect<=1.8 && area/(r.width*(double)r.height)>=0.45)
                        found.add(new Detection(color,r,area,w));
                    contour.release();
                }
            }
            found.sort((a,b)->Double.compare(b.area,a.area));
            Snapshot result=new Snapshot(captureTimeNanos,new double[]{mean.val[0],mean.val[1],mean.val[2]},sampleHsv,found);
            latest=result; return result;
        }
        @Override public void onDrawFrame(Canvas canvas,int onscreenWidth,int onscreenHeight,float scaleBmpPxToCanvasPx,float scaleCanvasDensity,Object userContext) {
            paint.setStyle(Paint.Style.STROKE); paint.setStrokeWidth(2*scaleCanvasDensity); paint.setColor(Color.WHITE);
            Rect box=sampleBox(); float z=scaleBmpPxToCanvasPx;
            canvas.drawRect(box.x*z,box.y*z,(box.x+box.width)*z,(box.y+box.height)*z,paint);
            if(!(userContext instanceof Snapshot))return;
            for(Detection d:((Snapshot)userContext).detections) {
                paint.setColor(d.color==BallColor.BLUE?Color.BLUE:d.color==BallColor.YELLOW?Color.YELLOW:Color.RED);
                canvas.drawRect((float)(d.x-d.width/2.0)*z,(float)(d.y-d.height/2.0)*z,(float)(d.x+d.width/2.0)*z,(float)(d.y+d.height/2.0)*z,paint);
            }
        }
    }
}
