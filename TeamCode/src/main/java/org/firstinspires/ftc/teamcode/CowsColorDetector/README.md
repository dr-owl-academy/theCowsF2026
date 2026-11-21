# The Cows: ball color calibration and detector

Copy CowsColorCalibration.java into TeamCode/src/main/java/org/firstinspires/ftc/teamcode in your FTC Android Studio project. Uses SDK VisionPortal and bundled OpenCV; no EasyOpenCV dependency needed. Configure your USB UVC global shutter camera as `Webcam 1`. Camera model and SDK version are not yet known: build in your project before deploying. This package has not been compiled against an FTC SDK or tested on hardware.

## Calibration
1. Mount the camera exactly as it will be used. Run `Cows RGB Calibration`. Open the camera preview; the white center box is the sampling area.
2. Set exposure, gain and white balance consistently using controls supported by your camera. Lock automatic controls after lighting settles if supported. This OpMode does not change those controls. Recalibrate after changing them, camera resolution, or lighting.
3. Fill the entire white box with a blue ball's surface, avoiding glare, edges and shadows. X saves blue. Repeat with yellow using Y and red using B. Each press replaces that color's prior sample. Values persist on this Robot Controller across restarts. A very dark or unsaturated sample is rejected; the program cannot verify that you placed the correct ball.
4. Record the center RGB readout (each channel 0–255) for the team. These are measurements, not universal ball constants. HSV is derived from the mean RGB. Move each ball around to verify colored candidate rectangles. Test actual distances and shadows, then test empty field, colored markings, shirts and other distractions. Initial hue tolerance and area/shape gates are starting points requiring field tuning.
5. Repeat several lighting/position checks. This initial version stores one representative sample per color, not a learned multi-sample distribution. If a color needs a wider range, tune the processor after collecting measurements.

| Ball | Save button | Measured RGB |
|---|---|---|
| Blue | X | Measure on robot |
| Yellow | Y | Measure on robot |
| Red | B | Measure on robot |

HSV hue uses OpenCV's 0–179 scale; S and V are 0–255. Red ranges wrap through zero. Color segmentation and aspect/fill filtering produce candidates; same-colored field objects can still pass. Partial occlusion, blur and small distant balls can fail.

## Reuse during autonomous
Create a `CowsColorCalibration.BallProcessor` with the same SharedPreferences and attach it to your auton's VisionPortal. Keep that portal open; do not open the same webcam twice. Read `detector.latest` once per loop. Each snapshot has a capture timestamp, immutable detection list and RGB/HSV sample. Each candidate has color, pixel center, bounding size, contour area and normalized `offsetX`: negative = image left, positive = image right, zero = image center. Camera mounting may reverse the desired motor command.

Example selection inside your existing nonblocking auton loop:

```java
CowsColorCalibration.Snapshot s = detector.latest;
CowsColorCalibration.Detection target = null;
if (s != null && System.nanoTime() - s.timeNanos < 250_000_000L) {
    for (CowsColorCalibration.Detection d : s.detections) {
        if (d.color == CowsColorCalibration.BallColor.BLUE) {
            target = d; // list is sorted largest contour first, NOT nearest distance
            break;
        }
    }
}
// Feed target to your state machine. No motor actions are included here.
```

Suggested next states: SCAN → CONFIRM → ALIGN → APPROACH → COLLECT, with timeout and loss recovery to SCAN. Turn slowly in SCAN; require the same-color candidate at similar image position across several distinct timestamps before confirming. Repeated reads of one frame do not count. Stop or return to scanning when observations become stale. Tune motor direction and turn speed on the actual drivetrain.

This deliverable implements calibration and image detection, not robot spinning or navigation. Global shutter helps with motion distortion but does not eliminate motion blur; shorter exposure needs adequate light. Pixel offset is not a field coordinate. For field bearing, calibrate camera intrinsics/distortion and camera-to-robot orientation, then combine each capture with robot heading at that capture time. For field position, also estimate distance via a calibrated ground-plane intersection or known ball geometry. RGB calibration is separate from lens calibration. Do not infer range from contour area alone or assume each frame contains a new ball while spinning.

## Validation before auton
Build against your installed FTC SDK. Confirm RGB channel order with solid red and blue objects. Check persisted samples after an OpMode restart. Check no-ball scenes and all three balls at intended ranges. Check latency and CPU load while turning. This calibration OpMode never commands motors.

References: FTC VisionProcessor API, VisionPortal Builder API, and FTC Color Processing Overview:
https://javadoc.io/static/org.firstinspires.ftc/Vision/11.0.0/org/firstinspires/ftc/vision/VisionProcessor.html
https://javadoc.io/static/org.firstinspires.ftc/Vision/10.2.0/org/firstinspires/ftc/vision/VisionPortal.Builder.html
https://ftc-docs.firstinspires.org/en/latest/color_processing/overview/overview.html
