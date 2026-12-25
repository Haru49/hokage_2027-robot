package org.firstinspires.ftc.teamcode.robot;

import android.util.Size;
import com.qualcomm.robotcore.hardware.HardwareMap;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Deque;
import java.util.List;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.Point2d;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.Pose2d;
import org.firstinspires.ftc.teamcode.biobuzz27.localization.AprilTagCorrection;
import org.firstinspires.ftc.teamcode.biobuzz27.localization.HiveTagLayout;
import org.firstinspires.ftc.teamcode.biobuzz27.localization.LocalizationInputs.TagObservation;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

/** 1台のカメラと、そのカメラから見たタグの計算。つながっていなければ何も見えないカメラとして動く。 */
final class TagCamera {
    private static final Point2d TURRET_AXIS = new Point2d(RobotConstants.Turret.AXIS_FORWARD_M, 0);
    final HiveTagLayout hive;
    final AprilTagCorrection correction;
    final Deque<List<TagObservation>> pending = new ArrayDeque<>();
    private final AprilTagProcessor processor;
    private final boolean onTurret;
    private int lastDetectionCount;
    private long lastDetectionAt;
    private long lastCapture = Long.MIN_VALUE;

    TagCamera(HardwareMap map, String name, double[] mount, boolean onTurret, FieldMap field, List<String> missing) {
        this.onTurret = onTurret;
        hive = field.tagLayout();
        correction = new AprilTagCorrection(new Pose2d(new Point2d(mount[0], mount[1]), Math.toRadians(mount[3])),
                mount[2], Math.toRadians(mount[4]), hive, RobotConstants.Camera.MAX_AGE,
                RobotConstants.Camera.MAX_PINPOINT_GAP, RobotConstants.Camera.MAX_RANGE, 1,
                RobotConstants.Camera.HIVE_HEIGHT_TOLERANCE, RobotConstants.Camera.MAX_CORRECTION,
                RobotConstants.Camera.GAIN);
        WebcamName webcam = map.tryGet(WebcamName.class, name);
        if (webcam == null) {
            missing.add(name);
            processor = null;
            return;
        }
        double[] lens = RobotConstants.Camera.LENS;
        processor = new AprilTagProcessor.Builder()
                .setTagLibrary(hiveTags())
                .setLensIntrinsics(lens[0], lens[1], lens[2], lens[3])
                .setOutputUnits(DistanceUnit.METER, AngleUnit.RADIANS)
                .build();
        processor.setDecimation(RobotConstants.Camera.DECIMATION);
        new VisionPortal.Builder()
                .setCamera(webcam)
                .setCameraResolution(new Size(RobotConstants.Camera.WIDTH, RobotConstants.Camera.HEIGHT))
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .enableLiveView(false)
                .addProcessor(processor)
                .build();
    }

    /** SDKの標準の一覧は4枚を1組で返す。1枚ずつの高さを見たいので、自分で登録する。 */
    private static AprilTagLibrary hiveTags() {
        AprilTagLibrary.Builder tags = new AprilTagLibrary.Builder();
        for (int id = 30; id <= 45; id++) tags.addTag(id, "HIVE " + id, 3.25, DistanceUnit.INCH);
        return tags.build();
    }

    /** 後から届く別カメラの画像と組にするため、新しい画像を撮影時刻順に保持する。 */
    void readNewTags(long now) {
        List<TagObservation> tags = new ArrayList<>();
        List<AprilTagDetection> detections = processor == null ? null : processor.getFreshDetections();
        if (detections == null) return;
        lastDetectionCount = detections.size();
        lastDetectionAt = now;
        for (AprilTagDetection detection : detections) {
            if (!(detection instanceof AprilTagSingleDetection) || detection.rawPose == null) continue;
            AprilTagSingleDetection tag = (AprilTagSingleDetection) detection;
            if (tag.frameAcquisitionNanoTime > now || tag.frameAcquisitionNanoTime <= lastCapture) continue;
            if (tag.hamming > 0 || !(tag.decisionMargin >= RobotConstants.Camera.MIN_DECISION_MARGIN)) continue;
            tags.add(new TagObservation(tag.frameAcquisitionNanoTime, tag.id,
                    tag.rawPose.x, tag.rawPose.y, tag.rawPose.z, 0));
        }
        if (tags.isEmpty()) return;
        lastCapture = captureTime(tags);
        tags.removeIf(tag -> tag.captureNanos != lastCapture);
        pending.addLast(tags);
    }

    static long captureTime(List<TagObservation> tags) {
        return tags == null || tags.isEmpty() ? Long.MAX_VALUE : tags.get(0).captureNanos;
    }

    /** 撮影した時のカメラの位置と向きで計算する。車体に固定したカメラは、タレットがどこを向いていても変わらない。 */
    AprilTagCorrection atAngle(double turretAngle) {
        return at(correction, onTurret, turretAngle);
    }

    static AprilTagCorrection at(AprilTagCorrection mounted, boolean onTurret, double turretAngle) {
        if (!onTurret) return mounted;
        return Double.isFinite(turretAngle) ? mounted.atTurretAngle(TURRET_AXIS, turretAngle) : null;
    }

    int detectionCount() {
        return System.nanoTime() - lastDetectionAt <= RobotConstants.Camera.MAX_AGE ? lastDetectionCount : 0;
    }
}
