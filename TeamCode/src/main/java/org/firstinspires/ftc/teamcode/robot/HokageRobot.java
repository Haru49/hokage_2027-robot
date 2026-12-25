package org.firstinspires.ftc.teamcode.robot;

import static java.lang.Math.toRadians;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.biobuzz27.aim.AimSolver;
import org.firstinspires.ftc.teamcode.biobuzz27.aim.BallFlight;
import org.firstinspires.ftc.teamcode.biobuzz27.aim.AimState;
import org.firstinspires.ftc.teamcode.biobuzz27.aim.BallisticSolver;
import org.firstinspires.ftc.teamcode.biobuzz27.auto.AutoCycleCommand;
import org.firstinspires.ftc.teamcode.biobuzz27.drive.DriveSubsystem;
import org.firstinspires.ftc.teamcode.biobuzz27.drive.PositionHold;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.Point2d;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.Pose2d;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.RobotModel;
import org.firstinspires.ftc.teamcode.biobuzz27.localization.AprilTagCorrection;
import org.firstinspires.ftc.teamcode.biobuzz27.localization.HiveSide;
import org.firstinspires.ftc.teamcode.biobuzz27.localization.LocalizationInputs.PinpointSample;
import org.firstinspires.ftc.teamcode.biobuzz27.localization.LocalizationInputs.TagObservation;
import org.firstinspires.ftc.teamcode.biobuzz27.localization.PinpointFilter;
import org.firstinspires.ftc.teamcode.biobuzz27.localization.PoseEstimator;
import org.firstinspires.ftc.teamcode.biobuzz27.localization.PositionSearch;
import org.firstinspires.ftc.teamcode.biobuzz27.localization.RobotVelocity;
import org.firstinspires.ftc.teamcode.biobuzz27.localization.TagLook;
import org.firstinspires.ftc.teamcode.biobuzz27.shoot.LauncherSubsystem;
import org.firstinspires.ftc.teamcode.biobuzz27.turret.TurretSubsystem;
import org.firstinspires.ftc.teamcode.robot.RobotConstants.Arm;
import org.firstinspires.ftc.teamcode.robot.RobotConstants.Auto;
import org.firstinspires.ftc.teamcode.robot.RobotConstants.Ball;
import org.firstinspires.ftc.teamcode.robot.RobotConstants.Camera;
import org.firstinspires.ftc.teamcode.robot.RobotConstants.Drive;
import org.firstinspires.ftc.teamcode.robot.RobotConstants.Hold;
import org.firstinspires.ftc.teamcode.robot.RobotConstants.IntakeFeed;
import org.firstinspires.ftc.teamcode.robot.RobotConstants.Shooter;
import org.firstinspires.ftc.teamcode.robot.RobotConstants.Turret;

/**
 * ロボット1台。TeleOpとAutoの両方がこれを使う。
 *
 * <p>1周の流れ
 * <pre>
 * readSensors()   読む   … 走行距離、カメラ、モーター → 位置、HIVEの傾き、狙いを決める
 * （コマンド）     決める … 走行、発射、Autoの段階（OpMode側）
 * writeOutputs()  動かす … 共用モーターの使い道を決めて送る
 * </pre>
 */
public final class HokageRobot {
    public final FieldMap field;
    public final DriveSubsystem drive;
    public final IntakeFeedMotor intakeFeed;
    public final HiveSide hiveSide;

    private final Alliance alliance;
    private final boolean outputsEnabled;
    private final List<String> missing = new ArrayList<>();
    private final List<LynxModule> hubs;
    private final SpeedMotor[] wheels;
    private final Servo arm;
    private final Launcher launcher;
    private final StatusLight light;
    private final PinpointSensor pinpoint;
    private final PinpointFilter pinpointFilter = new PinpointFilter();
    private final BackupHeading backupHeading;
    private final PositionSearch search = new PositionSearch();
    private PinpointSample lastMeasured;      // 最後に届いたPinpointの値
    private boolean onBackup, movedByTags;    // IMUの向きで続けている / その間にタグで位置を直した
    private final TagCamera[] cameras;
    private final PoseEstimator position;
    private final RobotVelocity velocity = new RobotVelocity();
    private final TagLook tagLook = new TagLook(cameraViewCenters());
    private final PositionHold hold = new PositionHold(Hold.GAIN, Hold.DEADBAND_M, Hold.MAX_SPEED_MPS, Hold.GIVE_UP_M,
            Hold.TURN_GAIN, toRadians(Hold.TURN_DEADBAND_DEG), Hold.MAX_TURN_RAD_PER_S);
    private PoseEstimator.FusionResult tagFusion;
    private long tagFusionAt;
    private long dashboardAt;

    private final BallisticSolver ballistic;
    private final AimSolver preset;
    private AimSolver.Solution aim;
    private boolean usePreset, aimingWithPreset;
    // 手動（BACK+十字左右）で決めたタレットの向き[rad]。NaN の間は自動でHIVEを追う。
    private double manualTurret = Double.NaN;
    private boolean started;
    private long tagCorrectedAt;
    private boolean everTagCorrected;
    private double drivenWithoutTag; // 最後にタグか決めた場所で位置を直してから走った長さ[m]
    private Pose2d lastOdometry;
    private double trimBearingDeg, trimRpm;

    private boolean armUp = true;
    private boolean drivenWithoutPosition;
    private long wheelsStoppedAt = System.nanoTime(), wheelsMovedAt = Long.MIN_VALUE;
    private long tagResetUntil;
    private String tagResetResult = "";
    private String lastError = "";
    private long loopStarted, loopNanos;

    /** @param newMatch Autoの開始。前の記録を消して、ジャイロを0から測り直す。 */
    public HokageRobot(HardwareMap map, Alliance alliance, Pose2d startIfUnknown, boolean newMatch) {
        this(map, alliance, startIfUnknown, newMatch, RobotConstants.ACTUATOR_OUTPUTS_ENABLED);
    }

    HokageRobot(HardwareMap map, Alliance alliance, Pose2d startIfUnknown, boolean newMatch, boolean outputsEnabled) {
        this.alliance = alliance;
        this.outputsEnabled = outputsEnabled;
        field = new FieldMap(alliance);
        if (newMatch) RobotMemory.clear();
        boolean continued = RobotMemory.usableFor(alliance);

        // 1周に1回だけHubからまとめて読む。読む前に clearBulkCache が必要。
        hubs = map.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        wheels = new SpeedMotor[] {
                new SpeedMotor(map, Drive.FRONT_LEFT, Drive.LEFT_DIRECTION, ZeroPowerBehavior.BRAKE, null, missing, outputsEnabled),
                new SpeedMotor(map, Drive.FRONT_RIGHT, Drive.RIGHT_DIRECTION, ZeroPowerBehavior.BRAKE, null, missing, outputsEnabled),
                new SpeedMotor(map, Drive.REAR_LEFT, Drive.LEFT_DIRECTION, ZeroPowerBehavior.BRAKE, null, missing, outputsEnabled),
                new SpeedMotor(map, Drive.REAR_RIGHT, Drive.RIGHT_DIRECTION, ZeroPowerBehavior.BRAKE, null, missing, outputsEnabled)};
        SpeedMotor intakeFeedMotor = new SpeedMotor(map, IntakeFeed.MOTOR, IntakeFeed.DIRECTION,
                ZeroPowerBehavior.BRAKE, null, missing, outputsEnabled);
        intakeFeed = new IntakeFeedMotor(IntakeFeed.COLLECT_RPM, IntakeFeed.REVERSE_RPM, intakeFeedMotor::setRpm);
        arm = map.tryGet(Servo.class, Arm.SERVO);
        if (arm == null) missing.add(Arm.SERVO);
        launcher = new Launcher(map, missing, outputsEnabled);
        light = StatusLight.from(map, outputsEnabled);

        pinpoint = new PinpointSensor(map, missing);
        if (!continued) pinpoint.calibrate();
        backupHeading = new BackupHeading(map, missing);
        cameras = new TagCamera[] {new TagCamera(map, Camera.FRONT, Camera.FRONT_MOUNT, Camera.FRONT_ON_TURRET, field, missing),
                new TagCamera(map, Camera.REAR, Camera.REAR_MOUNT, Camera.REAR_ON_TURRET, field, missing)};
        position = new PoseEstimator(continued ? RobotMemory.pose() : startIfUnknown, cameras[0].correction);
        hiveSide = new HiveSide(continued ? RobotMemory.hiveEnd() : 0);

        // 実機では、ぶつかりそうという予測で足回りを止めない（いつも null = 障害物なし）。
        drive = new DriveSubsystem(new RobotModel(Drive.WHEELBASE_M, Drive.TRACK_WIDTH_M), Drive.maxWheelSpeed(), .12,
                RobotConstants.Pinpoint.USE_LAST_POSE_FOR, position::pose, position::lastPinpointTimeNanos,
                System::nanoTime, (start, targets, seconds) -> null, this::sendWheels);

        Pose2d turretAxis = new Pose2d(new Point2d(Turret.AXIS_FORWARD_M, 0), 0);
        double maxHood = toRadians(RobotConstants.Hood.MAX_DEG);
        ballistic = new BallisticSolver(turretAxis, Long.MAX_VALUE, new BallisticSolver.Launcher(
                Shooter.HOOD_AXIS_FORWARD, Shooter.HOOD_AXIS_HEIGHT, Shooter.RELEASE_FORWARD, Shooter.RELEASE_UP,
                toRadians(Shooter.ELEVATION_DEG), Shooter.BALL_MPS_PER_RPM, maxHood, Shooter.MIN_RPM, Shooter.MAX_RPM,
                new BallFlight(Ball.DIAMETER_M, Ball.MASS_KG, Ball.DRAG_COEFFICIENT, Ball.AIR_DENSITY)),
                Shooter.USABLE_HALF_HEIGHT, Shooter.MIN_ENTRY);
        preset = AimSolver.withRegions(turretAxis, Long.MAX_VALUE, 0, maxHood, Shooter.MAX_RPM);
    }

    // ---- 1 読む ----

    public void readSensors() {
        long now = System.nanoTime();
        loopNanos = loopStarted == 0 ? 0 : now - loopStarted;
        loopStarted = now;
        for (LynxModule hub : hubs) hub.clearBulkCache();
        if (!readSafely("タレット・シューター", () -> launcher.read(now))) launcher.invalidateFeedback();
        if (!readSafely("Pinpoint", this::readPosition)) velocity.clear();
        if (!readSafely("IMU", this::readBackupHeading)) velocity.clear();
        readSafely("タグの統合", this::readTags);
        // 後でカラーセンサーを足す時は、ここで1周に1回だけ読む（続きは BallEstimate の説明）。
        chooseAim();
    }

    private boolean readSafely(String device, Runnable read) {
        try {
            read.run();
            return true;
        } catch (RuntimeException failure) {
            if (Thread.currentThread().isInterrupted()) throw failure;
            lastError = device + " " + failure;
            return false;
        }
    }

    private void readPosition() {
        PinpointSample sample = pinpointFilter.check(pinpoint.read());
        if (pinpointFilter.restarted()) {
            // 装置が数え直しても、場の位置は最後の値から続ける。
            pinpoint.configure();
            backupHeading.forget();
            position.resetTo(position.pose());
            velocity.clear();
        }
        if (sample != null && onBackup) {
            // 途切れている間にタグで位置を直していれば、そこから続ける。直していなければ、装置が数え続けていた値を使う。
            if (movedByTags) resetPosition(position.pose());
            onBackup = movedByTags = false;
        }
        position.update(System.nanoTime(), sample, null);
        if (sample != null) {
            lastMeasured = sample;
            Pose2d odometry = position.odometryPose();
            velocity.add(sample.timeNanos, odometry);
            if (lastOdometry != null) {
                drivenWithoutTag += Math.hypot(odometry.position.xMeters - lastOdometry.position.xMeters,
                        odometry.position.yMeters - lastOdometry.position.yMeters);
            }
            lastOdometry = odometry;
            drivenWithoutPosition = false;
            backupHeading.learn(System.nanoTime(), sample.headingRadians, velocity.turn());
        }
        // 途切れてから気づくまでの間に走っていたら、最後の場所はもう正しくない。
        if (lastMeasured != null && !positionMeasured() && wheelsMovedAt > Math.max(lastMeasured.timeNanos, tagCorrectedAt)) {
            drivenWithoutPosition = true;
        }
        if (!headingFresh()) velocity.clear();
    }

    /** Pinpointが途切れている間、最後の場所のまま、向きだけIMUの値で更新する。場所はタグが見えれば直る。 */
    private void readBackupHeading() {
        long now = System.nanoTime();
        if (lastMeasured == null || now - lastMeasured.timeNanos < RobotConstants.Pinpoint.USE_LAST_POSE_FOR / 2) return;
        double heading = backupHeading.read();
        if (!Double.isFinite(heading)) return;
        onBackup = true;
        PinpointSample sample = new PinpointSample(now, lastMeasured.xMeters, lastMeasured.yMeters, heading);
        position.update(now, sample, null);
        velocity.add(now, position.odometryPose());
    }

    private void readTags() {
        long now = System.nanoTime();
        for (TagCamera camera : cameras) {
            readSafely(camera == cameras[0] ? "前カメラ" : "後カメラ", () -> camera.readNewTags(now));
        }

        long frontTime = TagCamera.captureTime(cameras[0].pending.peekFirst());
        long rearTime = TagCamera.captureTime(cameras[1].pending.peekFirst());
        long oldest = Math.min(frontTime, rearTime);
        if (oldest > now - Camera.FRAME_HOLD_NANOS) {
            if (now - tagFusionAt > Camera.CORRECTED_FOR) tagFusion = null;
            return;
        }
        // 古い方の画像に近い撮影時刻だけを組にし、使った画像はキューから除く。
        List<TagObservation> front = frontTime - oldest <= Camera.PAIR_WINDOW_NANOS
                ? cameras[0].pending.removeFirst() : Collections.emptyList();
        List<TagObservation> rear = rearTime - oldest <= Camera.PAIR_WINDOW_NANOS
                ? cameras[1].pending.removeFirst() : Collections.emptyList();
        AprilTagCorrection frontCamera = cameraAtCapture(cameras[0], now, frontTime, front);
        AprilTagCorrection rearCamera = cameraAtCapture(cameras[1], now, rearTime, rear);
        boolean slow = Math.hypot(velocity.x(), velocity.y()) <= Camera.MAX_SPEED_MPS
                && Math.abs(velocity.turn()) <= toRadians(Camera.MAX_TURN_DEG_PER_S);
        if (slow) {
            boolean reset = now < tagResetUntil;
            tagFusionAt = now;
            tagFusion = reset ? position.recoverPair(now, wheelsStoppedAt, front, frontCamera, rear, rearCamera,
                    Camera.MAX_DISAGREEMENT_METERS, toRadians(Camera.MAX_RESET_YAW_DISAGREEMENT_DEG))
                    : position.observePair(now, front, frontCamera, rear, rearCamera, Camera.MAX_DISAGREEMENT_METERS);
            noteTagResult(now, tagFusion.result);
            if (reset) finishTagReset();
        }
        seeTilt(frontCamera, rearCamera, frontTime, rearTime);
    }

    private AprilTagCorrection cameraAtCapture(TagCamera camera, long now, long capture, List<TagObservation> tags) {
        if (tags.isEmpty() || now - capture > Camera.MAX_AGE) return null;
        AprilTagCorrection atCapture = camera.atAngle(launcher.turretAngleAt(capture));
        if (atCapture != null) for (TagObservation tag : tags) atCapture.judgeTilt(tag);
        return atCapture;
    }

    private void seeTilt(AprilTagCorrection front, AprilTagCorrection rear, long frontTime, long rearTime) {
        if (tagFusion != null && tagFusion.source == PoseEstimator.FusionSource.CONFLICT) return;
        boolean frontConfirmed = front != null && Long.valueOf(frontTime).equals(cameras[0].hive.confirmedAtNanos());
        boolean rearConfirmed = rear != null && Long.valueOf(rearTime).equals(cameras[1].hive.confirmedAtNanos());
        if (frontConfirmed && rearConfirmed && cameras[0].hive.confirmedEnd() != cameras[1].hive.confirmedEnd()) return;
        if (frontConfirmed) hiveSide.see(cameras[0].hive);
        if (rearConfirmed) hiveSide.see(cameras[1].hive);
    }

    private void noteTagResult(long now, PoseEstimator.TagResult result) {
        if (result != PoseEstimator.TagResult.APPLIED && result != PoseEstimator.TagResult.RELOCATED
                && result != PoseEstimator.TagResult.RECOVERED) return;
        tagCorrectedAt = now;
        everTagCorrected = true;
        movedByTags = onBackup;
        if (!positionMeasured()) drivenWithoutPosition = false;
        drivenWithoutTag = 0;
    }

    private void finishTagReset() {
        if (tagFusion.result == PoseEstimator.TagResult.RECOVERED) {
            tagResetResult = "成功";
            tagResetUntil = 0;
            resetPosition(position.pose());
        } else {
            tagResetResult = "まだ（" + tagFusion.front + " / " + tagFusion.rear + " : " + tagFusion.result + "）";
        }
    }

    /** 車体に固定したカメラにタグが写る範囲の中心[rad]。1台でもタレットに載せたら、いつもHIVEを向くので車体は回さない。 */
    private static double[] cameraViewCenters() {
        if (Camera.FRONT_ON_TURRET || Camera.REAR_ON_TURRET) return new double[0];
        return new double[] {toRadians(Camera.FRONT_VIEW_CENTER), toRadians(Camera.REAR_VIEW_CENTER)};
    }

    /**
     * 撃つ前に、タグが写る向きへ車体を回す。readSensors() の後に1周に1回呼ぶ。
     *
     * @param wanted 撃つボタンを押していて、スティックを動かしていない時だけ true
     */
    public TagLook lookForTags(boolean wanted) {
        boolean known = headingFresh() && !aimingWithPreset && !turretManual() && aim != null;
        long now = System.nanoTime();
        boolean visible = now - tagFusionAt <= Camera.CORRECTED_FOR && tagFusion != null
                && (tagFusion.result == PoseEstimator.TagResult.POSITION_JUMP || tagCorrected());
        tagLook.update(now, wanted, visible, tagCorrected(), known ? aim.bearingRadians : Double.NaN);
        return tagLook;
    }

    /**
     * 押されても元の位置へ戻る。lookForTags() の後に1周に1回呼ぶ。Pinpointが届いていない間は保持しない（操縦はできる）。
     *
     * @param wanted 撃つボタンを押していて、スティックを動かしていない時だけ true
     */
    public void holdPosition(boolean wanted) {
        hold.update(System.nanoTime(), Hold.ENABLED && wanted, positionMeasured() ? position.odometryPose() : null,
                position.odometryRestarts(), Math.hypot(velocity.x(), velocity.y()), velocity.turn(), tagLook.turnRate() != 0);
    }

    public PositionHold hold() {
        return hold;
    }

    /**
     * Autoで位置が分からなくなった時の探し方。Autoの間、1周に1回呼ぶ。
     * 回るかどうかを決めるだけで、実際に回すのは AutoCycleCommand。
     *
     * @param standing 今の段階は走らない（撃つ、待つ）。途切れる前から動いていなければ、場所は変わっていない
     */
    public PositionSearch searchPosition(boolean standing) {
        double heading = headingFresh() ? position.pose().headingRadians : Double.NaN;
        boolean visible = tagFusion != null && (tagCorrected() || tagFusion.result == PoseEstimator.TagResult.POSITION_JUMP);
        if (Double.isNaN(heading) && search.active()) {
            // IMUも使えない時は、同時に写った2枚のタグから、場所と向きの両方を出す。
            visible = Math.max(cameras[0].detectionCount(), cameras[1].detectionCount()) >= 2;
            requestTagReset();
        }
        Point2d goal = field.opening(hiveSide.end()).center;
        Pose2d pose = position.pose();
        double bearing = Math.atan2(goal.yMeters - pose.position.yMeters, goal.xMeters - pose.position.xMeters) - heading;
        double turnToView = Double.isFinite(bearing) ? new TagLook(cameraViewCenters()).turnToward(bearing) : Double.NaN;
        boolean known = !drivenWithoutPosition || tagCorrected() && search.state() == PositionSearch.State.FOUND;
        if (Double.isNaN(heading)) known = standing && !drivenWithoutPosition;
        if (lastMeasured == null) known = true; // 最初から付いていない時は、開始位置のまま撃てるだけ撃つ
        search.update(System.nanoTime(), positionMeasured(), known, visible, everTagCorrected ? tagCorrectedAt : Long.MIN_VALUE, heading, turnToView);
        return search;
    }

    public PositionSearch positionSearch() {
        return search;
    }

    /** 最近、タグで位置を直せたか。 */
    private boolean tagCorrected() {
        return everTagCorrected && System.nanoTime() - tagCorrectedAt <= Camera.CORRECTED_FOR;
    }

    public PoseEstimator.FusionResult tagFusion() {
        return tagFusion;
    }

    /**
     * 狙いは、いつもPinpointの位置と向きから計算する。タグはその位置を直すだけなので、
     * タグが1枚も見えなくても狙いは続き、見えた時に補正が入る。
     */
    private void chooseAim() {
        long now = System.nanoTime();
        // 途切れても、少しの間か、その後に走っていなければ、最後の位置で狙ってよい。
        boolean canCalculate = positionAge(now) <= RobotConstants.Pinpoint.AIM_WITH_LAST_POSE_FOR || !drivenWithoutPosition;
        aimingWithPreset = usePreset || !canCalculate;
        // 撃つ間は電圧が揺れるので、その前の値のまま使う。途中で角度が変わらない。
        if (!launcher.active()) ballistic.preferBelow(launcher.easyRpm());
        AimSolver.Solution solution = aimingWithPreset
                ? preset.fixedInRobot(0, toRadians(Shooter.PRESET_HOOD_DEG), Shooter.PRESET_RPM)
                : ballistic.solve(now, position.pose(), now, field.opening(hiveSide.end()), velocity.x(), velocity.y());
        aim = AimSolver.trimmed(solution, toRadians(trimBearingDeg), trimRpm, Shooter.MAX_RPM);
        aim = AimSolver.facing(aim, manualTurret); // 手動の間だけ、向きを置き換える
    }

    /** 機体から見て狙いが右へ回る速さ[rad/s]。旋回と横移動の分を、タレットが遅れずに打ち消す。 */
    private double targetTurnsRight() {
        if (turretManual() || aimingWithPreset) return 0; // 機体に対して固定
        Point2d robot = position.pose().position, goal = field.opening(hiveSide.end()).center;
        double dx = goal.xMeters - robot.xMeters, dy = goal.yMeters - robot.yMeters;
        double distanceSquared = Math.max(.25, dx * dx + dy * dy);
        return velocity.turn() - (dy * velocity.x() - dx * velocity.y()) / distanceSquared;
    }

    private long positionAge(long now) {
        return lastMeasured == null ? Long.MAX_VALUE : now - lastMeasured.timeNanos;
    }

    // ---- 2 決める（コマンドから使う） ----

    public LauncherSubsystem launcher() {
        return launcher.shooter;
    }

    public LauncherSubsystem.Feedback feedback() {
        return launcher.feedback(targetTurnsRight());
    }

    /** 連射の途中か。回転数が戻るのを待って、給弾だけ止めている間も true。 */
    public boolean isShooting() {
        return launcher.shooter.phase() == LauncherSubsystem.Phase.FEEDING;
    }

    /** いま球をシューターへ送っているか。 */
    public boolean isFeeding() {
        return intakeFeed.use() == IntakeFeedMotor.Use.FEEDING;
    }

    /** Autoで目標の場所へ向かう時の強さと、着いたとみなす範囲。 */
    public AutoCycleCommand.Config autoLimits() {
        return new AutoCycleCommand.Config(Auto.MAX_TURN_RAD_PER_S, Auto.POSITION_TOLERANCE_M,
                toRadians(Auto.HEADING_TOLERANCE_DEG), Auto.POSITION_GAIN, Auto.HEADING_GAIN, Auto.CAPACITY)
                .accelerating(Auto.ACCELERATION, Auto.TURN_ACCELERATION);
    }

    public AimSolver.Solution aim() {
        return aim;
    }

    public Pose2d pose() {
        return position.pose();
    }

    /** Pinpointが届いているか。短い途切れは、届いているうちに入れる。 */
    public boolean positionMeasured() {
        return positionAge(System.nanoTime()) <= RobotConstants.Pinpoint.USE_LAST_POSE_FOR;
    }

    /** 場の向きで走ってよいか。Pinpointが途切れても、IMUの向きがあれば走れる。 */
    public boolean headingFresh() {
        Long last = position.lastPinpointTimeNanos();
        return last != null && System.nanoTime() - last <= RobotConstants.Pinpoint.USE_LAST_POSE_FOR;
    }

    /** この1周で新しい走行距離が届いたか。壁に当たって止まったかの判断に使う。 */
    public boolean positionUpdated() {
        return positionAge(System.nanoTime()) <= loopNanos + 20 * RobotConstants.MS;
    }

    /** 見えたタグの位置と、走行距離で計算した位置が大きく違うか。続けて見えれば、タグの位置へ直る。 */
    public boolean positionDoubtful() {
        return tagFusion != null && tagFusion.result == PoseEstimator.TagResult.POSITION_JUMP;
    }

    /** 決めた場所に置き直した時。 */
    public void resetPosition(Pose2d known) {
        position.resetTo(known);
        velocity.clear();
        drivenWithoutTag = 0;
        lastOdometry = null; // 置き直した分は、走った長さに入れない
        for (TagCamera camera : cameras) camera.pending.clear();
        drivenWithoutPosition = false;
    }

    /** 止まってHIVEのタグ2枚が見えていれば、位置と向きを取り直す。1秒間だけ試す。 */
    public void requestTagReset() {
        tagResetUntil = System.nanoTime() + 1000 * RobotConstants.MS;
        tagResetResult = "タグが見えない";
    }

    public void touchWall(double x, double y) {
        position.touchWall(x, y, Auto.MAX_WALL_CORRECTION_M);
    }

    public void setArm(boolean up) {
        armUp = up;
        double target = up ? Arm.UP_POSITION : Arm.DOWN_POSITION;
        if (outputsEnabled && arm != null && Double.isFinite(target)) arm.setPosition(target);
    }

    public boolean armUp() {
        return armUp;
    }

    public void togglePreset() {
        usePreset = !usePreset;
    }

    public void trimAim(double bearingDeg, double rpm) {
        trimBearingDeg = limit(trimBearingDeg + bearingDeg, Shooter.MAX_TRIM_BEARING_DEG);
        trimRpm = limit(trimRpm + rpm, Shooter.MAX_TRIM_RPM);
    }

    public void clearTrim() {
        trimBearingDeg = trimRpm = 0;
    }

    private static double limit(double value, double most) {
        return Math.max(-most, Math.min(most, value));
    }

    /** 今の向きを正面(0°)にする。手動は終わり、自動でHIVEを追い始める。 */
    public void setTurretFront() {
        launcher.setTurretFront();
        followHive();
    }

    /** 正面を決め直した時、前回の正面から動いていた角度[度]。左が正。前回が無ければ0。 */
    public double turretFrontShiftDeg() {
        return launcher.frontShiftDeg();
    }

    public boolean turretFrontKnown() {
        return launcher.turretFrontKnown();
    }

    /**
     * タレットを手でゆっくり回す。input は -1〜1、左が正。回した時から手動になり、離してもその向きのまま。
     * followHive() を呼ぶまで自動には戻らない。手動の間も発射はできる。
     */
    public void turnTurretByHand(double input) {
        double now = launcher.turretRadians();
        if (Double.isNaN(now)) {
            launcher.turnBeforeFrontIsKnown(input);
            return;
        }
        double wanted = (turretManual() ? manualTurret : now)
                + input * toRadians(Turret.SLOW_DEG_PER_S) * Math.min(loopNanos, 100 * RobotConstants.MS) / 1e9;
        // 引っかかって動かない間に、目標だけ先へ進まないようにする。
        wanted = Math.max(now - toRadians(5), Math.min(now + toRadians(5), wanted));
        manualTurret = Math.max(toRadians(Turret.MIN_DEG), Math.min(toRadians(Turret.MAX_DEG), wanted));
    }

    /** タレットを自動に戻す。 */
    public void followHive() {
        manualTurret = Double.NaN;
    }

    public boolean turretManual() {
        return !Double.isNaN(manualTurret);
    }

    /** 照準の今の状態。画面とLEDの両方がこれを使う。 */
    public AimState aimState() {
        boolean conflict = tagFusion != null && tagFusion.source == PoseEstimator.FusionSource.CONFLICT;
        boolean tag = !conflict && tagCorrected();
        return AimState.of(started, launcher.shooter.tracking(), turretManual(), aimingWithPreset, tag,
                drivenWithoutTag <= Camera.TRUST_WITHOUT_TAG_M);
    }

    /**
     * コマンドの1つがエラーになっても、OpModeごと止めずに次の周へ進む。発射だけ止める。
     * STOPが押された時のSDKの中断は、そのまま通す。
     */
    public void runSafely(Runnable commands, boolean stopRequested) {
        try {
            commands.run();
        } catch (RuntimeException failure) {
            if (stopRequested || Thread.currentThread().isInterrupted()) throw failure;
            lastError = failure.toString();
            launcher.shooter.stop();
        }
    }

    // ---- 3 動かす ----

    private void sendWheels(DriveSubsystem.WheelSpeeds speeds) {
        double[] metersPerSecond = {speeds.frontLeft, speeds.frontRight, speeds.rearLeft, speeds.rearRight};
        boolean moving = false;
        for (int i = 0; i < wheels.length; i++) {
            wheels[i].setRpm(metersPerSecond[i] * Drive.rpmPerMps());
            moving |= metersPerSecond[i] != 0;
        }
        if (moving) {
            wheelsMovedAt = System.nanoTime();
            wheelsStoppedAt = System.nanoTime() + 200 * RobotConstants.MS; // 惰性で動く分
            if (!positionMeasured()) drivenWithoutPosition = true;
        }
    }

    public void writeOutputs() {
        if (!started) backupHeading.forget();
        started = true;
        TurretSubsystem.Tracking tracking = launcher.shooter.tracking();
        light.show(aimState(), aim != null && aim.hasShotSolution() && tracking != null
                && tracking.status == TurretSubsystem.Status.ALIGNED);
        intakeFeed.update(launcher.active(), launcher.feedRpm());
        launcher.driveShooter();
        launcher.remember();
        RobotMemory.save(alliance, position.pose(), hiveSide.end());
    }

    public void stop() {
        tagLook.reset();
        intakeFeed.setCollect(false);
        intakeFeed.setReverse(false);
        drive.stop();
        launcher.shooter.stop();
        intakeFeed.update(false, 0);
        light.off();
        launcher.remember();
    }

    // ---- 表示 ----

    public void show(Telemetry telemetry) {
        Pose2d pose = position.pose();
        if (!outputsEnabled) telemetry.addLine("練習・接続確認（実機出力無効）");
        if (!missing.isEmpty()) telemetry.addData("⚠ 見つからない部品", missing);
        if (Double.isNaN(Arm.UP_POSITION) || Double.isNaN(Arm.DOWN_POSITION)) telemetry.addLine("⚠ 腕の位置が未設定（RobotConstants.Arm）");
        if (RobotConstants.Hood.topPosition() < 0 || RobotConstants.Hood.topPosition() > 1) {
            telemetry.addLine("⚠ フードが上まで動かない。一番下の値か向きが違う（RobotConstants.Hood）");
        }
        if (!launcher.turretFrontKnown()) telemetry.addLine("⚠ タレットの正面が未設定（正面に向けてBACK+X）");
        if (Math.abs(turretFrontShiftDeg()) > Turret.FRONT_SHIFT_WARNING_DEG) {
            telemetry.addData("⚠ タレットの正面が前回と違う", "%+.1f°。合いマークを確かめる", turretFrontShiftDeg());
        }
        if (!lastError.isEmpty()) telemetry.addData("⚠ エラー", lastError);
        telemetry.addData("位置", "x %.2f  y %.2f  向き %.0f°  %s", pose.position.xMeters, pose.position.yMeters,
                Math.toDegrees(pose.headingRadians), positionMeasured() ? "" : "⚠ Pinpoint途切れ（" + pinpoint.status() + "）"
                        + (headingFresh() ? " 向きはIMU" : " 向きも不明"));
        if (!backupHeading.agrees()) telemetry.addLine("⚠ IMUの向きがPinpointと合わない。Hubの取り付けの向き（RobotConstants.HubImu）を確かめる");
        if (search.state() != PositionSearch.State.OFF) {
            telemetry.addData("⚠ 位置を探す", "%s　回った角度 %.0f°　%.1f 秒", searchWords(), Math.toDegrees(search.turnedRadians()), search.seconds());
        }
        telemetry.addData("撃つ側", "%s（%s）", field.raisedSideName(hiveSide.end()), hiveSide.source().label);
        String tracking = aimState().label;
        String detection = String.format("前 %d 枚 / 後 %d 枚", cameras[0].detectionCount(), cameras[1].detectionCount());
        String adoption = tagSummary();
        telemetry.addData("照準", tracking);
        if (tagLook.looking()) telemetry.addLine("⟳ タグを見るため車体を自動で回しています（スティックを動かすとやめる）");
        if (hold.active()) telemetry.addData("位置を保持", "ずれ %.0f cm（スティックを動かすとやめる）", 100 * hold.error());
        telemetry.addData("タグ検出", detection);
        if (tagFusion != null) {
            telemetry.addData("タグの評価", "前 %s (%d) / 後 %s (%d)", tagFusion.front, tagFusion.frontId,
                    tagFusion.rear, tagFusion.rearId);
        }
        telemetry.addData("タグの採用", adoption);
        String target = String.format("%s m  方位 %s°  %s rpm  フード %s°",
                number(aim.distanceMeters, "%.2f"), number(Math.toDegrees(aim.bearingRadians), "%.0f"),
                number(aim.motorRpm, "%.0f"), number(Math.toDegrees(aim.hoodRadians), "%.0f"));
        String shot = aim.shotReason.label + (aim.provisional ? "（未実測）" : "");
        telemetry.addData("狙い", "%s  補正 %+.0f° %+.0f rpm", target, trimBearingDeg, trimRpm);
        telemetry.addData("射撃解", shot);
        telemetry.addData("発射", words(launcher.shooter.feedStatus()));
        telemetry.addLine(launcher.describe());
        telemetry.addData("シューター", launcher.describeShooter());
        telemetry.addData("回収モーター", "%s  インテーク %s  腕 %s", intakeFeed.use().label,
                intakeFeed.collectOn() ? "ON" : "OFF", armUp ? "上" : "下");
        if (!tagResetResult.isEmpty()) telemetry.addData("タグで位置合わせ", tagResetResult);
        telemetry.addData("1周", "%d ms", loopNanos / RobotConstants.MS);
        showDashboard(pose, tracking, detection, adoption, target, shot);
    }

    private String searchWords() {
        switch (search.state()) {
            case SEARCHING: return "ゆっくり回ってタグを探しています";
            case FOUND: return "タグで位置が分かった。撃って駐車します";
            default: return "見つからないので止まっています";
        }
    }

    private String tagSummary() {
        if (tagFusion == null) return "なし";
        if (tagFusion.source == PoseEstimator.FusionSource.CONFLICT) {
            return String.format("食い違い %.2f m、補正保留", tagFusion.disagreementMeters);
        }
        return tagFusion.source + " / " + tagFusion.result
                + "（前 " + tagFusion.front + " / 後 " + tagFusion.rear + "）";
    }

    private static String number(double value, String format) {
        return Double.isFinite(value) ? String.format(format, value) : "—";
    }

    private void showDashboard(Pose2d pose, String tracking, String detection, String adoption, String target, String shot) {
        long now = System.nanoTime();
        if (now - dashboardAt < 100 * RobotConstants.MS) return;
        dashboardAt = now;
        readSafely("Panels", () -> {
            TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();
            panels.addData("実機出力", outputsEnabled ? "有効" : "無効");
            panels.addData("位置", String.format("x %.2f  y %.2f  向き %.0f°", pose.position.xMeters,
                    pose.position.yMeters, Math.toDegrees(pose.headingRadians)));
            panels.addData("照準", tracking);
            panels.addData("射撃解", shot);
            panels.addData("狙い", target);
            panels.addData("シューター", launcher.describeShooter());
            panels.addData("タグ検出", detection);
            panels.addData("タグの採用", adoption);
            panels.addData("腕", Double.isNaN(Arm.UP_POSITION) || Double.isNaN(Arm.DOWN_POSITION)
                    ? "未設定" : armUp ? "上" : "下");
            panels.update();
        });
    }

    private static String words(LauncherSubsystem.FeedStatus status) {
        switch (status) {
            case RELEASED: return "待機";
            case FEEDING: return "撃っている";
            case TURRET_UNAVAILABLE: return "待ち: タレットが使えない";
            case TURRET_UNWINDING: return "待ち: タレットが反対回りで戻っている";
            case TURRET_ALIGNING: return "待ち: タレットの向き";
            case HOOD_ALIGNING: return "待ち: フード";
            case RPM_UNAVAILABLE:
            case RPM_ALIGNING: return "待ち: シューターの回転数";
            case HOLD_TIME: return "待ち: 押し始め";
            default: return "待ち: " + status;
        }
    }
}
