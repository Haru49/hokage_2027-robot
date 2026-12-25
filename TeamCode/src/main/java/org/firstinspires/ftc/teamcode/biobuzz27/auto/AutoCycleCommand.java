package org.firstinspires.ftc.teamcode.biobuzz27.auto;

import java.util.Objects;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Function;
import java.util.function.IntSupplier;
import java.util.function.LongFunction;
import java.util.function.LongSupplier;
import java.util.function.Supplier;

import com.seattlesolvers.solverslib.command.CommandBase;
import org.firstinspires.ftc.teamcode.biobuzz27.aim.AimSolver;
import org.firstinspires.ftc.teamcode.biobuzz27.drive.DriveSubsystem;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.CoordinateTransform;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.Pose2d;
import org.firstinspires.ftc.teamcode.biobuzz27.localization.PositionSearch;
import org.firstinspires.ftc.teamcode.biobuzz27.localization.TagLook;
import org.firstinspires.ftc.teamcode.biobuzz27.shoot.LauncherSubsystem;

/**
 * Full autonomous cycle as a list of short steps: drive, collect and shoot.
 * A step that cannot finish is marked SKIPPED with a reason and the next step runs.
 *
 * <p>うまくいかない時の動き（どの場合も止まったままにせず、次の段階へ進む）
 * <pre>
 * 何かに当たって進めない       1秒たったら少し下がり、その場所から経路を作り直す。制限時間まで続けて、だめなら次へ（STUCK）
 * 撃つ場所でタグが見えない     lookFirst の段階だけ、見える向きまで車体を回してから撃つ。見えなければそのまま撃つ
 * 撃てる解が出ない             1秒待って次へ（NO_SHOT）。球は持ったまま、次の撃つ場所で撃つ
 * 球を持ったままで回収に来た   満タンに足すと5個になる（G407）ので、その回収は飛ばす（STILL_LOADED）
 * HIVEが予定と違う向き         onlyIf で、上を向いている側の段階だけを行う
 * 位置が分からない             止まり、その場で回ってタグを探す。Pinpointが戻れば続きから。タグだけで分かった時は、
 *                              そこで球を撃ってから、タグを見ながらゆっくり駐車する。見つからなければ止まったまま（POSITION_LOST）
 * 遅れた                       startBefore を過ぎた段階は始めない。finishBy の時刻を過ぎたら最後の段階へ移る
 * </pre>
 * Pausing zeroes every output and freezes the time limits.
 */
public final class AutoCycleCommand extends CommandBase {
    public enum Result { WAITING, RUNNING, DONE, SKIPPED,
        /** 条件に合わず、行う必要がなかった段階。失敗ではない。 */
        NOT_NEEDED }

    /** Arm and intake targets chosen by each step. */
    public interface Collector {
        void set(boolean armUp, boolean intakeOn);
    }

    /** Receives the known robot position on each axis whose wall is touched. NaN means no wall on that axis. */
    public interface WallReference {
        void touched(double xMeters, double yMeters);
    }

    public static final class Step {
        final String stage;
        private double wallX = Double.NaN, wallY = Double.NaN;
        final Pose2d target;
        private Pose2d[] route; // なめらかに通る場所。最後は target。null なら target へまっすぐ
        private double endSpeed; // 0より大きければ、止まらずに次の段階へ続ける
        private BooleanSupplier needed = () -> true;
        private int tiltsTo = -1;
        private boolean lookFirst;
        private double latestStart = Double.POSITIVE_INFINITY;
        final boolean shoot, armUp, intake, predictContact;
        final double speed;
        final long limitNanos;
        private Result result = Result.WAITING;
        private String reason = "-";

        private Step(String stage, Pose2d target, boolean shoot, boolean armUp, boolean intake,
                     boolean predictContact, double speed, double limitSeconds) {
            if (!(limitSeconds > 0) || (target != null && !(speed > 0))) {
                throw new IllegalArgumentException("Invalid auto step");
            }
            this.stage = Objects.requireNonNull(stage);
            this.target = target;
            this.shoot = shoot;
            this.armUp = armUp;
            this.intake = intake;
            this.predictContact = predictContact;
            this.speed = speed;
            limitNanos = Math.round(limitSeconds * 1e9);
        }

        public static Step drive(String stage, Pose2d target, double speed, boolean armUp, double limitSeconds) {
            return new Step(stage, Objects.requireNonNull(target), false, armUp, false, true, speed, limitSeconds);
        }

        /**
         * 通る場所をなめらかな曲線でつないで、途中で止まらずに走る。最後の場所が終点。
         * 経路はこの段階が始まる時に、その時いる場所から作る。
         */
        public static Step path(String stage, double speed, boolean armUp, double limitSeconds, Pose2d... route) {
            Step step = new Step(stage, route[route.length - 1], false, armUp, false, false, speed, limitSeconds);
            step.route = route.clone();
            return step;
        }

        /** 終点で止まらず、この速さ[m/s]のまま次の移動へ続ける。path だけで使う。 */
        public Step rollingInto(double metersPerSecond) {
            endSpeed = metersPerSecond;
            return this;
        }

        /** 始める時にこの条件が成り立つ時だけ行う。 */
        public Step onlyIf(BooleanSupplier condition) {
            needed = Objects.requireNonNull(condition);
            return this;
        }

        /** 予定どおりなら、この段階で撃った後にHIVEがこの向き（端0か端1）へ傾く。 */
        public Step tiltsTo(int end) {
            tiltsTo = end;
            return this;
        }

        /** 撃つ前にタグが見えていなければ、見える向きまで車体を回す。まわりに当たる物がない場所だけで使う。 */
        public Step lookFirst() {
            lookFirst = true;
            return this;
        }

        /** Autoの開始からこの秒数を過ぎていたら始めない。 */
        public Step startBefore(double seconds) {
            latestStart = seconds;
            return this;
        }

        /** Moves away from a wall it touches. The contact prediction would refuse every direction there. */
        public static Step leave(String stage, Pose2d target, double speed, boolean armUp, double limitSeconds) {
            return new Step(stage, Objects.requireNonNull(target), false, armUp, false, false, speed, limitSeconds);
        }

        /**
         * Drives with the intake on and ends early once the robot is full. The target may lie slightly inside
         * a wall or FLOWER: the step also ends when the robot is pressed against it and stops approaching.
         */
        public static Step collect(String stage, Pose2d target, double speed, boolean armUp, double limitSeconds) {
            return new Step(stage, Objects.requireNonNull(target), false, armUp, true, false, speed, limitSeconds);
        }

        /** Robot centre on an axis when this step ends pressed on a field wall. NaN for an axis without a wall. */
        public Step againstWall(double xMeters, double yMeters) {
            wallX = xMeters;
            wallY = yMeters;
            return this;
        }

        /** 何もせずに待つ。 */
        public static Step hold(String stage, boolean armUp, double seconds) {
            return new Step(stage, null, false, armUp, false, false, 0, seconds);
        }

        /** Fires until the robot is empty. */
        public static Step shoot(String stage, boolean armUp, double limitSeconds) {
            return new Step(stage, null, true, armUp, false, false, 0, limitSeconds);
        }

        public String stage() { return stage; }
        /** Null for a shooting step, which stays where the step before ended. */
        public Pose2d target() { return target; }
        /** 途中で通る場所も入れた経路。path でなければ null。 */
        public Pose2d[] route() { return route == null ? null : route.clone(); }
        /** 撃った後にHIVEが傾く予定の向き。予定が無ければ -1。 */
        public int tiltsTo() { return tiltsTo; }
        public boolean shoots() { return shoot; }
        public double limitSeconds() { return limitNanos / 1e9; }
        public Result result() { return result; }
        public String reason() { return reason; }
    }

    public static final class Config {
        final double maxTurnRate, positionTolerance, headingTolerance, positionGain, headingGain;
        final int capacity;
        private double acceleration = 1e6, turnAcceleration = 1e6; // 決めなければ制限なしと同じ

        public Config(double maxTurnRate, double positionTolerance, double headingTolerance,
                      double positionGain, double headingGain, int capacity) {
            if (!(maxTurnRate > 0) || !(positionTolerance > 0) || !(headingTolerance > 0 && headingTolerance < Math.PI)
                    || !(positionGain > 0) || !(headingGain > 0) || capacity <= 0) {
                throw new IllegalArgumentException("Invalid auto cycle limits");
            }
            this.maxTurnRate = maxTurnRate;
            this.positionTolerance = positionTolerance;
            this.headingTolerance = headingTolerance;
            this.positionGain = positionGain;
            this.headingGain = headingGain;
            this.capacity = capacity;
        }

        /** 1秒に変えてよい速さ[m/s²]と旋回の速さ[rad/s²]。車輪がすべると走行距離の計算がずれるため。 */
        public Config accelerating(double metersPerSecond2, double radiansPerSecond2) {
            if (!(metersPerSecond2 > 0) || !(radiansPerSecond2 > 0)) throw new IllegalArgumentException("Invalid acceleration");
            acceleration = metersPerSecond2;
            turnAcceleration = radiansPerSecond2;
            return this;
        }
    }

    private static final long STALLED_NANOS = 300_000_000;
    // 移動中に、これだけの間進めなければ、何かに当たっていると考える。
    private static final long STUCK_NANOS = 1_000_000_000;
    // その時に、来た方へ下がる時間と速さ[m/s]。
    private static final long BACK_OFF_NANOS = 400_000_000;
    private static final double BACK_OFF_SPEED = .5;
    // 撃つ場所で、これだけの間ずっと撃てる解が出なければ、撃たずに次へ進む。
    private static final long NO_SHOT_NANOS = 1_000_000_000;
    // タグが「位置が大きくずれている」と言っている時は、直るまでここまで待つ。
    private static final long CORRECTION_NANOS = 1_000_000_000;
    // 経路の終わりは、曲線ではなく終点そのものへ寄せる[m]。
    private static final double FINAL_APPROACH = .08;
    // 経路から横にずれた時に、戻る速さの上限[m/s]。
    private static final double MAX_SIDE_CORRECTION = .4;
    // 予定した減速に、追いつく余裕を残す。
    private static final double PLANNED_SHARE = .8;
    // The robot centre at a wall is only known while the robot is square to it.
    private static final double SQUARE_TO_WALL = Math.toRadians(5);

    private final Config config;
    private final DriveSubsystem drive;
    private final LauncherSubsystem launcher;
    private final Collector collector;
    private final LongSupplier clock;
    private final Supplier<Pose2d> pose;
    private final LongFunction<AimSolver.Solution> aim;
    private final Supplier<LauncherSubsystem.Feedback> feedback;
    private final IntSupplier held;
    private final WallReference walls;
    private final Step[] steps;
    private int index;
    private long stepElapsed, elapsed, last;
    private double closest;
    private long closestAt;
    private boolean paused;
    private String driveStatus = "IDLE";
    private BooleanSupplier poseUpdated = () -> true;
    private BooleanSupplier positionDoubtful = () -> false;
    private long settleNanos;
    private Function<Boolean, TagLook> look;
    private Function<Boolean, PositionSearch> search;
    private int whenFoundByTags;
    private boolean tagsOnly; // Pinpointが無く、タグだけで位置が分かっている。
    // その時の速さの上限[m/s]。タグは1秒に数回しか届かないので、ゆっくり走る。
    private static final double TAGS_ONLY_SPEED = .30;
    private boolean prepareShots, alwaysAim;
    private SmoothPath path;
    private double commandedX, commandedY, commandedTurn; // 前の周に出した速さ。急に変えないために覚える
    private long noShotSince;
    private boolean stillLoaded; // 撃つ段階を、撃ち終わらずに飛ばした
    private int lastStep = Integer.MAX_VALUE;
    private DoubleSupplier finishBy = () -> Double.POSITIVE_INFINITY;
    private long backOffUntil; // 下がり終わる時刻。0なら下がっていない
    private double backOffX, backOffY;

    public AutoCycleCommand(Config config, DriveSubsystem drive, LauncherSubsystem launcher, Collector collector,
                            LongSupplier clock, Supplier<Pose2d> pose, LongFunction<AimSolver.Solution> aim,
                            Supplier<LauncherSubsystem.Feedback> feedback, IntSupplier held,
                            WallReference walls, Step... steps) {
        this.config = Objects.requireNonNull(config);
        this.drive = Objects.requireNonNull(drive);
        this.launcher = Objects.requireNonNull(launcher);
        this.collector = Objects.requireNonNull(collector);
        this.clock = Objects.requireNonNull(clock);
        this.pose = Objects.requireNonNull(pose);
        this.aim = Objects.requireNonNull(aim);
        this.feedback = Objects.requireNonNull(feedback);
        this.held = Objects.requireNonNull(held);
        this.walls = Objects.requireNonNull(walls);
        this.steps = steps.clone();
        for (Step step : this.steps) Objects.requireNonNull(step);
        if (steps.length == 0) throw new IllegalArgumentException("Auto needs steps");
        addRequirements(drive, launcher, launcher.turret());
    }

    /** Tells whether odometry is arriving now. Without it, a robot that seems not to move is not judged as pressed. */
    public AutoCycleCommand withPoseCheck(BooleanSupplier poseUpdated) {
        this.poseUpdated = Objects.requireNonNull(poseUpdated);
        return this;
    }

    /** 走って着いてから撃つまで待つ時間[秒]。着いた直後は、まだ走っていると計算して狙いを横へずらしているため。 */
    public AutoCycleCommand settlingFor(double seconds) {
        settleNanos = Math.round(seconds * 1e9);
        return this;
    }

    /** 今の位置をタグが疑っているか。疑っている間は、少しだけ撃つのを待つ。 */
    public AutoCycleCommand withPositionDoubt(BooleanSupplier doubtful) {
        positionDoubtful = Objects.requireNonNull(doubtful);
        return this;
    }

    /** 撃つ前にタグを見る動き。lookFirst の段階の間だけ true で呼ぶ。 */
    public AutoCycleCommand lookingWith(Function<Boolean, TagLook> look) {
        this.look = Objects.requireNonNull(look);
        return this;
    }

    /**
     * 位置が分からなくなった時の探し方。
     *
     * @param search 止まっている段階（撃つ、待つ）なら true で、1周に1回呼ぶ
     * @param index Pinpointが戻らず、タグだけで位置が分かった時に移る段階
     */
    public AutoCycleCommand searchingWith(Function<Boolean, PositionSearch> search, int index) {
        this.search = Objects.requireNonNull(search);
        whenFoundByTags = index;
        return this;
    }

    /** Spins the wheel and aims already during the drive before a shot. */
    public AutoCycleCommand preparingShots() {
        prepareShots = true;
        return this;
    }

    /** 撃たない段階でも、タレットを狙いに向け続ける。 */
    public AutoCycleCommand alwaysAiming() {
        alwaysAim = true;
        return this;
    }

    /** この時刻[秒]を過ぎたら、途中でも index の段階（駐車など）へ移る。時刻は毎周聞く。 */
    public AutoCycleCommand finishBy(DoubleSupplier seconds, int index) {
        lastStep = index;
        finishBy = Objects.requireNonNull(seconds);
        return this;
    }

    @Override public void initialize() {
        index = 0;
        zeroOutputs();
        path = null;
        stillLoaded = false;
        noShotSince = backOffUntil = 0;
        stepElapsed = elapsed = closestAt = 0;
        closest = Double.POSITIVE_INFINITY;
        last = clock.getAsLong();
        for (Step step : steps) {
            step.result = Result.WAITING;
            step.reason = "-";
        }
        startNeededStep();
    }

    /** 条件に合わない段階を飛ばし、次に行う段階を始める。 */
    private void startNeededStep() {
        while (index < steps.length && !needed(index)) {
            steps[index].result = Result.NOT_NEEDED;
            steps[index].reason = !steps[index].needed.getAsBoolean() ? "CONDITION"
                    : steps[index].intake && stillLoaded ? "STILL_LOADED" : "TOO_LATE";
            index++;
        }
        if (index < steps.length) steps[index].result = Result.RUNNING;
    }

    private boolean needed(int i) {
        Step step = steps[i];
        return step.needed.getAsBoolean() && elapsed <= step.latestStart * 1e9 && !(step.intake && stillLoaded);
    }

    /** Applies from the next cycle, so the pausing cycle already commands zero. */
    public void setPaused(boolean paused) {
        this.paused = paused;
    }

    @Override public void execute() {
        long now = clock.getAsLong(), passed = Math.max(0, now - last);
        last = now;
        if (isFinished()) return;
        if (paused) {
            zeroOutputs();
            return;
        }
        elapsed += passed;
        stepElapsed += passed;
        if (index < lastStep && elapsed / 1e9 >= finishBy.getAsDouble()) {
            // 残り時間が少ない。今の段階を切り上げて、最後の段階だけを行う。
            steps[index].reason = "OUT_OF_TIME";
            end(Result.SKIPPED, "OUT_OF_TIME", lastStep);
            if (isFinished()) return;
        }
        if (positionLost(passed)) return;
        Step step = steps[index];
        collector.set(step.armUp, step.intake && held.getAsInt() < config.capacity);
        if (step.shoot) shoot(step, passed / 1e9);
        else if (step.target == null) {
            stopWheels();
            if (stepElapsed >= step.limitNanos) end(Result.DONE, "-");
        } else {
            driveTo(step, passed / 1e9);
            boolean prepare = prepareShots && step.result == Result.RUNNING && !step.intake && nextIsShot();
            if (prepare || (alwaysAim && step.result == Result.RUNNING)) {
                LauncherSubsystem.Feedback sample = feedback.get();
                long measured = clock.getAsLong();
                if (prepare) launcher.prepare(measured, aim.apply(measured), sample);
                else launcher.follow(measured, aim.apply(measured), sample);
            }
        }
        if (step.result == Result.RUNNING && stepElapsed >= step.limitNanos) end(Result.SKIPPED, "TIME_LIMIT");
    }

    /** 位置が分からない間は、ほかの動きをせずに探す。その間も、段階の制限時間は進めない。 */
    private boolean positionLost(long passed) {
        if (search == null) return false;
        PositionSearch now = search.apply(steps[index].target == null);
        tagsOnly = now.state() == PositionSearch.State.FOUND;
        if (!now.active()) {
            if (tagsOnly && index < whenFoundByTags) {
                end(Result.SKIPPED, "POSITION_LOST", whenFoundByTags, "POSITION_LOST");
                return isFinished();
            }
            return false;
        }
        stepElapsed -= passed;
        path = null;
        closest = Double.POSITIVE_INFINITY;
        closestAt = noShotSince = stepElapsed;
        backOffUntil = 0;
        commandedX = commandedY = commandedTurn = 0;
        driveStatus = "SEARCHING";
        collector.set(steps[index].armUp, false);
        // 向きも分からないことがあるので、機体から見た旋回だけを使う。
        drive.driveManual(0, now.forward(), now.turnRate(), false, false);
        launcher.stopShooting();
        return true;
    }

    private boolean nextIsShot() {
        int next = index + 1;
        while (next < steps.length && !needed(next)) next++;
        return next < steps.length && steps[next].shoot;
    }

    private void shoot(Step step, double seconds) {
        TagLook looking = look == null ? null : look.apply(step.lookFirst && held.getAsInt() > 0);
        if (looking != null && looking.looking()) {
            command(step, 0, 0, looking.turnRate(), seconds);
            LauncherSubsystem.Feedback sample = feedback.get();
            long measured = clock.getAsLong();
            launcher.prepare(measured, aim.apply(measured), sample);
            noShotSince = stepElapsed;
            return;
        }
        stopWheels();
        if (held.getAsInt() == 0) {
            stillLoaded = false;
            end(Result.DONE, "-");
            return;
        }
        // Read first and take the time after it, so the sample is never newer than the time.
        LauncherSubsystem.Feedback sample = feedback.get();
        long measured = clock.getAsLong();
        AimSolver.Solution solution = aim.apply(measured);
        boolean feeding = launcher.phase() == LauncherSubsystem.Phase.FEEDING;
        if (feeding || solution != null && solution.hasShotSolution()) {
            noShotSince = stepElapsed;
            if (!feeding && stepElapsed < (positionDoubtful.getAsBoolean() ? CORRECTION_NANOS : settleNanos)) {
                launcher.prepare(measured, solution, sample);
                return;
            }
            launcher.update(measured, true, solution, sample);
            return;
        }
        // 入らないと分かっている球は撃たない。向きと回転数だけ合わせて待つ。
        launcher.prepare(measured, solution, sample);
        if (stepElapsed - noShotSince >= NO_SHOT_NANOS) {
            step.reason = "NO_SHOT";
            end(Result.SKIPPED, "NO_SHOT");
        }
    }

    private void driveTo(Step step, double seconds) {
        Pose2d here = pose.get();
        if (here == null) {
            stopWheels();
            driveStatus = "NO_POSE";
            closestAt = stepElapsed;
            return;
        }
        if (step.intake && held.getAsInt() >= config.capacity) {
            end(Result.DONE, "-");
            return;
        }
        if (stepElapsed < backOffUntil) {
            command(step, backOffX, backOffY, 0, seconds);
            closestAt = stepElapsed;
            return;
        }
        if (step.route != null && path == null) {
            path = new SmoothPath(here, step.route, step.speed, step.endSpeed, PLANNED_SHARE * config.acceleration, config.maxTurnRate);
        }
        double dx = step.target.position.xMeters - here.position.xMeters;
        double dy = step.target.position.yMeters - here.position.yMeters;
        double distance = Math.hypot(dx, dy);
        double turn = CoordinateTransform.fieldToRobot(here, step.target).headingRadians;
        double left = distance;
        if (path != null) {
            path.moveTo(here.position.xMeters, here.position.yMeters);
            left = Math.max(distance, path.remaining());
        }
        boolean atPosition = distance <= config.positionTolerance, atHeading = Math.abs(turn) <= config.headingTolerance;
        // 止まらずに続ける時は、終点の近くまで来たらすぐ次の段階へ移る。
        if (atPosition && atHeading || step.endSpeed > 0 && left <= FINAL_APPROACH) {
            end(Result.DONE, "-");
            return;
        }
        if (left + Math.abs(turn) * .2 < closest - .004) {
            closest = left + Math.abs(turn) * .2;
            closestAt = stepElapsed;
        } else if (!poseUpdated.getAsBoolean()) {
            closestAt = stepElapsed;
        } else if (step.intake && stepElapsed - closestAt >= STALLED_NANOS) {
            boolean atWall = !Double.isNaN(step.wallX) || !Double.isNaN(step.wallY);
            if (atWall && Math.abs(turn) <= SQUARE_TO_WALL) walls.touched(step.wallX, step.wallY);
            end(Result.DONE, "PRESSED");
            return;
        } else if (stepElapsed - closestAt >= STUCK_NANOS) {
            step.reason = "STUCK"; // 制限時間まで進めなかった時の理由になる
            backOff(here);
            return;
        }
        if (path != null && path.remaining() > FINAL_APPROACH) {
            follow(step, here, seconds);
            return;
        }
        // 残りの距離で止まれる速さまでにする。
        double fastest = Math.min(step.speed, Math.sqrt(2 * PLANNED_SHARE * config.acceleration * distance));
        double gain = atPosition ? 0 : Math.min(config.positionGain, fastest / distance);
        double turnRate = Math.min(config.maxTurnRate, Math.sqrt(2 * PLANNED_SHARE * config.turnAcceleration * Math.abs(turn)));
        double rotation = atHeading ? 0 : Math.copySign(Math.min(turnRate, Math.abs(turn) * config.headingGain), turn);
        command(step, dx * gain, dy * gain, rotation, seconds);
    }

    /** 進もうとしていた向きの反対へ少し下がる。下がった後、経路はその場所から作り直す。 */
    private void backOff(Pose2d here) {
        double x = path != null ? path.x() - here.position.xMeters : steps[index].target.position.xMeters - here.position.xMeters;
        double y = path != null ? path.y() - here.position.yMeters : steps[index].target.position.yMeters - here.position.yMeters;
        if (path != null && Math.hypot(x, y) < .02) {
            x = path.directionX();
            y = path.directionY();
        }
        double length = Math.max(1e-6, Math.hypot(x, y));
        backOffX = -x / length * BACK_OFF_SPEED;
        backOffY = -y / length * BACK_OFF_SPEED;
        backOffUntil = stepElapsed + BACK_OFF_NANOS;
        path = null;
        closest = Double.POSITIVE_INFINITY;
    }

    /** 曲線に沿って走る。進む向きの速さに、曲線へ戻る動きと、曲線に合わせた旋回を足す。 */
    private void follow(Step step, Pose2d here, double seconds) {
        double offX = path.x() - here.position.xMeters, offY = path.y() - here.position.yMeters;
        double off = Math.hypot(offX, offY);
        double back = off == 0 ? 0 : Math.min(config.positionGain, MAX_SIDE_CORRECTION / off);
        // 出だしは止まっているので、曲線の旋回も今の速さに合わせて始める。
        double speed = Math.min(path.speed(), Math.hypot(commandedX, commandedY) + config.acceleration * seconds);
        double error = Math.IEEEremainder(path.heading() - here.headingRadians, 2 * Math.PI);
        double rotation = path.headingPerMeter() * speed + error * config.headingGain;
        rotation = Math.max(-config.maxTurnRate, Math.min(config.maxTurnRate, rotation));
        command(step, path.directionX() * path.speed() + offX * back, path.directionY() * path.speed() + offY * back, rotation, seconds);
    }

    /** 前の周の速さから、決めた加速度の分だけ近づけて車輪へ送る。 */
    private void command(Step step, double x, double y, double turn, double seconds) {
        double speed = Math.hypot(x, y), slower = tagsOnly && speed > TAGS_ONLY_SPEED ? TAGS_ONLY_SPEED / speed : 1;
        x *= slower;
        y *= slower;
        double changeX = x - commandedX, changeY = y - commandedY, change = Math.hypot(changeX, changeY);
        double most = config.acceleration * seconds, share = change > most ? most / change : 1;
        commandedX += changeX * share;
        commandedY += changeY * share;
        double mostTurn = config.turnAcceleration * seconds;
        commandedTurn += Math.max(-mostTurn, Math.min(mostTurn, turn - commandedTurn));
        driveStatus = drive.driveManual(commandedX, commandedY, commandedTurn, true, step.predictContact);
        if (!"DRIVING".equals(driveStatus)) {
            step.reason = driveStatus;
            commandedX = commandedY = commandedTurn = 0; // 車輪は止まっている
        }
    }

    private void stopWheels() {
        commandedX = commandedY = commandedTurn = 0;
        drive.stop();
    }

    private void end(Result result, String reason) {
        end(result, reason, index + 1);
    }

    private void end(Result result, String reason, int next) {
        end(result, reason, next, "OUT_OF_TIME");
    }

    /** @param passedOver 間にある、行わなかった段階の理由 */
    private void end(Result result, String reason, int next, String passedOver) {
        boolean rolling = result == Result.DONE && steps[index].endSpeed > 0 && next < steps.length && !nextIsShot();
        steps[index].result = result;
        steps[index].reason = result == Result.SKIPPED && !"-".equals(steps[index].reason) ? steps[index].reason : reason;
        if (steps[index].shoot && result == Result.SKIPPED) stillLoaded = true;
        if (rolling) {
            // 車輪は止めずに、次の移動へそのまま続ける。
        } else if (prepareShots && !steps[index].shoot && nextIsShot() && next == index + 1) {
            // The wheel is already spinning for the next step.
            stopWheels();
            driveStatus = "IDLE";
        } else {
            // 次の段階があるなら、タレットは止めずに向け続ける。
            zeroOutputs(alwaysAim && index + 1 < steps.length ? launcher::stopShooting : launcher::stop);
        }
        while (++index < next) { // 行わずに通り過ぎた段階
            steps[index].result = Result.SKIPPED;
            steps[index].reason = passedOver;
        }
        if (look != null) look.apply(false);
        stepElapsed = closestAt = noShotSince = backOffUntil = 0;
        closest = Double.POSITIVE_INFINITY;
        path = null;
        startNeededStep();
    }

    private void zeroOutputs() {
        zeroOutputs(launcher::stop);
    }

    private void zeroOutputs(Runnable stopLauncher) {
        driveStatus = "IDLE";
        RuntimeException failure = null;
        for (Runnable stop : new Runnable[] {this::stopWheels, stopLauncher,
                () -> collector.set(index < steps.length ? steps[index].armUp : true, false)}) {
            try { stop.run(); }
            catch (RuntimeException error) { if (failure == null) failure = error; else failure.addSuppressed(error); }
        }
        if (failure != null) throw failure;
    }

    @Override public boolean isFinished() { return index >= steps.length; }

    @Override public void end(boolean interrupted) { zeroOutputs(); }

    public int stepIndex() { return index; }
    public Step step(int i) { return steps[i]; }
    public int stepCount() { return steps.length; }
    public double elapsedSeconds() { return elapsed / 1e9; }
    public String driveStatus() { return driveStatus; }
    public boolean paused() { return paused; }
}
