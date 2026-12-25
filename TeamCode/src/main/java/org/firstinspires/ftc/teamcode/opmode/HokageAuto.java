package org.firstinspires.ftc.teamcode.opmode;

import com.seattlesolvers.solverslib.command.CommandOpMode;
import org.firstinspires.ftc.teamcode.biobuzz27.auto.AutoCycleCommand;
import org.firstinspires.ftc.teamcode.biobuzz27.auto.BallEstimate;
import org.firstinspires.ftc.teamcode.biobuzz27.shoot.ShootCommand;
import org.firstinspires.ftc.teamcode.robot.Alliance;
import org.firstinspires.ftc.teamcode.biobuzz27.localization.PositionSearch;
import org.firstinspires.ftc.teamcode.robot.AutoChoice;
import org.firstinspires.ftc.teamcode.robot.AutoPlan;
import org.firstinspires.ftc.teamcode.robot.FieldMap;
import org.firstinspires.ftc.teamcode.robot.HokageRobot;
import org.firstinspires.ftc.teamcode.robot.RobotConstants.Auto;

/**
 * 自動操縦。Driver Stationに出る入口は AutoRed / AutoBlue と、その後ろに Partner / Custom が付くクラス。
 * 種類と動く順番は AutoPlan、置く場所と選べることは AutoChoice に書いてある。
 *
 * <p>INITの前に: 機体を画面に出る開始位置に置き、タレットを正面に向け、腕を上げ、球を4個入れる。
 * INITの後は、ジャイロを測り終わるまで（約1秒）機体に触らない。
 */
abstract class HokageAuto extends CommandOpMode {
    private final Alliance alliance;
    private HokageRobot robot;
    private AutoCycleCommand auto;
    private BallEstimate balls;
    private final AutoPlan plan;
    private final AutoChoice choice;
    // 撃ち終わってからHIVEが傾き終わるまで。それより前に見たタグは、傾く前のものかもしれない。
    private static final long TILT_TAKES = 1_500_000_000L;
    // 傾き終わった後、タグで確かめるのを待つ時間。
    private static final long LOOK_FOR = 1_000_000_000L;
    private int seenSteps;                  // 終わったことを確かめた段階の数
    private long shotEnded;
    private int expectedEnd = -1;           // 予定の傾き。確かめ終わったら -1

    HokageAuto(Alliance alliance, AutoPlan plan) {
        this.alliance = alliance;
        this.plan = plan;
        choice = plan.choice();
    }

    @Override
    public void initialize() {
        robot = createRobot();
        balls = new BallEstimate(Auto.CAPACITY, Auto.SECONDS_PER_BALL, Auto.LAST_BALL_SECONDS);
        planAuto();
    }

    /** choice の内容で、段階を並べ直す。STARTの前だけ。 */
    private void planAuto() {
        AutoCycleCommand.Step[] steps = AutoPlan.steps(choice, robot.field, this::raisedEnd, robot::pose,
                () -> robot.positionSearch().state() == PositionSearch.State.FOUND);
        int park = steps.length - AutoPlan.PARK_STEPS;
        auto = new AutoCycleCommand(robot.autoLimits(), robot.drive, robot.launcher(),
                (armUp, intakeOn) -> {
                    robot.setArm(armUp);
                    robot.intakeFeed.setCollect(intakeOn);
                },
                System::nanoTime, robot::pose, now -> robot.aim(), robot::feedback, balls::held, robot::touchWall,
                steps)
                .finishBy(() -> AutoPlan.parkAt(robot.field, robot.pose()), park)
                .withPoseCheck(robot::positionUpdated)
                .settlingFor(Auto.SETTLE_SECONDS)
                .lookingWith(robot::lookForTags)
                .searchingWith(robot::searchPosition, park - AutoPlan.FOUND_STEPS)
                .withPositionDoubt(robot::positionDoubtful)
                .preparingShots()
                .alwaysAiming();
    }

    HokageRobot createRobot() {
        return new HokageRobot(hardwareMap, alliance, AutoPlan.start(choice, new FieldMap(alliance)), true);
    }

    @Override
    public void initialize_loop() {
        robot.readSensors();
        // 選んだ内容で置く場所も変わるので、下の「置く場所」を見てから置く。
        if (plan == AutoPlan.CUSTOM && choice.change(gamepad1)) planAuto();
        telemetry.addData("Auto", "%s　置く場所: %s", plan.label, choice.startPlace());
        if (plan == AutoPlan.CUSTOM) {
            telemetry.addLine("十字キー: 上下で選び、左右で変える");
            for (String line : choice.lines()) telemetry.addLine(line);
        }
        telemetry.addData("味方", plan.premise);
        telemetry.addLine("タレットは正面？（STARTの時の向きを正面にする） 腕は上？ 球は4個？");
        robot.show(telemetry);
        telemetry.update();
    }

    /** STARTの直後に1回。置いた時の向きをタレットの正面、置いた場所を開始位置とする。 */
    @Override
    public void preRun() {
        robot.readSensors();
        robot.setTurretFront();
        robot.resetPosition(AutoPlan.start(choice, robot.field));
        // 全部の段階が終わった後も、STOPまでタレットはHIVEを向き続ける。
        schedule(auto.andThen(new ShootCommand(robot.launcher(), System::nanoTime, () -> false,
                now -> robot.aim(), robot::feedback).alwaysAiming()));
    }

    @Override
    public void run() {
        robot.readSensors();
        robot.runSafely(super::run, isStopRequested());
        robot.writeOutputs();
        balls.update(System.nanoTime(), robot.isFeeding(), robot.intakeFeed.collectOn());
        assumeTiltAfterShots();

        for (int i = 0; i < auto.stepCount(); i++) {
            AutoCycleCommand.Step step = auto.step(i);
            if (i == auto.stepIndex()) telemetry.addData("▶ " + step.stage(), "%.1f 秒", auto.elapsedSeconds());
            if (step.result() == AutoCycleCommand.Result.SKIPPED) telemetry.addData("とばした: " + step.stage(), step.reason());
        }
        robot.show(telemetry);
        telemetry.update();
    }

    /**
     * 次の段階を選ぶ時に使う、上を向いている端。傾いている途中は、もう予定の側へ傾いたものとして先に動き始める。
     * 傾き終わった後のタグが見えていれば、そちらを使う。
     */
    private int raisedEnd() {
        Long seen = robot.hiveSide.seenAtNanos();
        boolean confirmed = seen != null && seen > shotEnded + TILT_TAKES;
        return expectedEnd < 0 || confirmed ? robot.hiveSide.end() : expectedEnd;
    }

    /**
     * 撃ち終わったら、HIVEは予定どおり反対へ傾いたと考える。
     * 傾き終わった後にタグが見えていれば、予定ではなくタグの方を信じる。後から見えた時もタグで直る。
     */
    private void assumeTiltAfterShots() {
        long now = System.nanoTime();
        for (; seenSteps < Math.min(auto.stepIndex(), auto.stepCount()); seenSteps++) {
            AutoCycleCommand.Step step = auto.step(seenSteps);
            if (step.result() != AutoCycleCommand.Result.DONE || step.tiltsTo() < 0) continue;
            shotEnded = now;
            expectedEnd = step.tiltsTo();
        }
        if (expectedEnd < 0 || now - shotEnded < TILT_TAKES + LOOK_FOR) return;
        robot.hiveSide.assumeUnlessSeenSince(expectedEnd, shotEnded + TILT_TAKES);
        expectedEnd = -1;
    }

    @Override
    public void end() {
        if (robot != null) robot.stop();
    }
}
