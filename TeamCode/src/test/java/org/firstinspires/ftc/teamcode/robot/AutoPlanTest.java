package org.firstinspires.ftc.teamcode.robot;

import static org.junit.Assert.*;

import com.qualcomm.robotcore.hardware.Gamepad;
import java.util.ArrayList;
import java.util.List;
import org.firstinspires.ftc.teamcode.biobuzz27.aim.AimSolver;
import org.firstinspires.ftc.teamcode.biobuzz27.aim.BallFlight;
import org.firstinspires.ftc.teamcode.biobuzz27.aim.BallisticSolver;
import org.firstinspires.ftc.teamcode.biobuzz27.auto.AutoCycleCommand;
import org.firstinspires.ftc.teamcode.biobuzz27.auto.AutoCycleCommand.Result;
import org.firstinspires.ftc.teamcode.biobuzz27.auto.AutoCycleCommand.Step;
import org.firstinspires.ftc.teamcode.biobuzz27.drive.DriveSubsystem;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.Point2d;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.Pose2d;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.RobotModel;
import org.firstinspires.ftc.teamcode.biobuzz27.shoot.LauncherSubsystem;
import org.firstinspires.ftc.teamcode.biobuzz27.turret.TurretSubsystem;
import org.junit.Test;

/**
 * 全部のAutoを、指令どおりに動く機体で最後まで走らせる。すべりや球の動きは入っていない。
 * タレットの範囲、撃つ場所、通る場所を変えて無理が出たら、ここで分かる。
 */
public class AutoPlanTest {
    private static final double WALL = 1.8288, FRONT = .242, SIDE = .219;

    private final BallisticSolver solver = new BallisticSolver(
            new Pose2d(new Point2d(RobotConstants.Turret.AXIS_FORWARD_M, 0), 0), 1,
            new BallisticSolver.Launcher(.058, .1919, -.059, .086, Math.toRadians(77), 5.6 / 5500,
                    Math.toRadians(26), 2500, 6000,
                    new BallFlight(.071, .0249, .47, 1.2)), .08, .45);

    /** 1回分の結果。場所は赤の座標。 */
    private final class Run {
        final FieldMap field;
        final AutoCycleCommand auto;
        final Step[] steps;
        long now;
        Pose2d pose;
        DriveSubsystem.WheelSpeeds wheels;
        double feed, fed;
        int end, volleys;

        Run(AutoChoice choice, Alliance alliance, boolean tilts) {
            field = new FieldMap(alliance);
            pose = AutoPlan.start(choice, field);
            DriveSubsystem drive = new DriveSubsystem(new RobotModel(.210, .276), 2.4, .12, 60_000_000L,
                    () -> pose, () -> now, () -> now, (p, s, t) -> null, value -> wheels = value);
            LauncherSubsystem launcher = new LauncherSubsystem(new LauncherSubsystem.Config(2000, 200, .02, .052, .26, 0, 0),
                    new TurretSubsystem(null, value -> { }), new LauncherSubsystem.Output() {
                        @Override public void feedMotorRpm(double rpm) { feed = rpm; }
                        @Override public void shooterMotorRpm(double rpm) { }
                        @Override public void hoodRadians(Double angle) { }
                    });
            steps = AutoPlan.steps(choice, field, () -> end, () -> pose, () -> false);
            auto = new AutoCycleCommand(new AutoCycleCommand.Config(RobotConstants.Auto.MAX_TURN_RAD_PER_S, .02,
                    Math.toRadians(1.5), 4, 5, 4).accelerating(RobotConstants.Auto.ACCELERATION, RobotConstants.Auto.TURN_ACCELERATION),
                    drive, launcher, (up, on) -> { if (on) fed = 0; }, () -> now, () -> pose, time -> aim(), () -> null,
                    () -> fed >= 2.1 ? 0 : 1, (x, y) -> { }, steps)
                    .finishBy(() -> AutoPlan.parkAt(field, pose), steps.length - AutoPlan.PARK_STEPS);
            auto.initialize();
            int seen = 0;
            while (!auto.isFinished() && now < 30_000_000_000L) {
                now += 20_000_000L;
                int index = auto.stepIndex();
                auto.execute();
                if (index < steps.length && steps[index].shoots()) checkShot(steps[index]);
                move();
                for (; seen < auto.stepIndex(); seen++) {
                    if (!steps[seen].shoots() || steps[seen].result() != Result.DONE) continue;
                    volleys++;
                    if (tilts && steps[seen].tiltsTo() >= 0) end = steps[seen].tiltsTo();
                }
            }
        }

        private AimSolver.Solution aim() {
            return solver.solve(now, pose, now, field.opening(end), 0, 0);
        }

        /** 撃つ段階では、解があり、タレットが範囲の端から10°以上内側にある。 */
        private void checkShot(Step step) {
            if (fed >= 2.1) return;
            AimSolver.Solution shot = aim();
            double turret = Math.toDegrees(shot.bearingRadians);
            assertTrue(step.stage() + " " + shot.shotReason + " x " + x() + " y " + y(), shot.hasShotSolution());
            assertTrue(step.stage() + " タレット " + turret,
                    turret > RobotConstants.Turret.MIN_DEG + 10 && turret < RobotConstants.Turret.MAX_DEG - 10);
            fed += .02; // エンコーダーの無いタレットなので、給弾したことにする
        }

        double x() { return field.axis(pose.position.xMeters); }
        double y() { return field.axis(pose.position.yMeters); }
        double reachX() { return Math.abs(Math.cos(pose.headingRadians)) * FRONT + Math.abs(Math.sin(pose.headingRadians)) * SIDE; }
        double reachY() { return Math.abs(Math.sin(pose.headingRadians)) * FRONT + Math.abs(Math.cos(pose.headingRadians)) * SIDE; }

        private void move() {
            double lever = .243, forward = (wheels.frontLeft + wheels.frontRight + wheels.rearLeft + wheels.rearRight) / 4;
            double left = (wheels.frontRight - wheels.frontLeft + wheels.rearLeft - wheels.rearRight) / 4;
            double turn = (wheels.frontRight - wheels.frontLeft - wheels.rearLeft + wheels.rearRight) / 4 / lever;
            double c = Math.cos(pose.headingRadians), s = Math.sin(pose.headingRadians);
            double x = pose.position.xMeters + (c * forward - s * left) * .02, y = pose.position.yMeters + (s * forward + c * left) * .02;
            double most = 1.61, front = 1.587; // 壁。角では横が x、前が y の壁に当たる
            Pose2d moved = new Pose2d(new Point2d(Math.max(-most, Math.min(most, x)), Math.max(-front, Math.min(front, y))),
                    pose.headingRadians + turn * .02);
            Pose2d before = pose;
            pose = moved;
            // FLOWERは前へ進めなくなるだけの壁とみなす。
            if (Math.abs(x() + .594) < .15 && y() > 1.422 || Math.abs(y() + .594) < .15 && x() < -1.423) pose = before;
            assertTrue("相手の側へ x " + x(), x() + reachX() < 0);
            // HIVEの枠は中央から x 0.628、y 0.495 まで。
            assertFalse("HIVEの枠に近い x " + x() + " y " + y(), x() + reachX() > -.64 && Math.abs(y()) - reachY() < .50);
        }
    }

    /** 選べる組み合わせ全部。積んだ球を撃たない時は、ほかの行は効かない。 */
    private static List<AutoChoice> everyChoice() {
        List<AutoChoice> all = new ArrayList<>();
        for (int bits = 0; bits < 8; bits++) all.add(new AutoChoice((bits & 1) != 0, (bits & 2) != 0, (bits & 4) != 0));
        AutoChoice parkOnly = AutoPlan.CUSTOM.choice(), waiting = AutoPlan.PARTNER.choice();
        parkOnly.shoot = false;
        waiting.waitSeconds = 3;
        all.add(parkOnly);
        all.add(waiting);
        return all;
    }

    @Test public void everyChoiceShootsWithinReachAndParksInTime() {
        for (Alliance alliance : Alliance.values()) for (AutoChoice choice : everyChoice()) for (boolean tilts : new boolean[] {true, false}) {
            Run run = new Run(choice, alliance, tilts);
            String name = String.join(" ", choice.lines()) + " " + alliance + (tilts ? "" : " 傾かない");
            assertTrue(name, run.auto.isFinished() && run.auto.elapsedSeconds() < 28);
            for (Step step : run.steps) assertNotEquals(name + " " + step.stage() + " " + step.reason(), Result.SKIPPED, step.result());
            // PARK: LOADING ZONE（横の壁から0.2795 m、y 0.6225〜1.2065）に一部が入る。LEAVE: 壁に触れない。
            assertTrue(name + " x " + run.x(), run.x() - run.reachX() < -WALL + .2795 - .05 && run.x() - run.reachX() > -WALL + .05);
            assertTrue(name + " y " + run.y(), run.y() + run.reachY() > .6225 + .05 && run.y() - run.reachY() < 1.2065 - .05);
            int places = (choice.corner ? 1 : 0) + (choice.backFlower ? 1 : 0) + (choice.sideFlower ? 1 : 0);
            if (tilts) assertEquals(name, choice.shoot ? 1 + places : 0, run.volleys);
        }
    }

    @Test public void theThreeAutosAndTheirChoices() {
        AutoChoice strong = AutoPlan.STRONG.choice(), partner = AutoPlan.PARTNER.choice(), custom = AutoPlan.CUSTOM.choice();
        assertTrue(strong.corner && strong.backFlower && strong.sideFlower);
        assertTrue(!partner.corner && partner.backFlower && partner.sideFlower);
        assertTrue(custom.corner && custom.backFlower && !custom.sideFlower);
    }

    /** 十字の上下で行を選び、左右で変える。押しっぱなしでは1回だけ。 */
    @Test public void theChoiceIsChangedWithThePadBeforeTheStart() {
        AutoChoice choice = AutoPlan.CUSTOM.choice();
        Gamepad pad = new Gamepad();
        pad.dpad_down = true;
        assertFalse(choice.change(pad));
        assertFalse(choice.change(pad));
        pad.dpad_down = false;
        pad.dpad_right = true;
        assertTrue(choice.change(pad));
        assertFalse(choice.change(pad));
        assertFalse("角の球を「しない」に変えた", choice.corner);
        assertFalse("置く場所も横の壁に変わる", choice.startsAtFrontWall());
        pad.dpad_right = false;
        choice.change(pad);
        pad.dpad_up = true;
        choice.change(pad);
        pad.dpad_up = false;
        choice.change(pad);
        pad.dpad_up = true;
        choice.change(pad); // 一番上から上へ行くと、一番下の「待つ」
        pad.dpad_right = true;
        assertTrue(choice.change(pad));
        assertEquals(1, choice.waitSeconds);
    }

    /** G304: 壁に触れ、自分の側にあり、LOADING ZONEとFLOWERに入っていない。 */
    @Test public void everyStartTouchesTheWallAndNothingElse() {
        for (AutoChoice choice : everyChoice()) {
            Pose2d start = AutoPlan.start(choice, new FieldMap(Alliance.RED));
            double x = start.position.xMeters, y = start.position.yMeters;
            assertEquals(-90, Math.toDegrees(start.headingRadians), 1e-9);
            assertEquals(choice.startPlace(), 0, Math.min(x - SIDE + WALL, y - FRONT + WALL), .006);
            assertTrue(x + SIDE < 0 && y + FRONT < .6225);
            for (double[] flower : new double[][] {{-1.728, -.594}, {-.594, 1.728}}) {
                double dx = Math.max(0, Math.abs(flower[0] - x) - SIDE), dy = Math.max(0, Math.abs(flower[1] - y) - FRONT);
                assertTrue(choice.startPlace(), Math.hypot(dx, dy) > .15);
            }
        }
    }
}
