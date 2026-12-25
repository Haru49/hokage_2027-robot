package org.firstinspires.ftc.teamcode.robot;

import static org.firstinspires.ftc.teamcode.biobuzz27.auto.AutoCycleCommand.Step.collect;
import static org.firstinspires.ftc.teamcode.biobuzz27.auto.AutoCycleCommand.Step.path;
import static org.firstinspires.ftc.teamcode.biobuzz27.auto.AutoCycleCommand.Step.shoot;

import java.util.ArrayList;
import java.util.List;
import java.util.function.BooleanSupplier;
import java.util.function.IntSupplier;
import java.util.function.Supplier;
import org.firstinspires.ftc.teamcode.biobuzz27.auto.AutoCycleCommand.Result;
import org.firstinspires.ftc.teamcode.biobuzz27.auto.AutoCycleCommand.Step;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.Pose2d;

/**
 * Autoの種類と、それぞれの順番と場所。赤の座標で書く。青は場の中心で180°回した場所になる。
 *
 * <p>何をするかは AutoChoice が決め、steps() がその分だけ段階を並べる。最後は必ずLOADING ZONEへ入って終わる（LEAVE 3点とPARK 5点）。
 * path はなめらかな曲線で走り抜ける移動、collect はインテークを回しながら押し当てる移動、shoot は止まって撃つ。
 * collect を除いて、段階の数字は 最高速度[m/s]、腕、制限時間[秒]、通る場所 の順。
 */
public enum AutoPlan {
    STRONG("強い場所", "味方は、角・2つのFLOWER・奥を使わない"),
    PARTNER("味方と被りにくい", "味方は、最初の約7秒だけ手前の撃つ場所を空ける。その後は手前と角を自由に使える"),
    CUSTOM("選んで変える", "選んだ場所を、味方は使わない");

    /** Driver Stationに出す名前と、味方に頼むこと。 */
    public final String label, premise;

    AutoPlan(String label, String premise) {
        this.label = label;
        this.premise = premise;
    }

    /** このAutoで行うこと。CUSTOM だけ、STARTの前に変えられる。 */
    public AutoChoice choice() {
        return new AutoChoice(this != PARTNER, true, this != CUSTOM);
    }

    private static final double NO_WALL = Double.NaN;
    // 【確認】機体の前・右を壁に当てた時の、機体中心の位置（シムの形から）。
    private static final double FRONT_AT_WALL_Y = -1.587, SIDE_AT_WALL_X = -1.610;
    private static final boolean ARM_UP = true, ARM_DOWN = false;
    // 端0 = 試合開始の傾き（手前が上）、端1 = 反対へ傾いた後（奥が上）。
    private static final int FRONT_UP = 0, BACK_UP = 1;
    // Autoは30秒。駐車の場所まで HOME_SPEED[m/s] の遅さで走っても、この時刻に着くように引き上げる。
    private static final double HOME_AT = 28.0, HOME_SPEED = .30;
    // 後ろのカメラ（左150°向き）にHIVEのタグが写る向きで撃つ。写れば、撃つ前に位置のずれが直る。
    private static final double BACK_SHOT_HEADING = 107, FRONT_SHOT_HEADING = 210;
    private static final double HOME_X = -1.45, HOME_Y = .72;

    /** 開始位置。どちらも壁に触れ、LOADING ZONEとFLOWERには触れない（G304）。 */
    public static Pose2d start(AutoChoice choice, FieldMap field) {
        return choice.startsAtFrontWall() ? field.autoStart() : field.pose(-1.606, .05, -90);
    }

    /** この時刻[秒]を過ぎたら、途中でも駐車へ移る。遠くにいるほど早い。 */
    public static double parkAt(FieldMap field, Pose2d here) {
        double distance = Math.hypot(field.axis(here.position.xMeters) - HOME_X, field.axis(here.position.yMeters) - HOME_Y);
        return HOME_AT - distance / HOME_SPEED;
    }

    /** 駐車の段階の数。いつも最後にある。FLOWERにいれば抜いてから、いる側に合う1つを行う。 */
    public static final int PARK_STEPS = 4;
    /** その前に1つだけある、位置を見失ってタグで見つけ直した時に、その場で撃つ段階。ふだんは行わない。 */
    public static final int FOUND_STEPS = 1;

    private static final double SPEED = 1.5, SHAKE = .03;

    private static final class Situation {
        final FieldMap field;
        final BooleanSupplier frontUp, backUp, atBack;
        final Supplier<Pose2d> pose;

        Situation(FieldMap field, IntSupplier raisedEnd, Supplier<Pose2d> pose) {
            this.field = field;
            this.pose = pose;
            frontUp = () -> raisedEnd.getAsInt() == FRONT_UP;
            backUp = () -> raisedEnd.getAsInt() == BACK_UP;
            atBack = () -> field.axis(pose.get().position.yMeters) > .5; // HIVEより奥にいるか
        }

        /** 下げた腕が、まだ奥のFLOWERに届く場所にいるか。抜けかけの時も含める。 */
        boolean inBackFlower() {
            return Math.abs(field.axis(pose.get().position.xMeters) + .594) < .30 && field.axis(pose.get().position.yMeters) > 1.26;
        }

        /** 下げた腕が、まだ横のFLOWERに届く場所にいるか。 */
        boolean inSideFlower() {
            return Math.abs(field.axis(pose.get().position.yMeters) + .594) < .30 && field.axis(pose.get().position.xMeters) < -1.26;
        }

        Pose2d at(double x, double y, double heading) {
            return field.pose(x, y, heading);
        }
    }

    /**
     * @param raisedEnd   今どちらのCELLが上を向いているか（タグで確かめた向き。見えなければ予定）
     * @param pose        今いる場所
     * @param foundByTags 位置を見失った後、タグだけで見つけ直した状態か
     */
    public static Step[] steps(AutoChoice choice, FieldMap field, IntSupplier raisedEnd, Supplier<Pose2d> pose,
                               BooleanSupplier foundByTags) {
        List<Step> steps = new ArrayList<>();
        Situation now = new Situation(field, raisedEnd, pose);
        if (choice.waitSeconds > 0) steps.add(Step.hold("味方を待つ", ARM_UP, choice.waitSeconds));
        if (choice.shoot) {
            shootPreload(steps, now, choice.corner);
            // 1回目に傾かせるのは積んだ4個、2回目は反対側に入れた8個。奥へ入れた回数を数えて、傾く予定を決める。
            int backShots = 0;
            if (choice.corner) {
                cornerThenShoot(steps, now);
                backShots++;
                if (choice.backFlower) backFlowerThenShoot(steps, now, ++backShots >= 2);
                if (choice.sideFlower) sideFlowerThenShoot(steps, now, ++backShots >= 2);
            } else {
                // 角へ行かない時は、近い横のFLOWERから。
                if (choice.sideFlower) sideFlowerThenShoot(steps, now, ++backShots >= 2);
                if (choice.backFlower) backFlowerThenShoot(steps, now, ++backShots >= 2);
            }
        }
        steps.add(shoot("見つけ直した場所で撃つ", ARM_UP, 5).onlyIf(foundByTags));
        park(steps, now, choice.shoot);
        return steps.toArray(new Step[0]);
    }

    /** 飛ばされずに始まった段階か。途中で切り上げていても true。 */
    private static boolean ran(Step step) {
        return step.result() == Result.DONE || step.result() == Result.SKIPPED;
    }

    private static void shootPreload(List<Step> steps, Situation now, boolean fromFrontWall) {
        String stage = "積んだ球を撃つ";
        // 手前の壁からは、機体を回さず、角へ向かう途中で撃つ。
        steps.add(fromFrontWall ? path(stage, SPEED, ARM_UP, 3, now.at(-1.15, -1.42, -90))
                : path(stage, SPEED, ARM_UP, 6, now.at(-1.30, -.45, -90), now.at(-1.10, -1.15, -90)));
        steps.add(shoot(stage, ARM_UP, 5).tiltsTo(BACK_UP));
    }

    /** 角の黄球4個。壁に押し当てたまま横へ動いて取る。押し当てた時に位置も直す。その後、反対側（奥）から撃つ。 */
    private static void cornerThenShoot(List<Step> steps, Situation now) {
        String stage = "角の球";
        double wallX = now.field.axis(SIDE_AT_WALL_X), wallY = now.field.axis(FRONT_AT_WALL_Y);
        steps.add(path(stage, SPEED, ARM_UP, 4, now.at(-1.52, -1.48, -90)).rollingInto(.4));
        steps.add(collect(stage, now.at(-1.56, -1.66, -90), .5, ARM_UP, 1.5).againstWall(NO_WALL, wallY));
        steps.add(collect(stage, now.at(-1.68, -1.62, -90), .3, ARM_UP, 1.5).againstWall(wallX, wallY));
        // 少しずれて残った球のために、もう1往復する。
        steps.add(collect(stage, now.at(-1.52, -1.62, -90), .4, ARM_UP, 1.0).againstWall(NO_WALL, wallY));
        steps.add(collect(stage, now.at(-1.68, -1.62, -90), .4, ARM_UP, 1.0).againstWall(wallX, wallY));

        // 予定と違って手前が上のままなら、手前からもう一度撃つ。
        Step again = shoot("角の球を手前から撃つ", ARM_UP, 5).lookFirst().onlyIf(now.frontUp).tiltsTo(BACK_UP);
        steps.add(path("角の球を手前から撃つ", SPEED, ARM_UP, 3, now.at(-1.15, -1.42, -90)).onlyIf(now.frontUp));
        steps.add(again);
        // HIVEの外側を回って奥へ。走りながら左へ回り、着いた時にFLOWERの方を向く。
        BooleanSupplier goAround = () -> now.backUp.getAsBoolean() && !ran(again);
        steps.add(path("角の球を奥から撃つ", SPEED, ARM_UP, 8, now.at(-1.38, -1.22, -70), now.at(-1.16, -.60, 0),
                now.at(-1.13, .45, 60), now.at(-.74, 1.17, BACK_SHOT_HEADING)).onlyIf(goAround));
        steps.add(shoot("角の球を奥から撃つ", ARM_UP, 5).lookFirst().onlyIf(goAround));
    }

    /** 奥のFLOWERの4個を取り、動かずにその場で撃つ。タレットは約-166°まで回る。 */
    private static void backFlowerThenShoot(List<Step> steps, Situation now, boolean tilts) {
        String stage = "奥のFLOWER";
        steps.add(path(stage, SPEED, ARM_DOWN, 8, now.at(-1.16, -.60, 0), now.at(-1.13, .45, 60),
                now.at(-.80, 1.10, 90), now.at(-.594, 1.33, 90)).onlyIf(() -> !now.atBack.getAsBoolean()).rollingInto(.4));
        steps.add(path(stage, SPEED, ARM_DOWN, 3, now.at(-.594, 1.33, 90)).onlyIf(now.atBack).rollingInto(.4));
        steps.add(collect(stage, now.at(-.594, 1.48, 90), .4, ARM_DOWN, 2.5));
        // 位置が2〜3 cmずれていると1個残ることがある。差し込んだまま左右に少し動いて、残りを取る。
        steps.add(collect(stage, now.at(-.594 + SHAKE, 1.48, 90), .3, ARM_DOWN, .8));
        steps.add(collect(stage, now.at(-.594 - SHAKE, 1.48, 90), .3, ARM_DOWN, .8));
        Step shot = shoot("奥のFLOWERの球を撃つ", ARM_DOWN, 5).onlyIf(now.backUp);
        steps.add(tilts ? shot.tiltsTo(FRONT_UP) : shot);
    }

    /**
     * 横のFLOWERの4個を取り、上を向いている側から撃つ。
     * 奥が上なら、奥へ回って撃つ。手前が上なら、手前から撃つ（2回傾いた後なら、TeleOpの3回目の準備になる）。
     */
    private static void sideFlowerThenShoot(List<Step> steps, Situation now, boolean tilts) {
        String stage = "横のFLOWER";
        Step before = steps.get(steps.size() - 1);
        Step fromBack = path(stage, SPEED, ARM_DOWN, 8, now.at(-.72, 1.18, 90), now.at(-1.13, .60, 110),
                now.at(-1.18, -.30, 160), now.at(-1.33, -.594, 180)).onlyIf(now.atBack).startBefore(20).rollingInto(.4);
        Step fromFront = path(stage, SPEED, ARM_DOWN, 3, now.at(-1.33, -.594, 180))
                .onlyIf(() -> !ran(fromBack) && !now.atBack.getAsBoolean()).startBefore(20).rollingInto(.4);
        BooleanSupplier arrived = () -> ran(fromBack) || ran(fromFront);
        steps.add(fromBack);
        steps.add(fromFront);
        steps.add(collect(stage, now.at(-1.48, -.594, 180), .4, ARM_DOWN, 2.5).onlyIf(arrived));
        steps.add(collect(stage, now.at(-1.48, -.594 + SHAKE, 180), .3, ARM_DOWN, .8).onlyIf(arrived));
        steps.add(collect(stage, now.at(-1.48, -.594 - SHAKE, 180), .3, ARM_DOWN, .8).onlyIf(arrived));

        // 球を持っている時だけ撃ちに行く（ここで回収した時と、前の段階で撃てなかった時）。
        BooleanSupplier loaded = () -> ran(fromBack) || ran(fromFront) || before.result() != Result.DONE;
        // ここまでにHIVEのタグが見えていれば、どちらが上かは確かめた向き。
        Step back = path("横のFLOWERの球を奥から撃つ", SPEED, ARM_DOWN, 7, now.at(-1.18, -.30, 160), now.at(-1.13, .50, 110),
                now.at(-.74, 1.17, BACK_SHOT_HEADING)).onlyIf(() -> now.backUp.getAsBoolean() && loaded.getAsBoolean());
        Step shot = shoot("横のFLOWERの球を奥から撃つ", ARM_DOWN, 5).lookFirst().onlyIf(() -> ran(back));
        steps.add(back);
        steps.add(tilts ? shot.tiltsTo(FRONT_UP) : shot);
        BooleanSupplier front = () -> !ran(back) && loaded.getAsBoolean();
        steps.add(path("横のFLOWERの球を手前から撃つ", SPEED, ARM_DOWN, 5, now.at(-1.15, -1.15, FRONT_SHOT_HEADING)).onlyIf(front));
        Step frontShot = shoot("横のFLOWERの球を手前から撃つ", ARM_DOWN, 5).lookFirst().onlyIf(front);
        steps.add(tilts ? frontShot : frontShot.tiltsTo(BACK_UP)); // まだ一度も傾いていないなら、これで傾く
    }

    /**
     * 壁には触れず、機体の横がゾーンの中へ約12 cm以上入る。着くまであきらめない。
     * 左（中央と反対）を向いて走ると、後ろのカメラにHIVEのタグが写ったままになる。
     */
    private static void park(List<Step> steps, Situation now, boolean moved) {
        // FLOWERに差し込んだ腕を先に上げると、輪に引っかかって動けなくなる。下げたまままっすぐ下がって抜く。
        steps.add(path("駐車", 1.1, ARM_DOWN, 3, now.at(-.594, 1.22, 90)).onlyIf(now::inBackFlower).rollingInto(.3));
        steps.add(path("駐車", 1.1, ARM_DOWN, 3, now.at(-1.22, -.594, 180)).onlyIf(now::inSideFlower).rollingInto(.3));
        steps.add(path("駐車", 1.1, ARM_UP, 30, now.at(-1.05, 1.17, 180), now.at(HOME_X, HOME_Y + .15, 180)).onlyIf(now.atBack));
        // 手前から来る時は、横の壁のFLOWERに当たらないよう、離れた所を通ってから近づく。
        double heading = moved ? 180 : -90;
        steps.add(path("駐車", 1.1, ARM_UP, 30, now.at(-1.33, -.20, heading), now.at(HOME_X, HOME_Y, heading))
                .onlyIf(() -> !now.atBack.getAsBoolean()));
    }
}
