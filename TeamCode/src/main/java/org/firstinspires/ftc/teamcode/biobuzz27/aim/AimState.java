package org.firstinspires.ftc.teamcode.biobuzz27.aim;

import org.firstinspires.ftc.teamcode.biobuzz27.turret.TurretSubsystem;

/**
 * タレットが今、何を頼りにHIVEを向いているか。画面とLEDは、どちらもこの1つを見る。
 * 上にあるものほど優先して表示する。
 */
public enum AimState {
    WAITING("待機（STARTで追尾を始める）"),
    UNAVAILABLE("使えない（正面が未設定、固着、読み取り不良）"),
    MANUAL("手動（BACK+Aで自動に戻る）"),
    UNWINDING("回り直し中"),
    FIXED("正面に固定（固定撃ち、または位置が不明）"),
    OUT_OF_REACH("範囲の外（端で待っている）"),
    TAG("タグで補正中"),
    ODOMETRY("タグは見えていない・Pinpointで追尾中"),
    UNSURE("タグが見えていない・向きは信用できない");

    public final String label;

    AimState(String label) {
        this.label = label;
    }

    /**
     * @param started      追尾を始めたか（STARTの後か）
     * @param tracking     タレットの最後の結果。無ければ null
     * @param manual       手動で向きを決めているか
     * @param fixed        HIVEを計算せず、正面に固定しているか
     * @param tagCorrected 最近、タグで位置を直せたか
     * @param trusted      タグが見えなくても、位置をまだ信用してよいか（直してから長く走っていないか）
     */
    public static AimState of(boolean started, TurretSubsystem.Tracking tracking, boolean manual, boolean fixed,
                              boolean tagCorrected, boolean trusted) {
        if (!started) return WAITING;
        if (tracking == null || !(tracking.hasTarget() || tracking.status == TurretSubsystem.Status.OUT_OF_REACH
                || tracking.status == TurretSubsystem.Status.RECOVERING)) return UNAVAILABLE;
        if (manual) return MANUAL;
        if (tracking.status == TurretSubsystem.Status.UNWINDING) return UNWINDING;
        if (fixed) return FIXED;
        if (!tracking.hasTarget()) return OUT_OF_REACH;
        return tagCorrected ? TAG : trusted ? ODOMETRY : UNSURE;
    }
}
