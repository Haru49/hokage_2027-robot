package org.firstinspires.ftc.teamcode.subsystems;

/** フードやタレットの実測位置が目標に達しているかを返す窓口。 */
@FunctionalInterface
public interface TargetReadiness {
    /** 機構の位置を確認できるようになるまで使う仮実装。 */
    TargetReadiness UNAVAILABLE = () -> false;

    boolean isAtTarget();
}
