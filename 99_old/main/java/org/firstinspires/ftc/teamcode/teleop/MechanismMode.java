package org.firstinspires.ftc.teamcode.teleop;

/** インテイクとシューターの動作モード。 */
public enum MechanismMode {
    /** 入力なし。両方とも出力ゼロ。 */
    STOPPED,
    /** RB。インテイクで回収し、シューターは停止。 */
    COLLECT,
    /** LB。シューターを回し、開始条件がそろうと給弾。 */
    SHOOT,
    /** LBを離して給弾を止め、シューターを止めるまで待つ。 */
    SHOOT_STOPPING,
    /** RT。インテイクを逆転し、シューターは停止。 */
    REVERSE;

    /**
     * 優先順位 RT（逆転） ＞ LB（射出） ＞ RB（回収） でモードを選ぶ。
     *
     * @param reverseTriggerValue     RTの値（0〜1）。{@code reverseTriggerThreshold} を超えたときだけ有効
     * @param isShootButtonPressed   LB
     * @param isCollectButtonPressed RB
     */
    public static MechanismMode select(double reverseTriggerValue, boolean isShootButtonPressed,
                                       boolean isCollectButtonPressed,
                                       double reverseTriggerThreshold) {
        if (reverseTriggerValue > reverseTriggerThreshold) {
            return REVERSE;
        }
        if (isShootButtonPressed) {
            return SHOOT;
        }
        if (isCollectButtonPressed) {
            return COLLECT;
        }
        return STOPPED;
    }
}
