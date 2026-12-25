package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.Gamepad;

/**
 * Autoで何をするか。「選んで変える」のAutoでは、INITの後、STARTの前に十字キーで変えられる。
 * 上下で行を選び、左右で変える。
 */
public final class AutoChoice {
    /** 積んだ球を撃つ、取りに行く球、最初に待つ時間[秒]（味方が先に動く時）。 */
    public boolean shoot = true, corner, backFlower, sideFlower;
    public int waitSeconds;

    private static final int LONGEST_WAIT = 10;
    private int row;
    private final Gamepad last = new Gamepad();

    public AutoChoice(boolean corner, boolean backFlower, boolean sideFlower) {
        this.corner = corner;
        this.backFlower = backFlower;
        this.sideFlower = sideFlower;
    }

    /** 置く場所。角へ行く時は手前の壁、行かない時は横の壁。 */
    public boolean startsAtFrontWall() {
        return shoot && corner;
    }

    public String startPlace() {
        return startsAtFrontWall() ? "手前の壁（前を壁に当てる）" : "横の壁（右を壁に当てる）";
    }

    /** STARTの前に1周に1回呼ぶ。変わった時だけ true。 */
    public boolean change(Gamepad pad) {
        boolean up = pad.dpad_up && !last.dpad_up, down = pad.dpad_down && !last.dpad_down;
        boolean left = pad.dpad_left && !last.dpad_left, right = pad.dpad_right && !last.dpad_right;
        last.copy(pad);
        if (up) row = (row + 4) % 5;
        if (down) row = (row + 1) % 5;
        if (!left && !right) return false;
        if (row == 0) shoot = !shoot;
        if (row == 1) corner = !corner;
        if (row == 2) sideFlower = !sideFlower;
        if (row == 3) backFlower = !backFlower;
        if (row == 4) waitSeconds = Math.max(0, Math.min(LONGEST_WAIT, waitSeconds + (right ? 1 : -1)));
        return true;
    }

    /** 画面に出す行。▶ が今選んでいる行。 */
    public String[] lines() {
        String[] text = {"積んだ球を撃つ: " + yes(shoot), "角の球: " + yes(corner), "横のFLOWER: " + yes(sideFlower),
                "奥のFLOWER: " + yes(backFlower), "最初に待つ: " + waitSeconds + " 秒"};
        for (int i = 0; i < text.length; i++) text[i] = (i == row ? "▶ " : "　 ") + text[i];
        return text;
    }

    private static String yes(boolean value) {
        return value ? "する" : "しない";
    }
}
