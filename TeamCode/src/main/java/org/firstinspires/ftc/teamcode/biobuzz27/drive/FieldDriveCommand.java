package org.firstinspires.ftc.teamcode.biobuzz27.drive;

import java.util.Objects;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

import com.seattlesolvers.solverslib.command.CommandBase;

/** Manual drive. Caller maps controller axes to field right, field away and CCW-positive turn. */
public final class FieldDriveCommand extends CommandBase {
    private final DriveSubsystem drive;
    private final DoubleSupplier fieldX, fieldY, turn;
    private final double translationLimit, rotationLimit, deadband;
    private final BooleanSupplier currentFieldPose, predictContact;
    private String status = "IDLE";
    private boolean robotBasis;
    // Stick up is field +Y by default, as seen by the spectators.
    private double driverSin = 1, driverCos = 0;
    private PositionHold hold;

    public FieldDriveCommand(DriveSubsystem drive, DoubleSupplier fieldX, DoubleSupplier fieldY,
                             DoubleSupplier turn, double translationLimit, double rotationLimit,
                             double deadband) {
        this(drive, fieldX, fieldY, turn, translationLimit, rotationLimit, deadband, null, () -> true);
    }

    /** Optional operator fallback. The legacy constructor still requires field coordinates. */
    public FieldDriveCommand(DriveSubsystem drive, DoubleSupplier fieldX, DoubleSupplier fieldY,
                             DoubleSupplier turn, double translationLimit, double rotationLimit,
                             double deadband, BooleanSupplier currentFieldPose, BooleanSupplier predictContact) {
        if (!Double.isFinite(translationLimit) || translationLimit <= 0
                || !Double.isFinite(rotationLimit) || rotationLimit <= 0
                || !(deadband >= 0 && deadband < 1)) {
            throw new IllegalArgumentException("Invalid manual drive configuration");
        }
        this.drive = Objects.requireNonNull(drive);
        this.fieldX = Objects.requireNonNull(fieldX);
        this.fieldY = Objects.requireNonNull(fieldY);
        this.turn = Objects.requireNonNull(turn);
        this.translationLimit = translationLimit;
        this.rotationLimit = rotationLimit;
        this.deadband = deadband;
        this.currentFieldPose = currentFieldPose;
        this.predictContact = Objects.requireNonNull(predictContact);
        addRequirements(drive);
    }

    /** Field direction the driver faces, counterclockwise from +X. Stick up then moves the robot that way. */
    public FieldDriveCommand drivenFacing(double radians) {
        driverSin = Math.sin(radians);
        driverCos = Math.cos(radians);
        return this;
    }

    /** スティックを動かしていない間、押されたら戻る。向きの指令(turn)があれば、向きはそちらを優先する。 */
    public FieldDriveCommand holdingWith(PositionHold hold) {
        this.hold = hold;
        return this;
    }

    @Override
    public void execute() {
        double right = axis(fieldX) * translationLimit;
        double away = axis(fieldY) * translationLimit;
        // 斜めに両方いっぱい倒した時も、最高速度を超えないように長さをそろえる。向きは変えない。
        double speed = Math.hypot(right, away);
        if (speed > translationLimit) {
            right *= translationLimit / speed;
            away *= translationLimit / speed;
        }
        double yaw = axis(turn) * rotationLimit;
        if (currentFieldPose == null) {
            status = drive.driveField(right, away, yaw);
            return;
        }
        if (!currentFieldPose.getAsBoolean()) robotBasis = true;
        else if (right == 0 && away == 0 && yaw == 0) robotBasis = false;
        double x = robotBasis ? right : away * driverCos + right * driverSin;
        double y = robotBasis ? away : away * driverSin - right * driverCos;
        if (hold != null && hold.active() && !robotBasis && right == 0 && away == 0) {
            x = hold.x();
            y = hold.y();
            if (yaw == 0) yaw = hold.turn();
        }
        status = drive.driveManual(x, y, yaw, !robotBasis, predictContact.getAsBoolean());
        // 鮮度の判定から指令までに期限を越えた場合も、操縦を続ける。
        if (!robotBasis && "NO_FRESH_POSE".equals(status)) {
            robotBasis = true;
            status = drive.driveManual(right, away, yaw, false, predictContact.getAsBoolean());
        }
    }

    private double axis(DoubleSupplier input) {
        double value = input.getAsDouble();
        if (!Double.isFinite(value)) return Double.NaN;
        return Math.abs(value) < deadband ? 0 : Math.max(-1, Math.min(1, value));
    }

    @Override
    public void end(boolean interrupted) {
        drive.stop();
        status = "IDLE";
    }

    public boolean usesRobotBasis() {
        return robotBasis;
    }

    public String status() {
        return status;
    }
}
