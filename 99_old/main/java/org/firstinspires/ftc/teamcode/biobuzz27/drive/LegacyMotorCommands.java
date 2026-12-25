package org.firstinspires.ftc.teamcode.biobuzz27.drive;

import org.firstinspires.ftc.teamcode.biobuzz27.drive.DriveSubsystem.WheelSpeeds;

/** Conversion for the existing HOKAGE motor-direction convention. Does not access hardware. */
public final class LegacyMotorCommands {
    public final double frontLeftRpm, frontRightRpm, rearLeftRpm, rearRightRpm;

    private LegacyMotorCommands(WheelSpeeds tread, double rpmPerMeterPerSecond) {
        frontLeftRpm = rpm(tread.frontLeft, rpmPerMeterPerSecond);
        frontRightRpm = rpm(tread.frontRight, rpmPerMeterPerSecond);
        rearLeftRpm = rpm(tread.rearLeft, -rpmPerMeterPerSecond);
        rearRightRpm = rpm(tread.rearRight, -rpmPerMeterPerSecond);
    }

    /** Inputs are tire diameter in meters and motor revolutions per wheel revolution. */
    public static LegacyMotorCommands fromWheelTread(WheelSpeeds tread,
            double wheelDiameterMeters, double motorTurnsPerWheelTurn) {
        if (!Double.isFinite(wheelDiameterMeters) || wheelDiameterMeters <= 0
                || !Double.isFinite(motorTurnsPerWheelTurn) || motorTurnsPerWheelTurn <= 0) {
            throw new IllegalArgumentException("Wheel diameter and reduction must be confirmed");
        }
        double factor = 60*motorTurnsPerWheelTurn/(Math.PI*wheelDiameterMeters);
        return new LegacyMotorCommands(tread,factor);
    }

    private static double rpm(double tread, double factor) {
        double value = tread*factor;
        if (!Double.isFinite(value)) throw new IllegalArgumentException("Non-finite legacy motor RPM");
        return value == 0 ? 0 : value;
    }
}
