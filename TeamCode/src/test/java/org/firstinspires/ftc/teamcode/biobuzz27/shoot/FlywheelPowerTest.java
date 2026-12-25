package org.firstinspires.ftc.teamcode.biobuzz27.shoot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class FlywheelPowerTest {
    private final FlywheelPower flywheel = new FlywheelPower(.07, 1.6e-4, 4e-4);

    @Test public void keepsTheSpeedWithTheKnownPower() {
        assertEquals(.07 + .8, flywheel.power(5000, 5000, 12), 1e-9);
    }

    @Test public void aWeakBatteryGetsMorePower() {
        assertEquals(.87 * 12 / 11, flywheel.power(5000, 5000, 11), 1e-9);
    }

    @Test public void aBallDropGivesFullPowerAndTooFastOnlyCoasts() {
        assertEquals(1, flywheel.power(5000, 4200, 12), 0);
        assertEquals("逆向きには回さない", 0, flywheel.power(3000, 5500, 12), 0);
    }

    @Test public void stopsWithoutATargetAndKeepsTurningWithoutAnEncoder() {
        assertEquals(0, flywheel.power(0, 3000, 12), 0);
        assertEquals(.87, flywheel.power(5000, Double.NaN, 12), 1e-9);
    }

    @Test public void fastestSpeedNeedsExactlyFullPower() {
        for (double volts : new double[] {11, 12, 13}) {
            double rpm = flywheel.fastestRpm(volts);
            assertEquals(1, flywheel.power(rpm, rpm, volts), 1e-9);
        }
        assertTrue(flywheel.fastestRpm(11) < flywheel.fastestRpm(13));
    }
}
