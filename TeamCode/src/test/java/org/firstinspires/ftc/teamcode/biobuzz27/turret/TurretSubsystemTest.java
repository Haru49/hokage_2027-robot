package org.firstinspires.ftc.teamcode.biobuzz27.turret;

import org.junit.Test;

import static java.lang.Math.toRadians;
import static org.junit.Assert.*;

public class TurretSubsystemTest {
    private double rate;
    private static final double ORIGIN = 300;
    private static final double GEAR_TEETH_RATIO = 125.0 / 24;
    private static final long MS = 1_000_000;
    private final Object epoch = new Object();
    private long clock;

    private TurretSubsystem make(double min, double max, double gear, int sign, double origin) {
        return new TurretSubsystem(reference(min,max,gear,sign,origin), value -> rate = value);
    }

    private TurretSubsystem.Config config(double min,double max,double gear,int sign) {
        return new TurretSubsystem.Config(toRadians(min), toRadians(max),
                28, gear*GEAR_TEETH_RATIO, sign, toRadians(200), toRadians(800), 10, toRadians(.5));
    }

    private TurretSubsystem.Reference reference(double min,double max,double gear,int sign,double origin) {
        return TurretSubsystem.Reference.verified(config(min,max,gear,sign),sample(0,origin),
                sign*28*gear*GEAR_TEETH_RATIO/(2*Math.PI),toRadians(min-5),toRadians(max+5),
                toRadians(10),60*MS,250*MS,40*MS);
    }

    private TurretSubsystem.EncoderSample sample(long at,double ticks) {
        return new TurretSubsystem.EncoderSample(at*MS,ticks,epoch);
    }

    private TurretSubsystem.Tracking track(TurretSubsystem turret,double ticks,double bearing) {
        clock+=20;
        return turret.track(clock*MS,sample(clock,ticks),bearing);
    }

    private double raw(double degrees, double gear, int sign) {
        return ORIGIN + degrees / 360 * 28 * gear * GEAR_TEETH_RATIO * sign;
    }

    @Test
    public void startupSampleIsZeroAndBothSignsAndGearChoicesMapToPhysicalAngle() {
        for (double gear : new double[] {76.0 / 21, 5.23}) {
            for (int sign : new int[] {-1, 1}) {
                TurretSubsystem turret = make(-190, 190, gear, sign, ORIGIN);
                assertEquals(0, track(turret,ORIGIN, 0).angleRadians, 0);
                for (int degrees : new int[] {-91, 89}) {
                    assertEquals(toRadians(degrees),
                            track(turret,raw(degrees, gear, sign), 0).angleRadians, 1e-12);
                }
            }
        }
    }

    @Test
    public void wrapsBearingButKeepsEncoderUnwrappedAndChoosesFeasiblePaths() {
        TurretSubsystem turret = make(-190, 190, 5.23, 1, ORIGIN);
        for (int sign : new int[] {-1, 1}) {
            turret.stop();
            TurretSubsystem.Tracking near = track(turret,raw(sign * 178, 5.23, 1), toRadians(-sign * 179));
            assertEquals(TurretSubsystem.Status.TRACKING, near.status);
            assertEquals(toRadians(sign * 181), near.targetRadians, 1e-12);
            TurretSubsystem.Tracking edge = track(turret,raw(sign * 189, 5.23, 1), toRadians(-sign * 169));
            assertEquals(TurretSubsystem.Status.UNWINDING, edge.status);
            assertEquals(toRadians(-sign * 169), edge.targetRadians, 1e-12);
            assertEquals(-sign, Math.signum(rate), 0);
            TurretSubsystem.Tracking midway = track(turret,raw(sign * 15, 5.23, 1), toRadians(-sign * 171));
            assertEquals(TurretSubsystem.Status.UNWINDING, midway.status);
            assertEquals(toRadians(-sign * 171), midway.targetRadians, 1e-12);
            assertEquals(TurretSubsystem.Status.ALIGNED,
                    track(turret,raw(-sign * 171, 5.23, 1), toRadians(-sign * 171)).status);
            assertEquals(0, rate, 0);
        }
    }

    @Test
    public void wideRangeCanPointInEveryDirection() {
        TurretSubsystem turret = make(-190, 190, 5.23, 1, ORIGIN);
        for (int degrees = -180; degrees <= 180; degrees++) {
            turret.stop();
            TurretSubsystem.Tracking result = track(turret,ORIGIN, toRadians(degrees));
            assertTrue(result.hasTarget());
            assertEquals(toRadians(degrees), result.targetRadians, 1e-12);
        }
    }

    @Test
    public void tapersTowardSoftLimitAndHoldsTheNearestEndWhenUnreachable() {
        TurretSubsystem turret = make(-140, 130, 5.23, 1, ORIGIN);
        track(turret,raw(129, 5.23, 1), toRadians(130));
        assertTrue(rate > 0 && rate <= toRadians(40));
        assertEquals(TurretSubsystem.Status.RECOVERING,
                track(turret,raw(131, 5.23, 1), 0).status);
        assertTrue(rate < 0);
        TurretSubsystem.Tracking unreachable = track(turret,ORIGIN, Math.PI);
        assertEquals(TurretSubsystem.Status.OUT_OF_REACH, unreachable.status);
        assertEquals(toRadians(-140), unreachable.targetRadians, 1e-12);
        assertEquals(TurretSubsystem.Status.NO_TARGET, track(turret,ORIGIN, Double.NaN).status);
        assertEquals(TurretSubsystem.Status.INVALID_ENCODER, track(turret,Double.NaN, 0).status);
        assertEquals(0, rate, 0);
        assertEquals(TurretSubsystem.Status.DISABLED,
                track(make(-140, 130, 5.23, 1, Double.NaN),ORIGIN,0).status);
        assertEquals(0, rate, 0);
    }

    @Test(expected = IllegalArgumentException.class)
    public void rejectsInvalidCalibration() {
        make(-190, 190, 0, 1, ORIGIN);
    }

    @Test public void fixedEncoderWithFreshTimestampsLatchesAndSurvivesModeHandoff() {
        TurretSubsystem.Reference reference=reference(-130,130,5.23,1,ORIGIN);
        TurretSubsystem turret=new TurretSubsystem(reference,value->rate=value);
        for(int t=0;t<250;t+=20) {
            assertEquals(TurretSubsystem.Status.TRACKING,turret.track(t*MS,sample(t,ORIGIN),.8).status);
            assertTrue(rate>0);
        }
        assertEquals(TurretSubsystem.Status.ENCODER_STALL,turret.track(260*MS,sample(260,ORIGIN),.8).status);
        assertEquals(0,rate,0);
        turret.stop();
        TurretSubsystem next=new TurretSubsystem(reference,value->rate=value);
        assertEquals(TurretSubsystem.Status.ENCODER_STALL,next.track(280*MS,sample(280,ORIGIN+8),.8).status);
        assertEquals(0,rate,0);
    }

    @Test public void oneOldOrInvalidSampleOnlySkipsThatCycle() {
        TurretSubsystem turret=make(-130,130,5.23,1,ORIGIN);
        turret.track(0,sample(0,ORIGIN),.8);
        assertEquals(TurretSubsystem.Status.ENCODER_STALE,turret.track(61*MS,sample(0,ORIGIN),.8).status);
        assertEquals(0,rate,0);
        assertEquals(TurretSubsystem.Status.TRACKING,turret.track(80*MS,sample(80,ORIGIN+3),.8).status);
        assertTrue(rate>0);
        assertEquals(TurretSubsystem.Status.INVALID_ENCODER,turret.track(100*MS,sample(100,Double.NaN),.8).status);
        assertEquals(0,rate,0);
        assertEquals(TurretSubsystem.Status.TRACKING,turret.track(300*MS,sample(300,ORIGIN+6),.8).status);
        assertTrue(rate>0);
    }

    @Test public void stallClearsAfterFiveDegreesOfMovementAndManualWorksThroughIt() {
        TurretSubsystem turret=make(-130,130,5.23,1,ORIGIN);
        for(int t=0;t<=260;t+=20) turret.track(t*MS,sample(t,ORIGIN),.8);
        assertEquals(TurretSubsystem.Status.ENCODER_STALL,turret.track(280*MS,sample(280,raw(4.9,5.23,1)),.8).status);
        assertEquals(0,rate,0);
        turret.manual(sample(300,raw(4.9,5.23,1)),1);
        assertEquals(toRadians(10),rate,1e-12);
        assertEquals(TurretSubsystem.Status.TRACKING,turret.track(320*MS,sample(320,raw(5.1,5.23,1)),.8).status);
        turret.manual(sample(340,raw(130,5.23,1)),1);
        assertEquals(0,rate,0);
    }

    @Test public void lostOriginStaysStoppedUntilTheOperatorConfirmsTheAngle() {
        TurretSubsystem turret=make(-130,130,5.23,1,ORIGIN);
        turret.track(0,sample(0,ORIGIN),.8);
        TurretSubsystem.EncoderSample restarted=new TurretSubsystem.EncoderSample(20*MS,0,new Object());
        for(int i=0;i<5;i++) assertEquals(TurretSubsystem.Status.REFERENCE_LOST,turret.track(20*MS,restarted,.8).status);
        assertEquals(0,rate,0);
        assertFalse(turret.rezero(restarted,toRadians(170)));
        assertTrue(turret.rezero(restarted,toRadians(30)));
        assertEquals(toRadians(30),turret.track(20*MS,restarted,.8).angleRadians,1e-12);
        assertTrue(rate>0);
    }

    @Test public void reservesBrakingTravelAndCanOnlyRecoverInwardWithinVerifiedTravel() {
        for(int sign:new int[]{-1,1}) {
            TurretSubsystem turret=make(-130,130,5.23,1,ORIGIN);
            track(turret,raw(sign*129,5.23,1),toRadians(sign*130));
            double speed=Math.abs(rate);
            assertTrue(speed>0 && speed*.1 + speed*speed/(2*toRadians(800)) <= toRadians(1)+1e-12);
            assertEquals(TurretSubsystem.Status.RECOVERING,
                    track(turret,raw(sign*131,5.23,1),toRadians(sign*140)).status);
            assertEquals(-sign,Math.signum(rate),0);
            clock+=20;
            TurretSubsystem.Tracking recovery=turret.recoverInward(clock*MS,sample(clock,raw(sign*131,5.23,1)));
            assertEquals(TurretSubsystem.Status.RECOVERING,recovery.status);
            assertEquals(-sign,Math.signum(rate),0);
            assertTrue(Math.abs(rate)<=toRadians(10));
            clock+=20;
            assertEquals(TurretSubsystem.Status.OUTSIDE_VERIFIED_TRAVEL,
                    turret.recoverInward(clock*MS,sample(clock,raw(sign*136,5.23,1))).status);
            assertEquals(0,rate,0);
        }
    }

    @Test public void modeHandoffKeepsTheOriginAndRejectsAResetOrMismatchedGear() {
        TurretSubsystem.Reference origin=reference(-130,130,5.23,1,ORIGIN);
        TurretSubsystem auto=new TurretSubsystem(origin,value->rate=value);
        auto.track(0,sample(0,raw(42,5.23,1)),toRadians(42));
        auto.stop();
        TurretSubsystem teleop=new TurretSubsystem(origin,value->rate=value);
        assertEquals(toRadians(42),teleop.track(20*MS,sample(20,raw(42,5.23,1)),0).angleRadians,1e-12);
        assertEquals(TurretSubsystem.Status.REFERENCE_LOST,teleop.track(40*MS,
                new TurretSubsystem.EncoderSample(40*MS,0,new Object()),0).status);
        assertEquals(0,rate,0);
        assertNull(TurretSubsystem.Reference.verified(config(-130,130,5.23,1),sample(0,ORIGIN),
                28*(76.0/21)*GEAR_TEETH_RATIO/(2*Math.PI),-3,3,.1,60*MS,250*MS,40*MS));
        assertNull(TurretSubsystem.Reference.verified(config(-130,130,5.23,1),sample(0,ORIGIN),
                Double.NaN,-3,3,.1,60*MS,250*MS,40*MS));
    }

    @Test public void aStalledTurretTriesAgainByItselfAndAWeakCommandIsNotAStall() {
        TurretSubsystem turret=make(-130,130,5.23,1,ORIGIN);
        for(int t=0;t<=260;t+=20) turret.track(t*MS,sample(t,ORIGIN),.8);
        assertEquals(TurretSubsystem.Status.ENCODER_STALL,turret.track(280*MS,sample(280,ORIGIN),.8).status);
        assertEquals(0,rate,0);
        assertEquals(TurretSubsystem.Status.TRACKING,turret.track(780*MS,sample(780,ORIGIN),.8).status);
        assertTrue(rate>0);

        TurretSubsystem slow=make(-130,130,5.23,1,ORIGIN);
        for(int t=0;t<=1000;t+=20) { // 1 degree of error commands 10 deg/s, which friction may hold.
            assertEquals(TurretSubsystem.Status.TRACKING,slow.track(t*MS,sample(t,ORIGIN),toRadians(1)).status);
        }
    }

    @Test public void measuredGearMayDifferByAFewPercentButNotByAnotherGearbox() {
        double calculated=28*5.23*GEAR_TEETH_RATIO/(2*Math.PI);
        for(double ratio:new double[] {.96,1,1.04}) {
            assertNotNull(TurretSubsystem.Reference.verified(config(-130,130,5.23,1),sample(0,ORIGIN),
                    calculated*ratio,-3,3,.1,60*MS,250*MS,40*MS));
        }
        assertNull(TurretSubsystem.Reference.verified(config(-130,130,5.23,1),sample(0,ORIGIN),
                calculated*1.1,-3,3,.1,60*MS,250*MS,40*MS));
    }

    @Test public void turnsAgainstTheChassisEvenWhileAlignedButNotPastTheLimit() {
        TurretSubsystem turret=make(-130,130,5.23,1,ORIGIN);
        assertEquals(TurretSubsystem.Status.ALIGNED,turret.track(20*MS,sample(20,ORIGIN),0,-1).status);
        assertEquals(-1,rate,1e-9);
        turret.track(40*MS,sample(40,raw(130,5.23,1)),toRadians(130),1);
        assertEquals(0,rate,1e-9);
    }

    @Test public void turnedBackInsideTheRangeItWorksAgain() {
        TurretSubsystem turret=make(-130,130,5.23,1,ORIGIN);
        assertEquals(TurretSubsystem.Status.OUTSIDE_VERIFIED_TRAVEL,track(turret,raw(140,5.23,1),0).status);
        turret.manual(sample(clock,raw(140,5.23,1)),1);
        assertEquals(0,rate,0);
        turret.manual(sample(clock,raw(140,5.23,1)),-1);
        assertTrue(rate<0);
        assertEquals(TurretSubsystem.Status.TRACKING,track(turret,raw(120,5.23,1),0).status);
    }

    /** ±180°ちょうどのタレット。毎周の指令どおりに回るとして、目標の動きに対する動き方を確かめる。 */
    private final class FullTurn {
        final TurretSubsystem turret;
        double degrees;
        int reversals;
        private double lastDirection;
        TurretSubsystem.Tracking last;

        FullTurn(double startDegrees) {
            degrees = startDegrees;
            TurretSubsystem.Config config = config(-180, 180, 5.23, 1).waitingAtSeam(toRadians(2), toRadians(10), 300 * MS);
            turret = new TurretSubsystem(TurretSubsystem.Reference.verified(config, sample(0, ORIGIN),
                    28 * 5.23 * GEAR_TEETH_RATIO / (2 * Math.PI), toRadians(-190), toRadians(190), toRadians(20),
                    60 * MS, 250 * MS, 40 * MS), value -> rate = value);
        }

        void step(double bearingDegrees) {
            last = track(turret, raw(degrees, 5.23, 1), toRadians(bearingDegrees));
            double move = Math.toDegrees(rate) * .02;
            if (Math.abs(move) > 1) {
                if (move * lastDirection < 0) reversals++;
                lastDirection = move;
            }
            degrees += move;
            assertTrue("範囲の外 " + degrees, Math.abs(degrees) <= 180 + 1e-6);
        }
    }

    @Test public void aTargetShakingAtTheSeamDoesNotMakeItGoAround() {
        for (int sign : new int[] {-1, 1}) {
            FullTurn full = new FullTurn(sign * 175);
            for (int i = 0; i < 300; i++) {
                full.step(sign * (180 + 1.8 * Math.sin(i * 1.3))); // 真後ろの前後1.8°
                assertNotEquals(TurretSubsystem.Status.UNWINDING, full.last.status);
                assertTrue(full.last.hasTarget());
            }
            assertTrue(sign * full.degrees > 177);
            assertTrue("撃ってよい誤差のまま", Math.abs(full.last.errorRadians) < toRadians(3));
        }
    }

    @Test public void aTargetPastTheSeamGoesAroundOnceAndIsNotTurnedBackByNoise() {
        for (int sign : new int[] {-1, 1}) {
            FullTurn full = new FullTurn(sign * 178);
            full.step(sign * 185);
            assertNotEquals("少しだけなら待つ", TurretSubsystem.Status.UNWINDING, full.last.status);
            int unwinding = 0;
            for (int i = 0; i < 250; i++) {
                full.step(sign * (185 + 7 * Math.sin(i * 1.3))); // 途中で境目の両側に揺れても引き返さない
                if (full.last.status == TurretSubsystem.Status.UNWINDING) unwinding++;
                else if (unwinding > 0) assertTrue(sign * full.degrees < 0);
            }
            assertTrue("回り直し中と分かる " + unwinding, unwinding > 50);
            assertTrue(sign * full.degrees < -165);
            assertTrue("向きを変えるのは回り始めだけ " + full.reversals, full.reversals <= 1 || full.degrees * sign < -165);
        }
    }

    @Test public void farPastTheSeamGoesAroundAtOnceAndCanBeCalledBack() {
        FullTurn full = new FullTurn(178);
        full.step(195);
        assertEquals(TurretSubsystem.Status.UNWINDING, full.last.status);
        assertEquals(toRadians(-165), full.last.targetRadians, 1e-9);
        for (int i = 0; i < 30; i++) full.step(195);
        for (int i = 0; i < 150; i++) full.step(90); // 行き先が大きく変わったら新しい目標へ
        assertEquals(TurretSubsystem.Status.ALIGNED, full.last.status);
        assertEquals(90, full.degrees, .6);
    }

    @Test public void theWholeCircleIsReachableWithoutABlindDirection() {
        for (int degrees = -180; degrees <= 180; degrees += 5) {
            FullTurn full = new FullTurn(0);
            for (int i = 0; i < 150; i++) full.step(degrees);
            assertTrue(degrees + "°", full.last.hasTarget() && Math.abs(full.last.errorRadians) < toRadians(.6));
        }
    }

    /** 1周ぶん機体を回し続けても、回り直しは1周に1回だけ。 */
    @Test public void aSpinningRobotCausesOneUnwindPerTurn() {
        FullTurn full = new FullTurn(0);
        int starts = 0;
        boolean before = false;
        for (int i = 0; i < 50 * 18; i++) { // 毎秒60°で3周
            full.step(Math.IEEEremainder(i * 1.2, 360));
            boolean now = full.last.status == TurretSubsystem.Status.UNWINDING;
            if (now && !before) starts++;
            before = now;
        }
        assertEquals(3, starts);
    }
}
