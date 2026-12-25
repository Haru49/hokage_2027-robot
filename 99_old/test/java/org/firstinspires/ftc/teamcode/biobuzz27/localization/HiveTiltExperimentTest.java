package org.firstinspires.ftc.teamcode.biobuzz27.localization;

import java.util.HashMap;
import java.util.Map;

import org.firstinspires.ftc.teamcode.biobuzz27.geometry.Point2d;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.Pose2d;
import org.firstinspires.ftc.teamcode.biobuzz27.localization.HiveTiltExperiment.Result;
import org.firstinspires.ftc.teamcode.biobuzz27.localization.HiveTiltExperiment.TagPositions;
import org.firstinspires.ftc.teamcode.biobuzz27.localization.LocalizationInputs.PinpointSample;
import org.firstinspires.ftc.teamcode.biobuzz27.localization.LocalizationInputs.TagObservation;
import org.junit.Test;

import static org.junit.Assert.*;

public class HiveTiltExperimentTest {
    private static final long MS = 1_000_000L;
    private static final Pose2d ZERO = new Pose2d(new Point2d(0, 0), 0);

    private HiveTiltExperiment experiment(double separation) {
        Map<Integer, TagPositions> tags = new HashMap<>();
        tags.put(34, new TagPositions(new Point2d(1.4, -.1), .9,
                new Point2d(1.4 + separation, -.1), .96));
        tags.put(35, new TagPositions(new Point2d(1.4, .1), .9,
                new Point2d(1.4 + separation, .1), .96));
        return new HiveTiltExperiment(ZERO, ZERO, .2, 0, tags);
    }

    private void pin(HiveTiltExperiment experiment, int time, double position) {
        experiment.updatePinpoint(time*MS, new PinpointSample(time*MS, position, 0, 0));
    }

    private TagObservation observation(int exposure, int id, double depth) {
        return observation(exposure, id, depth, -.7);
    }

    private TagObservation observation(int exposure, int id, double depth, double down) {
        return new TagObservation(exposure*MS, id, id == 34 ? .1 : -.1, down, depth, .2);
    }

    private Result observe(HiveTiltExperiment experiment, int now, int exposure, double depth) {
        return observe(experiment, now, exposure, depth, -.7);
    }

    private Result observe(HiveTiltExperiment experiment, int now, int exposure, double depth, double down) {
        return experiment.observe(now*MS, exposure*MS, observation(exposure, 34, depth, down),
                observation(exposure, 35, depth, down));
    }

    private double cameraTravel(int time) {
        int phase = time % 400;
        return .006*Math.min(phase, 400-phase);
    }

    @Test public void bothStableCandidatesCanWinUsingRawExposurePose() {
        for (int direction : new int[] {0, 1}) {
            HiveTiltExperiment experiment = experiment(.4);
            // Bounded motion keeps the tags in front of the camera for the full observation window.
            int nextSample = 0;
            for (int frame = 0; frame <= 16; frame++) {
                int exposure = 10 + frame*20, now = 70 + frame*20;
                double depth = 1.4 + direction*.4 - cameraTravel(exposure);
                while (nextSample <= now) {
                    pin(experiment, nextSample, cameraTravel(nextSample));
                    nextSample += 20;
                }
                Result settled = direction == 0 ? Result.MINUS_30_CANDIDATE : Result.PLUS_30_CANDIDATE;
                assertEquals(frame == 16 ? settled : Result.WAITING_FOR_STABILITY,
                        observe(experiment, now, exposure, depth, -.7 - direction*.06));
            }
        }
    }

    @Test public void bothNeitherAndInsufficientSeparationAbstain() {
        HiveTiltExperiment both = experiment(.12);
        pin(both, 0, 0);
        assertEquals(Result.BOTH_PLAUSIBLE, observe(both, 0, 0, 1.46));

        HiveTiltExperiment neither = experiment(.4);
        pin(neither, 0, 0);
        assertEquals(Result.NEITHER_PLAUSIBLE, observe(neither, 0, 0, 1.61));

        HiveTiltExperiment close = experiment(.18);
        pin(close, 0, 0);
        assertEquals(Result.INSUFFICIENT_MARGIN, observe(close, 0, 0, 1.48));
    }

    @Test public void rejectsDuplicateMissingUnbracketedAndStaleFrames() {
        HiveTiltExperiment experiment = experiment(.4);
        pin(experiment, 0, 0);
        assertEquals(Result.INSUFFICIENT_TAGS, experiment.observe(0, 0,
                observation(0, 34, 1.4), observation(0, 34, 1.4)));
        assertEquals(Result.NO_ODOMETRY, observe(experiment, 30, 20, 1.4));
        assertEquals(Result.BAD_TIME, observe(experiment, 131, 10, 1.4));
        assertEquals(Result.BAD_TIME, observe(experiment, 31, 32, 1.4));
        pin(experiment, 40, 0);
        assertEquals(Result.INSUFFICIENT_TAGS, experiment.observe(40*MS, 40*MS));
    }

    @Test public void changingCandidateAndOcclusionResetStability() {
        HiveTiltExperiment experiment = experiment(.4);
        pin(experiment, 0, 0);
        assertEquals(Result.WAITING_FOR_STABILITY, observe(experiment, 0, 0, 1.4));
        pin(experiment, 20, 0);
        assertEquals(Result.WAITING_FOR_STABILITY, observe(experiment, 20, 20, 1.4));
        pin(experiment, 40, 0);
        assertEquals(Result.WAITING_FOR_STABILITY, observe(experiment, 40, 40, 1.8));
        pin(experiment, 60, 0);
        assertEquals(Result.INSUFFICIENT_TAGS, experiment.observe(60*MS, 60*MS));
        for (int time = 80; time <= 400; time += 20) {
            pin(experiment, time, 0);
            assertEquals(time == 400 ? Result.PLUS_30_CANDIDATE : Result.WAITING_FOR_STABILITY,
                    observe(experiment, time, time, 1.8, -.76));
        }
    }

    @Test public void reversalCanShowMotionEvenWhenFrameToFrameResidualsAreSmall() {
        for (int sign : new int[]{-1, 1}) {
            HiveTiltExperiment experiment = experiment(.4);
            double depth = sign < 0 ? 1.4 : 1.8, down = sign < 0 ? -.7 : -.76;
            Result result = null;
            for (int frame = 0; frame <= 6; frame++) {
                int time = 60*frame;
                pin(experiment, time, 0);
                result = observe(experiment, time, time, depth, down + sign*.002*Math.min(frame, 6-frame));
            }
            assertEquals(Result.MOTION_OR_NOISE, result);
        }
    }
}
