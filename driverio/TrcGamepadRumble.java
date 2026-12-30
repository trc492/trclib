/*
 * Copyright (c) 2026 Titan Robotics Club (http://www.titanrobotics.com)
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

package trclib.driverio;

import org.wpilib.driverstation.GenericHID.RumbleType;

import trclib.robotcore.TrcRobot;
import trclib.robotcore.TrcTaskMgr;
import trclib.timer.TrcTimer;

/**
 * This class implements a priority indicator that tells the driver something by rumbling the gamepad. Set its patterns
 * (RumblePattern) with setPatternPriorities and turn one on with setPatternState. If several are on, the gamepad plays
 * the one with the highest priority. A pattern turns itself off when it has been played, so it can be turned on again.
 */
public class TrcGamepadRumble extends TrcPriorityIndicator
{
    private static final double BLIP_ON_TIME                = 0.25;     //in seconds
    private static final double BLIP_OFF_TIME               = 0.1;      //in seconds

    /**
     * This class contains one step of a rumble pattern: how strong each rumble motor runs and for how long.
     *
     * @param leftRumble specifies the power of the left rumble motor (0.0 to 1.0).
     * @param rightRumble specifies the power of the right rumble motor (0.0 to 1.0).
     * @param duration specifies the duration in seconds.
     */
    public record Step(double leftRumble, double rightRumble, double duration)
    {
    }   //record Step

    /**
     * This class contains a rumble pattern: the steps the gamepad plays one after the other.
     */
    public static class RumblePattern extends Pattern
    {
        private final Step[] steps;

        /**
         * Constructor: Creates an instance of the object.
         *
         * @param name specifies the name of the pattern.
         * @param steps specifies the steps of the pattern.
         */
        public RumblePattern(String name, Step... steps)
        {
            super(name, null, getTotalDuration(steps), 0.0);
            this.steps = steps;
        }   //RumblePattern

        /**
         * Constructor: Creates an instance of the object. The gamepad rumbles once.
         *
         * @param name specifies the name of the pattern.
         * @param leftRumble specifies the power of the left rumble motor (0.0 to 1.0).
         * @param rightRumble specifies the power of the right rumble motor (0.0 to 1.0).
         * @param duration specifies the duration in seconds.
         */
        public RumblePattern(String name, double leftRumble, double rightRumble, double duration)
        {
            this(name, new Step(leftRumble, rightRumble, duration));
        }   //RumblePattern

        /**
         * Constructor: Creates an instance of the object. The gamepad rumbles several times shortly.
         *
         * @param name specifies the name of the pattern.
         * @param blipCount specifies the number of blips.
         */
        public RumblePattern(String name, int blipCount)
        {
            this(name, createBlips(blipCount));
        }   //RumblePattern

        /**
         * This method creates the steps of the blips.
         *
         * @param blipCount specifies the number of blips.
         * @return steps.
         */
        private static Step[] createBlips(int blipCount)
        {
            Step[] steps = new Step[2*blipCount];

            for (int i = 0; i < blipCount; i++)
            {
                steps[2*i] = new Step(1.0, 1.0, BLIP_ON_TIME);
                steps[2*i + 1] = new Step(0.0, 0.0, BLIP_OFF_TIME);
            }

            return steps;
        }   //createBlips

        /**
         * This method returns how long the steps take together.
         *
         * @param steps specifies the steps.
         * @return total duration in seconds.
         */
        private static double getTotalDuration(Step[] steps)
        {
            double duration = 0.0;

            for (Step step: steps)
            {
                duration += step.duration;
            }

            return duration;
        }   //getTotalDuration

    }   //class RumblePattern

    private final TrcGamepad gamepad;
    // Guarded by this object: the indicator task sets the pattern on another thread.
    private RumblePattern currPattern = null;
    private boolean patternChanged = false;
    // Only used on the main robot thread. Null if the gamepad isn't rumbling.
    private Step[] playingSteps = null;
    private int stepIndex = 0;
    private double stepEndTime = 0.0;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param instanceName specifies the instance name.
     * @param gamepad specifies the gamepad.
     */
    public TrcGamepadRumble(String instanceName, TrcGamepad gamepad)
    {
        super(instanceName);
        this.gamepad = gamepad;
        // The gamepad must be used on the main robot thread.
        TrcTaskMgr.createTask(instanceName + ".rumbleTask", this::rumbleTask)
            .registerTask(TrcTaskMgr.TaskType.POST_PERIODIC_TASK);
    }   //TrcGamepadRumble

    //
    // Implements TrcPriorityIndicator abstract methods.
    //

    /**
     * This method returns the pattern that is on.
     *
     * @return current pattern, null if none.
     */
    @Override
    public synchronized Pattern getPattern()
    {
        return currPattern;
    }   //getPattern

    /**
     * This method starts playing a pattern. It replaces the one that is playing.
     *
     * @param pattern specifies the pattern, null to stop rumbling.
     */
    @Override
    public synchronized void setPattern(Pattern pattern)
    {
        currPattern = (RumblePattern) pattern;
        patternChanged = true;
    }   //setPattern

    /**
     * This method is called periodically on the main robot thread to play the current pattern.
     *
     * @param taskType specifies the type of task being run.
     * @param runMode specifies the competition mode that is running.
     * @param slowPeriodicLoop specifies true if it is running the slow periodic loop on the main robot thread,
     *        false otherwise.
     */
    private void rumbleTask(TrcTaskMgr.TaskType taskType, TrcRobot.RunMode runMode, boolean slowPeriodicLoop)
    {
        double currTime = TrcTimer.getCurrentTime();

        synchronized (this)
        {
            if (patternChanged)
            {
                patternChanged = false;
                playingSteps = currPattern != null? currPattern.steps: null;
                stepIndex = -1;
                stepEndTime = currTime;
                if (playingSteps == null)
                {
                    setRumble(0.0, 0.0);
                }
            }
        }

        if (playingSteps != null && currTime >= stepEndTime)
        {
            stepIndex++;
            if (stepIndex < playingSteps.length)
            {
                stepEndTime = currTime + playingSteps[stepIndex].duration;
                setRumble(playingSteps[stepIndex].leftRumble, playingSteps[stepIndex].rightRumble);
            }
            else
            {
                playingSteps = null;
                setRumble(0.0, 0.0);
            }
        }
    }   //rumbleTask

    /**
     * This method sets the power of both rumble motors.
     *
     * @param leftRumble specifies the power of the left rumble motor (0.0 to 1.0).
     * @param rightRumble specifies the power of the right rumble motor (0.0 to 1.0).
     */
    private void setRumble(double leftRumble, double rightRumble)
    {
        gamepad.setRumble(RumbleType.LEFT_RUMBLE, leftRumble, 0.0);
        gamepad.setRumble(RumbleType.RIGHT_RUMBLE, rightRumble, 0.0);
    }   //setRumble

}   //class TrcGamepadRumble
