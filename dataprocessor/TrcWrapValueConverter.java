/*
 * Copyright (c) 2024 Titan Robotics Club (http://www.titanrobotics.com)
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

package trclib.dataprocessor;

import java.util.function.DoubleSupplier;

import trclib.robotcore.TrcDbgTrace;
import trclib.robotcore.TrcRobot;
import trclib.robotcore.TrcTaskMgr;
import trclib.timer.TrcTimer;

/**
 * This class is typically used to monitor a sensor value that wraps around and convert it to a continuous value.
 * For example, absolute encoder usually returns a value range between 0.0 and 1.0. When the value crosses over the
 * zero crossing, it jumps to the other extreme end. This doesn't work well for controllers such as PID control.
 * This class will monitors the crossovers and will increment or decrement the crossover count depending on which
 * direction the value is crossing over. It provides a getContinuousValue method to return a continuous value
 * incorporating the crossover count as part of the value. For example, instead of returning a value between 0.0 and
 * 1.0, it will return a value such as 3.56 where 3 is the number of crossovers.
 * <p>
 * Glitch guard (optional, setMaxSpeed): a sensor glitch, e.g. an analog encoder reading 0 V for a moment when it loses
 * power, can look like a crossover and corrupt the crossover count. With a maximum speed set, a jump counts as a
 * crossover only if the value could have moved there by crossing the wrap point in the time since the previous sample
 * (the distance across the wrap point is within maximum speed times elapsed time). Any other jump of more than half the
 * range is a glitch: it is not counted. Using the elapsed time keeps legitimate crossovers when the task is delayed
 * (e.g. by the garbage collector): the longer the delay, the farther the value may have moved. The task may also sample
 * faster than the sensor reading is refreshed (e.g. a bulk cached analog input), so the elapsed time counts from when
 * the reading last changed, up to MAX_REFRESH_INTERVAL. A glitch is still caught because the task keeps sampling during
 * the glitch, so the samples around it are close in time. Once the delay is long enough for the value to move half the
 * range, the guard can't tell and counts the jump as a crossover, as without the guard. The reading is still taken as
 * the new previous reading, so a glitch that returns to where it started, or one that decays through several samples,
 * leaves the count unchanged. The reading itself is not filtered: during the glitch, getContinuousValue returns the
 * glitched value. If the mechanism moved while the sensor was glitching, the count may still be off:
 * syncContinuousValue sets it again at a known position.
 * </p>
 */
public class TrcWrapValueConverter
{
    // The longest the platform takes to refresh the sensor reading. A reading that is unchanged for longer is a sensor
    // that isn't moving.
    private static final double MAX_REFRESH_INTERVAL = 0.05;    //in seconds

    public TrcDbgTrace tracer;
    protected final String instanceName;
    protected final DoubleSupplier valueSupplier;
    private final double range, threshold;
    private final TrcTaskMgr.TaskObject converterTaskObj;

    private boolean enabled = false;
    // Glitch guard: the fastest the value can move in value units per second, null if the guard is off.
    private Double maxSpeed = null;
    // Time of prevReading in seconds (TrcTimer.getCurrentTime).
    private double prevTime = 0.0;
    // Time the task first saw prevReading: a refreshed reading may have moved since then.
    private double prevChangeTime = 0.0;
    private double prevReading = 0.0;
    private int numRotations = 0;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param instanceName specifies the instance name.
     * @param valueSupplier specifies the method to call to get the value.
     * @param rangeLow specifies the low range of the value.
     * @param rangeHigh specifies the high range of the value.
     */
    public TrcWrapValueConverter(String instanceName, DoubleSupplier valueSupplier, double rangeLow, double rangeHigh)
    {
        this.tracer = new TrcDbgTrace();
        this.instanceName = instanceName;
        this.valueSupplier = valueSupplier;
        this.range = rangeHigh - rangeLow;
        this.threshold = this.range/2.0;

        converterTaskObj = TrcTaskMgr.createTask(instanceName + ".converterTask", this::converterTask);
    }   //TrcWrapValueConverter

    /**
     * This method returns the instance name.
     *
     * @return instance name.
     */
    @Override
    public String toString()
    {
        return instanceName;
    }   //toString

    /**
     * This method returns the state of the converter task.
     *
     * @return true if converter task is enabled, false otherwise.
     */
    public synchronized boolean isTaskEnabled()
    {
        return enabled;
    }   //isTaskEnabled

    /**
     * This method enables/disables the converter task. It is not automatically enabled when created. You must
     * explicitly call this method to enable the converter.
     *
     * @param enabled specifies true for enabling the converter, disabling it otherwise.
     */
    public synchronized void setTaskEnabled(boolean enabled)
    {
        if (!this.enabled && enabled)
        {
            resetConverter();
            // We can't afford to miss any crossovers, so we register the task as a standalone task which runs in its
            // own thread and is not dependent on whether the other threads may get blocked.
            converterTaskObj.registerTask(TrcTaskMgr.TaskType.STANDALONE_TASK);
        }
        else if (this.enabled && !enabled)
        {
            converterTaskObj.unregisterTask();
        }
        this.enabled = enabled;
    }   //setTaskEnabled

    /**
     * This method resets the converter state.
     */
    public synchronized void resetConverter()
    {
        prevReading = valueSupplier.getAsDouble();
        prevTime = prevChangeTime = TrcTimer.getCurrentTime();
        numRotations = 0;
        tracer.traceDebug(instanceName, "resetConverter(numRot=%d, prevReading=%f)", numRotations, prevReading);
    }   //resetConverter

    /**
     * This method enables the glitch guard (see the class description) by setting the fastest the value can move.
     * Set it above the mechanism's top speed with margin (e.g. twice it), or a real crossover may be taken as a
     * glitch. A lower value catches more glitches: those starting farther than maxSpeed times the sample interval
     * from the wrap point.
     *
     * @param maxSpeed specifies the maximum speed in value units per second, null to disable the glitch guard.
     * @throws IllegalArgumentException if maxSpeed is not greater than 0.
     */
    public synchronized void setMaxSpeed(Double maxSpeed)
    {
        if (maxSpeed != null && maxSpeed <= 0.0)
        {
            throw new IllegalArgumentException(instanceName + ": maxSpeed must be greater than 0.");
        }
        this.maxSpeed = maxSpeed;
    }   //setMaxSpeed

    /**
     * This method sets the crossover count so that the continuous value is the one closest to the given expected
     * value, e.g. at a known position of the mechanism. It corrects a count that a glitch or a move while the sensor
     * was off made wrong.
     *
     * @param expectedValue specifies the expected continuous value at the current position (within half the range
     *        of the true value).
     */
    public synchronized void syncContinuousValue(double expectedValue)
    {
        prevReading = valueSupplier.getAsDouble();
        prevTime = prevChangeTime = TrcTimer.getCurrentTime();
        numRotations = (int) Math.round((expectedValue - prevReading)/range);
        tracer.traceInfo(
            instanceName, "syncContinuousValue(expected=%f): numRot=%d, reading=%f, value=%f",
            expectedValue, numRotations, prevReading, getContinuousValue(prevReading, numRotations));
    }   //syncContinuousValue

    /**
     * This method returns the cumulated number of rotations.
     *
     * @return number of rotations.
     */
    public synchronized int getRotations()
    {
        return numRotations;
    }   //getRotations

    /**
     * This method returns a continuous value from the sensor reading and a crossover count.
     *
     * @param reading specifies the sensor reading.
     * @param rotations specifies the crossover count.
     * @return calculated continuous value.
     */
    private double getContinuousValue(double reading, int rotations)
    {
        return reading + range*rotations;
    }   //getContinuousValue

    /**
     * This method returns the current continuous value.
     *
     * @return current continuous value.
     */
    public synchronized double getContinuousValue()
    {
        double reading = valueSupplier.getAsDouble();
        // The converter task may not have seen a crossover that happened since its last sample: count it here too
        // (without saving it, the task does that), so the value doesn't jump by a whole range until the task runs.
        int rotations = numRotations + getCrossover(prevReading, reading, getElapsedTime(TrcTimer.getCurrentTime()));

        tracer.traceDebug(
            instanceName, "numRot=%d, rotations=%d, range=%f, reading=%f", numRotations, rotations, range, reading);
        return getContinuousValue(reading, rotations);
    }   //getContinuousValue

    /**
     * This method returns how long the value may have been moving since the previous reading.
     *
     * @param currTime specifies the current time in seconds.
     * @return elapsed time in seconds.
     */
    private double getElapsedTime(double currTime)
    {
        return Math.max(currTime - prevTime, Math.min(currTime - prevChangeTime, MAX_REFRESH_INTERVAL));
    }   //getElapsedTime

    /**
     * This method checks if the value crossed the wrap point from one reading to the next.
     *
     * @param prevReading specifies the previous reading.
     * @param currReading specifies the current reading.
     * @param elapsedTime specifies the time the value may have been moving between the two readings in seconds.
     * @return 1 for a crossover forward (from the high end to the low end), -1 for a crossover backward, 0 for no
     *         crossover, or for a glitch when the glitch guard is on.
     */
    private int getCrossover(double prevReading, double currReading, double elapsedTime)
    {
        double delta = currReading - prevReading;
        int crossover = 0;

        // A jump of more than half the range is taken as a crossover: the value moved the short way across the wrap
        // point (a jump down is a crossover forward).
        if (Math.abs(delta) > threshold)
        {
            // Distance moved across the wrap point, and the most the value could have moved in the elapsed time.
            double wrapStep = range - Math.abs(delta);
            double maxStep = maxSpeed != null? maxSpeed*elapsedTime: threshold;

            // Past half the range, the guard can't tell a crossover from a glitch: count it as without the guard.
            if (maxStep >= threshold || wrapStep <= maxStep)
            {
                crossover = delta < 0.0? 1: -1;
            }
        }

        return crossover;
    }   //getCrossover

    /**
     * This method is called periodically to check for range crossovers.
     *
     * @param taskType specifies the type of task being run.
     * @param runMode specifies the competition mode that is running.
     * @param slowPeriodicLoop specifies true if it is running the slow periodic loop on the main robot thread,
     *        false otherwise.
     */
    private synchronized void converterTask(
        TrcTaskMgr.TaskType taskType, TrcRobot.RunMode runMode, boolean slowPeriodicLoop)
    {
        double currReading = valueSupplier.getAsDouble();
        double currTime = TrcTimer.getCurrentTime();
        double elapsedTime = getElapsedTime(currTime);
        int crossover = getCrossover(prevReading, currReading, elapsedTime);

        if (crossover != 0)
        {
            numRotations += crossover;
            tracer.traceDebug(
                instanceName, "Crossover: prevReading=%f, currReading=%f, numRot=%d",
                prevReading, currReading, numRotations);
        }
        else if (Math.abs(currReading - prevReading) > threshold)
        {
            // A jump of more than half the range that the glitch guard didn't take as a crossover.
            tracer.traceWarn(
                instanceName, "Glitch ignored: prevReading=%f, currReading=%f, elapsedTime=%.3f, numRot=%d",
                prevReading, currReading, elapsedTime, numRotations);
        }
        // Even after a glitch, take the reading as the previous one: when the sensor recovers, the jump back is not
        // counted either, so the count is unchanged.
        if (currReading != prevReading)
        {
            prevChangeTime = currTime;
        }
        prevReading = currReading;
        prevTime = currTime;
    }   //converterTask

}   //class TrcWrapValueConverter
