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
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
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

import trclib.timer.TrcTimer;

/**
 * This class debounces a boolean condition: the debounced state changes only after the new condition has held
 * continuously for the settling time, so a brief glitch (e.g. one noisy sensor sample) doesn't flip it. A settling
 * time of 0 follows the condition immediately. It is not thread safe; update it from one thread (e.g. a periodic
 * task).
 */
public class TrcDebouncer
{
    private final String instanceName;
    private final double settlingTime;
    private boolean state;
    private double pendingSince = 0.0;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param instanceName specifies the instance name.
     * @param settlingTime specifies the time in seconds a new condition must hold before the state changes.
     * @param initialState specifies the initial debounced state.
     */
    public TrcDebouncer(String instanceName, double settlingTime, boolean initialState)
    {
        this.instanceName = instanceName;
        this.settlingTime = settlingTime;
        this.state = initialState;
    }   //TrcDebouncer

    /**
     * Constructor: Creates an instance of the object with the initial state false.
     *
     * @param instanceName specifies the instance name.
     * @param settlingTime specifies the time in seconds a new condition must hold before the state changes.
     */
    public TrcDebouncer(String instanceName, double settlingTime)
    {
        this(instanceName, settlingTime, false);
    }   //TrcDebouncer

    /**
     * This method returns the instance name and state.
     *
     * @return instance name and state.
     */
    @Override
    public String toString()
    {
        return instanceName + "(state=" + state + ",settlingTime=" + settlingTime + ")";
    }   //toString

    /**
     * This method resets the debounced state and drops any pending change.
     *
     * @param state specifies the new debounced state.
     */
    public void reset(boolean state)
    {
        this.state = state;
        this.pendingSince = 0.0;
    }   //reset

    /**
     * This method updates the debouncer with the current condition.
     *
     * @param condition specifies the current (raw) condition.
     * @param currTime specifies the current time in seconds.
     * @return the debounced state.
     */
    public boolean update(boolean condition, double currTime)
    {
        if (condition == state)
        {
            // Back to the current state, drop any pending change.
            pendingSince = 0.0;
        }
        else
        {
            if (pendingSince == 0.0)
            {
                pendingSince = currTime;
            }

            if (currTime - pendingSince >= settlingTime)
            {
                state = condition;
                pendingSince = 0.0;
            }
        }

        return state;
    }   //update

    /**
     * This method updates the debouncer with the current condition at the current time.
     *
     * @param condition specifies the current (raw) condition.
     * @return the debounced state.
     */
    public boolean update(boolean condition)
    {
        return update(condition, TrcTimer.getCurrentTime());
    }   //update

    /**
     * This method returns the debounced state without updating it.
     *
     * @return the debounced state.
     */
    public boolean getState()
    {
        return state;
    }   //getState

}   //class TrcDebouncer
