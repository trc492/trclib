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

package trclib.simulation;

import org.wpilib.hardware.hal.NotifierJNI;
import org.wpilib.util.WPIUtilJNI;

/**
 * This class implements an alarm clock on the simulated time of WPILib (see SimHooks). A thread waits for it instead of
 * sleeping in real time, so the simulated time can be paused, or stepped faster than real time. It is for the threads
 * of the library, see TrcTimer.setSimulatedTime.
 * <p>
 * SimHooks.stepTiming only goes on when every thread whose alarm went off has set its next alarm. So a thread does its
 * work first and acknowledges the last alarm by setting the next one. A thread that ends must close its alarm, or
 * stepTiming waits for it forever.
 * </p>
 */
public class TrcSimAlarm
{
    private final int notifier;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param instanceName specifies the instance name.
     */
    public TrcSimAlarm(String instanceName)
    {
        notifier = NotifierJNI.createNotifier();
        NotifierJNI.setNotifierName(notifier, instanceName);
    }   //TrcSimAlarm

    /**
     * This method sets the time the alarm goes off. It replaces the time set before.
     *
     * @param nanoTime specifies the time in nanoseconds (TrcTimer.getNanoTime).
     * @param acknowledge specifies true if the waiting thread calls it, because it is done with the last alarm. False
     *        if another thread changes the time.
     */
    public void set(long nanoTime, boolean acknowledge)
    {
        NotifierJNI.setNotifierAlarm(notifier, nanoTime, 0, true, acknowledge);
    }   //set

    /**
     * This method cancels the alarm. The thread waits until it is set again.
     *
     * @param acknowledge specifies true if the waiting thread calls it, because it is done with the last alarm. False
     *        if another thread cancels it.
     */
    public void cancel(boolean acknowledge)
    {
        NotifierJNI.cancelNotifierAlarm(notifier, acknowledge);
    }   //cancel

    /**
     * This method waits until the alarm goes off.
     *
     * @throws InterruptedException if the alarm was closed.
     */
    public void await() throws InterruptedException
    {
        WPIUtilJNI.waitForObject(notifier);
    }   //await

    /**
     * This method closes the alarm. A thread that is waiting for it is interrupted. The alarm can't be used any more.
     */
    public void close()
    {
        NotifierJNI.destroyNotifier(notifier);
    }   //close

}   //class TrcSimAlarm
