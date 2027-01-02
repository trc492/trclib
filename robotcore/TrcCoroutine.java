/*
 * Copyright (c) 2027 Titan Robotics Club (http://www.titanrobotics.com)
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

package trclib.robotcore;

import static org.wpilib.units.Units.Seconds;

import org.wpilib.command3.Coroutine;

/**
 * This class lets a WPILib Commands v3 command wait for the operations of this library: they are asynchronous and
 * signal a TrcEvent when they are done. Waiting pauses only the command, the rest of the robot keeps running.
 */
public final class TrcCoroutine
{
    /**
     * Constructor: Creates an instance of the object. It is private because this class only has static methods.
     */
    private TrcCoroutine()
    {
    }   //TrcCoroutine

    /**
     * This method waits until the event is signaled or canceled, then clears it, so it can be used again. Pass the
     * event to the operation (which clears it) before calling this.
     *
     * @param coroutine specifies the coroutine of the command.
     * @param event specifies the event to wait for.
     * @return true if the event was signaled, false if it was canceled.
     */
    public static boolean awaitEvent(Coroutine coroutine, TrcEvent event)
    {
        return awaitEvent(coroutine, event, 0.0);
    }   //awaitEvent

    /**
     * This method waits until the event is signaled or canceled, or the timeout expired, then clears it, so it can be
     * used again. Pass the event to the operation (which clears it) before calling this. A timeout does not cancel
     * the operation.
     *
     * @param coroutine specifies the coroutine of the command.
     * @param event specifies the event to wait for.
     * @param timeout specifies the maximum time to wait in seconds, 0.0 for no timeout.
     * @return true if the event was signaled, false if it was canceled or the timeout expired.
     */
    public static boolean awaitEvent(Coroutine coroutine, TrcEvent event, double timeout)
    {
        if (timeout > 0.0)
        {
            coroutine.waitUntil(() -> event.isSignaled() || event.isCanceled(), Seconds.of(timeout));
        }
        else
        {
            coroutine.waitUntil(() -> event.isSignaled() || event.isCanceled());
        }

        boolean signaled = event.isSignaled();
        event.clear();

        return signaled;
    }   //awaitEvent

}   //class TrcCoroutine
