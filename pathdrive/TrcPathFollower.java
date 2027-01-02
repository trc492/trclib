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

package trclib.pathdrive;

import trclib.robotcore.TrcEvent;

/**
 * This interface is implemented by every path follower: it drives the robot along a path that somebody else has
 * planned. There can be several of them on the same robot, and an autonomous picks the one it needs. Only one can drive
 * at a time: startPath must call TrcDriveBase.setActivePathFollower and only start the path if it returns an event. It
 * takes care of the ownership and cancels the path that was driven before. From then on, this path is canceled together
 * with the other drive operations. At the end of the path, signal the returned event instead of the one of the caller.
 * <p>
 * It only has what the callers of all path followers need. Everything else (e.g. tuning, velocity limits, waypoint
 * callbacks) depends on how the path follower works, so it has its own methods for that.
 * </p>
 */
public interface TrcPathFollower
{
    /**
     * This method starts driving a path and returns right away. If the drive base is available to the owner, it
     * replaces the path being driven, if there is one. If not, it does nothing.
     *
     * @param owner specifies the owner ID to check if the caller has ownership of the drive base, can be null if the
     *        caller is not ownership aware.
     * @param completionEvent specifies the event to clear now and to signal when the path is done or the timeout
     *        expired. It is canceled if the path is canceled. Can be null if not provided.
     * @param timeout specifies the maximum time for the path in seconds, 0.0 for no timeout.
     * @param poses specifies the poses to go through: field position in inches and heading in degrees. The path starts
     *        where the robot is, so don't include that.
     */
    void startPath(String owner, TrcEvent completionEvent, double timeout, TrcPose2d... poses);

    /**
     * This method checks if it is driving a path.
     *
     * @return true if it is driving a path, false otherwise.
     */
    boolean isActive();

    /**
     * This method stops the robot and cancels the path and its completion event. It does nothing if there is no path
     * or the caller doesn't have ownership of the drive base.
     *
     * @param owner specifies the owner ID to check if the caller has ownership of the drive base, can be null if the
     *        caller is not ownership aware.
     */
    void cancel(String owner);

}   //interface TrcPathFollower
