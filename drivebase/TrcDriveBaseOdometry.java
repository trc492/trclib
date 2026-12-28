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

package trclib.drivebase;

import trclib.pathdrive.TrcPose2d;

/**
 * This interface is implemented by every odometry driver: an odometry computer (e.g. goBILDA Pinpoint or SparkFun OTOS)
 * or the wheels of the drive base (TrcWheelOdometry). A driver takes its own configuration (e.g. IMU, scales, encoder
 * resolution) when it is created.
 * <p>
 * A driver only tracks the movement of the robot. It doesn't know where the robot is on the field: after power up, its
 * pose starts at zero or anywhere else. The field position is set with TrcDriveBase.setFieldPosition (start pose) or
 * by vision. TrcDriveBase keeps it and moves it by how much the driver's pose changed, so it is never written to the
 * device.
 * If the device may lose its pose while running (e.g. it restarts), the driver must hide that by continuing from the
 * last pose, or the field position would jump.
 */
public interface TrcDriveBaseOdometry
{
    /**
     * This method reads the device. It is called once at the beginning of every IO loop. The other methods return what
     * was read by it.
     */
    void updateCache();

    /**
     * This method returns the pose tracked by the device: X and Y in inches, heading in degrees, counter-clockwise
     * positive. The heading may wrap around.
     *
     * @return pose tracked by the device.
     */
    TrcPose2d getPosition();

    /**
     * This method returns the robot velocity in the same frame as the pose returned by getPosition, not relative to
     * the direction the robot is facing: X and Y in inches per second, turn rate in degrees per second,
     * counter-clockwise positive.
     *
     * @return robot velocity in the frame of the pose.
     */
    TrcPose2d getVelocity();

}   //interface TrcDriveBaseOdometry
