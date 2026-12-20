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

package trclib.drivebase;

import trclib.dataprocessor.TrcUtil;
import trclib.pathdrive.TrcPose2D;
import trclib.robotcore.TrcDbgTrace;

/**
 * This class keeps a holonomic robot rolling back and forth along a straight line inside a test area (see
 * TrcTestArea), for tests that need the robot moving (e.g. tuning steering under rolling load). The line starts at the
 * robot pose when start is called and runs straight ahead of it. The caller calls drive every loop with the direction
 * it wants the robot to travel relative to the line (e.g. a steering sweep); this class keeps the robot in the area
 * using the drive base's odometry pose:
 * <ul>
 *   <li>Along the line: the robot turns around when its position along the line reaches the run distance or gets
 *       back to the start, measured by odometry (not wheel travel, which overstates the distance when the robot
 *       travels at an angle or the wheels slip), so every pass turns at the same two points.</li>
 *   <li>Sideways: a sideways correction proportional to the robot's distance from the line pulls it back, so passes
 *       that don't retrace exactly (e.g. steering that lags differently one way) don't creep to one side.</li>
 *   <li>Heading: a heading hold keeps the robot facing the way it faced at the start, so slightly unequal wheels
 *       don't rotate it and bend the passes.</li>
 *   <li>Safety: if the robot gets further than the test area's lateral limit from the line, or more than
 *       TrcTestArea.COAST_MARGIN past a turnaround point, it stops.</li>
 * </ul>
 * Drive powers are in the robot frame, which matches the line's frame while the heading is held.
 */
public class TrcTestAreaDrive
{
    private static final String moduleName = TrcTestAreaDrive.class.getSimpleName();
    // Sideways correction power per inch from the line, and heading correction power per degree from the start
    // heading, each limited to MAX_CORRECTION_POWER.
    private static final double LATERAL_GAIN            = 0.05;     //in power per inch
    private static final double HEADING_GAIN            = 0.01;     //in power per degree
    private static final double MAX_CORRECTION_POWER    = 0.1;

    private final TrcDbgTrace tracer = new TrcDbgTrace();
    private final String instanceName;
    private final TrcDriveBase driveBase;
    private TrcPose2D startPose = null;
    private double runDistance = 0.0;
    private double lateralLimit = 0.0;
    private double drivePower = 0.0;
    // 1.0 driving away from the start, -1.0 driving back.
    private double direction = 1.0;
    private int passCount = 0;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param instanceName specifies the instance name.
     * @param driveBase specifies the drive base, which must support holonomic drive.
     */
    public TrcTestAreaDrive(String instanceName, TrcDriveBase driveBase)
    {
        if (!driveBase.supportsHolonomicDrive())
        {
            throw new IllegalArgumentException(instanceName + ": the drive base must support holonomic drive.");
        }

        this.instanceName = instanceName;
        this.driveBase = driveBase;
    }   //TrcTestAreaDrive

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
     * This method starts the back and forth runs from the current robot pose: the line runs straight ahead of the
     * robot. Call drive every loop from then on.
     *
     * @param testArea specifies the test area layout: the robot turns around after testArea.runDistance and is
     *        stopped if it gets further than testArea.lateralLimit from the line.
     * @param drivePower specifies the drive power along the line (0.0 to 1.0).
     */
    public void start(TrcTestArea testArea, double drivePower)
    {
        this.startPose = driveBase.getFieldPosition();
        this.runDistance = testArea.runDistance;
        this.lateralLimit = testArea.lateralLimit;
        this.drivePower = drivePower;
        this.direction = 1.0;
        this.passCount = 0;
        tracer.traceInfo(
            instanceName, "Start: startPose=%s, runDistance=%.1f, lateralLimit=%.1f, drivePower=%.2f",
            startPose, runDistance, lateralLimit, drivePower);
    }   //start

    /**
     * This method stops the robot and the runs.
     */
    public void stop()
    {
        if (startPose != null)
        {
            driveBase.stop();
            startPose = null;
            tracer.traceInfo(instanceName, "Stop: passCount=%d", passCount);
        }
    }   //stop

    /**
     * This method checks if the runs are active.
     *
     * @return true if active, false otherwise.
     */
    public boolean isActive()
    {
        return startPose != null;
    }   //isActive

    /**
     * This method returns the number of passes completed (each turnaround counts one).
     *
     * @return number of passes completed.
     */
    public int getPassCount()
    {
        return passCount;
    }   //getPassCount

    /**
     * This method returns the robot pose relative to the start pose: x is the distance along the line, y the
     * distance to the side of the line (positive to the left), angle the heading change (counter-clockwise
     * positive).
     *
     * @return robot pose relative to the start pose, null if not active.
     */
    public TrcPose2D getAreaPose()
    {
        return startPose != null? driveBase.getFieldPosition().relativeTo(startPose): null;
    }   //getAreaPose

    /**
     * This method is called every loop to drive the robot in the given direction relative to the line, with the
     * turnarounds, the sideways and heading corrections and the safety stop described in the class description.
     *
     * @param travelAngle specifies the travel direction relative to the line in degrees: 0 along the line, positive
     *        to the left. It applies on both passes (driving back, positive is still to the robot's left).
     * @return true if the robot is driving, false if it is stopped (not active, or stopped for leaving the area).
     */
    public boolean drive(double travelAngle)
    {
        TrcPose2D areaPose = getAreaPose();

        if (areaPose == null)
        {
            return false;
        }

        if (Math.abs(areaPose.y) > lateralLimit || areaPose.x > runDistance + TrcTestArea.COAST_MARGIN ||
            areaPose.x < -TrcTestArea.COAST_MARGIN)
        {
            tracer.traceWarn(instanceName, "Robot left the test area (areaPose=%s), stopping.", areaPose);
            stop();
            return false;
        }

        if (direction > 0.0 && areaPose.x >= runDistance)
        {
            direction = -1.0;
            passCount++;
        }
        else if (direction < 0.0 && areaPose.x <= 0.0)
        {
            direction = 1.0;
            passCount++;
        }

        double angle = Math.toRadians(travelAngle);
        double xPower = direction*drivePower*Math.cos(angle);
        double yPower =
            drivePower*Math.sin(angle) + TrcUtil.clipRange(-LATERAL_GAIN*areaPose.y, MAX_CORRECTION_POWER);
        // Positive turn power increases the heading; areaPose.angle is the heading change since the start.
        double turnPower =
            TrcUtil.clipRange(-HEADING_GAIN*TrcUtil.normalizeAngle(areaPose.angle), MAX_CORRECTION_POWER);

        driveBase.holonomicDrive(xPower, yPower, turnPower);
        return true;
    }   //drive

}   //class TrcTestAreaDrive
