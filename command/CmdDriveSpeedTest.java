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

package trclib.command;

import java.util.Locale;

import trclib.dataprocessor.TrcUtil;
import trclib.drivebase.TrcDriveBase;
import trclib.driverio.TrcDashboard;
import trclib.pathdrive.TrcPose2D;
import trclib.robotcore.TrcDbgTrace;
import trclib.robotcore.TrcRobot;
import trclib.timer.TrcTimer;

/**
 * This class implements a drive speed test command. While the robot is driven (e.g. by gamepad), it measures the
 * maximum drive velocity, acceleration and deceleration and the maximum turn rate from the drive base odometry. The
 * results are the values for the drive base profiled velocity parameters. Acceleration and deceleration are computed
 * over a sample period instead of every loop, because differentiating odometry velocity every loop is noisy.
 */
public class CmdDriveSpeedTest implements TrcRobot.RobotCommand
{
    private static final String moduleName = CmdDriveSpeedTest.class.getSimpleName();
    public static final double DEF_ACCEL_SAMPLE_PERIOD = 0.1;   // in seconds

    private final TrcDashboard dashboard = TrcDashboard.getInstance();
    private final TrcDbgTrace tracer = new TrcDbgTrace();
    private final TrcDriveBase driveBase;
    private final double accelSamplePeriod;
    private boolean active = false;
    // Current values.
    private double velocity = 0.0;
    private double acceleration = 0.0;
    private double deceleration = 0.0;
    private double turnRate = 0.0;
    // Maximum values.
    private double maxVelocity = 0.0;
    private double maxAcceleration = 0.0;
    private double maxDeceleration = 0.0;
    private double maxTurnRate = 0.0;
    // Last acceleration sample.
    private Double sampleTime = null;
    private double sampleVelocity = 0.0;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param driveBase specifies the drive base to measure.
     * @param accelSamplePeriod specifies the period in seconds over which acceleration and deceleration are computed.
     */
    public CmdDriveSpeedTest(TrcDriveBase driveBase, double accelSamplePeriod)
    {
        this.driveBase = driveBase;
        this.accelSamplePeriod = accelSamplePeriod;
    }   //CmdDriveSpeedTest

    /**
     * Constructor: Creates an instance of the object with the default acceleration sample period.
     *
     * @param driveBase specifies the drive base to measure.
     */
    public CmdDriveSpeedTest(TrcDriveBase driveBase)
    {
        this(driveBase, DEF_ACCEL_SAMPLE_PERIOD);
    }   //CmdDriveSpeedTest

    /**
     * This method returns the measured values in string form.
     *
     * @return measured values in string form.
     */
    @Override
    public String toString()
    {
        return String.format(
            Locale.US,
            "maxVel=%.1f, maxAccel=%.1f, maxDecel=%.1f, maxTurnRate=%.1f",
            maxVelocity, maxAcceleration, maxDeceleration, maxTurnRate);
    }   //toString

    //
    // Implements the TrcRobot.RobotCommand interface.
    //

    /**
     * This method starts the measurement from scratch.
     */
    @Override
    public void start()
    {
        velocity = acceleration = deceleration = turnRate = 0.0;
        maxVelocity = maxAcceleration = maxDeceleration = maxTurnRate = 0.0;
        sampleTime = null;
        active = true;
    }   //start

    /**
     * This method stops the measurement and logs the results.
     */
    @Override
    public void cancel()
    {
        if (active)
        {
            active = false;
            tracer.traceInfo(moduleName, "Drive speed test: %s", this);
        }
    }   //cancel

    /**
     * This method checks if the measurement is running.
     *
     * @return true if the measurement is running, false otherwise.
     */
    @Override
    public boolean isActive()
    {
        return active;
    }   //isActive

    /**
     * This method is called periodically to take a measurement sample.
     *
     * @param elapsedTime specifies the elapsed time of the period in seconds.
     * @return false, the measurement runs until canceled.
     */
    @Override
    public boolean cmdPeriodic(double elapsedTime)
    {
        if (active)
        {
            double currTime = TrcTimer.getCurrentTime();
            TrcPose2D robotVel = driveBase.getRobotVelocity();

            velocity = TrcUtil.magnitude(robotVel.x, robotVel.y);
            turnRate = Math.abs(robotVel.angle);
            maxVelocity = Math.max(maxVelocity, velocity);
            maxTurnRate = Math.max(maxTurnRate, turnRate);

            if (sampleTime == null)
            {
                sampleTime = currTime;
                sampleVelocity = velocity;
            }
            else if (currTime - sampleTime >= accelSamplePeriod)
            {
                double velChangeRate = (velocity - sampleVelocity)/(currTime - sampleTime);

                acceleration = Math.max(velChangeRate, 0.0);
                deceleration = Math.max(-velChangeRate, 0.0);
                maxAcceleration = Math.max(maxAcceleration, acceleration);
                maxDeceleration = Math.max(maxDeceleration, deceleration);
                sampleTime = currTime;
                sampleVelocity = velocity;
            }
        }

        return false;
    }   //cmdPeriodic

    /**
     * This method displays the current and maximum values on the dashboard (4 lines).
     *
     * @param lineNum specifies the first dashboard line to use.
     * @return next available dashboard line.
     */
    public int displayStatus(int lineNum)
    {
        dashboard.displayPrintf(lineNum++, "Drive Vel: (%.1f/%.1f)", velocity, maxVelocity);
        dashboard.displayPrintf(lineNum++, "Drive Accel: (%.1f/%.1f)", acceleration, maxAcceleration);
        dashboard.displayPrintf(lineNum++, "Drive Decel: (%.1f/%.1f)", deceleration, maxDeceleration);
        dashboard.displayPrintf(lineNum++, "Turn Rate: (%.1f/%.1f)", turnRate, maxTurnRate);

        return lineNum;
    }   //displayStatus

    /**
     * This method returns the maximum drive velocity measured.
     *
     * @return maximum drive velocity in distance units per second.
     */
    public double getMaxVelocity()
    {
        return maxVelocity;
    }   //getMaxVelocity

    /**
     * This method returns the maximum drive acceleration measured.
     *
     * @return maximum drive acceleration in distance units per second squared.
     */
    public double getMaxAcceleration()
    {
        return maxAcceleration;
    }   //getMaxAcceleration

    /**
     * This method returns the maximum drive deceleration measured.
     *
     * @return maximum drive deceleration in distance units per second squared.
     */
    public double getMaxDeceleration()
    {
        return maxDeceleration;
    }   //getMaxDeceleration

    /**
     * This method returns the maximum turn rate measured.
     *
     * @return maximum turn rate in degrees per second.
     */
    public double getMaxTurnRate()
    {
        return maxTurnRate;
    }   //getMaxTurnRate

}   //class CmdDriveSpeedTest
