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
import trclib.driverio.TrcDashboard;
import trclib.motor.TrcMotor;
import trclib.robotcore.TrcDbgTrace;
import trclib.robotcore.TrcRobot;
import trclib.robotcore.TrcTaskMgr;
import trclib.timer.TrcTimer;

/**
 * This class runs swerve steer motor PID tuning under rolling load. The robot rolls back and forth in a test area
 * (TrcTestAreaDrive) while its travel direction sweeps as a triangle wave between -SWEEP_AMPLITUDE and
 * +SWEEP_AMPLITUDE every SWEEP_PERIOD. So, the steer motors follow a moving target with the wheels loaded, as in a
 * match. A task on the main robot thread runs it until stop is called or the robot leaves the test area.
 * <p>
 * The caller applies the PID coefficients to the steer motors; changes take effect while it runs. Each loop, the steer
 * motor furthest from its own target is tracked for graphing (each module gets its own target from the swerve
 * kinematics, a few degrees apart while TrcTestAreaDrive corrects the path). On stop, the steer motors' PID and
 * feedforward coefficients are written to the trace log.
 */
public class TrcSwerveSteerTuner
{
    // Travel direction sweep relative to the line, and the drive power along it.
    private static final double SWEEP_AMPLITUDE     = 45.0;     //in degrees
    private static final double SWEEP_PERIOD        = 2.0;      //in seconds
    private static final double DRIVE_POWER         = 0.25;

    private final TrcDbgTrace tracer = new TrcDbgTrace();
    private final TrcDashboard dashboard = TrcDashboard.getInstance();
    private final String instanceName;
    private final TrcMotor[] steerMotors;
    private final TrcTestAreaDrive areaDrive;
    private final TrcTaskMgr.TaskObject tuneTaskObj;
    // When the run started, null if not running.
    private Double startTime = null;
    private TrcMotor worstMotor = null;
    private double worstTarget = 0.0;
    private double worstError = 0.0;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param instanceName specifies the instance name.
     * @param driveBase specifies the swerve drive base.
     * @param steerMotors specifies the steer motors of the swerve modules.
     */
    public TrcSwerveSteerTuner(String instanceName, TrcDriveBase driveBase, TrcMotor... steerMotors)
    {
        this.instanceName = instanceName;
        this.steerMotors = steerMotors;
        this.areaDrive = new TrcTestAreaDrive(instanceName + ".areaDrive", driveBase);
        this.tuneTaskObj = TrcTaskMgr.createTask(instanceName + ".tuneTask", this::tuneTask);
    }   //TrcSwerveSteerTuner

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
     * This method starts the tuning run from the current robot pose, which must be the test area's start position
     * (see TrcTestArea). It does nothing if it is already running.
     *
     * @param testArea specifies the test area layout, which must fit (its error is null).
     * @throws IllegalArgumentException if the test area doesn't fit.
     */
    public void start(TrcTestArea testArea)
    {
        if (testArea.error != null)
        {
            throw new IllegalArgumentException(instanceName + ": " + testArea.error);
        }

        if (startTime == null)
        {
            areaDrive.start(testArea, DRIVE_POWER);
            startTime = TrcTimer.getCurrentTime();
            worstMotor = null;
            worstTarget = 0.0;
            worstError = 0.0;
            tuneTaskObj.registerTask(TrcTaskMgr.TaskType.POST_PERIODIC_TASK);
            tracer.traceInfo(instanceName, "Start: testArea={%s}", testArea);
        }
    }   //start

    /**
     * This method stops the tuning run and the steer motors, and writes the steer motor PID and feedforward
     * coefficients to the trace log.
     */
    public void stop()
    {
        if (startTime != null)
        {
            tuneTaskObj.unregisterTask();
            areaDrive.stop();
            startTime = null;
            for (TrcMotor motor: steerMotors)
            {
                motor.cancel();
            }

            TrcMotor.PidParams pidParams = steerMotors[0].getPositionPidParameters();
            tracer.traceInfo(
                instanceName, "Stop: passCount=%d, steer pidCoeffs=%s, pidTolerance=%.1f, ffCoeffs=%s",
                areaDrive.getPassCount(), pidParams.pidCoeffs, pidParams.pidTolerance, pidParams.ffCoeffs);
        }
    }   //stop

    /**
     * This method checks if the tuning run is active.
     *
     * @return true if active, false otherwise.
     */
    public boolean isActive()
    {
        return startTime != null;
    }   //isActive

    /**
     * This method returns the target of the steer motor furthest from its target in the last loop, in degrees within
     * (-90, 90]. A module pointing 180 degrees the other way with its wheel reversed travels the same direction, so
     * the target is folded into that range to keep a graph continuous when the travel reverses at a turnaround.
     *
     * @return worst steer motor target in degrees.
     */
    public double getWorstTarget()
    {
        return worstTarget;
    }   //getWorstTarget

    /**
     * This method returns the error of the steer motor furthest from its target in the last loop (position minus
     * target, in degrees within (-180, 180]).
     *
     * @return worst steer motor error in degrees.
     */
    public double getWorstError()
    {
        return worstError;
    }   //getWorstError

    /**
     * This method displays the tuning status on the dashboard (1 line).
     *
     * @param lineNum specifies the dashboard line to use.
     * @return next available dashboard line.
     */
    public int displayStatus(int lineNum)
    {
        dashboard.displayPrintf(
            lineNum++, "SteerTune: passes=%d, worst=%s, error=%.1f, areaPose=%s",
            areaDrive.getPassCount(), worstMotor, worstError, areaDrive.getAreaPose());

        return lineNum;
    }   //displayStatus

    /**
     * This method runs the tuning on the main robot thread: it drives the robot in the swept travel direction and
     * tracks the steer motor furthest from its target. If the robot leaves the test area, it stops.
     *
     * @param taskType specifies the type of task being run.
     * @param runMode specifies the competition mode that is running.
     * @param slowPeriodicLoop specifies true if it is running the slow periodic loop on the main robot thread,
     *        false otherwise.
     */
    private void tuneTask(TrcTaskMgr.TaskType taskType, TrcRobot.RunMode runMode, boolean slowPeriodicLoop)
    {
        double phase = ((TrcTimer.getCurrentTime() - startTime)%SWEEP_PERIOD)/SWEEP_PERIOD;
        // Triangle wave: -1 at phase 0, +1 at phase 0.5, back to -1 at phase 1. Starting at -1 keeps the robot's
        // sideways swing centered on the line.
        double sweep = phase < 0.5? 4.0*phase - 1.0: 3.0 - 4.0*phase;

        if (!areaDrive.drive(sweep*SWEEP_AMPLITUDE))
        {
            stop();
        }
        else
        {
            worstError = 0.0;
            worstMotor = steerMotors[0];
            for (TrcMotor motor: steerMotors)
            {
                double error = TrcUtil.normalizeAngle(motor.getPosition() - motor.getPidTarget());

                if (Math.abs(error) > Math.abs(worstError))
                {
                    worstMotor = motor;
                    worstError = error;
                }
            }
            worstTarget = TrcUtil.normalizeAngle(worstMotor.getPidTarget());
            if (worstTarget > 90.0)
            {
                worstTarget -= 180.0;
            }
            else if (worstTarget <= -90.0)
            {
                worstTarget += 180.0;
            }
        }
    }   //tuneTask

}   //class TrcSwerveSteerTuner
