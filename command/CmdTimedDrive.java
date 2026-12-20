/*
 * Copyright (c) 2018 Titan Robotics Club (http://www.titanrobotics.com)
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

import trclib.drivebase.TrcDriveBase;
import trclib.driverio.TrcDashboard;
import trclib.robotcore.TrcCommand;
import trclib.robotcore.TrcEvent;
import trclib.robotcore.TrcStateMachine;
import trclib.timer.TrcTimer;

/**
 * This class implements a generic timed drive command. The command drives the robot in the given direction
 * for the given amount of time.
 */
public class CmdTimedDrive extends TrcCommand
{
    private enum State
    {
        DO_DELAY,
        DRIVE_BY_TIME,
        DONE
    }   //enum State

    private final TrcDashboard dashboard = TrcDashboard.getInstance();
    private final TrcDriveBase driveBase;
    private final double delay;
    private final double driveTime;
    private final double xDrivePower;
    private final double yDrivePower;
    private final double turnPower;
    private final TrcEvent event;
    private final TrcTimer timer;
    private final TrcStateMachine<State> sm;

    /**
     * Constructor: Create an instance of the object.
     *
     * @param instanceName specifies the instance name.
     * @param driveBase specifies the drive base object.
     * @param delay specifies delay in seconds before timed drive starts. 0 means no delay.
     * @param driveTime specifies the amount of drive time in seconds.
     * @param xDrivePower specifies the motor power in the X direction (forward).
     * @param yDrivePower specifies the motor power in the Y direction (left), ignored by a non-holonomic drive base.
     * @param turnPower specifies the motor power for turning.
     */
    public CmdTimedDrive(
        String instanceName, TrcDriveBase driveBase, double delay, double driveTime,
        double xDrivePower, double yDrivePower, double turnPower)
    {
        super(instanceName);
        tracer.traceInfo(
            instanceName, "delay=%.3f, time=%.1f, xPower=%.1f, yPower=%.1f, turnPower=%.1f",
            delay, driveTime, xDrivePower, yDrivePower, turnPower);
        this.driveBase = driveBase;
        this.delay = delay;
        this.driveTime = driveTime;
        this.xDrivePower = xDrivePower;
        this.yDrivePower = yDrivePower;
        this.turnPower = turnPower;
        event = new TrcEvent(instanceName);
        timer = new TrcTimer(instanceName);
        sm = new TrcStateMachine<>(instanceName);
    }   //CmdTimedDrive

    //
    // Implements the TrcCommand abstract methods.
    //

    /**
     * This method is called by start to set up the command to run from the beginning.
     */
    @Override
    protected void startCommand()
    {
        sm.start(State.DO_DELAY);
    }   //startCommand

    /**
     * This method is called when the command is completed or canceled to stop it.
     *
     * @param completed specifies true if the command completed, false if it was canceled.
     */
    @Override
    protected void stopCommand(boolean completed)
    {
        timer.cancel();
        driveBase.stop();
        sm.stop();
    }   //stopCommand

    /**
     * This method is called periodically on the main robot thread to run the command sequence.
     *
     * @param elapsedTime specifies the elapsed time in seconds since the start of the robot mode.
     * @return true if the command sequence is completed, false otherwise.
     */
    @Override
    protected boolean runCmdTask(double elapsedTime)
    {
        State state = sm.checkReadyAndGetState();

        if (state == null)
        {
            dashboard.displayPrintf(1, "State: disabled or waiting...");
        }
        else
        {
            dashboard.displayPrintf(1, "State: " + state);
            tracer.tracePreStateInfo(sm.toString(), state);
            switch (state)
            {
                case DO_DELAY:
                    //
                    // Do delay if any.
                    //
                    if (delay == 0.0)
                    {
                        sm.setState(State.DRIVE_BY_TIME);
                        //
                        // Intentionally falling through to DRIVE_BY_TIME.
                        //
                    }
                    else
                    {
                        timer.set(delay, event);
                        sm.waitForEvents(State.DRIVE_BY_TIME, event);
                        break;
                    }

                case DRIVE_BY_TIME:
                    //
                    // Drive the robot with the given power for a set amount of time.
                    //
                    if (driveBase.supportsHolonomicDrive())
                    {
                        driveBase.holonomicDrive(xDrivePower, yDrivePower, turnPower, driveTime, event);
                    }
                    else
                    {
                        driveBase.arcadeDrive(xDrivePower, turnPower, driveTime, event);
                    }
                    sm.waitForEvents(State.DONE, event);
                    break;

                case DONE:
                default:
                    //
                    // We are done.
                    //
                    sm.stop();
                    break;
            }
        }

        return !sm.isEnabled();
    }   //runCmdTask

}   //class CmdTimedDrive
