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

package trclib.command;

import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;

import trclib.robotcore.TrcCommand;

/**
 * This class runs a WPILib Commands v3 command as a TrcCommand, e.g. an autonomous that is written as a coroutine. So
 * it is started and canceled, also at the end of the robot mode, in the same way as a command with a state machine.
 * <p>
 * Like every TrcCommand, construct it once and call start to run it again. The clean up of the v3 command belongs in
 * its whenExited: a finally block in the coroutine doesn't run when the command is canceled.
 * </p>
 */
public class CmdCoroutine extends TrcCommand
{
    private final Command command;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param command specifies the Commands v3 command to run. Its name is used as the instance name.
     */
    public CmdCoroutine(Command command)
    {
        super(command.name());
        this.command = command;
    }   //CmdCoroutine

    //
    // Implements the TrcCommand abstract methods.
    //

    /**
     * This method is called by start to set up the command to run from the beginning.
     */
    @Override
    protected void startCommand()
    {
        // If it is still running, the scheduler would ignore the new start.
        Scheduler.getDefault().cancel(command);
        if (Scheduler.getDefault().schedule(command) instanceof Scheduler.ScheduleResult.Failure failure)
        {
            tracer.traceWarn(instanceName, "Failed to start: " + failure);
        }
    }   //startCommand

    /**
     * This method is called periodically on the main robot thread to check if the command is completed. The scheduler
     * runs it.
     *
     * @param elapsedTime specifies the elapsed time in seconds since the start of the robot mode.
     * @return true if the command is completed, false otherwise.
     */
    @Override
    protected boolean runCmdTask(double elapsedTime)
    {
        return !Scheduler.getDefault().isScheduledOrRunning(command);
    }   //runCmdTask

    /**
     * This method is called when the command is completed or canceled to stop it.
     *
     * @param completed specifies true if the command completed, false if it was canceled.
     */
    @Override
    protected void stopCommand(boolean completed)
    {
        Scheduler.getDefault().cancel(command);
    }   //stopCommand

}   //class CmdCoroutine
