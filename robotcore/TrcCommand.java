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

package trclib.robotcore;

import java.util.List;
import java.util.concurrent.CopyOnWriteArrayList;

import trclib.timer.TrcTimer;

/**
 * This class is the base class of a robot command. A robot command consists of a sequence of actions, typically
 * executed using a state machine. It can implement an entire autonomous strategy or a part of one that is reused
 * by several strategies, which reduces code duplication.
 * <p>
 * Commands run themselves. A command is added to the command list when it is constructed, paused, so it can be
 * created at init time and leave as little work as possible for the start of the match. One task on the main robot
 * thread (POST_PERIODIC), also created at construction, calls runCmdTask of every running command each loop, in the
 * order they were constructed. start unpauses the command: it calls the subclass startCommand to set it up and runs
 * it. When runCmdTask returns true (completed) or cancel is called, the command is paused again and the subclass
 * stopCommand cleans up. The caller never calls runCmdTask. When a competition mode ends, all commands are canceled.
 * </p>
 * <p>
 * Construct each command once (at init) and reuse it: call start again to run it again, with a setter for any
 * parameters that change between runs (e.g. CmdPidDrive.setPath, CmdDriveCharacterization.setParams). A command
 * stays in the command list until the robot program ends (clearCommandList), so constructing a new one for every use
 * keeps all the old ones.
 * </p>
 */
public abstract class TrcCommand
{
    /**
     * This method is called by start to set up the command to run from the beginning (e.g. reset its state machine
     * and timers).
     * <p>
     * Keep it quick: start is typically called when the match starts, and any time spent here delays the robot.
     * Typically it only starts the state machine (sm.start). Do time consuming work (creating objects, reading files,
     * building paths, reading slow sensors) in the constructor or in a setter called at init time instead.
     * </p>
     */
    protected abstract void startCommand();

    /**
     * This method is called periodically on the main robot thread while the command is running, typically to run a
     * state machine.
     *
     * @param elapsedTime specifies the elapsed time in seconds since the start of the robot mode.
     * @return true if the command is completed, false otherwise.
     */
    protected abstract boolean runCmdTask(double elapsedTime);

    /**
     * This method is called when the command is completed or canceled, to stop what it is doing and clean up (e.g.
     * stop the drive base, cancel timers, stop the state machine, restore changed settings).
     *
     * @param completed specifies true if the command completed, false if it was canceled.
     */
    protected abstract void stopCommand(boolean completed);

    private static final String moduleName = TrcCommand.class.getSimpleName();
    // All constructed commands, running or paused. Added to from any thread, iterated on the main robot thread.
    private static final List<TrcCommand> commandList = new CopyOnWriteArrayList<>();
    private static TrcTaskMgr.TaskObject cmdTaskObj = null;
    protected final String instanceName;
    protected final TrcDbgTrace tracer;
    private volatile boolean running = false;

    /**
     * Constructor: Creates an instance of the object and adds it to the command list, paused.
     *
     * @param instanceName specifies the instance name, used in trace messages and exceptions.
     */
    protected TrcCommand(String instanceName)
    {
        this.instanceName = instanceName;
        this.tracer = new TrcDbgTrace();

        synchronized (commandList)
        {
            if (cmdTaskObj == null)
            {
                // One task runs all commands; another cancels them when the competition mode ends.
                cmdTaskObj = TrcTaskMgr.createTask(moduleName + ".cmdTask", TrcCommand::cmdTask);
                cmdTaskObj.registerTask(TrcTaskMgr.TaskType.POST_PERIODIC_TASK);
                TrcTaskMgr.createTask(moduleName + ".stopTask", TrcCommand::stopTask)
                    .registerTask(TrcTaskMgr.TaskType.STOP_TASK);
            }
            commandList.add(this);
        }
    }   //TrcCommand

    /**
     * This method starts the command from the beginning: the subclass startCommand sets it up, then it runs. If it is
     * already running, it starts over.
     */
    public final void start()
    {
        startCommand();
        running = true;
        tracer.traceDebug(instanceName, "Started.");
    }   //start

    /**
     * This method cancels the command if it is running: it pauses it and the subclass stopCommand cleans up.
     */
    public final void cancel()
    {
        if (running)
        {
            running = false;
            tracer.traceDebug(instanceName, "Canceled.");
            stopCommand(false);
        }
    }   //cancel

    /**
     * This method checks if the command is running.
     *
     * @return true if the command is running, false if it is paused.
     */
    public final boolean isActive()
    {
        return running;
    }   //isActive

    /**
     * This method cancels all running commands.
     */
    public static void cancelAll()
    {
        for (TrcCommand command: commandList)
        {
            command.cancel();
        }
    }   //cancelAll

    /**
     * This method cancels any command still running, clears the command list and forgets the tasks. It is called by
     * the platform when the robot program ends (e.g. at the end of an FTC OpMode, which leaves the static state behind
     * for the next OpMode while the task manager drops all its tasks). Normally the commands were already canceled
     * when the competition mode ended; after an exception they may not have been. A command whose cleanup throws is
     * logged and skipped, so the platform's remaining cleanup still runs and the original exception is not hidden.
     */
    public static void clearCommandList()
    {
        synchronized (commandList)
        {
            for (TrcCommand command: commandList)
            {
                try
                {
                    command.cancel();
                }
                catch (Exception e)
                {
                    command.tracer.traceErr(command.instanceName, "Cleanup failed: %s", e);
                }
            }
            commandList.clear();
            cmdTaskObj = null;
        }
    }   //clearCommandList

    /**
     * This method is called when the command is completed: it pauses the command and the subclass stopCommand cleans
     * up.
     */
    private void complete()
    {
        if (running)
        {
            running = false;
            tracer.traceDebug(instanceName, "Completed.");
            stopCommand(true);
        }
    }   //complete

    /**
     * This method runs all running commands periodically on the main robot thread.
     *
     * @param taskType specifies the type of task being run.
     * @param runMode specifies the competition mode that is running.
     * @param slowPeriodicLoop specifies true if it is running the slow periodic loop on the main robot thread,
     *        false otherwise.
     */
    private static void cmdTask(TrcTaskMgr.TaskType taskType, TrcRobot.RunMode runMode, boolean slowPeriodicLoop)
    {
        double elapsedTime = TrcTimer.getModeElapsedTime();

        for (TrcCommand command: commandList)
        {
            // Checked per command: a command may start or cancel another one during this loop.
            if (command.running && command.runCmdTask(elapsedTime))
            {
                command.complete();
            }
        }
    }   //cmdTask

    /**
     * This method cancels all running commands when the competition mode is about to end.
     *
     * @param taskType specifies the type of task being run.
     * @param runMode specifies the competition mode that is running.
     * @param slowPeriodicLoop specifies true if it is running the slow periodic loop on the main robot thread,
     *        false otherwise.
     */
    private static void stopTask(TrcTaskMgr.TaskType taskType, TrcRobot.RunMode runMode, boolean slowPeriodicLoop)
    {
        cancelAll();
    }   //stopTask

}   //class TrcCommand
