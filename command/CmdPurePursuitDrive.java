/*
 * Copyright (c) 2019 Titan Robotics Club (http://www.titanrobotics.com)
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

import trclib.controller.TrcPidController;
import trclib.drivebase.TrcDriveBase;
import trclib.pathdrive.TrcPurePursuitDrive;
import trclib.robotcore.TrcCommand;
import trclib.robotcore.TrcEvent;

/**
 * This class implements a generic Pure Pursuit Drive command. The caller sets the drive path with setPath (waypoint
 * poses, a TrcPath or a path file), then calls start.
 */
public class CmdPurePursuitDrive extends TrcCommand
{
    private static final double DEF_FOLLOWING_DISTANCE = 6.0;
    private static final double DEF_POS_TOLERANCE = 2.0;
    private static final double DEF_TURN_TOLERANCE = 1.0;

    private final TrcPurePursuitDrive purePursuitDrive;
    private final TrcEvent event;
    private TrcPurePursuitDrive.PathParams pathParams = null;

    /**
     * Constructor: Create an instance of the object.
     *
     * @param instanceName specifies the instance name.
     * @param driveBase specifies the drive base object.
     * @param followingDistance specifies the following distance.
     * @param posTolerance specifies the position tolerance
     * @param turnTolerance specifies the turn tolerance.
     * @param xPosPidCoeff specifies the PID coefficients for X position PID controller.
     * @param yPosPidCoeff specifies the PID coefficients for Y position PID controller.
     * @param turnPidCoeff specifies the PID coefficients for turn PID controller.
     * @param velPidCoeff specifies the PID coefficients for velocity PID controller.
     */
    public CmdPurePursuitDrive(
        String instanceName, TrcDriveBase driveBase, double followingDistance, double posTolerance,
        double turnTolerance, TrcPidController.PidCoefficients xPosPidCoeff,
        TrcPidController.PidCoefficients yPosPidCoeff, TrcPidController.PidCoefficients turnPidCoeff,
        TrcPidController.PidCoefficients velPidCoeff)
    {
        super(instanceName);
        purePursuitDrive = new TrcPurePursuitDrive(
            instanceName, driveBase, followingDistance, posTolerance, turnTolerance,
            xPosPidCoeff, yPosPidCoeff, turnPidCoeff, velPidCoeff);
        event = new TrcEvent(instanceName);
    }   //CmdPurePursuitDrive

    /**
     * Constructor: Create an instance of the object.
     *
     * @param instanceName specifies the instance name.
     * @param driveBase specifies the drive base object.
     * @param xPosPidCoeff specifies the PID coefficients for X position PID controller.
     * @param yPosPidCoeff specifies the PID coefficients for Y position PID controller.
     * @param turnPidCoeff specifies the PID coefficients for turn PID controller.
     * @param velPidCoeff specifies the PID coefficients for velocity PID controller.
     */
    public CmdPurePursuitDrive(
        String instanceName, TrcDriveBase driveBase, TrcPidController.PidCoefficients xPosPidCoeff,
        TrcPidController.PidCoefficients yPosPidCoeff, TrcPidController.PidCoefficients turnPidCoeff,
        TrcPidController.PidCoefficients velPidCoeff)
    {
        this(instanceName, driveBase, DEF_FOLLOWING_DISTANCE, DEF_POS_TOLERANCE, DEF_TURN_TOLERANCE, xPosPidCoeff,
             yPosPidCoeff, turnPidCoeff, velPidCoeff);
    }   //CmdPurePursuitDrive

    /**
     * This method sets the path for start to drive.
     *
     * @param pathParams specifies the path and how to drive it. The command sets the completion event.
     */
    public void setPath(TrcPurePursuitDrive.PathParams pathParams)
    {
        this.pathParams = pathParams;
    }   //setPath

    //
    // Implements the TrcCommand abstract methods.
    //

    /**
     * This method is called by start to start the drive on the path set by setPath.
     *
     * @throws IllegalStateException if no path was set.
     */
    @Override
    protected void startCommand()
    {
        if (pathParams == null)
        {
            throw new IllegalStateException(instanceName + ": setPath must be called before start.");
        }

        purePursuitDrive.start(pathParams.setCompletionEvent(event));
    }   //startCommand

    /**
     * This method is called when the command is completed or canceled to stop it.
     *
     * @param completed specifies true if the command completed, false if it was canceled.
     */
    @Override
    protected void stopCommand(boolean completed)
    {
        purePursuitDrive.cancel();
    }   //stopCommand

    /**
     * This method is called periodically on the main robot thread to check if the drive is done.
     *
     * @param elapsedTime specifies the elapsed time in seconds since the start of the robot mode.
     * @return true if the drive is done (reached the end of the path, timed out or was canceled), false otherwise.
     */
    @Override
    protected boolean runCmdTask(double elapsedTime)
    {
        return event.isSignaled() || event.isCanceled();
    }   //runCmdTask

}   //CmdPurePursuitDrive
