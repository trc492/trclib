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
import trclib.pathdrive.TrcPath;
import trclib.pathdrive.TrcPose2D;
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
    // The path and drive parameters set by setPath (path and poses are both null until a path is set).
    private double timeout = 0.0;
    private boolean incrementalPath = false;
    private boolean useDefaultProfile = true;
    private Double maxVel = null;
    private Double maxAccel = null;
    private Double maxDecel = null;
    private Double drivePowerLimit = null;
    private Double turnPowerLimit = null;
    private TrcPath path = null;
    private TrcPose2D[] poses = null;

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
     * This method sets the path for start to drive, from the specified drive path.
     *
     * @param timeout specifies the maximum time allowed for this operation.
     * @param maxVel specifies the maximum velocity if applying trapezoid velocity profile, null if not.
     * @param maxAccel specifies the maximum acceleration if applying trapezoid velocity profile, null if not.
     * @param maxDecel specifies the maximum deceleration if applying trapezoid velocity profile, null if not.
     * @param drivePowerLimit specifies the drive power limit, null if not provided.
     * @param turnPowerLimit specifies the turn power limit, null if not provided.
     * @param path specifies the drive path with waypoints.
     */
    public void setPath(
        double timeout, Double maxVel, Double maxAccel, Double maxDecel, Double drivePowerLimit, Double turnPowerLimit,
        TrcPath path)
    {
        setPathParams(timeout, false, false, maxVel, maxAccel, maxDecel, drivePowerLimit, turnPowerLimit, path, null);
    }   //setPath

    /**
     * This method sets the path for start to drive, from the specified drive path.
     *
     * @param maxVel specifies the maximum velocity if applying trapezoid velocity profile, null if not.
     * @param maxAccel specifies the maximum acceleration if applying trapezoid velocity profile, null if not.
     * @param maxDecel specifies the maximum deceleration if applying trapezoid velocity profile, null if not.
     * @param path specifies the drive path with waypoints.
     */
    public void setPath(Double maxVel, Double maxAccel, Double maxDecel, TrcPath path)
    {
        setPathParams(0.0, false, false, maxVel, maxAccel, maxDecel, null, null, path, null);
    }   //setPath

    /**
     * This method sets the path for start to drive, from the specified drive path.
     *
     * @param timeout specifies the maximum time allowed for this operation.
     * @param path specifies the drive path with waypoints.
     */
    public void setPath(double timeout, TrcPath path)
    {
        setPathParams(timeout, false, true, null, null, null, null, null, path, null);
    }   //setPath

    /**
     * This method sets the path for start to drive, from the specified drive path.
     *
     * @param path specifies the drive path with waypoints.
     */
    public void setPath(TrcPath path)
    {
        setPathParams(0.0, false, true, null, null, null, null, null, path, null);
    }   //setPath

    /**
     * This method sets the path for start to drive, from the specified poses in the drive path.
     *
     * @param timeout specifies the maximum time allowed for this operation.
     * @param incrementalPath specifies true if appending point is relative to the previous point in the path,
     *        false if appending point is in the same reference frame as startingPose.
     * @param maxVel specifies the maximum velocity if applying trapezoid velocity profile, null if not.
     * @param maxAccel specifies the maximum acceleration if applying trapezoid velocity profile, null if not.
     * @param maxDecel specifies the maximum deceleration if applying trapezoid velocity profile, null if not.
     * @param drivePowerLimit specifies the drive power limit, null if not provided.
     * @param turnPowerLimit specifies the turn power limit, null if not provided.
     * @param poses specifies an array of waypoint poses in the drive path.
     */
    public void setPath(
        double timeout, boolean incrementalPath, Double maxVel, Double maxAccel, Double maxDecel,
        Double drivePowerLimit, Double turnPowerLimit, TrcPose2D... poses)
    {
        setPathParams(
            timeout, incrementalPath, false, maxVel, maxAccel, maxDecel, drivePowerLimit, turnPowerLimit, null, poses);
    }   //setPath

    /**
     * This method sets the path for start to drive, from the specified poses in the drive path.
     *
     * @param timeout specifies the maximum time allowed for this operation.
     * @param incrementalPath specifies true if appending point is relative to the previous point in the path,
     *        false if appending point is in the same reference frame as startingPose.
     * @param maxVel specifies the maximum velocity if applying trapezoid velocity profile, null if not.
     * @param maxAccel specifies the maximum acceleration if applying trapezoid velocity profile, null if not.
     * @param maxDecel specifies the maximum deceleration if applying trapezoid velocity profile, null if not.
     * @param poses specifies an array of waypoint poses in the drive path.
     */
    public void setPath(
        double timeout, boolean incrementalPath, Double maxVel, Double maxAccel, Double maxDecel, TrcPose2D... poses)
    {
        setPathParams(timeout, incrementalPath, false, maxVel, maxAccel, maxDecel, null, null, null, poses);
    }   //setPath

    /**
     * This method sets the path for start to drive, from the specified poses read either from the built-in resources
     * or from a file.
     *
     * @param timeout specifies the maximum time allowed for this operation.
     * @param incrementalPath specifies true if appending point is relative to the previous point in the path,
     *        false if appending point is in the same reference frame as startingPose.
     * @param maxVel specifies the maximum velocity if applying trapezoid velocity profile, null if not.
     * @param maxAccel specifies the maximum acceleration if applying trapezoid velocity profile, null if not.
     * @param maxDecel specifies the maximum deceleration if applying trapezoid velocity profile, null if not.
     * @param drivePowerLimit specifies the drive power limit, null if not provided.
     * @param turnPowerLimit specifies the turn power limit, null if not provided.
     * @param path specifies the file system path or resource name.
     * @param loadFromResources specifies true if the data is from attached resources, false if from file system.
     */
    public void setPath(
        double timeout, boolean incrementalPath, Double maxVel, Double maxAccel, Double maxDecel,
        Double drivePowerLimit, Double turnPowerLimit, String path, boolean loadFromResources)
    {
        // Read the file now (typically at init), so start doesn't have to.
        setPathParams(
            timeout, incrementalPath, false, maxVel, maxAccel, maxDecel, drivePowerLimit, turnPowerLimit, null,
            TrcPose2D.loadPosesFromCsv(path, loadFromResources));
    }   //setPath

    /**
     * This method sets the path for start to drive, from the specified poses in the drive path.
     *
     * @param incrementalPath specifies true if appending point is relative to the previous point in the path,
     *        false if appending point is in the same reference frame as startingPose.
     * @param maxVel specifies the maximum velocity if applying trapezoid velocity profile, null if not.
     * @param maxAccel specifies the maximum acceleration if applying trapezoid velocity profile, null if not.
     * @param maxDecel specifies the maximum deceleration if applying trapezoid velocity profile, null if not.
     * @param poses specifies an array of waypoint poses in the drive path.
     */
    public void setPath(
        boolean incrementalPath, Double maxVel, Double maxAccel, Double maxDecel, TrcPose2D... poses)
    {
        setPathParams(0.0, incrementalPath, false, maxVel, maxAccel, maxDecel, null, null, null, poses);
    }   //setPath

    /**
     * This method sets the path for start to drive, from the specified poses in the drive path.
     *
     * @param timeout specifies the maximum time allowed for this operation.
     * @param incrementalPath specifies true if appending point is relative to the previous point in the path,
     *        false if appending point is in the same reference frame as startingPose.
     * @param poses specifies an array of waypoint poses in the drive path.
     */
    public void setPath(double timeout, boolean incrementalPath, TrcPose2D... poses)
    {
        setPathParams(timeout, incrementalPath, true, null, null, null, null, null, null, poses);
    }   //setPath

    /**
     * This method sets the path for start to drive, from the specified poses in the drive path.
     *
     * @param incrementalPath specifies true if appending point is relative to the previous point in the path,
     *        false if appending point is in the same reference frame as startingPose.
     * @param poses specifies an array of waypoint poses in the drive path.
     */
    public void setPath(boolean incrementalPath, TrcPose2D... poses)
    {
        setPathParams(0.0, incrementalPath, true, null, null, null, null, null, null, poses);
    }   //setPath

    /**
     * This method stores the path and drive parameters that startCommand starts the drive with.
     *
     * @param timeout specifies the maximum time allowed for the drive, 0 for no timeout.
     * @param incrementalPath specifies true if each pose is relative to the previous pose in the path, false if the
     *        poses are in the same reference frame as the start pose (poses only).
     * @param useDefaultProfile specifies true to use the drive's default trapezoid velocity profile, false to use
     *        maxVel, maxAccel and maxDecel.
     * @param maxVel specifies the maximum velocity of the trapezoid velocity profile, null if not applying one.
     * @param maxAccel specifies the maximum acceleration of the trapezoid velocity profile, null if not applying one.
     * @param maxDecel specifies the maximum deceleration of the trapezoid velocity profile, null if not applying one.
     * @param drivePowerLimit specifies the drive power limit, null to keep the current one.
     * @param turnPowerLimit specifies the turn power limit, null to keep the current one.
     * @param path specifies the drive path, null if the path is given by poses.
     * @param poses specifies the waypoint poses of the drive path, null if the path is given by path.
     */
    private void setPathParams(
        double timeout, boolean incrementalPath, boolean useDefaultProfile, Double maxVel, Double maxAccel,
        Double maxDecel, Double drivePowerLimit, Double turnPowerLimit, TrcPath path, TrcPose2D[] poses)
    {
        this.timeout = timeout;
        this.incrementalPath = incrementalPath;
        this.useDefaultProfile = useDefaultProfile;
        this.maxVel = maxVel;
        this.maxAccel = maxAccel;
        this.maxDecel = maxDecel;
        this.drivePowerLimit = drivePowerLimit;
        this.turnPowerLimit = turnPowerLimit;
        this.path = path;
        this.poses = poses;
    }   //setPathParams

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
        if (path == null && poses == null)
        {
            throw new IllegalStateException(instanceName + ": setPath must be called before start.");
        }

        if (drivePowerLimit != null)
        {
            purePursuitDrive.setMoveOutputLimit(drivePowerLimit);
        }

        if (turnPowerLimit != null)
        {
            purePursuitDrive.setRotOutputLimit(turnPowerLimit);
        }

        if (path != null)
        {
            if (useDefaultProfile)
            {
                purePursuitDrive.start(event, timeout, path);
            }
            else
            {
                purePursuitDrive.start(event, timeout, maxVel, maxAccel, maxDecel, null, path);
            }
        }
        else if (useDefaultProfile)
        {
            purePursuitDrive.start(event, timeout, incrementalPath, null, poses);
        }
        else
        {
            purePursuitDrive.start(event, timeout, incrementalPath, maxVel, maxAccel, maxDecel, null, poses);
        }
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
