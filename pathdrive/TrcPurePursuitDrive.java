/*
 * Copyright (c) 2021 Titan Robotics Club (http://www.titanrobotics.com)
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

import org.apache.commons.math3.linear.RealVector;

import trclib.controller.TrcPidController;
import trclib.dataprocessor.TrcUtil;
import trclib.dataprocessor.TrcWarpSpace;
import trclib.drivebase.TrcDriveBase;
import trclib.robotcore.TrcDbgTrace;
import trclib.robotcore.TrcEvent;
import trclib.robotcore.TrcRobot;
import trclib.robotcore.TrcTaskMgr;
import trclib.sensor.TrcRobotBattery;
import trclib.timer.TrcTimer;

/**
 * This class implements a platform independent Pure Pursuit drive for holonomic or non-holonomic robots.
 * Essentially, a pure pursuit drive navigates the robot to chase a point along the path. The point to chase is
 * chosen by intersecting a lookahead circle centered on the robot with a specific radius with the path, and chasing
 * the "furthest" intersection. The smaller the radius is, the more "tightly" the robot will follow a path, but it
 * will be more prone to oscillation and sharp turns. A larger radius will tend to smooth out turns and corners. Note
 * that the error tolerance must be less than the lookahead radius, so choose them accordingly.
 * <p>
 * A path consists of an array of waypoints, specifying position, velocity, and heading. All other properties
 * of the TrcWaypoint object may be ignored.The path may be low resolution, as this automatically interpolates between
 * waypoints. If you want the robot to maintain heading to a fixed target, call enableFixedHeading with the target
 * heading offset and it will ignore all the heading values. Otherwise, call disableFixedHeading, ensure that the
 * heading tolerance and pid coefficients are set, and it will follow the heading values specified by the path. Note
 * that FixedHeading is only supported for holonomic robots.
 * <p>
 * A somewhat similar idea is here:
 * <a href="https://www.chiefdelphi.com/t/paper-implementation-of-the-adaptive-pure-pursuit-controller/166552">...</a>
 * or <a href="https://www.ri.cmu.edu/pub_files/pub3/coulter_r_craig_1992_1/coulter_r_craig_1992_1.pdf">...</a>
 * <p>
 * Note that this paper is for non-holonomic robots. This means that all the turning radius stuff isn't very relevant.
 * Technically, we could impose limits on the turning radius as a function of robot velocity and max rot vel, but that's
 * unnecessarily complicated, in my view. Additionally, it does point injection instead of interpolation, and path
 * smoothing, which we don't do, since a nonzero lookahead radius will naturally smooth it anyway.
 */
public class TrcPurePursuitDrive
{
    private static final boolean applySquidOnVel = false;

    public static class WaypointContext
    {
        public int index;
        public TrcWaypoint waypoint;
    }   //class WaypointContext

    public interface TargetHeadingOffset
    {
        /**
         * This method is called when fixed heading mode is enabled to get the fixed heading offset from the current
         * robot heading.
         *
         * @return target heading offset from current robot heading.
         */
        Double getOffset();

    }   //interface TargetHeadingOffset

    public enum InterpolationType
    {
        LINEAR(1), QUADRATIC(2), CUBIC(3), QUARTIC(4), QUADRATIC_INV(2), CUBIC_INV(3), QUARTIC_INV(4);

        final int value;

        InterpolationType(int value)
        {
            this.value = value;
        }   //InterpolationType

    }   //enum InterpolationType

    public TrcDbgTrace tracer;
    private String instanceName;
    private TrcDriveBase driveBase;
    private volatile double lookaheadRadius;    // Volatile so it can be changed at runtime
    private volatile double posTolerance;       // Volatile so it can be changed at runtime
    private volatile double turnTolerance;      // Volatile so it can be changed at runtime
    private TrcPidController xPosPidCtrl, yPosPidCtrl, turnPidCtrl, velPidCtrl;
    private TrcWarpSpace warpSpace;
    private TrcTaskMgr.TaskObject driveTaskObj;
    // Tracer config.
    private boolean tracePidInfo = false;
    private boolean verbosePidInfo = false;
    private TrcRobotBattery battery = null;

    private double moveOutputLimit = Double.POSITIVE_INFINITY;
    private double rotOutputLimit = Double.POSITIVE_INFINITY;
    private TrcEvent.Callback waypointCallback = null;
    private TrcEvent waypointEvent = null;
    private WaypointContext waypointContext = null;
    private InterpolationType interpolationType = InterpolationType.LINEAR;
    private volatile boolean incrementalTurn;
    private TargetHeadingOffset targetHeadingOffset = null;
    private volatile boolean stalled = false;
    private Double maxVelocity = null;
    private Double maxAcceleration = null;
    private Double maxDeceleration = null;

    private String owner = null;
    private TrcPath path;
    private TrcEvent onFinishedEvent;
    private double timedOutTime;
    private int pathIndex;
    private TrcPose2d referencePose;
    // Pose of the point the robot is following on the path, relative to referencePose; null if not following a path.
    private TrcPose2d followingPointPose = null;
    private TrcPose2d relTargetPose;
    private boolean fastModeEnabled = true;
    private Double targetVelocity = null;
    private boolean nearStartPath = false;
    private boolean nearEndPath = false;

    /**
     * Constructor: Create an instance of the object.
     *
     * @param instanceName specifies the instance name.
     * @param driveBase specifies the reference to the drive base.
     * @param lookaheadRadius specifies the distance between the robot and next following point.
     * @param posTolerance specifies the position tolerance.
     * @param turnTolerance specifies the turn tolerance.
     * @param xPidCtrl specifies the position PID controller for X (forward).
     * @param yPidCtrl specifies the position PID controller for Y (left), null for a non-holonomic drive base.
     * @param turnPidCtrl specifies the turn PID controller.
     * @param velPidCtrl specifies the velocity PID controller.
     */
    public void commonInit(
        String instanceName, TrcDriveBase driveBase, double lookaheadRadius, double posTolerance, double turnTolerance,
        TrcPidController xPidCtrl, TrcPidController yPidCtrl, TrcPidController turnPidCtrl,
        TrcPidController velPidCtrl)
    {
        this.tracer = new TrcDbgTrace();
        this.instanceName = instanceName;
        this.driveBase = driveBase;
        this.xPosPidCtrl = xPidCtrl;
        this.yPosPidCtrl = yPidCtrl;
        this.turnPidCtrl = turnPidCtrl;
        this.velPidCtrl = velPidCtrl;
        incrementalTurn = yPidCtrl != null;
        turnPidCtrl.setAbsoluteSetPoint(true);
        turnPidCtrl.setNoOscillation(false);
        // We are not checking velocity being onTarget, so we don't need velocity tolerance.
        velPidCtrl.setAbsoluteSetPoint(true);

        setPositionToleranceAndLookaheadRadius(posTolerance, lookaheadRadius);
        this.turnTolerance = turnTolerance;

        warpSpace = new TrcWarpSpace(instanceName + ".warpSpace", 0.0, 360.0);
        driveTaskObj = TrcTaskMgr.createTask(instanceName + ".driveTask", this::driveTask);
    }   //commonInit

    /**
     * Constructor: Create an instance of the object.
     *
     * @param instanceName specifies the instance name.
     * @param driveBase specifies the reference to the drive base.
     * @param lookaheadRadius specifies the distance between the robot and next following point.
     * @param posTolerance specifies the position tolerance.
     * @param turnTolerance specifies the turn tolerance.
     * @param xPidCtrl specifies the position PID controller for X (forward).
     * @param yPidCtrl specifies the position PID controller for Y (left), null for a non-holonomic drive base.
     * @param turnPidCtrl specifies the turn PID controller.
     * @param velPidCtrl specifies the velocity PID controller.
     */
    public TrcPurePursuitDrive(
        String instanceName, TrcDriveBase driveBase, double lookaheadRadius, double posTolerance, double turnTolerance,
        TrcPidController xPidCtrl, TrcPidController yPidCtrl, TrcPidController turnPidCtrl, TrcPidController velPidCtrl)
    {
        if (yPidCtrl != null && !driveBase.supportsHolonomicDrive())
        {
            throw new IllegalArgumentException(
                "yPosPidCtrl is provided but drive base does not support holonomic drive!");
        }

        commonInit(
            instanceName, driveBase, lookaheadRadius, posTolerance, turnTolerance, xPidCtrl, yPidCtrl, turnPidCtrl,
            velPidCtrl);
    }   //TrcPurePursuitDrive

    /**
     * Constructor: Create an instance of the object.
     *
     * @param instanceName specifies the instance name.
     * @param driveBase specifies the reference to the drive base.
     * @param lookaheadRadius specifies the distance between the robot and next following point.
     * @param posTolerance specifies the position tolerance.
     * @param turnTolerance specifies the turn tolerance.
     * @param xPosPidCoeff specifies the position PID coefficients for X (forward).
     * @param yPosPidCoeff specifies the position PID coefficients for Y (left), null for a non-holonomic drive base.
     * @param turnPidCoeff specifies the turn PID coefficients.
     * @param velPidCoeff specifies the velocity PID coefficients.
     */
    public TrcPurePursuitDrive(
        String instanceName, TrcDriveBase driveBase, double lookaheadRadius, double posTolerance, double turnTolerance,
        TrcPidController.PidCoefficients xPosPidCoeff, TrcPidController.PidCoefficients yPosPidCoeff,
        TrcPidController.PidCoefficients turnPidCoeff, TrcPidController.PidCoefficients velPidCoeff)
//        TrcPidController.FFCoefficients velFfCoeff)
    {
        if (yPosPidCoeff != null && !driveBase.supportsHolonomicDrive())
        {
            throw new IllegalArgumentException(
                "yPosPidCoeff is provided but drive base does not support holonomic drive!");
        }

        TrcPidController xPidCtrl, yPidCtrl, turnPidCtrl, velPidCtrl;
        // If INVERTED_TARGET is true, use Abhay's way to set target to zero and just keep changing getInput.
        xPidCtrl = new TrcPidController(instanceName + ".xPosPid", xPosPidCoeff, driveBase::getXPosition);
        yPidCtrl = yPosPidCoeff == null ? null :
            new TrcPidController(instanceName + ".yPosPid", yPosPidCoeff, driveBase::getYPosition);
        turnPidCtrl = new TrcPidController(instanceName + ".turnPid", turnPidCoeff, driveBase::getHeading);
        // We are not checking velocity being onTarget, so we don't need velocity tolerance.
        velPidCtrl = new TrcPidController(instanceName + ".velPid", velPidCoeff, this::getPathRobotVelocity);

        commonInit(
            instanceName, driveBase, lookaheadRadius, posTolerance, turnTolerance, xPidCtrl, yPidCtrl, turnPidCtrl,
            velPidCtrl);
    }   //TrcPurePursuitDrive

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
     * This method returns the X position PID controller created for Pure Pursuit Drive.
     *
     * @return X position PID controller.
     */
    public TrcPidController getXPosPidCtrl()
    {
        return xPosPidCtrl;
    }   //getXPosPidCtrl

    /**
     * This method returns the Y position PID controller created for the Pure Pursuit Drive.
     *
     * @return Y position PID controller.
     */
    public TrcPidController getYPosPidCtrl()
    {
        return yPosPidCtrl;
    }   //getYPosPidCtrl

    /**
     * This method returns the turn PID controller created for the Pure Pursuit Drive.
     *
     * @return turn PID controller.
     */
    public TrcPidController getTurnPidCtrl()
    {
        return turnPidCtrl;
    }   //getTurnPidCtrl

    public synchronized void setMotionProfileParameters(
        Double maxVelocity, Double maxAcceleration, Double maxDeceleration)
    {
        this.maxVelocity = maxVelocity;
        this.maxAcceleration = maxAcceleration;
        this.maxDeceleration = maxDeceleration;
    }   //setMotionProfileParameters

    /**
     * This method enables/disables SQUID mode of the PID controllers.
     *
     * @param enable specifies true to enable and false to disable.
     */
    public synchronized void setSquidModeEnabled(boolean enable)
    {
        xPosPidCtrl.setSquidModeEnabled(enable);
        if (yPosPidCtrl != null)
        {
            yPosPidCtrl.setSquidModeEnabled(enable);
        }
        turnPidCtrl.setSquidModeEnabled(enable);
        if (applySquidOnVel)
        {
            velPidCtrl.setSquidModeEnabled(enable);
        }
    }   //setSquidModeEnabled

    /**
     * This method sets the message tracer for logging trace messages.
     *
     * @param msgLevel specifies the message level.
     * @param tracePidInfo specifies true to enable tracing of PID info, false otherwise.
     * @param verbosePidInfo specifies true to trace verbose PID info, false otherwise.
     * @param battery specifies the battery object to get battery info for the message.
     */
    public synchronized void setTraceLevel(
        TrcDbgTrace.MsgLevel msgLevel, boolean tracePidInfo, boolean verbosePidInfo, TrcRobotBattery battery)
    {
        tracer.setTraceLevel(msgLevel);
        this.tracePidInfo = tracePidInfo;
        this.verbosePidInfo = verbosePidInfo;
        this.battery = battery;
    }   //setTraceLevel

    /**
     * This method sets the message tracer for logging trace messages.
     *
     * @param msgLevel specifies the message level.
     * @param tracePidInfo specifies true to enable tracing of PID info, false otherwise.
     * @param verbosePidInfo specifies true to trace verbose PID info, false otherwise.
     */
    public void setTraceLevel(TrcDbgTrace.MsgLevel msgLevel, boolean tracePidInfo, boolean verbosePidInfo)
    {
        setTraceLevel(msgLevel, tracePidInfo, verbosePidInfo, null);
    }   //setTraceLevel

    /**
     * This method enables/disables stall detection.
     *
     * @param stallDetectionDelay specifies stall detection start delay in seconds, zero to disable stall detection.
     * @param stallDetectionTimeout specifies stall timeout in seconds which is the minimum elapsed time for the
     *        motor to be motionless to be considered stalled.
     * @param stallErrorRateThreshold specifies the error rate threshold below which it will consider stalling.
     */
    public void setStallDetectionEnabled(
        double stallDetectionDelay, double stallDetectionTimeout, double stallErrorRateThreshold)
    {
        xPosPidCtrl.setStallDetectionEnabled(stallDetectionDelay, stallDetectionTimeout, stallErrorRateThreshold);
        if (yPosPidCtrl != null)
        {
            yPosPidCtrl.setStallDetectionEnabled(stallDetectionDelay, stallDetectionTimeout, stallErrorRateThreshold);
        }
        turnPidCtrl.setStallDetectionEnabled(stallDetectionDelay, stallDetectionTimeout, stallErrorRateThreshold);
    }   //setStallDetectionEnabled

    /**
     * This method enables/disables stall detection.
     *
     * @param enabled specifies true to enable stall detection, false to disable.
     */
    public void setStallDetectionEnabled(boolean enabled)
    {
        xPosPidCtrl.setStallDetectionEnabled(enabled);
        if (yPosPidCtrl != null)
        {
            yPosPidCtrl.setStallDetectionEnabled(enabled);
        }
        turnPidCtrl.setStallDetectionEnabled(enabled);
    }   //setStallDetectionEnabled

    /**
     * This method enables/disables fast mode.
     *
     * @param enabled specifies true to enable fast mode, false to disable.
     */
    public synchronized void setFastModeEnabled(boolean enabled)
    {
        this.fastModeEnabled = enabled;
    }   //setFastModeEnabled

    /**
     * This method enables/disables incremental turn when running a path segment. Incremental turn is only
     * applicable for holonomic drive base.
     *
     * @param enabled specifies true to enable incremental turn, false to disable.
     */
    public void setIncrementalTurnEnabled(boolean enabled)
    {
        if (yPosPidCtrl != null)
        {
            this.incrementalTurn = enabled;
        }
    }   //setIncrementalTurn

    /**
     * This method enables fixed heading mode. This is especially useful for the robot to track a vision target while
     * following the path. To do this, the Turn PID controller must be vision-based and the heading offset to the
     * vision target is typically zero.
     *
     * @param headingOffset specifies the heading offset supplier.
     */
    public synchronized void enableFixedHeading(TargetHeadingOffset headingOffset)
    {
        if (yPosPidCtrl == null)
        {
            throw new UnsupportedOperationException("FixedHeading is only support on holonomic drive base.");
        }
        this.targetHeadingOffset = headingOffset;
    }   //enableFixedHeading

    /**
     * This method disables fixed heading mode.
     */
    public synchronized void disableFixedHeading()
    {
        this.targetHeadingOffset = null;
    }   //disableFixedHeading

    /**
     * Set both the position tolerance and lookahead radius.
     *
     * @param posTolerance specifies the distance at which the controller will stop itself.
     * @param lookaheadRadius specifies the distance between the robot and next following point.
     */
    public synchronized void setPositionToleranceAndLookaheadRadius(Double posTolerance, Double lookaheadRadius)
    {
        if (posTolerance != null && lookaheadRadius != null && posTolerance >= lookaheadRadius)
        {
            throw new IllegalArgumentException("Position tolerance must be less than lookaheadRadius!");
        }

        if (posTolerance != null)
        {
            this.posTolerance = posTolerance;
        }

        if (lookaheadRadius != null)
        {
            this.lookaheadRadius = lookaheadRadius;
        }
    }   //setPositionToleranceAndLookaheadRadius

    /**
     * Set the position tolerance to end the path. Units need to be consistent.
     *
     * @param posTolerance specifies the distance at which the controller will stop itself.
     */
    public void setPositionTolerance(double posTolerance)
    {
        setPositionToleranceAndLookaheadRadius(posTolerance, null);
    }   //setPositionTolerance

    /**
     * Set the following distance for the pure pursuit controller.
     *
     * @param lookaheadRadius specifies the distance between the robot and next following point.
     */
    public void setlookaheadRadius(double lookaheadRadius)
    {
        setPositionToleranceAndLookaheadRadius(null, lookaheadRadius);
    }   //setlookaheadRadius

    /**
     * Set the turn tolerance for the closed loop control on turning.
     *
     * @param turnTolerance specifies the turn tolerance, in degrees. Should be positive.
     */
    public synchronized void setTurnTolerance(double turnTolerance)
    {
        this.turnTolerance = turnTolerance;
    }   //setTurnTolerance

    /**
     * Sets the pid coefficients for the X position controller. This will work in the middle of an operation as well.
     *
     * @param xPidCoefficients specifies the new PID coefficients for the X position controller.
     */
    public synchronized void setXPositionPidCoefficients(TrcPidController.PidCoefficients xPidCoefficients)
    {
        xPosPidCtrl.setPidCoefficients(xPidCoefficients);
    }   //setXPositionPidCoefficients

    /**
     * Sets the pid coefficients for the Y position controller. This will work in the middle of an operation as well.
     *
     * @param yPidCoefficients specifies the new PID coefficients for the Y position controller.
     */
    public synchronized void setYPositionPidCoefficients(TrcPidController.PidCoefficients yPidCoefficients)
    {
        if (yPosPidCtrl != null)
        {
            yPosPidCtrl.setPidCoefficients(yPidCoefficients);
        }
    }   //setYPositionPidCoefficients

    /**
     * Sets the pid coefficients for both X and Y position controllers. This will work in the middle of an operation as
     * well.
     *
     * @param pidCoefficients specifies the new PID coefficients for both X and Y position controllers.
     */
    public synchronized void setPositionPidCoefficients(TrcPidController.PidCoefficients pidCoefficients)
    {
        setXPositionPidCoefficients(pidCoefficients);
        setYPositionPidCoefficients(pidCoefficients);
    }   //setPositionPidCoefficients

    /**
     * Sets the pid coefficients for the turn controller. This will work in the middle of an operation as well.
     *
     * @param pidCoefficients specifies the new PID coefficients for the heading controller.
     */
    public synchronized void setTurnPidCoefficients(TrcPidController.PidCoefficients pidCoefficients)
    {
        turnPidCtrl.setPidCoefficients(pidCoefficients);
    }   //setTurnPidCoefficients

    /**
     * Sets the pid coefficients for the position controller. This will work in the middle of an operation as well.
     * Note that velocity controllers should have an F term as well.
     *
     * @param pidCoefficients specifies the new PIDF coefficients for the velocity controller.
     */
    public synchronized void setVelocityPidCoefficients(TrcPidController.PidCoefficients pidCoefficients)
    {
        velPidCtrl.setPidCoefficients(pidCoefficients);
    }   //setVelocityPidCoefficients

    /**
     * Sets the movement output power limit.
     *
     * @param limit specifies the output power limit for movement (X and Y).
     */
    public synchronized void setMoveOutputLimit(double limit)
    {
        moveOutputLimit = Math.abs(limit);
    }   //setMoveOutputLimit

    /**
     * Sets the rotation output power limit.
     *
     * @param limit specifies the output power limit for rotation.
     */
    public synchronized void setRotOutputLimit(double limit)
    {
        rotOutputLimit = Math.abs(limit);
    }   //setRotOutputLimit

    /**
     * Configure the method of interpolating between waypoints. Methods ending with INV will favor the ending point.
     *
     * @param interpolationType The type of interpolation to use.
     */
    public synchronized void setInterpolationType(InterpolationType interpolationType)
    {
        this.interpolationType = interpolationType == null ? InterpolationType.LINEAR : interpolationType;
    }   //setInterpolationType

    /**
     * This method returns the field position of the target waypoint of the path (i.e. the last waypoint in the path).
     *
     * @return field position of the last waypoint in the path.
     */
    public TrcPose2d getTargetFieldPosition()
    {
        TrcPose2d targetFieldPose = null;

        if (referencePose != null && path != null && path.getSize() > 0)
        {
            targetFieldPose = referencePose.addRelativePose(path.getLastWaypoint().pose);
        }

        return targetFieldPose;
    }   //getTargetFieldPosition

    /**
     * This method returns the field position of the point the robot is following on the path right now (the point
     * on the path a lookahead distance ahead of the robot, which the drive steers toward), e.g. for showing it next to
     * the robot pose in a data log viewer.
     *
     * @return field position of the following point, null if not following a path.
     */
    public synchronized TrcPose2d getFollowingPointFieldPosition()
    {
        return followingPointPose != null && referencePose != null?
            referencePose.addRelativePose(followingPointPose): null;
    }   //getFollowingPointFieldPosition

    /**
     * This method returns the position target.
     *
     * @return position target, zero if path is not started or already finished.
     */
    public synchronized double getPathPositionTarget()
    {
        return relTargetPose != null? TrcUtil.magnitude(relTargetPose.x, relTargetPose.y): 0.0;
    }   //getPathPositionTarget

    /**
     * This method returns the robot position relative to target.
     *
     * @return position relative to target, zero if path is not started or already finished.
     */
    public synchronized double getPathRelativePosition()
    {
        if (relTargetPose != null)
        {
            return TrcUtil.magnitude(relTargetPose.x, relTargetPose.y) -
                   TrcUtil.magnitude(xPosPidCtrl.getError(), yPosPidCtrl != null? yPosPidCtrl.getError(): 0.0);
        }
        else
        {
            return 0.0;
        }
    }   //getPathRelativePosition

    /**
     * This method returns the target velocity of the current point on the path.
     *
     * @return target velocity of the current point on the path, zero if path is not started or already finished.
     */
    public synchronized double getPathTargetVelocity()
    {
        return targetVelocity != null? targetVelocity: 0.0;
    }   //getPathTargetVelocity

    /**
     * This method is called by the Velocity PID controller to get the polar magnitude of the robot's velocity.
     *
     * @return robot's velocity magnitude.
     */
    public synchronized double getPathRobotVelocity()
    {
        return TrcUtil.magnitude(driveBase.getXVelocity(), driveBase.getYVelocity());
    }   //getPathRobotVelocity

    /**
     * This method performs the waypoint callback when crossing a waypoint or reaching the end of the path.
     *
     * @param index specifies the index of the waypoint in the path, -1 if the path is completed or canceled.
     * @param waypoint specifies the current target waypoint, null if the path is completed or canceled.
     */
    private void performWaypointCallback(int index, TrcWaypoint waypoint)
    {
        if (waypointEvent != null)
        {
            waypointContext.index = index;
            waypointContext.waypoint = waypoint;
            waypointEvent.setCallback(waypointCallback, waypointContext);
            waypointEvent.signal();
        }
    }   //performWaypointCallback

    /**
     * This method clears the waypoint callback and related event and context.
     */
    private void clearWaypointCallback()
    {
        if (waypointCallback != null)
        {
            waypointCallback = null;
            waypointEvent = null;
            waypointContext = null;
        }
    }   //clearWaypointCallback

    /**
     * This method prepares the path for following. It applies motion profile if the parameters are provided, and
     * labels the waypoints with corresponding path indexes. For non-holonomic drive base, it also computes the
     * heading for each waypoint based on the relative angle from the start point to the end point of each path
     * segment, since the robot heading must be pointing to the endpoint of the line segment. Note that the provided
     * path is not modified. A new path is created if motion profile is applied or the drive base is non-holonomic.
     * Otherwise, the provided path is returned as is.
     *
     * @param maxVel specifies the maximum velocity if applying trapezoid velocity profile, null if not.
     * @param maxAccel specifies the maximum acceleration if applying trapezoid velocity profile, null if not.
     * @param maxDecel specifies the maximum deceleration if applying trapezoid velocity profile, null if not.
     * @param path The path to follow. Must start at (0,0).
     * @return the prepared path ready for following.
     */
    public synchronized TrcPath preparePath(Double maxVel, Double maxAccel, Double maxDecel, TrcPath path)
    {
        if (path == null || path.getSize() == 0)
        {
            throw new IllegalArgumentException("Path cannot be null or empty!");
        }

        // Label waypoints with corresponding path indexes.
        TrcWaypoint[] waypoints = path.getAllWaypoints();
        for (int i = 0; i < waypoints.length; i++)
        {
            waypoints[i].index = i;
        }

        TrcPath newPath =
            maxVel != null && maxAccel != null && maxDecel != null?
                path.trapezoidVelocity(maxVel, maxAccel, maxDecel): path;

        if (yPosPidCtrl == null)
        {
            //
            // For non-holonomic drive base, the robot heading must be pointing to the endpoint of the line segment.
            // So, we must ignore the provided startpoint heading and compute our own based on the startpoint heading
            // and the relative angle of the startpoint from the endpoint.
            //
            for (int i = 0; i < newPath.getSize() - 1; i++)
            {
                TrcWaypoint startPoint = newPath.getWaypoint(i);
                TrcWaypoint endPoint = newPath.getWaypoint(i + 1);
                startPoint.pose.angle = Math.toDegrees(Math.atan2(endPoint.pose.y - startPoint.pose.y,
                                                                    endPoint.pose.x - startPoint.pose.x));
            }
        }

        tracer.traceDebug(instanceName, "Path=" + newPath.toAbsolute(referencePose));
        return newPath;
    }   //preparePath

    /**
     * Start following the supplied path using a pure pursuit controller. The velocity must always be positive, and
     * the path must start at (0,0). Heading is absolute and position is relative in the starting robot reference frame.
     *
     * @param owner specifies the ID string of the caller requesting exclusive access.
     * @param event When finished, signal this event.
     * @param timeout Number of seconds after which to cancel this operation. 0.0 for no timeout.
     * @param waypointCallback specifies the method to call when reaching a waypoint, can be null if not provided.
     * @param path The prepared path to follow. Must start at (0,0).
     */
    public synchronized void start(
        String owner, TrcEvent event, double timeout, TrcEvent.Callback waypointCallback, TrcPath path)
    {
        if (driveBase.validateOwnership(owner))
        {
            if (isActive())
            {
                // We successfully validated the ownership but PudrivrePursuit was active. It means somebody was doing
                // PurePursuitDrive with no ownership. Let's cancel it before we take over.
                cancel();
            }

            this.owner = owner;
            this.onFinishedEvent = event;
            if (onFinishedEvent != null)
            {
                onFinishedEvent.clear();
            }
            this.waypointCallback = waypointCallback;
            if (waypointCallback != null)
            {
                this.waypointEvent = new TrcEvent(instanceName + ".waypointEvent");
                this.waypointContext = new WaypointContext();
            }

            double currTime = TrcTimer.getCurrentTime();
            timedOutTime = timeout == 0.0 ? Double.POSITIVE_INFINITY : currTime + timeout;

            referencePose = driveBase.getFieldPosition();
            pathIndex = 1;
            targetVelocity = null;
            nearStartPath = true;
            nearEndPath = false;

            xPosPidCtrl.reset();
            xPosPidCtrl.startStallDetection();
            if (yPosPidCtrl != null)
            {
                yPosPidCtrl.reset();
                yPosPidCtrl.startStallDetection();
            }
            turnPidCtrl.reset();
            turnPidCtrl.startStallDetection();
            velPidCtrl.reset();
            this.path = path;
            performWaypointCallback(0, null);
            // driveTaskObj.registerTask(TrcTaskMgr.TaskType.POST_PERIODIC_TASK);
            driveTaskObj.registerTask(TrcTaskMgr.TaskType.OUTPUT_TASK);
        }
    }   //start

    /**
     * Start following the supplied path using a pure pursuit controller. The velocity must always be positive, and
     * the path must start at (0,0). Heading is absolute and position is relative in the starting robot reference frame.
     *
     * @param owner specifies the ID string of the caller requesting exclusive access.
     * @param event When finished, signal this event.
     * @param timeout Number of seconds after which to cancel this operation. 0.0 for no timeout.
     * @param maxVel specifies the maximum velocity if applying trapezoid velocity profile, null if not.
     * @param maxAccel specifies the maximum acceleration if applying trapezoid velocity profile, null if not.
     * @param maxDecel specifies the maximum deceleration if applying trapezoid velocity profile, null if not.
     * @param waypointCallback specifies the method to call when reaching a waypoint, can be null if not provided.
     * @param path The path to follow. Must start at (0,0).
     */
    public synchronized void start(
        String owner, TrcEvent event, double timeout, Double maxVel, Double maxAccel, Double maxDecel,
        TrcEvent.Callback waypointCallback, TrcPath path)
    {
        if (path == null || path.getSize() == 0)
        {
            throw new IllegalArgumentException("Path cannot be null or empty!");
        }

        if (driveBase.validateOwnership(owner))
        {
            if (isActive())
            {
                // We successfully validated the ownership but PudrivrePursuit was active. It means somebody was doing
                // PurePursuitDrive with no ownership. Let's cancel it before we take over.
                cancel();
            }

            this.owner = owner;
            this.onFinishedEvent = event;
            if (onFinishedEvent != null)
            {
                onFinishedEvent.clear();
            }
            this.waypointCallback = waypointCallback;
            if (waypointCallback != null)
            {
                this.waypointEvent = new TrcEvent(instanceName + ".waypointEvent");
                this.waypointContext = new WaypointContext();
            }
            // Label waypoints with corresponding path indexes.
            TrcWaypoint[] waypoints = path.getAllWaypoints();
            for (int i = 0; i < waypoints.length; i++)
            {
                waypoints[i].index = i;
            }

            TrcPath newPath =
                maxVel != null && maxAccel != null && maxDecel != null?
                    path.trapezoidVelocity(maxVel, maxAccel, maxDecel): path;

            double currTime = TrcTimer.getCurrentTime();
            timedOutTime = timeout == 0.0 ? Double.POSITIVE_INFINITY : currTime + timeout;

            referencePose = driveBase.getFieldPosition();
            pathIndex = 1;
            targetVelocity = null;
            nearStartPath = true;
            nearEndPath = false;

            xPosPidCtrl.reset();
            xPosPidCtrl.startStallDetection();
            if (yPosPidCtrl != null)
            {
                yPosPidCtrl.reset();
                yPosPidCtrl.startStallDetection();
            }
            else
            {
                //
                // For non-holonomic drive base, the robot heading must be pointing to the endpoint of the line segment.
                // So, we must ignore the provided startpoint heading and compute our own based on the startpoint
                // heading and the relative angle of the startpoint from the endpoint.
                //
                for (int i = 0; i < newPath.getSize() - 1; i++)
                {
                    TrcWaypoint startPoint = newPath.getWaypoint(i);
                    TrcWaypoint endPoint = newPath.getWaypoint(i + 1);
                    startPoint.pose.angle = Math.toDegrees(Math.atan2(endPoint.pose.y - startPoint.pose.y,
                                                                      endPoint.pose.x - startPoint.pose.x));
                }
            }
            turnPidCtrl.reset();
            turnPidCtrl.startStallDetection();
            velPidCtrl.reset();
            this.path = newPath;
            performWaypointCallback(0, null);
            // driveTaskObj.registerTask(TrcTaskMgr.TaskType.POST_PERIODIC_TASK);
            driveTaskObj.registerTask(TrcTaskMgr.TaskType.OUTPUT_TASK);
            // tracer.traceDebug(instanceName, "Path=" + newPath.toAbsolute(referencePose));
        }
    }   //start

    /**
     * Start following the supplied path using a pure pursuit controller. The velocity must always be positive, and
     * the path must start at (0,0). Heading is absolute and position is relative in the starting robot reference frame.
     *
     * @param event When finished, signal this event.
     * @param timeout Number of seconds after which to cancel this operation. 0.0 for no timeout.
     * @param maxVel specifies the maximum velocity if applying trapezoid velocity profile, null if not.
     * @param maxAccel specifies the maximum acceleration if applying trapezoid velocity profile, null if not.
     * @param maxDecel specifies the maximum deceleration if applying trapezoid velocity profile, null if not.
     * @param waypointCallback specifies the method to call when reaching a waypoint, can be null if not provided.
     * @param path The path to follow. Must start at (0,0).
     */
    public void start(
        TrcEvent event, double timeout, Double maxVel, Double maxAccel, Double maxDecel,
        TrcEvent.Callback waypointCallback, TrcPath path)
    {
        start(null, event, timeout, maxVel, maxAccel, maxDecel, waypointCallback, path);
    }   //start

    /**
     * Start following the supplied path using a pure pursuit controller. The velocity must always be positive, and
     * the path must start at (0,0). Heading is absolute and position is relative in the starting robot reference frame.
     *
     * @param event When finished, signal this event.
     * @param maxVel specifies the maximum velocity if applying trapezoid velocity profile, null if not.
     * @param maxAccel specifies the maximum acceleration if applying trapezoid velocity profile, null if not.
     * @param maxDecel specifies the maximum deceleration if applying trapezoid velocity profile, null if not.
     * @param waypointCallback specifies the method to call when reaching a waypoint, can be null if not provided.
     * @param path The path to follow. Must start at (0,0).
     */
    public void start(
        TrcEvent event, Double maxVel, Double maxAccel, Double maxDecel, TrcEvent.Callback  waypointCallback,
        TrcPath path)
    {
        start(null, event, 0.0, maxVel, maxAccel, maxDecel, waypointCallback, path);
    }   //start

    /**
     * Start following the supplied path using a pure pursuit controller. The velocity must always be positive, and
     * the path must start at (0,0). Heading is absolute and position is relative in the starting robot reference frame.
     *
     * @param maxVel specifies the maximum velocity if applying trapezoid velocity profile, null if not.
     * @param maxAccel specifies the maximum acceleration if applying trapezoid velocity profile, null if not.
     * @param maxDecel specifies the maximum deceleration if applying trapezoid velocity profile, null if not.
     * @param waypointCallback specifies the method to call when reaching a waypoint, can be null if not provided.
     * @param path The path to follow. Must start at (0,0).
     */
    public void start(
        Double maxVel, Double maxAccel, Double maxDecel, TrcEvent.Callback  waypointCallback, TrcPath path)
    {
        start(null, null, 0.0, maxVel, maxAccel, maxDecel, waypointCallback, path);
    }   //start

    /**
     * Start following the supplied path using a pure pursuit controller. The velocity must always be positive, and
     * the path must start at (0,0). Heading is absolute and position is relative in the starting robot reference frame.
     *
     * @param owner specifies the ID string of the caller requesting exclusive access.
     * @param event When finished, signal this event.
     * @param timeout Number of seconds after which to cancel this operation. 0.0 for no timeout.
     * @param path The path to follow. Must start at (0,0).
     */
    public void start(String owner, TrcEvent event, double timeout, TrcPath path)
    {
        start(owner, event, timeout, maxVelocity, maxAcceleration, maxDeceleration, null, path);
    }   //start

    /**
     * Start following the supplied path using a pure pursuit controller. The velocity must always be positive, and
     * the path must start at (0,0). Heading is absolute and position is relative in the starting robot reference frame.
     *
     * @param event When finished, signal this event.
     * @param timeout Number of seconds after which to cancel this operation. 0.0 for no timeout.
     * @param path The path to follow. Must start at (0,0).
     */
    public void start(TrcEvent event, double timeout, TrcPath path)
    {
        start(null, event, timeout, maxVelocity, maxAcceleration, maxDeceleration, null, path);
    }   //start

    /**
     * Start following the supplied path using a pure pursuit controller. The velocity must always be positive, and
     * the path must start at (0,0). Heading is absolute and position is relative in the starting robot reference frame.
     *
     * @param event When finished, signal this event.
     * @param path The path to follow. Must start at (0,0).
     */
    public void start(TrcEvent event, TrcPath path)
    {
        start(null, event, 0.0, maxVelocity, maxAcceleration, maxDeceleration, null, path);
    }   //start

    /**
     * Start following the supplied path using a pure pursuit controller. The velocity must always be positive, and
     * the path must start at (0,0). Heading is absolute and position is relative in the starting robot reference frame.
     *
     * @param path The path to follow. Must start at (0,0).
     */
    public void start(TrcPath path)
    {
        start(null, null, 0.0, maxVelocity, maxAcceleration, maxDeceleration, null, path);
    }   //start

    /**
     * This method starts the Pure Pursuit drive with the specified poses in the drive path.
     *
     * @param owner specifies the ID string of the caller requesting exclusive access.
     * @param event When finished, signal this event.
     * @param timeout specifies the maximum time allowed for this operation, 0.0 for no timeout.
     * @param incrementalPath specifies true if appending point is relative to the previous point in the path,
     *        false if appending point is in the same reference frame as startingPose.
     * @param maxVel specifies the maximum velocity if applying trapezoid velocity profile, null if not.
     * @param maxAccel specifies the maximum acceleration if applying trapezoid velocity profile, null if not.
     * @param maxDecel specifies the maximum deceleration if applying trapezoid velocity profile, null if not.
     * @param waypointCallback specifies the method to call when reaching a waypoint, can be null if not provided.
     * @param poses specifies an array of waypoint poses in the drive path.
     */
    public void start(
        String owner, TrcEvent event, double timeout, boolean incrementalPath, Double maxVel, Double maxAccel,
        Double maxDecel, TrcEvent.Callback  waypointCallback, TrcPose2d... poses)
    {
        TrcPathBuilder pathBuilder = new TrcPathBuilder(driveBase.getFieldPosition(), incrementalPath);

        for (TrcPose2d pose: poses)
        {
            pathBuilder.append(pose);
        }

        start(owner, event, timeout, maxVel, maxAccel, maxDecel, waypointCallback, pathBuilder.toRelativeStartPath());
    }   //start

    /**
     * This method starts the Pure Pursuit drive with the specified poses in the drive path.
     *
     * @param event When finished, signal this event.
     * @param timeout specifies the maximum time allowed for this operation, 0.0 for no timeout.
     * @param incrementalPath specifies true if appending point is relative to the previous point in the path,
     *        false if appending point is in the same reference frame as startingPose.
     * @param maxVel specifies the maximum velocity if applying trapezoid velocity profile, null if not.
     * @param maxDecel specifies the maximum deceleration if applying trapezoid velocity profile, null if not.
     * @param maxAccel specifies the maximum acceleration if applying trapezoid velocity profile, null if not.
     * @param waypointCallback specifies the method to call when reaching a waypoint, can be null if not provided.
     * @param poses specifies an array of waypoint poses in the drive path.
     */
    public void start(
        TrcEvent event, double timeout, boolean incrementalPath, Double maxVel, Double maxAccel, Double maxDecel,
        TrcEvent.Callback  waypointCallback, TrcPose2d... poses)
    {
        start(null, event, timeout, incrementalPath, maxVel, maxAccel, maxDecel, waypointCallback, poses);
    }   //start

    /**
     * This method starts the Pure Pursuit drive with the specified poses read either from the built-in resources
     * or from a file.
     *
     * @param event When finished, signal this event.
     * @param timeout specifies the maximum time allowed for this operation, 0.0 for no timeout.
     * @param incrementalPath specifies true if appending point is relative to the previous point in the path,
     *        false if appending point is in the same reference frame as startingPose.
     * @param maxVel specifies the maximum velocity if applying trapezoid velocity profile, null if not.
     * @param maxAccel specifies the maximum acceleration if applying trapezoid velocity profile, null if not.
     * @param maxDecel specifies the maximum deceleration if applying trapezoid velocity profile, null if not.
     * @param waypointCallback specifies the method to call when reaching a waypoint, can be null if not provided.
     * @param path specifies the file system path or resource name.
     * @param loadFromResources specifies true if the data is from attached resources, false if from file system.
     */
    public void start(
        TrcEvent event, double timeout, boolean incrementalPath, Double maxVel, Double maxAccel, Double maxDecel,
        TrcEvent.Callback  waypointCallback, String path, boolean loadFromResources)
    {
        start(null, event, timeout, incrementalPath, maxVel, maxAccel, maxDecel, waypointCallback,
              TrcPose2d.loadPosesFromCsv(path, loadFromResources));
    }   //start

    /**
     * This method starts the Pure Pursuit drive with the specified poses in the drive path.
     *
     * @param event When finished, signal this event.
     * @param incrementalPath specifies true if appending point is relative to the previous point in the path,
     *        false if appending point is in the same reference frame as startingPose.
     * @param maxVel specifies the maximum velocity if applying trapezoid velocity profile, null if not.
     * @param maxAccel specifies the maximum acceleration if applying trapezoid velocity profile, null if not.
     * @param maxDecel specifies the maximum deceleration if applying trapezoid velocity profile, null if not.
     * @param waypointCallback specifies the method to call when reaching a waypoint, can be null if not provided.
     * @param poses specifies an array of waypoint poses in the drive path.
     */
    public void start(
        TrcEvent event, boolean incrementalPath, Double maxVel, Double maxAccel, Double maxDecel,
        TrcEvent.Callback  waypointCallback, TrcPose2d... poses)
    {
        start(null, event, 0.0, incrementalPath, maxVel, maxAccel, maxDecel, waypointCallback, poses);
    }   //start

    /**
     * This method starts the Pure Pursuit drive with the specified poses in the drive path.
     *
     * @param incrementalPath specifies true if appending point is relative to the previous point in the path,
     *        false if appending point is in the same reference frame as startingPose.
     * @param maxVel specifies the maximum velocity if applying trapezoid velocity profile, null if not.
     * @param maxAccel specifies the maximum acceleration if applying trapezoid velocity profile, null if not.
     * @param maxDecel specifies the maximum deceleration if applying trapezoid velocity profile, null if not.
     * @param waypointCallback specifies the method to call when reaching a waypoint, can be null if not provided.
     * @param poses specifies an array of waypoint poses in the drive path.
     */
    public void start(
        boolean incrementalPath, Double maxVel, Double maxAccel, Double maxDecel,
        TrcEvent.Callback  waypointCallback, TrcPose2d... poses)
    {
        start(null, null, 0.0, incrementalPath, maxVel, maxAccel, maxDecel, waypointCallback, poses);
    }   //start

    /**
     * This method starts the Pure Pursuit drive with the specified poses in the drive path.
     *
     * @param owner specifies the ID string of the caller requesting exclusive access.
     * @param event When finished, signal this event.
     * @param timeout specifies the maximum time allowed for this operation, 0.0 for no timeout.
     * @param incrementalPath specifies true if appending point is relative to the previous point in the path,
     *        false if appending point is in the same reference frame as startingPose.
     * @param waypointCallback specifies the method to call when reaching a waypoint, can be null if not provided.
     * @param poses specifies an array of waypoint poses in the drive path.
     */
    public void start(
        String owner, TrcEvent event, double timeout, boolean incrementalPath, TrcEvent.Callback waypointCallback,
        TrcPose2d... poses)
    {
        start(owner, event, timeout, incrementalPath, maxVelocity, maxAcceleration, maxDeceleration, waypointCallback,
              poses);
    }   //start

    /**
     * This method starts the Pure Pursuit drive with the specified poses in the drive path.
     *
     * @param event When finished, signal this event.
     * @param timeout specifies the maximum time allowed for this operation, 0.0 for no timeout.
     * @param incrementalPath specifies true if appending point is relative to the previous point in the path,
     *        false if appending point is in the same reference frame as startingPose.
     * @param waypointCallback specifies the method to call when reaching a waypoint, can be null if not provided.
     * @param poses specifies an array of waypoint poses in the drive path.
     */
    public void start(
        TrcEvent event, double timeout, boolean incrementalPath, TrcEvent.Callback waypointCallback,
        TrcPose2d... poses)
    {
        start(null, event, timeout, incrementalPath, maxVelocity, maxAcceleration, maxDeceleration, waypointCallback,
              poses);
    }   //start

    /**
     * This method starts the Pure Pursuit drive with the specified poses in the drive path.
     *
     * @param event When finished, signal this event.
     * @param incrementalPath specifies true if appending point is relative to the previous point in the path,
     *        false if appending point is in the same reference frame as startingPose.
     * @param waypointCallback specifies the method to call when reaching a waypoint, can be null if not provided.
     * @param poses specifies an array of waypoint poses in the drive path.
     */
    public void start(
        TrcEvent event, boolean incrementalPath, TrcEvent.Callback  waypointCallback, TrcPose2d... poses)
    {
        start(null, event, 0.0, incrementalPath, maxVelocity, maxAcceleration, maxDeceleration, waypointCallback,
              poses);
    }   //start

    /**
     * This method starts the Pure Pursuit drive with the specified poses in the drive path.
     *
     * @param incrementalPath specifies true if appending point is relative to the previous point in the path,
     *        false if appending point is in the same reference frame as startingPose.
     * @param waypointCallback specifies the method to call when reaching a waypoint, can be null if not provided.
     * @param poses specifies an array of waypoint poses in the drive path.
     */
    public void start(boolean incrementalPath, TrcEvent.Callback  waypointCallback, TrcPose2d... poses)
    {
        start(null, null, 0.0, incrementalPath, maxVelocity, maxAcceleration, maxDeceleration, waypointCallback,
              poses);
    }   //start

    /**
     * Checks if the robot is currently following a path.
     *
     * @return True if the pure pursuit controller is active, false otherwise.
     */
    public synchronized boolean isActive()
    {
        return driveTaskObj.isRegistered();
    }   //isActive

    /**
     * If the controller is currently active, cancel the path following operation. Otherwise, do nothing.
     * If there is an event to signal, mark it as cancelled.
     *
     * @param owner specifies the ID string of the caller requesting exclusive access.
     */
    public synchronized void cancel(String owner)
    {
        if (isActive() && driveBase.validateOwnership(owner))
        {
            stop();

            if (onFinishedEvent != null)
            {
                onFinishedEvent.cancel();
                onFinishedEvent = null;
            }
            //
            // Either the path is done or canceled, call the event handler one last time with index -1 and be done.
            //
            if (waypointCallback != null)
            {
                performWaypointCallback(-1, null);
                clearWaypointCallback();
            }
        }
    }   //cancel

    /**
     * If the controller is currently active, cancel the path following operation. Otherwise, do nothing.
     * If there is an event to signal, mark it as cancelled.
     */
    public void cancel()
    {
        cancel(null);
    }   //cancel

    /**
     * Stops PurePursuit drive.
     */
    private synchronized void stop()
    {
        driveTaskObj.unregisterTask();
        driveBase.stop(owner);
        path = null;
        followingPointPose = null;
        owner = null;
    }   //stop

    /**
     * This method returns the pure pursuit path.
     *
     * @return path.
     */
    public synchronized TrcPath getPath()
    {
        return path;
    }   //getPath

    /**
     * This task is called periodically to calculate the next target point on the path. The next target point on
     * the path has a distance of followDistance from the current robot position intersecting with the path segment
     * towards the end of the endpoint of the path segment.
     *
     * @param taskType specifies the type of task being run.
     * @param runMode specifies the competition mode that is about to end (e.g. Autonomous, TeleOp, Test).
     * @param slowPeriodicLoop specifies true if it is running the slow periodic loop on the main robot thread,
     *        false otherwise.
     */
    private synchronized void driveTask(
        TrcTaskMgr.TaskType taskType, TrcRobot.RunMode runMode, boolean slowPeriodicLoop)
    {
        if (path != null)
        {
            TrcPose2d absRobotPose = driveBase.getFieldPosition();
            TrcPose2d relRobotPose = absRobotPose.relativeTo(referencePose, true);
            TrcWaypoint targetPoint = getFollowingPoint(relRobotPose);
            followingPointPose = targetPoint.pose;
            TrcWaypoint segmentStart = path.getWaypoint(pathIndex - 1);
            TrcWaypoint segmentEnd = path.getWaypoint(pathIndex);
            double segmentLength = segmentEnd.distanceTo(segmentStart);
            boolean lastSegment = pathIndex == path.getSize() - 1;

            if (nearStartPath && relRobotPose.distanceTo(segmentStart.pose) > lookaheadRadius)
            {
                // Leaving path start point.
                nearStartPath = false;
            }
            else if (!nearEndPath && lastSegment && relRobotPose.distanceTo(segmentEnd.pose) <= lookaheadRadius)
            {
                // Entering path end point.
                nearEndPath = true;
            }

            tracer.traceDebug(
                instanceName,
                "\n\tabsRobotPose=%s\n\trelRobotPose=%s\n\tlookaheadPose=%s\n\tindex=%d/%d, segStart=%s(vel=%f), " +
                "segEnd=%s(vel=%f), len=%f",
                absRobotPose, relRobotPose, targetPoint.pose, pathIndex, path.getSize(), segmentStart.pose,
                segmentStart.velocity, segmentEnd.pose, segmentEnd.velocity, segmentLength);
            relTargetPose = getRelativeTargetPose(relRobotPose, targetPoint, segmentStart, segmentEnd);
            targetVelocity = getTargetVelocity(relRobotPose, segmentStart, segmentEnd);

            double xPosPower = xPosPidCtrl.calculate(absRobotPose.x, relTargetPose.x);
            double yPosPower = yPosPidCtrl != null? yPosPidCtrl.calculate(absRobotPose.y, relTargetPose.y): 0.0;
            double turnPower = turnPidCtrl.calculate(
                absRobotPose.angle, warpSpace.getOptimizedTarget(relTargetPose.angle, absRobotPose.angle));
            double velPower = segmentLength > 0.0? velPidCtrl.calculate(getPathRobotVelocity(), targetVelocity): 0.0;
            double theta = Math.atan2(relTargetPose.y, relTargetPose.x);
            xPosPower = TrcUtil.clipRange(xPosPower + velPower * Math.cos(theta), -moveOutputLimit, moveOutputLimit);
            yPosPower = yPosPidCtrl == null? 0.0:
                TrcUtil.clipRange(yPosPower + velPower * Math.sin(theta), -moveOutputLimit, moveOutputLimit);
            turnPower = TrcUtil.clipRange(turnPower, -rotOutputLimit, rotOutputLimit);

            tracer.traceDebug(
                instanceName,
                "Targets(x/y/turn/vel)=%f/%f/%f/%f, Inputs(x/y/turn/vel)=%f/%f/%f/%f",
                xPosPidCtrl.getPositionSetpoint(), yPosPidCtrl != null? yPosPidCtrl.getPositionSetpoint(): 0.0,
                turnPidCtrl.getPositionSetpoint(), velPidCtrl.getPositionSetpoint(),
                driveBase.getXPosition(), yPosPidCtrl != null? driveBase.getYPosition(): 0.0, driveBase.getHeading(),
                getPathRobotVelocity());
            tracer.traceDebug(
                instanceName,
                "Errors(x/y/turn/vel)=%f/%f/%f/%f, Powers(x/y/turn/vel)=%f/%f/%f/%f, theta=%f",
                xPosPidCtrl.getError(), yPosPidCtrl != null? yPosPidCtrl.getError(): 0.0, turnPidCtrl.getError(),
                velPidCtrl.getError(), xPosPower, yPosPower, turnPower, velPower, Math.toDegrees(theta));

            // If we have timed out or finished, stop the operation.
            double currTime = TrcTimer.getCurrentTime();
            boolean timedOut = currTime >= timedOutTime;

            // Don't combine these calls with &&: short-circuit evaluation would skip the later ones. isStalled must be
            // called every loop to restart its stall timer when there is movement, and isOnTarget to restart its
            // settling timer when the error is outside the tolerance.
            boolean xStalled = xPosPidCtrl.isStalled();
            boolean yStalled = yPosPidCtrl == null || yPosPidCtrl.isStalled();
            boolean turnStalled = turnPidCtrl.isStalled();
            stalled = xStalled && yStalled && turnStalled;
            boolean xOnTarget = xPosPidCtrl.isOnTarget(posTolerance);
            boolean yOnTarget = yPosPidCtrl == null || yPosPidCtrl.isOnTarget(posTolerance);
            boolean posOnTarget = xOnTarget && yOnTarget;
            boolean headingOnTarget = turnPidCtrl.isOnTarget(turnTolerance);

            tracer.traceDebug(
                instanceName,
                "OnTarget(pos/turn)=%s/%s, timedOut=%s, stalled=%s", posOnTarget, headingOnTarget, timedOut, stalled);
            if (timedOut || lastSegment && (stalled || posOnTarget && headingOnTarget))
            {
                tracer.traceInfo(
                    instanceName,
                    "Done: index=" + pathIndex + "/" + path.getSize() +
                    ", stalled=" + stalled +
                    ", timeout=" + timedOut +
                    ", posOnTarget=" + posOnTarget +
                    ", headingOnTarget=" + headingOnTarget +
                    ", robotPose=" + driveBase.getFieldPosition());
                if (tracePidInfo)
                {
                    xPosPidCtrl.printPidInfo(tracer, verbosePidInfo, battery);
                    if (yPosPidCtrl != null) yPosPidCtrl.printPidInfo(tracer, verbosePidInfo, battery);
                    turnPidCtrl.printPidInfo(tracer, verbosePidInfo, battery);
                    velPidCtrl.printPidInfo(tracer, verbosePidInfo, battery);
                }

                stop();
                if (waypointCallback != null)
                {
                    // Do waypoint callback for the end point.
                    performWaypointCallback(-1, targetPoint);
                    clearWaypointCallback();
                }

                if (onFinishedEvent != null)
                {
                    tracer.traceInfo(instanceName, "Signal completion event " + onFinishedEvent + ".");
                    onFinishedEvent.signal();
                    onFinishedEvent = null;
                }

                xPosPidCtrl.endStallDetection();
                if (yPosPidCtrl != null) yPosPidCtrl.endStallDetection();
                turnPidCtrl.endStallDetection();
            }
            else if (yPosPidCtrl != null)
            {
                driveBase.holonomicDrive(owner, xPosPower, yPosPower, turnPower);
            }
            else
            {
                driveBase.arcadeDrivePid(owner, xPosPower, turnPower);
            }

            if (tracePidInfo)
            {
                xPosPidCtrl.printPidInfo(tracer, verbosePidInfo, battery);
                if (yPosPidCtrl != null) yPosPidCtrl.printPidInfo(tracer, verbosePidInfo, battery);
                turnPidCtrl.printPidInfo(tracer, verbosePidInfo, battery);
                velPidCtrl.printPidInfo(tracer, verbosePidInfo, battery);
            }
        }
    }   //driveTask

    /**
     * This method determines the next relative target pose.
     *
     * @param relRobotPose specifies the robot pose relative to the beginning of path.
     * @param lookaheadPoint specifies the lookahead pose on the path.
     * @param segmentStart specifies the start waypoint of the current path segment.
     * @param segmentEnd specifies the end waypoint of the current path segment.
     * @return next relative target pose.
     */
    private TrcPose2d getRelativeTargetPose(
        TrcPose2d relRobotPose, TrcWaypoint lookaheadPoint, TrcWaypoint segmentStart, TrcWaypoint segmentEnd)
    {
        TrcPose2d targetPose;
        double targetHeading;
        targetPose = lookaheadPoint.pose.relativeTo(relRobotPose, true);
        if (targetHeadingOffset != null)
        {
            Double headingOffset = targetHeadingOffset.getOffset();
            if (headingOffset != null)
            {
                targetHeading = driveBase.getHeading() + headingOffset;
            }
            else
            {
                targetHeading = targetPose.angle + referencePose.angle + relRobotPose.angle;
            }
        }
        else
        {
            targetHeading = targetPose.angle + referencePose.angle + relRobotPose.angle;
        }

        double distanceToStart = relRobotPose.distanceTo(segmentStart.pose);
        double distanceToEnd = relRobotPose.distanceTo(segmentEnd.pose);
        if (nearStartPath || nearEndPath ||
            fastModeEnabled && distanceToStart > lookaheadRadius && distanceToEnd > lookaheadRadius)
        {
            // Use segment end as position target.
            targetPose = segmentEnd.pose.relativeTo(relRobotPose, true);
        }
        // Use interpolated heading instead of the end point heading.
        targetPose.angle = targetHeading;
        tracer.traceDebug(
            instanceName,
            "RelTargetPose=%s (distToStart=%f, distToEnd=%f)", targetPose, distanceToStart, distanceToEnd);

        return targetPose;
    }   //getRelativeTargetPose

    /**
     * This method determines the next target velocity. If the projected robot pose is on the segment, it interpolates
     * the velocity on the motion profile segment linearly with respect to time. If the projected pose is outside of
     * the start point of the segment, it will use the start point velocity. If the projected pose is outside of the
     * end point of the segment, it will use the end point velocity.
     *
     * @param relRobotPose specifies the robot pose relative to the beginning of path.
     * @param segmentStart specifies the start waypoint of the current path segment.
     * @param segmentEnd specifies the end waypoint of the current path segment.
     * @return next target velocity.
     */
    private double getTargetVelocity(TrcPose2d relRobotPose, TrcWaypoint segmentStart, TrcWaypoint segmentEnd)
    {
        TrcPose2d projectedPoseOnSegment = orthogonalProjectedPointOnLine(
            segmentStart.pose, segmentEnd.pose, relRobotPose);
        double segmentLen = segmentStart.distanceTo(segmentEnd);
        double distToStart = projectedPoseOnSegment.distanceTo(segmentStart.pose);
        double distToEnd = projectedPoseOnSegment.distanceTo(segmentEnd.pose);

        if (distToEnd > segmentLen)
        {
            // Projected pose is outside of the start point, use start point velocity.
            return segmentStart.velocity;
        }
        else if (distToStart > segmentLen)
        {
            // Projected pose is outside of the end point, use end point velocity.
            return segmentEnd.velocity;
        }
        else
        {
            // Projected pose is on the segment, interpolate the velocity linearly with respect to time.
            return segmentStart.velocity +
                   (segmentEnd.velocity - segmentStart.velocity) * Math.sqrt(distToStart/segmentLen);
        }
//        double targetVel;
//
//        if (segmentEnd.distanceTo(segmentStart) == 0.0)
//        {
//            // Turn only.
//            targetVel = 0.0;
//            tracer.traceDebug(instanceName, "TargetVel=0.0 (Turn-only)");
//        }
//        else
//        {
//            double distanceToStart = relRobotPose.distanceTo(segmentStart.pose);
//            double distanceToEnd = relRobotPose.distanceTo(segmentEnd.pose);
//            boolean nearSegStart = false, nearSegEnd = false;   // These are for tracing.
//
//            if (nearEndPath)
//            {
//                targetVel = segmentEnd.velocity;
//            }
//            else if (distanceToEnd <= lookaheadRadius)
//            {
//                targetVel = segmentEnd.velocity;
//                nearSegEnd = true;
//            }
//            else if (distanceToStart <= lookaheadRadius)
//            {
//                targetVel = segmentStart.velocity != 0.0? segmentStart.velocity:
//                    interpolateVelocityByDistanceWeight(
//                        segmentStart.velocity, segmentEnd.velocity, distanceToStart/(distanceToStart + distanceToEnd));
//                nearSegStart = true;
//            }
//            else
//            {
//                targetVel = interpolate(
//                    segmentStart.velocity, segmentEnd.velocity, distanceToStart/(distanceToStart + distanceToEnd));
//            }
//            tracer.traceDebug(
//                instanceName, "TargetVel=%f (NearSegStart=%s, NearSegEnd=%s, robotVel=%f)",
//                targetVel, nearSegStart, nearSegEnd, getPathRobotVelocity());
//        }
//
//        return targetVel;
    }   //getTargetVelocity

    /**
     * This method orthogonally projects the given point onto the given line segment and returns the projected point.
     * <a href="https://math.stackexchange.com/questions/62633/orthogonal-projection-of-a-point-onto-a-line">...</a>
     * <p>
     * m = (Y1 - Y0)/(X1 - X0)
     * <p>
     * -1/m = (Y - Yp)/(X - Xp)
     * => m(Y - Yp) = Xp - X
     * => mY - mYp = Xp - X
     * => Xp + mYp = X + mY
     * <p>
     * Yp = mXp + b
     * => Xp + m(mXp + b) = X + mY
     * => Xp + m^2*Xp + mb = X + mY
     * => Xp(1 + m^2) + mb = X + mY
     * => Xp = (X + mY - mb)/(1 + m^2)
     * => Xp = (X + m(Y - b))/(1 + m^2)
     * <p>
     * Yp = m(X + mY - mb)/(1 + m^2) + b
     * => Yp = (mX + m^2*Y - m^2*b)/(1 + m^2) + b
     * => Yp = (mX + m^2*Y - m^2*b + b + m^2*b)/(1 + m^2)
     * => Yp = (mX + m^2*Y + b)/(1 + m^2)
     * => Yp = (m*(X + mY) + b)/(1 + m^2)
     *
     * @param lineStart specifies the starting point of the line segment.
     * @param lineEnd specifies the ending point of the line segment.
     * @param point specifies the point to be projected onto the line segment.
     * @return projected point.
     */
    private TrcPose2d orthogonalProjectedPointOnLine(TrcPose2d lineStart, TrcPose2d lineEnd, TrcPose2d point)
    {
        double deltaX = lineEnd.x - lineStart.x;
        if (deltaX != 0.0)
        {
            double m = (lineEnd.y - lineStart.y)/deltaX;
            double b = lineStart.y - m*lineStart.x;
            double den = 1.0 + m*m;
            return new TrcPose2d((point.x + m*(point.y - b))/den, (m*(point.x + m*point.y) + b)/den, point.angle);
        }
        else
        {
            return new TrcPose2d(lineStart.x, point.y, point.angle);
        }
    }   //orthogonalProjectedPointOnLine

    /**
     * Returns a weighted value between given values.
     *
     * @param startValue specifies the start value.
     * @param endValue specifies the end value.
     * @param weight specifies the weight between the values.
     * @return weighted value between the given values.
     */
    private double interpolate(double startValue, double endValue, double weight)
    {
        switch (interpolationType)
        {
            case LINEAR:
            case QUADRATIC:
            case CUBIC:
            case QUARTIC:
                weight = Math.pow(weight, interpolationType.value);
                break;

            case QUADRATIC_INV:
            case CUBIC_INV:
            case QUARTIC_INV:
                weight = Math.pow(weight, 1.0 / interpolationType.value);
                break;
        }
        // This should work for interpolate as well as extrapolate.
        return startValue + weight*(endValue - startValue);
    }   //interpolate

    /**
     * Interpolates a waypoint that's weighted between two given waypoints.
     *
     * @param point1 specifies the start point of the path segment.
     * @param point2 specifies the end point of the path segment.
     * @param weight specifies the weight between the two provided points.
     * @param robotPose specifies the robot's position, set to null for holonomic drivebase.
     * @return weighted interpolated waypoint.
     */
    private TrcWaypoint interpolate(TrcWaypoint point1, TrcWaypoint point2, double weight, TrcPose2d robotPose)
    {
        double timestep = interpolate(point1.timeStep, point2.timeStep, weight);
        double x = interpolate(point1.pose.x, point2.pose.x, weight);
        double y = interpolate(point1.pose.y, point2.pose.y, weight);
        double position = interpolate(point1.encoderPosition, point2.encoderPosition, weight);
        double velocity = interpolate(point1.velocity, point2.velocity, weight);
        double acceleration = interpolate(point1.acceleration, point2.acceleration, weight);
        double jerk = interpolate(point1.jerk, point2.jerk, weight);

        double heading;
//        double turningRadius = lookaheadRadius + posTolerance;
        if (robotPose == null)
        {
            // For holonomic drivebase with incremental turn.
            heading = interpolate(
                point1.pose.angle, warpSpace.getOptimizedTarget(point2.pose.angle, point1.pose.angle), weight);
        }
        else
        {
            // For non-holonomic drivebase or holonomic drivebase but without incremental turn.
            heading = point1.pose.angle;
        }
//        if (robotPose == null || robotPose.distanceTo(point2.pose) <= turningRadius)
//        {
//            if (robotPose != null)
//            {
//                // For non-holonomic drivebase and the end-waypoint is within the robot's lookahead circle +
//                // posTolerance, we will interpolate the heading weight differently than holonomic drivebase.
//                // The heading weight is the percentage distance of the robot position to the end-waypoint over
//                // lookahead radius.
//                weight = 1 - point2.pose.distanceTo(point1.pose)*(1 - weight)/turningRadius;
//            }
//            heading = interpolate(
//                point1.pose.angle, warpSpace.getOptimizedTarget(point2.pose.angle, point1.pose.angle), weight);
//        }
//        else
//        {
//            // TODO: This is wrong, fix it.
//            // For non-holonomic drivebase, maintain the robot heading pointing to the end-waypoint unless the
//            // end-waypoint is within the robot's lookahead circle.
//            TrcPose2d endpointPose = point2.pose.clone();
//            endpointPose.angle = point1.pose.angle;
//            heading = point1.pose.angle + endpointPose.relativeTo(robotPose).angle;
//        }

        return new TrcWaypoint(timestep, new TrcPose2d(x, y, heading), position, velocity, acceleration, jerk);
    }   //interpolate

    /**
     * This method calculates the waypoint on the path segment that intersects the robot's lookahead circle that is
     * closest to the end point of the path segment. The algorithm is based on this article:
     * <a href="https://stackoverflow.com/questions/1073336/circle-line-segment-collision-detection-algorithm">...</a>
     *
     * @param startWaypoint specifies the start point of the path segment.
     * @param endWaypoint specifies the end point of the path segment.
     * @param robotPose specifies the robot's position.
     * @return calculated waypoint.
     */
    private TrcWaypoint getFollowingPointOnSegment(
        TrcWaypoint startWaypoint, TrcWaypoint endWaypoint, TrcPose2d robotPose)
    {
        // Find intersection of path segment with the lookahead circle of the robot.
        RealVector startVector = startWaypoint.getPositionPose().toPosVector();
        RealVector endVector = endWaypoint.getPositionPose().toPosVector();
        RealVector robotVector = robotPose.toPosVector();

        RealVector startToEnd = endVector.subtract(startVector);
        RealVector robotToStart = startVector.subtract(robotVector);
        // Solve quadratic formula
        double a = startToEnd.dotProduct(startToEnd);
        double b = 2 * robotToStart.dotProduct(startToEnd);
        double c = robotToStart.dotProduct(robotToStart) - lookaheadRadius * lookaheadRadius;

        double discriminant = b * b - 4 * a * c;
        if (discriminant < 0 || a == 0.0)
        {
            // No valid intersection or end waypoint has the same location as the start waypoint.
            // (i.e. same x and y but could have different angles).
            tracer.traceDebug(instanceName, "No valid intersection.");
            return null;
        }
        else
        {
            // line is a parametric equation, where t=0 is start waypoint, t=1 is end waypoint of the line segment.
            discriminant = Math.sqrt(discriminant);
            // t1 and t2 represent the relative positions of the intersection points on the line segment. If they are
            // in the range of 0.0 and 1.0, they are on the line segment. Otherwise, the intersection points are
            // outside of the line segment. If the relative position is towards 0.0, it is closer to the start
            // waypoint of the line segment. If the relative position is towards 1.0, it is closer to the end
            // waypoint of the line segment.
            //
            // t represents the furthest intersection point (the one closest to the end waypoint of the line segment).
            double t1 = (-b - discriminant)/(2*a);
            double t2 = (-b + discriminant)/(2*a);
            double t = Math.max(t1, t2);

            if (!TrcUtil.inRange(t, 0.0, 1.0))
            {
                //
                // The furthest intersection point is not on the line segment, so skip this segment.
                //
                tracer.traceDebug(
                    instanceName, "Intersection not on line segment t1=%f, t2=%f, t=%f, stalled=%s",
                    t1, t2, t, stalled);
                return null;
            }

            TrcWaypoint interpolated =
                interpolate(startWaypoint, endWaypoint, t, yPosPidCtrl == null || !incrementalTurn? robotPose: null);
            tracer.traceDebug(
                instanceName,
                "InterpolatedPoint=%s, startPoint=%s, endPoint=%s",
                interpolated.getPositionPose(), startWaypoint.getPositionPose(), endWaypoint.getPositionPose());

            return interpolated;
        }
    }   //getFollowingPointOnSegment

    /**
     * This method determines the next target point for Pure Pursuit Drive to follow. The robot passes the waypoints
     * strictly in order. A waypoint is passed when it is within the robot's lookahead circle, or when the robot has
     * driven past the end of its segment (e.g. it missed the waypoint sideways in a fast turn). It never looks for the
     * robot on a later segment, because segments may overlap (e.g. a path that goes back the way it came).
     *
     * @param robotPose specifies the robot's location.
     * @return next target point for the robot to follow.
     */
    private TrcWaypoint getFollowingPoint(TrcPose2d robotPose)
    {
        int lastIndex = path.getSize() - 1;
        TrcWaypoint passedWaypoint = null;
        TrcWaypoint segmentStart = path.getWaypoint(pathIndex - 1);
        TrcWaypoint segmentEnd = path.getWaypoint(pathIndex);
        // A stalled robot that is off the path can't get back to its segment, so give up on it.
        boolean leaveSegment =
            getSegmentPosition(segmentStart, segmentEnd, robotPose) > 1.0 ||
            stalled && getFollowingPointOnSegment(segmentStart, segmentEnd, robotPose) == null;

        while (pathIndex < lastIndex && (leaveSegment || robotPose.distanceTo(segmentEnd.pose) <= lookaheadRadius))
        {
            tracer.traceDebug(
                instanceName, "Passed waypoint %d:%s, stalled=%s", pathIndex, segmentEnd.pose, stalled);
            // Points inserted by the motion profile have no index. They are not waypoints of the caller.
            if (segmentEnd.index != -1)
            {
                passedWaypoint = segmentEnd;
            }
            leaveSegment = false;
            pathIndex++;
            segmentStart = segmentEnd;
            segmentEnd = path.getWaypoint(pathIndex);
        }

        if (passedWaypoint != null && waypointCallback != null)
        {
            performWaypointCallback(passedWaypoint.index, passedWaypoint);
        }

        TrcWaypoint followingPoint = getFollowingPointOnSegment(segmentStart, segmentEnd, robotPose);
        if (followingPoint == null)
        {
            double segmentLength = segmentStart.distanceTo(segmentEnd);
            // The lookahead circle doesn't cross the segment. Either the robot is near the end of the path, or it is
            // off the path. If it is off the path, go back to the segment, a lookahead distance ahead of the nearest
            // point.
            double position =
                segmentLength == 0.0 || robotPose.distanceTo(segmentEnd.pose) <= lookaheadRadius? 1.0:
                    Math.max(getSegmentPosition(segmentStart, segmentEnd, robotPose), 0.0) +
                    lookaheadRadius/segmentLength;
            followingPoint =
                position >= 1.0? segmentEnd:
                    interpolate(
                        segmentStart, segmentEnd, position,
                        yPosPidCtrl == null || !incrementalTurn? robotPose: null);
        }
        tracer.traceDebug(
            instanceName, "Segment[%d:%s->%d:%s] Target=%s",
            pathIndex - 1, segmentStart.pose, pathIndex, segmentEnd.pose, followingPoint);

        return followingPoint;
    }   //getFollowingPoint

    /**
     * This method determines where the robot is along a path segment, sideways distance ignored.
     *
     * @param segmentStart specifies the start waypoint of the path segment.
     * @param segmentEnd specifies the end waypoint of the path segment.
     * @param robotPose specifies the robot's location.
     * @return 0.0 at the start of the segment, 1.0 at the end, less than 0.0 before the start, greater than 1.0 past
     *         the end. A segment without length returns 0.0.
     */
    private double getSegmentPosition(TrcWaypoint segmentStart, TrcWaypoint segmentEnd, TrcPose2d robotPose)
    {
        double deltaX = segmentEnd.pose.x - segmentStart.pose.x;
        double deltaY = segmentEnd.pose.y - segmentStart.pose.y;
        double lengthSquared = deltaX*deltaX + deltaY*deltaY;

        return lengthSquared == 0.0? 0.0:
            ((robotPose.x - segmentStart.pose.x)*deltaX + (robotPose.y - segmentStart.pose.y)*deltaY)/lengthSquared;
    }   //getSegmentPosition

}   //class TrcPurePursuitDrive
