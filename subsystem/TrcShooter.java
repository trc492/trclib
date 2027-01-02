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
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

package trclib.subsystem;

import java.util.ArrayList;
import java.util.Locale;
import java.util.concurrent.atomic.AtomicReference;
import java.util.function.BooleanSupplier;

import trclib.controller.TrcPidController;
import trclib.dataprocessor.TrcUtil;
import trclib.drivebase.TrcDriveBase;
import trclib.motor.TrcMotor;
import trclib.pathdrive.TrcPose2d;
import trclib.robotcore.TrcBufferLogger;
import trclib.robotcore.TrcDbgTrace;
import trclib.robotcore.TrcEvent;
import trclib.robotcore.TrcExclusiveSubsystem;
import trclib.robotcore.TrcRobot;
import trclib.robotcore.TrcTaskMgr;
import trclib.timer.TrcTimer;

/**
 * This class implements a platform independent auto shooter subsystem. It consists of one or two shoot motors and
 * optionally a tilt motor and/or a pan motor. It provides methods to automate the shooting operation which includes
 * aiming by panning and tilting to the specified angles and spinning the shoot motors to the specified velocity.
 * It then uses the caller provided shoot method to deliver the object to the shooter and signals completion if
 * necessary.
 */
public class TrcShooter implements TrcExclusiveSubsystem
{
    /**
     * This interface must be implemented by the caller to provide a method for shooting the object.
     */
    public interface ShootOperation
    {
        void shoot(String owner, TrcEvent completionEvent, Object context);
    }   //interface ShootOperation

    /**
     * This class encapsulates the parameters for the pan or tilt motors.
     */
    public static class PanTiltParams
    {
        private final double powerLimit;
        private final double minPos, maxPos;

        /**
         * Constructor: Create an instance of the object.
         *
         * @param powerLimit specifies the max power limit of the motor.
         * @param minPos specifies the min position.
         * @param maxPos specifies the max position.
         */
        public PanTiltParams(double powerLimit, double minPos, double maxPos)
        {
            this.powerLimit = powerLimit;
            this.minPos = minPos;
            this.maxPos = maxPos;
        }   //PanTiltParams
    }   //class PanTiltParams

    public static class AimInfo
    {
        public Double flywheel1RPM;
        public Double flywheel2RPM;
        public Double panAngle;
        public Double tiltAngle;

        public AimInfo(Double flywheel1RPM, Double flywheel2RPM, Double panAngle, Double tiltAngle)
        {
            this.flywheel1RPM = flywheel1RPM;
            this.flywheel2RPM = flywheel2RPM;
            this.panAngle = panAngle;
            this.tiltAngle = tiltAngle;
        }   //AimInfo

        @Override
        public AimInfo clone()
        {
            return new AimInfo(flywheel1RPM, flywheel2RPM, panAngle, tiltAngle);
        }   //clone

        @Override
        public String toString()
        {
            return "(RPM1=" + flywheel1RPM +
                   ", RPM2=" + flywheel2RPM +
                   ", pan=" + panAngle +
                   ", tilt=" + tiltAngle + ")";
        }   //toString
    }   //class AimInfo

    public interface AimInfoSource
    {
        AimInfo getAimInfo();
    }   //interface AimInfoSource

    public static class TargetInfo
    {
        public TrcPose2d targetPose;
        public AimInfo aimInfo;
        public double tof;

        public TargetInfo(TrcPose2d targetPose, AimInfo aimInfo, double tof)
        {
            this.targetPose = targetPose;
            this.aimInfo = aimInfo;
            this.tof = tof;
        }   //TargetInfo

        @Override
        public String toString()
        {
            return "(targetPose=" + targetPose + ", aimInfo=" + aimInfo + ", tof=" + tof + ")";
        }   //toString
    }   //class TargetInfo

    public interface TargetInfoSource
    {
        TargetInfo getTargetInfo(TrcPose2d targetPose);
    }   //interface TargetInfoSource

    public static class AimConvergenceState
    {
        public enum ExitReason
        {
            CONVERGED,
            DIVERGING,
            OSCILLATING,
            STAGNATED,
            MAX_ITERATIONS,
            SKIPPED_NO_MOTION
        }   //enum ExitReason

        public ExitReason exitReason = null;
        public int iterations = 0;
        public double startTof = 0.0;
        public double lastTof = 0.0;
        public double lastTofError = 0.0;
        public TrcPose2d lastCompensation = null;
        public double maxCompensationMag = 0.0;
        public double vRobotRadial = 0.0;
        public double vShooterRadial = 0.0;
        public double vEffective = 0.0;

        @Override
        public String toString()
        {
            return "exitReason=" + exitReason +
                   "\niterations=" + iterations +
                   "\nstartTof=" + startTof +
                   "\nlastTof=" + lastTof +
                   "\nlastTofError=" + lastTofError +
                   "\nlastCompensation=" + lastCompensation +
                   "\nmaxCompensationMag=" + maxCompensationMag +
                   "\nvRobotRadial=" + vRobotRadial +
                   "\nvShooterRadial=" + vShooterRadial +
                   "\nvEffective=" + vEffective + ")";
        }   //toString
    }   //class AimConvergenceState

    public static class TargetTrackingParams
    {
        public boolean trackFlywheelVel = false;
        public boolean trackTiltPos = false;
        public boolean trackPanPos = false;

        public TargetTrackingParams(boolean trackFlywheelVel, boolean trackTiltPos, boolean trackPanPos)
        {
            this.trackFlywheelVel = trackFlywheelVel;
            this.trackTiltPos = trackTiltPos;
            this.trackPanPos = trackPanPos;
        }   //TargetTrackingParams

        @Override
        public String toString()
        {
            return "(trackFlywheelVel=" + trackFlywheelVel +
                   ",trackTiltPos=" + trackTiltPos +
                   ",trackPanPos=" + trackPanPos + ")";
        }   //toString
    }   //class TargetTrackingParams

    private static class ShooterState
    {
        private boolean active = false;
        private TrcEvent shooterReadyEvent = null;
        private double shooterReadyTimeout = 0.0;
        private TrcEvent shootMotor1OnTargetEvent = null;
        private TrcEvent shootMotor2OnTargetEvent = null;
        private TrcEvent tiltOnTargetEvent = null;
        private TrcEvent panOnTargetEvent = null;
    }   //class ShooterState

    private final ShooterState shooterState = new ShooterState();
    private final AtomicReference<TargetTrackingParams> targetTrackingParams = new AtomicReference<>(null);

    public final TrcDbgTrace tracer;
    private final String instanceName;
    public final TrcMotor shootMotor1;
    public final TrcMotor shootMotor2;
    public final TrcMotor tiltMotor;
    private final PanTiltParams tiltParams;
    public final TrcMotor panMotor;
    private final PanTiltParams panParams;
    private final TrcTimer aimTimer;
    private final TrcTimer shootTimer;
    private final TrcTaskMgr.TaskObject targetTrackingTaskObj;

    private String currOwner = null;
    private TrcEvent completionEvent = null;
    private ShootOperation shootOp = null;
    private Object shootContext = null;
    private String shootOpOwner = null;
    private Double shootOffDelay = null;
    private Double maxShootMotor1MaxRPM = null;
    private Double maxShootMotor2MaxRPM = null;
    private AimInfoSource aimInfoSource = null;
    // Pan velocity, computed from the change in pan angle between target tracking loops.
    private static final double PAN_VEL_MAX_GAP = 0.2;     // in seconds
    private Double prevPanAngle = null;
    private double prevPanTime = 0.0;
    private volatile double panVelocity = 0.0;
    // Cleared once the pan motor turns out not to report velocity, then velocity is computed from the pan angle.
    private boolean panVelocityMeasured = true;
    // False: the pan and tilt motion profiles (if any) are suspended while they track a target (they move every loop,
    // and restarting a profile each loop only adds lag); presets and one-off aims still use them.
    private boolean motionProfileWhileTracking = false;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param instanceName specifies the hardware name.
     * @param shootMotor1 specifies the shoot motor 1 object.
     * @param shootMotor2 specifies the shoot motor 2 object, can be null for one-motor shooter.
     * @param tiltMotor specifies the tilt motor object, can be null if none.
     * @param tiltParams specifies the tilt parameters, null if no tilt motor.
     * @param panMotor specifies the pan motor object, can be null if none.
     * @param panParams specifies the pan parameters, null if no pan motor.
     */
    public TrcShooter(
        String instanceName, TrcMotor shootMotor1, TrcMotor shootMotor2, TrcMotor tiltMotor, PanTiltParams tiltParams,
        TrcMotor panMotor, PanTiltParams panParams)
    {
        this.tracer = new TrcDbgTrace();
        this.instanceName = instanceName;
        this.shootMotor1 = shootMotor1;
        this.shootMotor2 = shootMotor2;
        this.tiltMotor = tiltMotor;
        this.tiltParams = tiltParams;
        this.panMotor = panMotor;
        this.panParams = panParams;

        aimTimer = new TrcTimer(instanceName + ".aimTimer");
        shootTimer = new TrcTimer(instanceName + ".shootTimer");
        targetTrackingTaskObj = TrcTaskMgr.createTask(instanceName + ".targetTracking", this::targetTrackingTask);
    }   //TrcShooter

    /**
     * This method checks if the shooter is active.
     *
     * @return true if shooter is active, false otherwise.
     */
    public boolean isActive()
    {
        synchronized (shooterState)
        {
            return shooterState.active;
        }
    }   //isActive

    /**
     * This method is called when the shooter operation is finished or canceled.
     *
     * @param completed specifies true if the operation is completed, false if canceled.
     */
    private void finish(boolean completed)
    {
        synchronized (shooterState)
        {
            aimTimer.cancel();
            shootTimer.cancel();

            if (!completed)
            {
                // The operation was canceled, stop the shooter motor.
                stopShootMotors();
                if (tiltMotor != null)
                {
                    tiltMotor.cancel();
                }

                if (panMotor != null)
                {
                    panMotor.cancel();
                }
            }

            shootOp = null;
            shootContext = null;
            shootOpOwner = null;
            shootOffDelay = null;

            if (currOwner != null)
            {
                releaseExclusiveAccess(currOwner);
                currOwner = null;
            }

            if (completionEvent != null)
            {
                if (completed)
                {
                    completionEvent.signal();
                }
                else
                {
                    completionEvent.cancel();
                }
                completionEvent = null;
            }

            shooterState.active = false;
        }
    }   //finish

    /**
     * This method cancel a pending shooter operation if any.
     *
     * @param owner specifies the ID string of the caller for checking ownership, can be null if caller is not
     *        ownership aware.
     */
    public void cancel(String owner)
    {
        tracer.traceInfo(instanceName, "owner=" + owner);
        disableTargetTracking();
        if (validateOwnership(owner))
        {
            finish(false);
        }
    }   //cancel

    /**
     * This method cancel a pending shooter operation if any.
     */
    public void cancel()
    {
        cancel(null);
    }   //cancel

    /**
     * This method stops Target Tracking.
     */
    private void stopTargetTracking()
    {
        tracer.traceInfo(instanceName, "Stop TargetTracking.");
        if (panMotor != null) panMotor.cancel();
        if (tiltMotor != null) tiltMotor.cancel();
        stopShootMotors();
    }   //stopTargetTracking

    /**
     * This method is called periodically to perform target tracking.
     *
     * @param taskType specifies the type of task being run. This may be useful for handling multiple task types.
     * @param runMode specifies the competition mode (e.g. Autonomous, TeleOp, Test).
     * @param slowPeriodicLoop specifies true if it is running the slow periodic loop on the main robot thread,
     *        false otherwise.
     */
    private void targetTrackingTask(TrcTaskMgr.TaskType taskType, TrcRobot.RunMode runMode, boolean slowPeriodicLoop)
    {
        // If targetTrackingTask is running, aimInfoSource should not be null.
        TargetTrackingParams trackingParams = targetTrackingParams.get();
        // Update the pan velocity before getting AimInfo, the AimInfo source may use it.
        updatePanVelocity();
        AimInfo aimInfo = aimInfoSource.getAimInfo();

        // Update aiming if available.
        if (aimInfo != null)
        {
            if (trackingParams.trackFlywheelVel &&
                (aimInfo.flywheel1RPM != null || aimInfo.flywheel2RPM != null))
            {
                setShootMotorRPM(aimInfo.flywheel1RPM, aimInfo.flywheel2RPM);
            }

            if (trackingParams.trackTiltPos && aimInfo.tiltAngle != null)
            {
                setTiltAngle(aimInfo.tiltAngle);
            }

            if (trackingParams.trackPanPos && aimInfo.panAngle != null)
            {
                setPanAngle(aimInfo.panAngle);
            }
        }

        synchronized (shooterState)
        {
            // Check for aiming ready (i.e. flywheel velocities, pan/tilt positions are all on-target) and signal
            // shooter ready event (or timed out).
            if (shooterState.shooterReadyEvent != null)
            {
                boolean timedOut = shooterState.shooterReadyTimeout > 0.0 &&
                                   TrcTimer.getCurrentTime() > shooterState.shooterReadyTimeout;
                if (timedOut ||
                    (shootMotor1 == null || shootMotor1.isVelocityOnTarget()) &&
                    (shootMotor2 == null || shootMotor2.isVelocityOnTarget()) &&
                    (panMotor == null || panMotor.isPositionOnTarget()) &&
                    (tiltMotor == null || tiltMotor.isPositionOnTarget()))
                {
                    // Signal and consume the event.
                    shooterState.shooterReadyEvent.signal();
                    shooterState.shooterReadyEvent = null;
                    shooterState.shooterReadyTimeout = 0.0;
                    tracer.traceInfo(
                        instanceName, "%s is %s: rpm1=%f/%f, rpm2=%f/%f, tilt=%f/%f, pan=%f/%f",
                        instanceName,
                        timedOut? "TimedOut": "Ready",
                        getShootMotor1RPM(), getShootMotor1TargetRPM(),
                        getShootMotor2RPM(), getShootMotor2TargetRPM(),
                        getTiltAngle(), getTiltAngleTarget(),
                        getPanAngle(), getPanAngleTarget());
                }
            }
        }
    }   //targetTrackingTask

    /**
     * This method sets whether the pan and tilt keep their motion profiles (TrcMotor.enableMotionProfile, if any)
     * while they track a target. Default is false: they follow the target with plain PID (its target moves every
     * loop, and restarting a profile each loop only adds lag); presets and one-off aims use the profiles. Applies
     * from the next enableTargetTracking.
     *
     * @param enabled specifies true to keep the profiles while tracking, false to suspend them.
     */
    public void setMotionProfileWhileTracking(boolean enabled)
    {
        motionProfileWhileTracking = enabled;
    }   //setMotionProfileWhileTracking

    /**
     * This method checks if Target Tracking is enabled.
     *
     * @return true if Target Tracking is enabled, false if disabled.
     */
    public boolean isTargetTrackingEnabled()
    {
        return targetTrackingParams.get() != null;
    }   //isTargetTrackingEnabled

    /**
     * This method enables Target Tracking.
     *
     * @param trackingParams specifies the target tracking parameters.
     * @param aimInfoSource specifies the method to call for getting AimInfo.
     */
    public void enableTargetTracking(TargetTrackingParams trackingParams, AimInfoSource aimInfoSource)
    {
        tracer.traceInfo(instanceName, "Enable TargetTracking (trackingParams=%s).", trackingParams);
        synchronized (shooterState)
        {
            // Cancel a pending aim/shoot operation if any, so it doesn't fight with Target Tracking.
            if (shooterState.active)
            {
                finish(false);
            }
        }
        // Stop whatever the new tracking mode doesn't track, otherwise it would hold its last target. Motors that
        // are tracked are left alone, so changing the tracking mode doesn't cause a glitch.
        if (!trackingParams.trackFlywheelVel) stopShootMotors();
        if (!trackingParams.trackTiltPos && tiltMotor != null) tiltMotor.cancel();
        if (!trackingParams.trackPanPos && panMotor != null) panMotor.cancel();
        // Tracked pan/tilt follow the target without their motion profile (unless motionProfileWhileTracking).
        if (tiltMotor != null)
        {
            tiltMotor.suspendMotionProfile(trackingParams.trackTiltPos && !motionProfileWhileTracking);
        }
        if (panMotor != null)
        {
            panMotor.suspendMotionProfile(trackingParams.trackPanPos && !motionProfileWhileTracking);
        }

        this.aimInfoSource = aimInfoSource;
        if (targetTrackingParams.getAndSet(trackingParams) == null)
        {
            // Tracking task was not enabled, enable it now.
            targetTrackingTaskObj.registerTask(TrcTaskMgr.TaskType.POST_PERIODIC_TASK);
        }
    }   //enableTargetTracking

    /**
     * This method disables Target Tracking.
     */
    public void disableTargetTracking()
    {
        TargetTrackingParams trackingParams = targetTrackingParams.getAndSet(null);
        if (trackingParams != null)
        {
            tracer.traceInfo(instanceName, "Disable Target Tracking.");
            stopTargetTracking();
            // Presets and one-off aims use the motion profiles again.
            if (tiltMotor != null) tiltMotor.suspendMotionProfile(false);
            if (panMotor != null) panMotor.suspendMotionProfile(false);
            targetTrackingTaskObj.unregisterTask();
            aimInfoSource = null;
            // Pan velocity is only updated while tracking, don't leave a stale value.
            prevPanAngle = null;
            panVelocity = 0.0;
        }
    }   //disableTargetTracking

    /**
     * This method returns the current Target Tracking parameters.
     *
     * @return target tracking parameters, null if Target Tracking is disabled.
     */
    public TargetTrackingParams getTargetTrackingParams()
    {
        return targetTrackingParams.get();
    }   //getTargetTrackingParams

    /**
     * This method adjusts a target pan angle so the turret reaches it without crossing its hard stops, using the pan
     * limits from the pan PanTiltParams and the current pan angle. See the other adjustPanAngleToAvoidCrossover for
     * the rules.
     *
     * @param targetPanAngle specifies the target pan angle in degrees.
     * @return adjusted pan angle in degrees, the target unchanged if there is no pan motor or pan params.
     */
    public double adjustPanAngleToAvoidCrossover(double targetPanAngle)
    {
        return panMotor != null && panParams != null?
            adjustPanAngleToAvoidCrossover(targetPanAngle, panParams.minPos, panParams.maxPos): targetPanAngle;
    }   //adjustPanAngleToAvoidCrossover

    /**
     * This method adjusts a target pan angle so the turret reaches it without crossing its hard stops. Of the angles
     * equivalent to the target (target + k*360) within the pan limits, it picks the one closest to the current pan
     * angle, so a turret with more than 360 degrees of travel doesn't swing the long way. If none is within the
     * limits, the target is in the dead zone between the hard stops and the turret goes to the nearer limit.
     *
     * @param targetPanAngle specifies the target pan angle in degrees.
     * @param minPanAngle specifies the lower limit of pan angle in degrees.
     * @param maxPanAngle specifies the upper limit of pan angle in degrees.
     * @return adjusted pan angle in degrees.
     */
    public double adjustPanAngleToAvoidCrossover(double targetPanAngle, double minPanAngle, double maxPanAngle)
    {
        Double currPanAngle = getPanAngle();
        // Without a current angle, prefer the equivalent angle closest to the target itself.
        double refAngle = currPanAngle != null? currPanAngle: targetPanAngle;
        int kMin = (int) Math.ceil((minPanAngle - targetPanAngle)/360.0);
        int kMax = (int) Math.floor((maxPanAngle - targetPanAngle)/360.0);
        double adjustedAngle;

        if (kMin <= kMax)
        {
            adjustedAngle = targetPanAngle + kMin*360.0;
            for (int k = kMin + 1; k <= kMax; k++)
            {
                double angle = targetPanAngle + k*360.0;
                if (Math.abs(angle - refAngle) < Math.abs(adjustedAngle - refAngle))
                {
                    adjustedAngle = angle;
                }
            }
        }
        else
        {
            // In the dead zone: the equivalent angle above maxPanAngle is between maxPanAngle and minPanAngle + 360.
            double deadZoneAngle = maxPanAngle + (((targetPanAngle - maxPanAngle)%360.0) + 360.0)%360.0;
            adjustedAngle =
                deadZoneAngle - maxPanAngle <= minPanAngle + 360.0 - deadZoneAngle? maxPanAngle: minPanAngle;
            tracer.traceDebug(
                instanceName, "Target %f in dead zone, going to the nearer limit %f.", targetPanAngle,
                adjustedAngle);
        }

        if (adjustedAngle != targetPanAngle)
        {
            tracer.traceDebug(
                instanceName, "Adjusted pan angle %f to %f (currPanAngle=%s).", targetPanAngle, adjustedAngle,
                currPanAngle);
        }

        return adjustedAngle;
    }   //adjustPanAngleToAvoidCrossover

    /**
     * This method enables power mode on the shoot motors. In power mode, it will do open-loop control of the
     * flywheel using percentage power of targetRPM/maxRPM. This is a failsafe mode in case the flywheel encoder
     * has malfunctioned.
     *
     * @param maxShootMotor1MaxRPM specifies maximum shoot motor RPM for enabling power mode,
     *        null for disabling power mode.
     * @param maxShootMotor2MaxRPM specifies maximum shoot motor RPM, null if motor 2 does not exist.
     */
    public void enablePowerShootMode(Double maxShootMotor1MaxRPM, Double maxShootMotor2MaxRPM)
    {
        this.maxShootMotor1MaxRPM = maxShootMotor1MaxRPM;
        this.maxShootMotor2MaxRPM = maxShootMotor2MaxRPM;
    }   //enablePowerShootMode

    /**
     * This method disables power mode on the shooter motors.
     */
    public void disablePowerShootMode()
    {
        this.maxShootMotor1MaxRPM = null;
        this.maxShootMotor2MaxRPM = null;
    }   //disablePowerShootMode

    /**
     * This method checks if the shoot motor power mode is enabled.
     *
     * @return true if power mode is enabled, false if disabled.
     */
    public boolean isPowerShootModeEnabled()
    {
        // Only need to check max velocity of motor 1. Max velocity of motor 2 could be null because it doesn't exist,
        // not because power mode is disabled.
        return maxShootMotor1MaxRPM != null;
    }   //isPowerShootModeEnabled

    /**
     * This method traces the shooter state for debugging, e.g. for plotting the flywheel velocity dip and recovery
     * when shooting: flywheel RPM, target RPM, power and bang-bang mode of each shoot motor, and angle, target and
     * power of the pan and tilt motors if present. It is up to the caller when to call it.
     *
     * @param label specifies the label to identify the caller.
     * @param extraInfo specifies additional info to append to the trace (e.g. balls remaining), null if none.
     */
    public void traceShooterState(String label, String extraInfo)
    {
        StringBuilder msg = new StringBuilder();

        msg.append(String.format(Locale.US, "ShooterDiag[%s] t=%.3f", label, TrcTimer.getCurrentTime()));
        appendFlywheelState(msg, "", shootMotor1, getShootMotor1RPM(), getShootMotor1TargetRPM());
        if (shootMotor2 != null)
        {
            appendFlywheelState(msg, "2", shootMotor2, getShootMotor2RPM(), getShootMotor2TargetRPM());
        }

        if (panMotor != null)
        {
            msg.append(String.format(
                Locale.US, ", pan=%.1f/%s, panPower=%.2f", getPanAngle(), getPanAngleTarget(), panMotor.getPower()));
        }

        if (tiltMotor != null)
        {
            msg.append(String.format(
                Locale.US, ", tilt=%.1f/%s, tiltPower=%.2f", getTiltAngle(), getTiltAngleTarget(),
                tiltMotor.getPower()));
        }

        if (extraInfo != null)
        {
            msg.append(", ").append(extraInfo);
        }

        tracer.traceInfo(instanceName, msg.toString());
    }   //traceShooterState

    /**
     * This method appends the state of a shoot motor to the shooter state trace.
     *
     * @param msg specifies the trace message to append to.
     * @param suffix specifies the field name suffix to identify the motor ("" for motor 1, "2" for motor 2).
     * @param motor specifies the shoot motor.
     * @param rpm specifies the motor RPM.
     * @param targetRpm specifies the motor target RPM.
     */
    private void appendFlywheelState(StringBuilder msg, String suffix, TrcMotor motor, Double rpm, Double targetRpm)
    {
        TrcPidController velPidCtrl = motor.getVelocityPidController();

        msg.append(String.format(
            Locale.US, ", rpm%s=%.0f, targetRpm%s=%.0f, power%s=%.2f, bangBang%s=%s",
            suffix, rpm, suffix, targetRpm, suffix, motor.getPower(), suffix,
            velPidCtrl != null && velPidCtrl.isBangBangModeEnabled()));
    }   //appendFlywheelState

    //
    // Data log: high resolution recording of the shooter for post mortem analysis (e.g. flywheel dip and recovery).
    //

    // Seconds of samples the data log holds. Longer recordings keep the most recent samples.
    public static final double DEF_DATA_LOG_TIME = 20.0;
    // Keep recording this long after the flywheel turns off, to capture the coast-down.
    public static final double DEF_DATA_LOG_TAIL = 3.0;     // in seconds
    private TrcBufferLogger dataLogger = null;

    /**
     * This method returns the usual data log columns of this shooter: revs, rpm, targetRpm, power and bangBang of shoot
     * motor 1 (and of shoot motor 2 with a "2" suffix if present), tiltAngle, tiltTarget and tiltPower if there is a
     * tilt motor, panAngle, panTarget and panPower if there is a pan motor. Add season specific columns to these
     * and pass them to enableDataLog. The columns carry their units (rev, rpm, deg; powers and flags have none) for
     * the stream writer, so graphing tools label their axes.
     *
     * @return data log columns.
     */
    public TrcBufferLogger.Column[] getDataLogColumns()
    {
        ArrayList<TrcBufferLogger.Column> columns = new ArrayList<>();

        addFlywheelColumns(columns, "", shootMotor1);
        if (shootMotor2 != null)
        {
            addFlywheelColumns(columns, "2", shootMotor2);
        }

        if (tiltMotor != null)
        {
            columns.add(new TrcBufferLogger.Column("tiltAngle", "%.2f", "deg", tiltMotor::getPosition));
            columns.add(new TrcBufferLogger.Column("tiltTarget", "%.2f", "deg", tiltMotor::getPidTarget));
            columns.add(new TrcBufferLogger.Column("tiltPower", "%.2f", tiltMotor::getPower));
        }

        if (panMotor != null)
        {
            columns.add(new TrcBufferLogger.Column("panAngle", "%.2f", "deg", panMotor::getPosition));
            columns.add(new TrcBufferLogger.Column("panTarget", "%.2f", "deg", panMotor::getPidTarget));
            columns.add(new TrcBufferLogger.Column("panPower", "%.2f", panMotor::getPower));
        }

        return columns.toArray(new TrcBufferLogger.Column[0]);
    }   //getDataLogColumns

    /**
     * This method adds the data log columns of a shoot motor. Use differences of revs for velocity analysis: rpm is the
     * motor controller's velocity, which is quantized.
     *
     * @param columns specifies the list to add to.
     * @param suffix specifies the column name suffix ("" for motor 1, "2" for motor 2).
     * @param motor specifies the shoot motor.
     */
    private void addFlywheelColumns(ArrayList<TrcBufferLogger.Column> columns, String suffix, TrcMotor motor)
    {
        columns.add(new TrcBufferLogger.Column("revs" + suffix, "%.4f", "rev", motor::getPosition));
        columns.add(new TrcBufferLogger.Column("rpm" + suffix, "%.0f", "rpm", () -> motor.getVelocity()*60.0));
        columns.add(
            new TrcBufferLogger.Column("targetRpm" + suffix, "%.0f", "rpm", () -> motor.getPidTarget()*60.0));
        columns.add(new TrcBufferLogger.Column("power" + suffix, "%.2f", motor::getPower));
        columns.add(
            new TrcBufferLogger.Column(
                "bangBang" + suffix, "%.0f",
                () ->
                {
                    TrcPidController velPidCtrl = motor.getVelocityPidController();
                    return velPidCtrl != null && velPidCtrl.isBangBangModeEnabled()? 1.0: 0.0;
                }));
    }   //addFlywheelColumns

    /**
     * This method turns on the data log: it records the given columns while the flywheel is on (or the extra trigger
     * is true) plus DEF_DATA_LOG_TAIL, then dumps the recording to the trace log, or to a CSV file next to the trace
     * log file if it is long. Recording is on the IO thread with no formatting; dumping is on its own thread.
     *
     * @param extraTrigger specifies an additional condition to record (e.g. a shoot sequence is active), null if
     *        none.
     * @param columns specifies the columns, e.g. getDataLogColumns() plus season specific columns.
     */
    public void enableDataLog(BooleanSupplier extraTrigger, TrcBufferLogger.Column... columns)
    {
        disableDataLog();
        dataLogger = TrcBufferLogger.createByDuration(instanceName + "DataLog", DEF_DATA_LOG_TIME, columns);
        dataLogger.setAutoRecord(
            () -> getShootMotor1TargetRPM() > 0.0 || extraTrigger != null && extraTrigger.getAsBoolean(),
            DEF_DATA_LOG_TAIL);
        tracer.traceInfo(instanceName, "Data log enabled (%d columns).", columns.length);
    }   //enableDataLog

    /**
     * This method turns on the data log with the usual columns of this shooter (see getDataLogColumns), recording
     * while the flywheel is on.
     */
    public void enableDataLog()
    {
        enableDataLog(null, getDataLogColumns());
    }   //enableDataLog

    /**
     * This method turns off the data log. A recording in progress is discarded.
     */
    public void disableDataLog()
    {
        if (dataLogger != null)
        {
            dataLogger.setAutoRecord(null, 0.0);
            dataLogger.stop();
            dataLogger = null;
        }
    }   //disableDataLog

    //
    // SOTM Support.
    //

    private static final boolean COMPENSATE_ROBOT_ROTATION = true;
    private static final boolean COMPENSATE_TURRET_OFFSET = false;
    private static final boolean COMPENSATE_EXIT_VELOCITY = false;
    private static final double ROTATION_COMP_GAIN = COMPENSATE_TURRET_OFFSET? 1.0: 0.2;

    /**
     * This method compensates the TargetInfo by the motion of the robot.
     *
     * @param driveBase specifies the drive base object for getting drive base velocity.
     * @param turretOffsetX specifies the X offset of the turret from robot center.
     * @param turretOffsetY specifies the Y offset of the turret from robot center.
     * @param targetInfoSource specifies the method to call to recompute TargetInfo by current target pose.
     * @param targetInfo specifies the original TargetInfo.
     * @param dragCoeff specifies the drag coefficient.
     * @param tofErrorThreshold specifies the TimeOfFlight error threshold to terminate iterations.
     * @param maxIterations specifies the maximum number of iterations.
     * @param shooterExitDelay specifies the delay in seconds between when this method is called and the ball
     *        exits the shooter. TOF only accounts after the ball exits the shooter.
     * @return compensated Target Info.
     */
    public TargetInfo compensateRobotMotion(
        TrcDriveBase driveBase, double turretOffsetX, double turretOffsetY, TargetInfoSource targetInfoSource,
        TargetInfo targetInfo, double dragCoeff, double tofErrorThreshold, int maxIterations, double shooterExitDelay)
    {
        TargetInfo compensatedInfo = targetInfo;
        TrcPose2d robotVel = driveBase.getRobotVelocity();
        double omegaDeg = COMPENSATE_ROBOT_ROTATION? driveBase.getTurnRate(): 0.0;
        AimConvergenceState state = new AimConvergenceState();
        state.startTof = targetInfo.tof;
        // Only compensate if robot is moving linearly or rotating
        if (Math.hypot(robotVel.x, robotVel.y) > 0.01 || Math.abs(omegaDeg) > 1.0)
        {
            TrcPose2d origTargetPose = targetInfo.targetPose;
            double tof = targetInfo.tof;

            state.lastTofError = Double.NaN;
            maxIterations = Math.min(maxIterations, 12);
            for (int i = 0; i < maxIterations; i++)
            {
                double totalTime = tof + shooterExitDelay;
                double dx = robotVel.x * totalTime;
                double dy = robotVel.y * totalTime;
                double dthetaDeg = ROTATION_COMP_GAIN * omegaDeg * totalTime;
                TrcPose2d compensation = new TrcPose2d(-dx, -dy, -dthetaDeg);
                TrcPose2d adjustedPose;

                // Rotate point (origX, origY) by -dtheta (counter the robot's counter-clockwise rotation)
                double dthetaRad = -Math.toRadians(dthetaDeg);
                double cosTheta = Math.cos(dthetaRad);
                double sinTheta = Math.sin(dthetaRad);
                double rotatedX = origTargetPose.x * cosTheta - origTargetPose.y * sinTheta;
                double rotatedY = origTargetPose.x * sinTheta + origTargetPose.y * cosTheta;
                // Compute motion-compensated target.
                adjustedPose = new TrcPose2d(rotatedX - dx, rotatedY - dy, 0.0);

                compensatedInfo = targetInfoSource.getTargetInfo(adjustedPose);
                state.lastCompensation = compensation;

                double adjustedTof;
                double distance = Math.hypot(adjustedPose.x, adjustedPose.y);

                if (COMPENSATE_TURRET_OFFSET)
                {
                    double dirX = adjustedPose.x / distance;
                    double dirY = adjustedPose.y / distance;
                    // Tangential velocity due to robot rotation at the turret location
                    double omegaRadPerSec = Math.toRadians(omegaDeg);
                    // omega x r with omega counter-clockwise positive: (-omega*ry, omega*rx).
                    double vTangX = -omegaRadPerSec * turretOffsetY;
                    double vTangY =  omegaRadPerSec * turretOffsetX;
                    double effectiveVx = robotVel.x + vTangX;
                    double effectiveVy = robotVel.y + vTangY;
                    state.vRobotRadial = effectiveVx * dirX + effectiveVy * dirY;
                }
                else
                {
                    state.vRobotRadial = 0.0;
                }

                if (COMPENSATE_EXIT_VELOCITY)
                {
                    double hoodDeg = compensatedInfo.aimInfo.tiltAngle;
                    double vExit = getExitVelocity(compensatedInfo.aimInfo.flywheel1RPM, hoodDeg);
                    // 0° hood = vertical.
                    double launchAngleRad = Math.toRadians(90.0 - hoodDeg);
                    // horizontal component toward target
                    state.vShooterRadial = vExit * Math.cos(launchAngleRad);
                }
                else
                {
                    // Fallback: use average speed implied by the table
                    state.vShooterRadial = distance / compensatedInfo.tof;
                }
                // Effective closing speed = shooter contribution + robot contribution
                state.vEffective = state.vShooterRadial + state.vRobotRadial;
                // Clamp to prevent negative or near-zero speed (physics sanity)
                state.vEffective = Math.max(state.vEffective, 0.5);

                if (dragCoeff < 1e-6)
                {
                    adjustedTof = distance / state.vEffective;
                }
                else
                {
                    double ratio = 1.0 - (distance * dragCoeff / state.vEffective);
                    ratio = Math.max(ratio, 1e-6);
                    adjustedTof = -Math.log(ratio) / dragCoeff;
                }
                // Convergence check.
                double tofError = adjustedTof - tof;
                double absTofError = Math.abs(tofError);
                if (absTofError <= tofErrorThreshold)
                {
                    state.exitReason = AimConvergenceState.ExitReason.CONVERGED;
                }
                else if (!Double.isNaN(state.lastTofError))
                {
                    if (absTofError > Math.abs(state.lastTofError) * 1.15)
                    {
                        state.exitReason = AimConvergenceState.ExitReason.DIVERGING;
                    }
                    else if (Math.signum(tofError) != Math.signum(state.lastTofError) &&
                             absTofError > tofErrorThreshold * 2.0)
                    {
                        state.exitReason = AimConvergenceState.ExitReason.OSCILLATING;
                    }
                    else if (absTofError < 1e-3 && i >= 2)
                    {
                        state.exitReason = AimConvergenceState.ExitReason.STAGNATED;
                    }
                }
                state.lastTof = adjustedTof;
                state.lastTofError = tofError;
                tof = adjustedTof;

                double compensationMag = Math.hypot(state.lastCompensation.x, state.lastCompensation.y);
                if (compensationMag > state.maxCompensationMag)
                {
                    state.maxCompensationMag = compensationMag;
                }

                state.iterations = i + 1;
                if (state.exitReason != null)
                {
                    break;
                }
            }

            if (state.exitReason == null)
            {
                state.exitReason = AimConvergenceState.ExitReason.MAX_ITERATIONS;
            }
        }
        else
        {
            state.exitReason = AimConvergenceState.ExitReason.SKIPPED_NO_MOTION;
        }

        tracer.traceDebug(
            instanceName, "robotVel=%s, omegaDeg=%f\nAimConvergenceState=%s", robotVel, omegaDeg, state);
        return compensatedInfo;
    }   //compensateRobotMotion

    /**
     * This method computes the exit velocity from the given flywheel RPM and tiltAngle.
     *
     * @param flywheelRPM specifies the flywheel RPM.
     * @param tiltAngle specifies the tilt angle in degrees from vertical.
     * @return exit velocity in inches/sec.
     */
    private double getExitVelocity(double flywheelRPM, double tiltAngle)
    {
        return 0.025 * flywheelRPM + 1.5 * tiltAngle - 50;
    }   //getExitVelocity

    /**
     * This method monitors for the shooter finished aiming the target and will signal the given event.
     *
     * @param event specifies the event to signal when aiming is on-target.
     * @param timeout specifies timeout in seconds.
     */
    public void monitorShooterReady(TrcEvent event, double timeout)
    {
        synchronized (shooterState)
        {
            event.clear();
            shooterState.shooterReadyEvent = event;
            shooterState.shooterReadyTimeout = timeout > 0.0? TrcTimer.getCurrentTime() + timeout: 0.0;
        }
    }   //monitorShooterReady

    /**
     * This method cancels a previous call to monitorShooterReady.
     */
    public void cancelShooterMonitor()
    {
        synchronized (shooterState)
        {
            shooterState.shooterReadyEvent = null;
            shooterState.shooterReadyTimeout = 0.0;
        }
    }   //cancelShooterMonitor

    /**
     * This method sets the shoot velocity and the tilt/pan angles if tilt/pan exist. This method is asynchronous.
     * When both shoot velocities and tilt/pan positions have reached target and if shoot method is provided, it will
     * shoot and signal an event if provided.
     *
     * @param owner specifies the owner that acquired the subsystem ownerships, null if no ownership required.
     * @param flywheel1RPM specifies flywheel 1 RPM, can be null if not provided.
     * @param flywheel2RPM specifies flywheel 2 RPM, can be null if not provided.
     * @param panAngle specifies pan angle, can be null if not provided.
     * @param tiltAngle specifies tilt angle, can be null if not provided.
     * @param event specifies an event to signal when both reached target, can be null if not provided.
     * @param timeout specifies maximum timeout period, can be zero if no timeout.
     * @param shootOp specifies the shoot method, can be null if aim only.
     * @param shootContext specifies the context object passed to the ShootOp method.
     * @param shootOffDelay specifies the delay in seconds to turn off shooter after shooting, or zero if no delay
     *        (turn off immediately), only applicable if shootOp is not null. Can also be null if keeping the shooter
     *        on.
     */
    public void aimShooter(
        String owner, Double flywheel1RPM, Double flywheel2RPM, Double panAngle, Double tiltAngle, TrcEvent event,
        double timeout, ShootOperation shootOp, Object shootContext, Double shootOffDelay)
    {
        tracer.traceDebug(
            instanceName,
            "owner=" + owner +
            ", currOwner=" + getCurrentOwner() +
            ", flywheel1RPM=" + flywheel1RPM +
            ", flywheel2RPM=" + flywheel2RPM +
            ", panAngle=" + panAngle +
            ", tiltAngle=" + tiltAngle +
            ", event=" + event +
            ", timeout=" + timeout +
            ", aimOnly=" + (shootOp == null) +
            ", shootOffDelay=" + shootOffDelay);
        // Caller specifies an owner but has not acquired ownership, let's acquire ownership on its behalf.
        if (owner != null && !hasOwnership(owner) && acquireExclusiveAccess(owner))
        {
            currOwner = owner;
        }

        if (validateOwnership(owner))
        {
            synchronized (shooterState)
            {
                // This operation replaces the previous one if there is one.
                aimTimer.cancel();
                shootTimer.cancel();
                if (completionEvent != null)
                {
                    completionEvent.cancel();
                }

                if (event != null)
                {
                    event.clear();
                }
                this.completionEvent = event;
                this.shootOp = shootOp;
                this.shootContext = shootContext;
                this.shootOpOwner = shootOp != null ? owner : null;
                this.shootOffDelay = shootOffDelay;

                if (flywheel1RPM != null)
                {
                    if (maxShootMotor1MaxRPM != null)
                    {
                        // Shoot motor is in power mode.
                        shooterState.shootMotor1OnTargetEvent = null;
                        shootMotor1.setPower(TrcUtil.clipRange(flywheel1RPM/maxShootMotor1MaxRPM));
                    }
                    else
                    {
                        // Shoot motor is in velocity mode.
                        shooterState.shootMotor1OnTargetEvent = new TrcEvent(instanceName + ".shootMotor1OnTarget");
                        shooterState.shootMotor1OnTargetEvent.setCallback(this::onTarget, null);
                        shootMotor1.setVelocity(0.0, flywheel1RPM/60.0, 0.0, shooterState.shootMotor1OnTargetEvent);
                    }
                }
                else
                {
                    shooterState.shootMotor1OnTargetEvent = null;
                }

                if (flywheel2RPM != null && shootMotor2 != null)
                {
                    if (maxShootMotor2MaxRPM != null)
                    {
                        shooterState.shootMotor2OnTargetEvent = null;
                        shootMotor2.setPower(TrcUtil.clipRange(flywheel2RPM/maxShootMotor2MaxRPM));
                    }
                    else
                    {
                        shooterState.shootMotor2OnTargetEvent = new TrcEvent(instanceName + ".shootMotor2OnTarget");
                        shooterState.shootMotor2OnTargetEvent.setCallback(this::onTarget, null);
                        shootMotor2.setVelocity(0.0, flywheel2RPM/60.0, 0.0, shooterState.shootMotor2OnTargetEvent);
                    }
                }
                else
                {
                    shooterState.shootMotor2OnTargetEvent = null;
                }

                if (tiltMotor != null && tiltAngle != null)
                {
                    shooterState.tiltOnTargetEvent = new TrcEvent(instanceName + ".tiltOnTarget");
                    shooterState.tiltOnTargetEvent.setCallback(this::onTarget, null);
                    tiltMotor.setPosition(0.0, tiltAngle, true, tiltParams.powerLimit, shooterState.tiltOnTargetEvent);
                }
                else
                {
                    shooterState.tiltOnTargetEvent = null;
                }

                if (panMotor != null && panAngle != null)
                {
                    shooterState.panOnTargetEvent = new TrcEvent(instanceName + ".panOnTarget");
                    shooterState.panOnTargetEvent.setCallback(this::onTarget, null);
                    panMotor.setPosition(0.0, panAngle, true, panParams.powerLimit, shooterState.panOnTargetEvent);
                }
                else
                {
                    shooterState.panOnTargetEvent = null;
                }

                if (timeout > 0.0)
                {
                    aimTimer.set(timeout, this::timedOut, false);
                }

                shooterState.active = true;
            }
        }
    }   //aimShooter

    /**
     * This method sets the shooter velocity and the tilt/pan angles if tilt/pan exist. This method is asynchronous.
     * When both shooter velocity and tilt/pan positions have reached target and if shoot method is provided, it will
     * shoot and signal an event if provided.
     *
     * @param owner specifies the owner that acquired the subsystem ownerships, null if no ownership required.
     * @param aimInfo specifies the AimInfo for aiming the target.
     * @param event specifies an event to signal when both reached target, can be null if not provided.
     * @param timeout specifies maximum timeout period, can be zero if no timeout.
     * @param shootOp specifies the shoot method, can be null if aim only.
     * @param shootContext specifies the context object passed to the ShootOp method.
     * @param shootOffDelay specifies the delay in seconds to turn off shooter after shooting, or zero if no delay
     *        (turn off immediately), only applicable if shootOp is not null. Can also be null if keeping the shooter
     *        on.
     */
    public void aimShooter(
        String owner, AimInfo aimInfo, TrcEvent event, double timeout, ShootOperation shootOp, Object shootContext,
        Double shootOffDelay)
    {
        aimShooter(
            owner, aimInfo.flywheel1RPM, aimInfo.flywheel2RPM, aimInfo.panAngle, aimInfo.tiltAngle, event, timeout,
            shootOp, shootContext, shootOffDelay);
    }   //aimShooter

    /**
     * This method sets the shooter velocity and the tilt/pan angles if tilt/pan exist. This method is asynchronous.
     * When both shooter velocity and tilt/pan positions have reached target and if shoot method is provided, it will
     * shoot and signal an event if provided.
     *
     * @param owner specifies the ID string of the caller for checking ownership, can be null if caller is not
     *        ownership aware.
     * @param aimInfo specifies the AimInfo for aiming the target.
     * @param event specifies an event to signal when both reached target, can be null if not provided.
     * @param timeout specifies maximum timeout period, can be zero if no timeout.
     */
    public void aimShooter(String owner, AimInfo aimInfo, TrcEvent event, double timeout)
    {
        aimShooter(owner, aimInfo, event, timeout, null, null, null);
    }   //aimShooter

    /**
     * This method sets the shooter velocity and the tilt/pan angles if tilt/pan exist. This method is asynchronous.
     * When both shooter velocity and tilt/pan positions have reached target and if shoot method is provided, it will
     * shoot and signal an event if provided.
     *
     * @param owner specifies the ID string of the caller for checking ownership, can be null if caller is not
     *        ownership aware.
     * @param aimInfo specifies the AimInfo for aiming the target.
     */
    public void aimShooter(String owner, AimInfo aimInfo)
    {
        aimShooter(owner, aimInfo, null, 0.0, null, null, null);
    }   //aimShooter

    /**
     * This method sets the shooter velocity and the tilt/pan angles if tilt/pan exist. This method is asynchronous.
     * When both shooter velocity and tilt/pan positions have reached target and if shoot method is provided, it will
     * shoot and signal an event if provided.
     *
     * @param aimInfo specifies the AimInfo for aiming the target.
     */
    public void aimShooter(AimInfo aimInfo)
    {
        aimShooter(null, aimInfo, null, 0.0, null, null, null);
    }   //aimShooter

    /**
     * This method is called when the shooter has reached target velocity or tilt/pan has reached target positions.
     *
     * @param context not used.
     * @param canceled specifies true if canceled.
     */
    private void onTarget(Object context, boolean canceled)
    {
        synchronized (shooterState)
        {
            tracer.traceDebug(
                instanceName,
                "canceled=" + canceled +
                ",shooter1Event=" + shooterState.shootMotor1OnTargetEvent +
                ",shooter2Event=" + shooterState.shootMotor2OnTargetEvent +
                ",tiltEvent=" + shooterState.tiltOnTargetEvent +
                ",panEvent=" + shooterState.panOnTargetEvent +
                ",aimOnly=" + (shootOp == null));
            if (!canceled)
            {
                if ((shooterState.shootMotor1OnTargetEvent == null ||
                     shooterState.shootMotor1OnTargetEvent.isSignaled()) &&
                    (shooterState.shootMotor2OnTargetEvent == null ||
                     shooterState.shootMotor2OnTargetEvent.isSignaled()) &&
                    (shooterState.tiltOnTargetEvent == null || shooterState.tiltOnTargetEvent.isSignaled()) &&
                    (shooterState.panOnTargetEvent == null || shooterState.panOnTargetEvent.isSignaled()))
                {
                    if (shootOp != null)
                    {
                        // If both shooter velocity and tilt/pan position have reached target, shoot.
                        TrcEvent shootCompletionEvent = new TrcEvent(instanceName + ".shootCompletionEvent");
                        shootCompletionEvent.setCallback(this::shootCompleted, null);
                        shootOp.shoot(shootOpOwner, shootCompletionEvent, shootContext);
                    }
                    else
                    {
                        finish(true);
                    }
                }
            }
        }
    }   //onTarget

    /**
     * This method is called when the object has been ejected from the shooter.
     *
     * @param context not used.
     * @param canceled specifies true if canceled.
     */
    private void shootCompleted(Object context, boolean canceled)
    {
        if (canceled)
        {
            tracer.traceInfo(instanceName, "Shoot canceled.");
            finish(false);
        }
        else if (shootOffDelay == null)
        {
            tracer.traceInfo(instanceName, "Shoot completed, keeping shooter motor running.");
            finish(true);
        }
        else if (shootOffDelay == 0.0)
        {
            tracer.traceInfo(instanceName, "Shoot completed, stop shooter motor.");
            stopShootMotors();
            finish(true);
        }
        else
        {
            tracer.traceInfo(
                instanceName, "Shoot completed, delay stopping shooter motor for " + shootOffDelay + "s.");
            // // Even if we have a shootOffDelay, don't delay signaling completion.
            // if (completionEvent != null)
            // {
            //     completionEvent.signal();
            //     completionEvent = null;
            // }
            shootTimer.set(shootOffDelay, this::timedOut, true);
        }
    }   //shootCompleted

    /**
     * This method is called if the shooter operation has timed out.
     *
     * @param context specifies true for shoot off timeout, false for operation timeout.
     * @param canceled specifies true if the operation was finished or replaced before the timeout.
     */
    private void timedOut(Object context, boolean canceled)
    {
        if (!canceled)
        {
            Boolean completion = (Boolean) context;
            tracer.traceInfo(instanceName, "Timed out: completion=" + completion);
            // Either the operation was timed out or there was a shootOffDelay.
            // Either way, we will turn off the shoot motor.
            stopShootMotors();
            finish(completion);
        }
    }   //timedOut

    //
    // Shooter motor methods.
    //

    /**
     * This method returns the shoot motor 1 object.
     *
     * @return shoot motor 1.
     */
    public TrcMotor getShootMotor1()
    {
        return shootMotor1;
    }   //getShootMotor1

    /**
     * This method returns the shoot motor 2 object if any.
     *
     * @return shoot motor 2, null if none.
     */
    public TrcMotor getShootMotor2()
    {
        return shootMotor2 != null? shootMotor2: shootMotor1.getFollower(0);
    }   //getShootMotor2

    /**
     * This method returns the shoot motor 1 power.
     *
     * @return shoot motor 1 power.
     */
    public double getShootMotor1Power()
    {
        return shootMotor1.getPower();
    }   //getShootMotor1Power

    /**
     * This method returns the shoot motor 2 power if any.
     *
     * @return shoot motor 2 power, null if none.
     */
    public Double getShootMotor2Power()
    {
        TrcMotor motor2 = getShootMotor2();
        return motor2 != null? motor2.getPower(): null;
    }   //getShootMotor2Power

    /**
     * This method returns the shoot motor 1 current.
     *
     * @return shoot motor 1 current.
     */
    public double getShootMotor1Current()
    {
        return shootMotor1.getCurrent();
    }   //getShootMotor1Current

    /**
     * This method returns the shoot motor 2 current if any.
     *
     * @return shoot motor 2 current, null if none.
     */
    public Double getShootMotor2Current()
    {
        TrcMotor motor2 = getShootMotor2();
        return motor2 != null? motor2.getCurrent(): null;
    }   //getShootMotor2Current

    /**
     * This method returns the shoot motor 1 current velocity.
     *
     * @return shoot motor 1 current velocity in revolutions per second.
     */
    public double getShootMotor1Velocity()
    {
        return shootMotor1.getVelocity();
    }   //getShootMotor1Velocity

    /**
     * This method returns the shoot motor 1 current RPM.
     *
     * @return shoot motor 1 current velocity in RPM.
     */
    public double getShootMotor1RPM()
    {
        return shootMotor1.getVelocity() * 60.0;
    }   //getShootMotor1RPM

    /**
     * This method returns the shoot motor 2 current velocity if any.
     *
     * @return shoot motor 2 current velocity in revolutions per second, null if none.
     */
    public Double getShootMotor2Velocity()
    {
        TrcMotor motor2 = getShootMotor2();
        return motor2 != null? motor2.getVelocity(): null;
    }   //getShootMotor2Velocity

    /**
     * This method returns the shoot motor 2 current RPM if any.
     *
     * @return shoot motor 2 current velocity in RPM, null if none.
     */
    public Double getShootMotor2RPM()
    {
        TrcMotor motor2 = getShootMotor2();
        return motor2 != null? motor2.getVelocity() * 60.0: null;
    }   //getShootMotor2RPM

    /**
     * This method returns the shoot motor 1 current target velocity.
     *
     * @return shoot motor 1 current target velocity in revolutions per second.
     */
    public double getShootMotor1TargetVelocity()
    {
        return shootMotor1.getPidTarget();
    }   //getShootMotor1TargetVelocity

    /**
     * This method returns the shoot motor 1 current target RPM.
     *
     * @return shoot motor 1 current target velocity in RPM.
     */
    public double getShootMotor1TargetRPM()
    {
        return shootMotor1.getPidTarget() * 60.0;
    }   //getShootMotor1TargetRPM

    /**
     * This method returns the shoot motor 2 current target velocity if any.
     *
     * @return shoot motor 2 current target velocity in revolutions per second, 0.0 if none.
     */
    public double getShootMotor2TargetVelocity()
    {
        TrcMotor motor2 = getShootMotor2();
        return motor2 != null? motor2.getPidTarget(): 0.0;
    }   //getShootMotor2TargetVelocity

    /**
     * This method returns the shoot motor 2 current target RPM if any.
     *
     * @return shoot motor 2 current target velocity in RPM, 0.0 if none.
     */
    public double getShootMotor2TargetRPM()
    {
        TrcMotor motor2 = getShootMotor2();
        return motor2 != null? motor2.getPidTarget() * 60.0: 0.0;
    }   //getShootMotor2TargetRPM

    /**
     * This method sets the shoot motor velocity.
     *
     * @param flywheel1RPM specifies the motor 1 RPM.
     * @param flywheel2RPM specifies the motor 2 RPM, ignore if no motor 2.
     */
    public void setShootMotorRPM(Double flywheel1RPM, Double flywheel2RPM)
    {
        if (flywheel1RPM != null)
        {
            if (maxShootMotor1MaxRPM != null)
            {
                shootMotor1.setPower(TrcUtil.clipRange(flywheel1RPM/maxShootMotor1MaxRPM));
            }
            else
            {
                shootMotor1.setVelocity(null, 0.0, flywheel1RPM/60.0, 0.0, null);
            }
        }

        if (flywheel2RPM != null && shootMotor2 != null)
        {
            if (maxShootMotor2MaxRPM != null)
            {
                shootMotor2.setPower(TrcUtil.clipRange(flywheel2RPM/maxShootMotor2MaxRPM));
            }
            else
            {
                shootMotor2.setVelocity(null, 0.0, flywheel2RPM/60.0, 0.0, null);
            }
        }
    }   //setShootMotorRPM

    /**
     * This method sets the shoot motor velocities in RPM.
     *
     * @param velocity1 specifies the motor 1 velocity in rev/sec.
     * @param velocity2 specifies the motor 2 velocity in rev/sec, null if motor2 does not exist.
     */
    public void setShootMotorVelocity(Double velocity1, Double velocity2)
    {
        setShootMotorRPM(velocity1 != null? velocity1*60.0: null, velocity2 != null? velocity2*60.0: null);
    }   //setShootMotorVelocity

    /**
     * This method stops the shoot motors. Use this method instead of setting shoot velocity to zero because the shoot
     * motors will coast to a stop instead of stopping abruptly.
     */
    public void stopShootMotors()
    {
        shootMotor1.cancel();
        if (shootMotor2 != null)
        {
            shootMotor2.cancel();
        }
    }   //stopShootMotors

    //
    // Tilt motor methods.
    //

    /**
     * This method returns the tilt motor object if any.
     *
     * @return tilt motor, null if none.
     */
    public TrcMotor getTiltMotor()
    {
        return tiltMotor;
    }   //getTiltMotor

    /**
     * This method returns the current absolute tilt angle from horizontal if any.
     *
     * @return current tilt angle in degrees, null if no tilt motor.
     */
    public Double getTiltAngle()
    {
        return tiltMotor != null? tiltMotor.getPosition(): null;
    }   //getTiltAngle

    /**
     * This method returns the current absolute tilt angle target from horizontal if any.
     *
     * @return current tilt angle target in degrees, null if no tilt motor.
     */
    public Double getTiltAngleTarget()
    {
        return tiltMotor != null? tiltMotor.getPidTarget(): null;
    }   //getTiltAngleTarget

    /**
     * This method sets the tilt angle.
     *
     * @param owner specifies the ID string of the caller for checking ownership, can be null if caller is not
     *        ownership aware.
     * @param angle specifies the tilt absolute angle from horizontal in degrees (horizontal is 0-degree).
     * @param completionEvent specifies the event to signal when tilt reached target angle, can be null if not
     *        provided.
     * @param timeout specifies timeout in seconds in case PID control cannot reach target.
     */
    public void setTiltAngle(String owner, double angle, TrcEvent completionEvent, double timeout)
    {
        if (tiltMotor != null)
        {
            tiltMotor.setPosition(owner, 0.0, angle, true, tiltParams.powerLimit, completionEvent, timeout);
        }
    }   //setTiltAngle

    /**
     * This method sets the tilt angle.
     *
     * @param angle specifies the tilt absolute angle from horizontal in degrees (horizontal is 0-degree).
     * @param completionEvent specifies the event to signal when tilt reached target angle, can be null if not
     *        provided.
     * @param timeout specifies timeout in seconds in case PID control cannot reach target.
     */
    public void setTiltAngle(double angle, TrcEvent completionEvent, double timeout)
    {
        setTiltAngle(null, angle, completionEvent, timeout);
    }   //setTiltAngle

    /**
     * This method sets the tilt angle.
     *
     * @param owner specifies the ID string of the caller for checking ownership, can be null if caller is not
     *        ownership aware.
     * @param angle specifies the tilt absolute angle from horizontal in degrees (horizontal is 0-degree).
     */
    public void setTiltAngle(String owner, double angle)
    {
        setTiltAngle(owner, angle, null, 0.0);
    }   //setTiltAngle

    /**
     * This method sets the tilt angle.
     *
     * @param angle specifies the tilt absolute angle from horizontal in degrees (horizontal is 0-degree).
     */
    public void setTiltAngle(double angle)
    {
        setTiltAngle(null, angle, null, 0.0);
    }   //setTiltAngle

    /**
     * This method returns the current applied tilt power duty cycle (in the range of -1 to 1) if any.
     *
     * @return current tilt power, null if no tilt motor.
     */
    public Double getTiltPower()
    {
        return tiltMotor != null? tiltMotor.getPower(): null;
    }   //getTiltPower

    /**
     * This method moves tilt up and down with the specified power. It is typically used by TeleOp to control
     * tilting by a joystick value in manual override mode.
     *
     * @param owner specifies the ID string of the caller for checking ownership, can be null if caller is not
     *        ownership aware.
     * @param power specifies the power duty cycle used to move tilt (in the range of -1 to 1).
     */
    public void setTiltPower(String owner, double power)
    {
        // Nobody should call setTiltPower if TargetTracking is enabled.
        if (tiltMotor != null && !isTargetTrackingEnabled())
        {
            tiltMotor.setPower(owner, 0.0, power, 0.0, null);;
        }
    }   //setTiltPower

    /**
     * This method moves tilt up and down with the specified power. It is typically used by TeleOp to control
     * tilting by a joystick value in manual override mode.
     *
     * @param power specifies the power duty cycle used to move tilt (in the range of -1 to 1).
     */
    public void setTiltPower(double power)
    {
        setTiltPower(null, power);
    }   //setTiltPower

    /**
     * This method moves tilt up and down with the specified power using PID control. It is typically used by
     * TeleOp to control tilting by a joystick value.
     *
     * @param owner specifies the owner ID to check if the caller has ownership of the motor.
     * @param power specifies the upper bound power of the motor.
     * @param powerLimit specifies the maximum power limit of the motor.
     * @param holdTarget specifies true to hold target when speed is set to 0, false otherwise.
     */
    public void setTiltPidPower(String owner, double power, double powerLimit, boolean holdTarget)
    {
        // Nobody should call setTiltPidPower if TargetTracking is enabled.
        if (tiltMotor != null && !isTargetTrackingEnabled())
        {
            tiltMotor.setPidPower(owner, power, powerLimit, tiltParams.minPos, tiltParams.maxPos, holdTarget);
        }
    }   //setTiltPidPower

    /**
     * This method moves tilt up and down with the specified power using PID control. It is typically used by
     * TeleOp to control tilting by a joystick value.
     *
     * @param power specifies the upper bound power of the motor.
     * @param powerLimit specifies the maximum power limit of the motor.
     * @param holdTarget specifies true to hold target when speed is set to 0, false otherwise.
     */
    public void setTiltPidPower(double power, double powerLimit, boolean holdTarget)
    {
        setTiltPidPower(null, power, powerLimit, holdTarget);
    }   //setTiltPidPower

    /**
     * This method checks if tilt's lower limit switch is active.
     *
     * @return true if active, false otherwise.
     */
    public boolean tiltLowerLimitSwitchActive()
    {
        return tiltMotor != null && tiltMotor.isLowerLimitSwitchActive();
    }   //tiltLowerLimitSwitchActive

    /**
     * This method checks if tilt's upper limit switch is active.
     *
     * @return true if active, false otherwise.
     */
    public boolean tiltUpperLimitSwitchActive()
    {
        return tiltMotor != null && tiltMotor.isUpperLimitSwitchActive();
    }   //tiltUpperLimitSwitchActive

    //
    // Pan motor methods.
    //

    /**
     * This method returns the pan motor object if any.
     *
     * @return pan motor, null if none.
     */
    public TrcMotor getPanMotor()
    {
        return panMotor;
    }   //getPanMotor

    /**
     * This method returns the current absolute pan angle if any.
     *
     * @return current pan angle in degrees, null if no pan motor.
     */
    public Double getPanAngle()
    {
        return panMotor != null? panMotor.getPosition(): null;
    }   //getPanAngle

    /**
     * This method returns the pan angular velocity. It is the pan motor velocity if the motor (or its external
     * encoder) reports velocity, otherwise it is computed from the change in pan angle between target tracking loops
     * (e.g. a CR servo with an analog absolute encoder). It is updated only while target tracking is enabled, and is
     * 0 otherwise.
     *
     * @return pan angular velocity in degrees per second, null if no pan motor.
     */
    public Double getPanVelocity()
    {
        return panMotor != null? panVelocity: null;
    }   //getPanVelocity

    /**
     * This method updates the pan angular velocity, from the pan motor if it reports velocity, otherwise from the
     * change in pan angle since the last call. It is called once per target tracking loop.
     */
    private void updatePanVelocity()
    {
        Double currAngle = getPanAngle();
        double currTime = TrcTimer.getNanoTime()/1_000_000_000.0;

        if (currAngle == null)
        {
            prevPanAngle = null;
            panVelocity = 0.0;
        }
        else
        {
            Double measuredVel = null;

            if (panVelocityMeasured)
            {
                try
                {
                    measuredVel = panMotor.getVelocity();
                }
                catch (UnsupportedOperationException e)
                {
                    panVelocityMeasured = false;
                    tracer.traceInfo(
                        instanceName, "Pan motor doesn't report velocity, computing it from the pan angle.");
                }
            }

            if (measuredVel != null)
            {
                panVelocity = measuredVel;
            }
            else
            {
                double deltaTime = currTime - prevPanTime;
                // Skip the first sample and samples after a long gap.
                panVelocity = prevPanAngle != null && deltaTime > 0.0 && deltaTime < PAN_VEL_MAX_GAP?
                    (currAngle - prevPanAngle)/deltaTime: 0.0;
            }
            prevPanAngle = currAngle;
            prevPanTime = currTime;
        }
    }   //updatePanVelocity

    /**
     * This method returns the current absolute pan angle target from horizontal if any.
     *
     * @return current pan angle target in degrees, null if no pan motor.
     */
    public Double getPanAngleTarget()
    {
        return panMotor != null? panMotor.getPidTarget(): null;
    }   //getPanAngleTarget

    /**
     * This method sets the pan angle.
     *
     * @param owner specifies the ID string of the caller for checking ownership, can be null if caller is not
     *        ownership aware.
     * @param angle specifies the pan absolute angle in degrees.
     * @param completionEvent specifies the event to signal when pan reached target angle, can be null if not
     *        provided.
     * @param timeout specifies timeout in seconds in case PID control cannot reach target.
     */
    public void setPanAngle(String owner, double angle, TrcEvent completionEvent, double timeout)
    {
        if (panMotor != null)
        {
            panMotor.setPosition(owner, 0.0, angle, true, panParams.powerLimit, completionEvent, timeout);
        }
    }   //setPanAngle

    /**
     * This method sets the pan angle.
     *
     * @param angle specifies the pan absolute angle in degrees.
     * @param completionEvent specifies the event to signal when pan reached target angle, can be null if not
     *        provided.
     * @param timeout specifies timeout in seconds in case PID control cannot reach target.
     */
    public void setPanAngle(double angle, TrcEvent completionEvent, double timeout)
    {
        setPanAngle(null, angle, completionEvent, timeout);
    }   //setPanAngle

    /**
     * This method sets the pan angle.
     *
     * @param owner specifies the ID string of the caller for checking ownership, can be null if caller is not
     *        ownership aware.
     * @param angle specifies the pan absolute angle in degrees.
     */
    public void setPanAngle(String owner, double angle)
    {
        setPanAngle(owner, angle, null, 0.0);
    }   //setPanAngle

    /**
     * This method sets the pan angle.
     *
     * @param angle specifies the pan absolute angle in degrees.
     */
    public void setPanAngle(double angle)
    {
        setPanAngle(null, angle, null, 0.0);
    }   //setPanAngle

    /**
     * This method returns the current applied pan power duty cycle (in the range of -1 to 1) if any.
     *
     * @return current pan power, null if no pan motor.
     */
    public Double getPanPower()
    {
        return panMotor != null? panMotor.getPower(): null;
    }   //getPanPower

    /**
     * This method moves pan left and right with the specified power. It is typically used by TeleOp to control
     * panning by a joystick value in manual override mode.
     *
     * @param owner specifies the ID string of the caller for checking ownership, can be null if caller is not
     *        ownership aware.
     * @param power specifies the power duty cycle used to move pan (in the range of -1 to 1).
     */
    public void setPanPower(String owner, double power)
    {
        // Nobody should call setPanPower if TargetTracking is enabled.
        if (panMotor != null && !isTargetTrackingEnabled())
        {
            panMotor.setPower(owner, 0.0, power, 0.0, null);;
        }
    }   //setPanPower

    /**
     * This method moves pan left and right with the specified power. It is typically used by TeleOp to control
     * panning by a joystick value in manual override mode.
     *
     * @param power specifies the power duty cycle used to move pan (in the range of -1 to 1).
     */
    public void setPanPower(double power)
    {
        setPanPower(null, power);
    }   //setPanPower

    /**
     * This method moves pan left and right with the specified power using PID control. It is typically used by
     * TeleOp to control panning by a joystick value.
     *
     * @param owner specifies the owner ID to check if the caller has ownership of the motor.
     * @param power specifies the upper bound power of the motor.
     * @param powerLimit specifies the maximum power limit of the motor.
     * @param holdTarget specifies true to hold target when speed is set to 0, false otherwise.
     */
    public void setPanPidPower(String owner, double power, double powerLimit, boolean holdTarget)
    {
        // Nobody should call setPanPidPower if TargetTracking is enabled.
        if (panMotor != null && !isTargetTrackingEnabled())
        {
            panMotor.setPidPower(owner, power, powerLimit, panParams.minPos, panParams.maxPos, holdTarget);
        }
    }   //setPanPidPower

    /**
     * This method moves pan left and right with the specified power using PID control. It is typically used by
     * TeleOp to control panning by a joystick value.
     *
     * @param power specifies the upper bound power of the motor.
     * @param powerLimit specifies the maximum power limit of the motor.
     * @param holdTarget specifies true to hold target when speed is set to 0, false otherwise.
     */
    public void setPanPidPower(double power, double powerLimit, boolean holdTarget)
    {
        setPanPidPower(null, power, powerLimit, holdTarget);
    }   //setPanPidPower

    /**
     * This method checks if pan's lower limit switch is active.
     *
     * @return true if active, false otherwise.
     */
    public boolean panLowerLimitSwitchActive()
    {
        return panMotor != null && panMotor.isLowerLimitSwitchActive();
    }   //panLowerLimitSwitchActive

    /**
     * This method checks if pan's upper limit switch is active.
     *
     * @return true if active, false otherwise.
     */
    public boolean panUpperLimitSwitchActive()
    {
        return panMotor != null && panMotor.isUpperLimitSwitchActive();
    }   //panUpperLimitSwitchActive

}   //class TrcShooter
