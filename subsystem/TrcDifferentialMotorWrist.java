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

package trclib.subsystem;

import java.util.Arrays;
import java.util.function.DoubleSupplier;

import trclib.controller.TrcPidController;
import trclib.controller.TrcTrapezoidProfile;
import trclib.dataprocessor.TrcUtil;
import trclib.motor.TrcMotor;
import trclib.robotcore.TrcDbgTrace;
import trclib.robotcore.TrcEvent;
import trclib.robotcore.TrcExclusiveSubsystem;
import trclib.robotcore.TrcPresets;
import trclib.robotcore.TrcRobot;
import trclib.robotcore.TrcTaskMgr;
import trclib.sensor.TrcAbsoluteEncoder;
import trclib.timer.TrcTimer;

/**
 * This class implements a platform independent Differential Motor Wrist Subsystem: a 2-DOF wrist (tilt and rotate)
 * driven by two motors through a differential (bevel gears). Both motors turning the same way tilt the wrist,
 * opposite ways rotate it. Unlike TrcDifferentialServoWrist, the motors are under closed-loop control (e.g. CR servos
 * with absolute encoders, or DC motors with encoders), so rotate is not limited by a servo's travel.
 * <p>
 * Kinematics: each motor's position is in wrist degrees (its position scale includes its gearing to the wrist, so a
 * pure tilt of 1 degree moves both motors by 1), zero at tilt 0 and rotate 0, with the motors' inversion set so that
 * positive power on both tilts up. Then tilt = (m1 + m2)/2 and rotate = rotateScale*(m1 - m2)/2 (rotateScale is the
 * bevel ratio between the motors and the rotate axis, 1.0 if a motor degree is a rotate degree), and the inverse is
 * m1 = tilt + rotate/rotateScale, m2 = tilt - rotate/rotateScale.
 * </p>
 * <p>
 * Control: the PID runs in tilt/rotate space, one TrcPidController per axis (with optional FeedForward and an optional
 * trapezoid motion profile per axis), and the two axis powers are mixed into motor powers: m1 = tiltPower +
 * rotatePower, m2 = tiltPower - rotatePower, both scaled down by the same factor if either exceeds 1 so the direction
 * of motion is kept. The motors are used as power outputs only (TrcMotor.setPower); their own PIDs are not used.
 * Rotate gains are in rotate-axis units (a rotate velocity needs rotateVelocity/rotateScale of motor velocity, which
 * the rotate gains absorb). Tilt can have a gravity term kG*cos(baseAngle + tilt - tiltHorizontal), where baseAngle
 * is the angle of the arm the wrist rides on (see WristParams.setTiltGravityComp); it assumes the end effector's
 * center of mass is on the rotate axis, so rotate has no gravity term.
 * </p>
 * <p>
 * Life cycle: construct with the two motors and WristParams. If the motors' positions come from absolute encoders
 * that must be read or synced first (WristParams.setPositionSyncRequired), the wrist refuses position control until
 * setPositionValid(true) (ftclib's FtcDifferentialMotorWrist.syncPosition does that). setPosition starts the control
 * task (OUTPUT_TASK), which moves both axes to their targets (following the motion profiles if configured), signals
 * the completion event once both are on target (or the timeout expires), then keeps holding until the next command.
 * setPower drives the axes open loop (with the gravity term), stopping an axis at its position limit. cancel stops
 * the control task and sets both motors to zero power.
 * </p>
 * <p>
 * With voltage gain (PidParams.setVoltageGainEnabled), the gains are in volts and the PID output is divided by the
 * battery voltage: don't also enable the motors' voltage compensation, or the battery is compensated twice.
 * </p>
 */
public class TrcDifferentialMotorWrist implements TrcExclusiveSubsystem
{
    /**
     * This class contains all the parameters of the Differential Motor Wrist.
     */
    public static class WristParams
    {
        private TrcMotor.PidParams tiltPidParams = null;
        private TrcMotor.PidParams rotatePidParams = null;
        private double rotateScale = 1.0;
        private double tiltGravityKG = 0.0;
        private double tiltHorizontalPos = 0.0;
        private DoubleSupplier baseAngleSupplier = null;
        private double tiltPosLowLimit = Double.NEGATIVE_INFINITY;
        private double tiltPosHighLimit = Double.POSITIVE_INFINITY;
        private double rotatePosLowLimit = Double.NEGATIVE_INFINITY;
        private double rotatePosHighLimit = Double.POSITIVE_INFINITY;
        private double tiltPowerLimit = 1.0;
        private double rotatePowerLimit = 1.0;
        private TrcTrapezoidProfile tiltProfile = null;
        private TrcTrapezoidProfile rotateProfile = null;
        private double presetTolerance = 0.0;
        private double[] tiltPosPresets = null;
        private double[] rotatePosPresets = null;
        private boolean positionSyncRequired = false;
        private Double encoderMaxSpeed = null;

        /**
         * This method returns the string format of the Params info.
         *
         * @return string format of the params info.
         */
        @Override
        public String toString()
        {
            return "(tiltPid=" + tiltPidParams +
                   ",rotatePid=" + rotatePidParams +
                   ",rotateScale=" + rotateScale +
                   ",tiltKG=" + tiltGravityKG +
                   ",tiltHorizontal=" + tiltHorizontalPos +
                   ",hasBaseAngle=" + (baseAngleSupplier != null) +
                   ",tiltLimits=" + tiltPosLowLimit + "/" + tiltPosHighLimit +
                   ",rotateLimits=" + rotatePosLowLimit + "/" + rotatePosHighLimit +
                   ",powerLimits=" + tiltPowerLimit + "/" + rotatePowerLimit +
                   ",tiltProfile=" + tiltProfile +
                   ",rotateProfile=" + rotateProfile +
                   ",presetTolerance=" + presetTolerance +
                   ",tiltPosPresets=" + Arrays.toString(tiltPosPresets) +
                   ",rotatePosPresets=" + Arrays.toString(rotatePosPresets) +
                   ",positionSyncRequired=" + positionSyncRequired +
                   ",encoderMaxSpeed=" + encoderMaxSpeed + ")";
        }   //toString

        /**
         * This method sets the tilt PID parameters (coefficients, FeedForward, tolerance, settling time, voltage gain,
         * hold deadband, static friction ramp, SQUID and integral reset; useSoftwarePid is ignored). Required for
         * position control.
         *
         * @param pidParams specifies the tilt PID parameters, in degrees of tilt.
         * @return this object for chaining.
         */
        public WristParams setTiltPidParams(TrcMotor.PidParams pidParams)
        {
            this.tiltPidParams = pidParams;
            return this;
        }   //setTiltPidParams

        /**
         * This method sets the rotate PID parameters (see setTiltPidParams). Required for position control.
         *
         * @param pidParams specifies the rotate PID parameters, in degrees of rotate.
         * @return this object for chaining.
         */
        public WristParams setRotatePidParams(TrcMotor.PidParams pidParams)
        {
            this.rotatePidParams = pidParams;
            return this;
        }   //setRotatePidParams

        /**
         * This method sets the rotate scale: rotate degrees per degree of (m1 - m2)/2, i.e. the bevel ratio between
         * the motors and the rotate axis. Default is 1.0.
         *
         * @param scale specifies the rotate scale (not zero).
         * @return this object for chaining.
         * @throws IllegalArgumentException if scale is zero.
         */
        public WristParams setRotateScale(double scale)
        {
            if (scale == 0.0)
            {
                throw new IllegalArgumentException("Rotate scale must not be zero.");
            }
            this.rotateScale = scale;
            return this;
        }   //setRotateScale

        /**
         * This method sets the tilt gravity compensation: kG*cos(baseAngle + tilt - tiltHorizontal) is added to the
         * tilt power, in position control, while holding and in power control. Default kG is 0 (none).
         *
         * @param kG specifies the power (or volts with voltage gain, as the tilt FeedForward) that holds the wrist
         *        horizontal against gravity.
         * @param tiltHorizontal specifies the tilt position in degrees that is horizontal when baseAngle is 0.
         * @param baseAngleSupplier specifies the method that returns the angle in degrees above horizontal of what
         *        the wrist is mounted on (e.g. () -> arm.getPosition() - ARM_HORIZONTAL_POS), null for a fixed mount
         *        (baseAngle 0).
         * @return this object for chaining.
         */
        public WristParams setTiltGravityComp(double kG, double tiltHorizontal, DoubleSupplier baseAngleSupplier)
        {
            this.tiltGravityKG = kG;
            this.tiltHorizontalPos = tiltHorizontal;
            this.baseAngleSupplier = baseAngleSupplier;
            return this;
        }   //setTiltGravityComp

        /**
         * This method sets the tilt and rotate position limits. Targets are clipped to them and power control stops
         * an axis at them. Default is no limits.
         *
         * @param tiltPosLowLimit specifies the tilt position low limit in degrees.
         * @param tiltPosHighLimit specifies the tilt position high limit in degrees.
         * @param rotatePosLowLimit specifies the rotate position low limit in degrees.
         * @param rotatePosHighLimit specifies the rotate position high limit in degrees.
         * @return this object for chaining.
         */
        public WristParams setPositionLimits(
            double tiltPosLowLimit, double tiltPosHighLimit, double rotatePosLowLimit, double rotatePosHighLimit)
        {
            this.tiltPosLowLimit = tiltPosLowLimit;
            this.tiltPosHighLimit = tiltPosHighLimit;
            this.rotatePosLowLimit = rotatePosLowLimit;
            this.rotatePosHighLimit = rotatePosHighLimit;
            return this;
        }   //setPositionLimits

        /**
         * This method sets the power limit of each axis (before mixing). Default is 1.0.
         *
         * @param tiltPowerLimit specifies the tilt power limit (0 to 1).
         * @param rotatePowerLimit specifies the rotate power limit (0 to 1).
         * @return this object for chaining.
         */
        public WristParams setPowerLimits(double tiltPowerLimit, double rotatePowerLimit)
        {
            this.tiltPowerLimit = Math.abs(tiltPowerLimit);
            this.rotatePowerLimit = Math.abs(rotatePowerLimit);
            return this;
        }   //setPowerLimits

        /**
         * This method enables the tilt trapezoid motion profile with the same limits in both directions and equal
         * acceleration and deceleration. Without a profile, a move is plain PID with the power limit.
         *
         * @param maxVelocity specifies the maximum tilt velocity in degrees per second.
         * @param maxAcceleration specifies the maximum tilt acceleration and deceleration in degrees per second
         *        squared.
         * @return this object for chaining.
         * @throws IllegalArgumentException if maxVelocity or maxAcceleration is not greater than 0.
         */
        public WristParams setTiltMotionProfile(double maxVelocity, double maxAcceleration)
        {
            return setTiltMotionProfile(new TrcTrapezoidProfile(maxVelocity, maxAcceleration));
        }   //setTiltMotionProfile

        /**
         * This method enables the tilt trapezoid motion profile with a configured profile, e.g. with a different
         * deceleration or direction-dependent limits (tilting down faster than up). The profile belongs to the wrist
         * from then on (one profile per wrist axis).
         *
         * @param profile specifies the tilt profile, in degrees.
         * @return this object for chaining.
         */
        public WristParams setTiltMotionProfile(TrcTrapezoidProfile profile)
        {
            this.tiltProfile = profile;
            return this;
        }   //setTiltMotionProfile

        /**
         * This method enables the rotate trapezoid motion profile with the same limits in both directions and equal
         * acceleration and deceleration (see setTiltMotionProfile).
         *
         * @param maxVelocity specifies the maximum rotate velocity in degrees per second.
         * @param maxAcceleration specifies the maximum rotate acceleration and deceleration in degrees per second
         *        squared.
         * @return this object for chaining.
         * @throws IllegalArgumentException if maxVelocity or maxAcceleration is not greater than 0.
         */
        public WristParams setRotateMotionProfile(double maxVelocity, double maxAcceleration)
        {
            return setRotateMotionProfile(new TrcTrapezoidProfile(maxVelocity, maxAcceleration));
        }   //setRotateMotionProfile

        /**
         * This method enables the rotate trapezoid motion profile with a configured profile (see
         * setTiltMotionProfile).
         *
         * @param profile specifies the rotate profile, in degrees.
         * @return this object for chaining.
         */
        public WristParams setRotateMotionProfile(TrcTrapezoidProfile profile)
        {
            this.rotateProfile = profile;
            return this;
        }   //setRotateMotionProfile

        /**
         * This method sets the position preset parameters for both tilt and rotate.
         *
         * @param presetTolerance specifies the preset tolerance in degrees.
         * @param tiltPosPresets specifies the tilt position preset array, null for none.
         * @param rotatePosPresets specifies the rotate position preset array, null for none.
         * @return this object for chaining.
         */
        public WristParams setPosPresets(double presetTolerance, double[] tiltPosPresets, double[] rotatePosPresets)
        {
            this.presetTolerance = presetTolerance;
            this.tiltPosPresets = tiltPosPresets;
            this.rotatePosPresets = rotatePosPresets;
            return this;
        }   //setPosPresets

        /**
         * This method specifies that the motor positions are not valid until synced (e.g. absolute encoders that read
         * 0 until powered, or that track turns from a known start pose): the wrist then refuses position control
         * until setPositionValid(true). Default is false (positions valid from the start).
         *
         * @param required specifies true if the positions must be synced before position control.
         * @return this object for chaining.
         */
        public WristParams setPositionSyncRequired(boolean required)
        {
            this.positionSyncRequired = required;
            return this;
        }   //setPositionSyncRequired

        /**
         * This method enables the glitch guard of the motors' absolute encoders that count turns (see
         * TrcWrapValueConverter.setMaxSpeed): an encoder reading 0 V for a moment then doesn't change the turn count.
         *
         * @param maxSpeed specifies the fastest an encoder can turn, in encoder revolutions per second, with margin
         *        (e.g. twice the top speed).
         * @return this object for chaining.
         */
        public WristParams setEncoderMaxSpeed(double maxSpeed)
        {
            this.encoderMaxSpeed = maxSpeed;
            return this;
        }   //setEncoderMaxSpeed

    }   //class WristParams

    /**
     * Specifies the control mode of the control task.
     */
    private enum ControlMode
    {
        Off,
        Power,
        Position
    }   //enum ControlMode

    /**
     * This class encapsulates the parameters of a (possibly delayed) wrist command.
     */
    private static class ActionParams
    {
        final ControlMode controlMode;
        final Double tiltValue;
        final Double rotateValue;
        final TrcEvent event;
        final double timeout;

        /**
         * Constructor: Creates an instance of the object.
         *
         * @param controlMode specifies the control mode of the command.
         * @param tiltValue specifies the tilt power or position, null to keep the tilt target (position only).
         * @param rotateValue specifies the rotate power or position, null to keep the rotate target (position only).
         * @param event specifies the completion event, null if none.
         * @param timeout specifies the timeout in seconds, 0 for none.
         */
        ActionParams(ControlMode controlMode, Double tiltValue, Double rotateValue, TrcEvent event, double timeout)
        {
            this.controlMode = controlMode;
            this.tiltValue = tiltValue;
            this.rotateValue = rotateValue;
            this.event = event;
            this.timeout = timeout;
        }   //ActionParams

        /**
         * This method returns the parameters in string form.
         *
         * @return parameters in string form.
         */
        @Override
        public String toString()
        {
            return "(mode=" + controlMode +
                   ",tilt=" + tiltValue +
                   ",rotate=" + rotateValue +
                   ",event=" + event +
                   ",timeout=" + timeout + ")";
        }   //toString

    }   //class ActionParams

    private static final double DEF_BATTERY_VOLTAGE = 12.0;

    public final TrcDbgTrace tracer;
    private final String instanceName;
    private final TrcMotor motor1, motor2;
    private final WristParams wristParams;
    private final TrcTimer delayTimer;
    private final TrcTaskMgr.TaskObject controlTaskObj;
    private final TrcPresets tiltPosPresets;
    private final TrcPresets rotatePosPresets;
    private final TrcPidController tiltPidCtrl;
    private final TrcPidController rotatePidCtrl;
    // Motion profiles, null if none.
    private final TrcTrapezoidProfile tiltProfile;
    private final TrcTrapezoidProfile rotateProfile;
    // Control state, guarded by synchronized (this): the control task runs on the output thread.
    private boolean positionValid;
    private ControlMode controlMode = ControlMode.Off;
    private double tiltCommand = 0.0;
    private double rotateCommand = 0.0;
    private double tiltTarget = 0.0;
    private double rotateTarget = 0.0;
    private double profileStartTime = 0.0;
    private boolean tiltInHoldDeadband = false;
    private boolean rotateInHoldDeadband = false;
    private TrcEvent completionEvent = null;
    private double expiredTime = 0.0;
    private double tiltPower = 0.0;
    private double rotatePower = 0.0;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param instanceName specifies the instance name.
     * @param motor1 specifies motor 1 (m1 = tilt + rotate/rotateScale).
     * @param motor2 specifies motor 2 (m2 = tilt - rotate/rotateScale).
     * @param wristParams specifies the wrist parameters.
     */
    public TrcDifferentialMotorWrist(String instanceName, TrcMotor motor1, TrcMotor motor2, WristParams wristParams)
    {
        this.tracer = new TrcDbgTrace();
        this.instanceName = instanceName;
        this.motor1 = motor1;
        this.motor2 = motor2;
        this.wristParams = wristParams;
        this.delayTimer = new TrcTimer(instanceName + ".delayTimer");
        this.controlTaskObj = TrcTaskMgr.createTask(instanceName + ".controlTask", this::controlTask);
        this.tiltPosPresets =
            wristParams.tiltPosPresets != null?
                new TrcPresets(
                    instanceName + ".tiltPosPresets", wristParams.presetTolerance, wristParams.tiltPosPresets):
                null;
        this.rotatePosPresets =
            wristParams.rotatePosPresets != null?
                new TrcPresets(
                    instanceName + ".rotatePosPresets", wristParams.presetTolerance, wristParams.rotatePosPresets):
                null;
        this.tiltPidCtrl =
            wristParams.tiltPidParams != null?
                createPidController(instanceName + ".tiltPidCtrl", wristParams.tiltPidParams, this::getTiltPosition):
                null;
        this.rotatePidCtrl =
            wristParams.rotatePidParams != null?
                createPidController(
                    instanceName + ".rotatePidCtrl", wristParams.rotatePidParams, this::getRotatePosition):
                null;
        this.tiltProfile = wristParams.tiltProfile;
        this.rotateProfile = wristParams.rotateProfile;
        this.positionValid = !wristParams.positionSyncRequired;
        if (wristParams.encoderMaxSpeed != null)
        {
            setEncoderMaxSpeed(motor1);
            setEncoderMaxSpeed(motor2);
        }
    }   //TrcDifferentialMotorWrist

    /**
     * This method enables the glitch guard of a motor's encoder if it is an absolute encoder that counts turns.
     *
     * @param motor specifies the motor.
     */
    private void setEncoderMaxSpeed(TrcMotor motor)
    {
        TrcAbsoluteEncoder encoder = getTurnCountingEncoder(motor);

        if (encoder != null)
        {
            encoder.setMaxSpeed(wristParams.encoderMaxSpeed);
        }
        else
        {
            tracer.traceWarn(instanceName, motor + ": no absolute encoder that counts turns, so no glitch guard.");
        }
    }   //setEncoderMaxSpeed

    /**
     * This method returns a motor's encoder if it is an absolute encoder that counts turns.
     *
     * @param motor specifies the motor.
     * @return the motor's absolute encoder, null if it has none or it doesn't count turns.
     */
    private static TrcAbsoluteEncoder getTurnCountingEncoder(TrcMotor motor)
    {
        return motor.getEncoder() instanceof TrcAbsoluteEncoder encoder && encoder.isTaskEnabled()? encoder: null;
    }   //getTurnCountingEncoder

    /**
     * This method syncs the wrist positions with the wrist at a known pose (its start pose, or e.g. stowed). Both
     * motors must have an absolute encoder. It wakes the motors (zero power), waits for each motor's position to be
     * valid and settled, sets the turn count of the encoders that have one so that the motor position matches the pose,
     * and marks the wrist position valid if all of it succeeded. Call it once during init, with the wrist at the pose.
     * It blocks for up to the sync timeout per motor.
     *
     * @param syncParams specifies the settling parameters and the minimum valid raw reading, null for the defaults.
     * @param tiltPos specifies the tilt position of the pose in degrees.
     * @param rotatePos specifies the rotate position of the pose in degrees.
     * @return true if the positions are valid, false otherwise (the wrist refuses position control).
     */
    public boolean syncPosition(TrcMotor.SyncParams syncParams, double tiltPos, double rotatePos)
    {
        // Wake the servos without moving them (an Axon encoder reads 0 V while its servo has no power).
        cancel();

        boolean valid = motor1.waitForValidPosition(syncParams) && motor2.waitForValidPosition(syncParams);

        if (valid)
        {
            syncEncoder(motor1, getMotor1Position(tiltPos, rotatePos));
            syncEncoder(motor2, getMotor2Position(tiltPos, rotatePos));
            tracer.traceInfo(
                instanceName, "Synced to tilt=%.2f, rotate=%.2f: m1=%.2f, m2=%.2f, tilt=%.2f, rotate=%.2f",
                tiltPos, rotatePos, motor1.getPosition(), motor2.getPosition(), getTiltPosition(),
                getRotatePosition());
        }
        else
        {
            tracer.traceErr(
                instanceName, "Wrist encoders not settled (no power or unplugged?): position control off.");
        }
        setPositionValid(valid);

        return valid;
    }   //syncPosition

    /**
     * This method sets the turn count of a motor's absolute encoder so that its position matches the expected one. A
     * motor with an encoder that doesn't count turns keeps its position.
     *
     * @param motor specifies the motor.
     * @param expectedPos specifies the expected motor position.
     */
    private static void syncEncoder(TrcMotor motor, double expectedPos)
    {
        TrcAbsoluteEncoder encoder = getTurnCountingEncoder(motor);

        if (encoder != null)
        {
            encoder.syncPosition(expectedPos);
        }
    }   //syncEncoder

    /**
     * This method creates an axis PID controller and applies the PID parameters to it.
     *
     * @param name specifies the name of the PID controller.
     * @param pidParams specifies the PID parameters.
     * @param pidInput specifies the method that returns the axis position.
     * @return created PID controller.
     */
    private static TrcPidController createPidController(
        String name, TrcMotor.PidParams pidParams, DoubleSupplier pidInput)
    {
        TrcPidController pidCtrl = new TrcPidController(name, pidParams.pidCoeffs, pidParams.ffCoeffs, pidInput);
        pidCtrl.setAbsoluteSetPoint(true);
        applyPidParams(pidCtrl, pidParams);
        return pidCtrl;
    }   //createPidController

    /**
     * This method applies PID parameters to an axis PID controller, as TrcMotor does for its position PID.
     *
     * @param pidCtrl specifies the PID controller.
     * @param pidParams specifies the PID parameters.
     */
    private static void applyPidParams(TrcPidController pidCtrl, TrcMotor.PidParams pidParams)
    {
        pidCtrl.setPidCoefficients(pidParams.pidCoeffs);
        pidCtrl.setFFCoefficients(pidParams.ffCoeffs);
        pidCtrl.setSquidModeEnabled(pidParams.enableSquid);
        pidCtrl.setResetIntegralOnSignChange(pidParams.enableIntegralReset);
        pidCtrl.setVoltageGainEnabled(pidParams.voltageGainEnabled);
        pidCtrl.setStaticFrictionWindow(
            pidParams.holdDeadband != null? pidParams.holdDeadband: 0.0,
            pidParams.staticFrictionRamp != null? pidParams.staticFrictionRamp: pidParams.pidTolerance);
    }   //applyPidParams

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
     * This method returns motor 1.
     *
     * @return motor 1.
     */
    public TrcMotor getMotor1()
    {
        return motor1;
    }   //getMotor1

    /**
     * This method returns motor 2.
     *
     * @return motor 2.
     */
    public TrcMotor getMotor2()
    {
        return motor2;
    }   //getMotor2

    /**
     * This method sets whether the motor positions are valid (see WristParams.setPositionSyncRequired). Setting it
     * invalid cancels the current operation.
     *
     * @param valid specifies true if the positions are valid, false otherwise.
     */
    public void setPositionValid(boolean valid)
    {
        tracer.traceInfo(instanceName, "positionValid=" + valid);
        synchronized (this)
        {
            positionValid = valid;
        }

        if (!valid)
        {
            stop();
        }
    }   //setPositionValid

    /**
     * This method checks if the motor positions are valid for position control.
     *
     * @return true if the positions are valid, false otherwise.
     */
    public synchronized boolean isPositionValid()
    {
        return positionValid;
    }   //isPositionValid

    /**
     * This method cancels the wrist operation: it stops the control task and sets both motors to zero power. A
     * pending completion event is canceled.
     *
     * @param owner specifies the owner ID to check if the caller has ownership of the subsystem.
     */
    public void cancel(String owner)
    {
        tracer.traceInfo(instanceName, "owner=" + owner);
        if (validateOwnership(owner))
        {
            stop();
        }
    }   //cancel

    /**
     * This method cancels the wrist operation (see cancel(owner)).
     */
    public void cancel()
    {
        cancel(null);
    }   //cancel

    /**
     * This method stops the wrist: no control, zero power, a pending delayed command and completion event canceled.
     */
    private void stop()
    {
        TrcEvent event;

        delayTimer.cancel();
        synchronized (this)
        {
            controlTaskObj.unregisterTask();
            controlMode = ControlMode.Off;
            tiltPower = rotatePower = 0.0;
            event = completionEvent;
            completionEvent = null;
        }
        motor1.setPower(0.0);
        motor2.setPower(0.0);

        if (event != null)
        {
            event.cancel();
        }
    }   //stop

    /**
     * This method drives the wrist open loop: the axis powers are mixed into the motor powers, the tilt gravity term
     * is added, and an axis is stopped at its position limit. It replaces any position control.
     *
     * @param owner specifies the owner ID to check if the caller has ownership of the subsystem.
     * @param delay specifies the delay in seconds before setting the power, 0 for no delay.
     * @param tiltPower specifies the tilt power (-1 to 1, clipped to the tilt power limit).
     * @param rotatePower specifies the rotate power (-1 to 1, clipped to the rotate power limit).
     */
    public void setPower(String owner, double delay, double tiltPower, double rotatePower)
    {
        tracer.traceDebug(
            instanceName, "owner=%s, delay=%.3f, tiltPower=%.3f, rotatePower=%.3f",
            owner, delay, tiltPower, rotatePower);
        if (validateOwnership(owner))
        {
            startAction(new ActionParams(ControlMode.Power, tiltPower, rotatePower, null, 0.0), delay);
        }
    }   //setPower

    /**
     * This method drives the wrist open loop (see setPower(owner, delay, tiltPower, rotatePower)).
     *
     * @param tiltPower specifies the tilt power (-1 to 1).
     * @param rotatePower specifies the rotate power (-1 to 1).
     */
    public void setPower(double tiltPower, double rotatePower)
    {
        setPower(null, 0.0, tiltPower, rotatePower);
    }   //setPower

    /**
     * This method moves the wrist to the tilt and rotate positions (clipped to the position limits) and holds them.
     * A null position keeps that axis' current target (its current position if the wrist was not in position
     * control). The completion event is signaled when both axes are on target, or when the timeout expires (the
     * wrist keeps holding either way).
     *
     * @param owner specifies the owner ID to check if the caller has ownership of the subsystem.
     * @param delay specifies the delay in seconds before moving, 0 for no delay.
     * @param tiltPos specifies the tilt position in degrees, null to keep the tilt target.
     * @param rotatePos specifies the rotate position in degrees, null to keep the rotate target.
     * @param completionEvent specifies the event to signal when done, null if none.
     * @param timeout specifies the timeout in seconds, 0 for none.
     */
    public void setPosition(
        String owner, double delay, Double tiltPos, Double rotatePos, TrcEvent completionEvent, double timeout)
    {
        tracer.traceDebug(
            instanceName, "owner=%s, delay=%.3f, tiltPos=%s, rotatePos=%s, event=%s, timeout=%.3f",
            owner, delay, tiltPos, rotatePos, completionEvent, timeout);
        if (completionEvent != null)
        {
            completionEvent.clear();
        }

        TrcEvent releaseOwnershipEvent = acquireOwnership(owner, completionEvent, tracer);
        if (releaseOwnershipEvent != null) completionEvent = releaseOwnershipEvent;

        if (validateOwnership(owner))
        {
            if (tiltPidCtrl == null || rotatePidCtrl == null)
            {
                throw new IllegalStateException(instanceName + ": position control needs tilt and rotate PID params.");
            }
            else if (!isPositionValid())
            {
                tracer.traceErr(instanceName, "Position not valid (not synced?): position control refused.");
                if (completionEvent != null)
                {
                    completionEvent.cancel();
                }
            }
            else
            {
                startAction(
                    new ActionParams(ControlMode.Position, tiltPos, rotatePos, completionEvent, timeout), delay);
            }
        }
    }   //setPosition

    /**
     * This method moves the wrist to the tilt and rotate positions and holds them (see setPosition with owner).
     *
     * @param delay specifies the delay in seconds before moving, 0 for no delay.
     * @param tiltPos specifies the tilt position in degrees, null to keep the tilt target.
     * @param rotatePos specifies the rotate position in degrees, null to keep the rotate target.
     * @param completionEvent specifies the event to signal when done, null if none.
     * @param timeout specifies the timeout in seconds, 0 for none.
     */
    public void setPosition(double delay, Double tiltPos, Double rotatePos, TrcEvent completionEvent, double timeout)
    {
        setPosition(null, delay, tiltPos, rotatePos, completionEvent, timeout);
    }   //setPosition

    /**
     * This method moves the wrist to the tilt and rotate positions and holds them (see setPosition with owner).
     *
     * @param tiltPos specifies the tilt position in degrees, null to keep the tilt target.
     * @param rotatePos specifies the rotate position in degrees, null to keep the rotate target.
     * @param completionEvent specifies the event to signal when done, null if none.
     * @param timeout specifies the timeout in seconds, 0 for none.
     */
    public void setPosition(Double tiltPos, Double rotatePos, TrcEvent completionEvent, double timeout)
    {
        setPosition(null, 0.0, tiltPos, rotatePos, completionEvent, timeout);
    }   //setPosition

    /**
     * This method moves the wrist to the tilt and rotate positions and holds them (see setPosition with owner).
     *
     * @param tiltPos specifies the tilt position in degrees, null to keep the tilt target.
     * @param rotatePos specifies the rotate position in degrees, null to keep the rotate target.
     */
    public void setPosition(Double tiltPos, Double rotatePos)
    {
        setPosition(null, 0.0, tiltPos, rotatePos, null, 0.0);
    }   //setPosition

    /**
     * This method starts a command, now or after a delay.
     *
     * @param actionParams specifies the command.
     * @param delay specifies the delay in seconds, 0 for none.
     */
    private void startAction(ActionParams actionParams, double delay)
    {
        delayTimer.cancel();
        if (delay > 0.0)
        {
            delayTimer.set(delay, this::performAction, actionParams);
        }
        else
        {
            performAction(actionParams, false);
        }
    }   //startAction

    /**
     * This method performs a command: it sets up the control state and makes sure the control task runs.
     *
     * @param context specifies the command (ActionParams).
     * @param canceled specifies true if the delay timer was canceled.
     */
    private void performAction(Object context, boolean canceled)
    {
        if (!canceled)
        {
            ActionParams actionParams = (ActionParams) context;
            TrcEvent prevEvent;

            tracer.traceDebug(instanceName, "actionParams=" + actionParams);
            synchronized (this)
            {
                prevEvent = completionEvent;
                completionEvent = null;
                if (actionParams.controlMode == ControlMode.Power)
                {
                    tiltCommand = actionParams.tiltValue;
                    rotateCommand = actionParams.rotateValue;
                }
                else
                {
                    startPositionControl(actionParams);
                }
                controlMode = actionParams.controlMode;
                controlTaskObj.registerTask(TrcTaskMgr.TaskType.OUTPUT_TASK);
            }
            // The new command replaces the previous one, which didn't finish.
            if (prevEvent != null && prevEvent != actionParams.event)
            {
                prevEvent.cancel();
            }
        }
    }   //performAction

    /**
     * This method sets up position control for new targets: the targets (a null axis keeps its target, or its
     * current position if not in position control), the motion profiles (from the current set points, so a target
     * change in the middle of a move stays smooth), the PID controllers, the completion event and the timeout.
     * Called with the lock held.
     *
     * @param actionParams specifies the position command.
     */
    private void startPositionControl(ActionParams actionParams)
    {
        double currTime = TrcTimer.getCurrentTime();
        double currTilt = getTiltPosition();
        double currRotate = getRotatePosition();
        boolean wasInPositionControl = controlMode == ControlMode.Position;
        // Profile time of the previous move (its set points are where the new profiles start).
        double prevProfileTime = currTime - profileStartTime;
        double tiltStart = currTilt, tiltStartVel = 0.0;
        double rotateStart = currRotate, rotateStartVel = 0.0;

        if (wasInPositionControl)
        {
            if (tiltProfile != null)
            {
                tiltStart = tiltProfile.getPosition(prevProfileTime);
                tiltStartVel = tiltProfile.getVelocity(prevProfileTime);
            }

            if (rotateProfile != null)
            {
                rotateStart = rotateProfile.getPosition(prevProfileTime);
                rotateStartVel = rotateProfile.getVelocity(prevProfileTime);
            }
        }
        else
        {
            tiltTarget = currTilt;
            rotateTarget = currRotate;
        }

        if (actionParams.tiltValue != null)
        {
            tiltTarget = TrcUtil.clipRange(
                actionParams.tiltValue, wristParams.tiltPosLowLimit, wristParams.tiltPosHighLimit);
        }

        if (actionParams.rotateValue != null)
        {
            rotateTarget = TrcUtil.clipRange(
                actionParams.rotateValue, wristParams.rotatePosLowLimit, wristParams.rotatePosHighLimit);
        }

        if (tiltProfile != null)
        {
            tiltProfile.start(tiltStart, tiltStartVel, tiltTarget);
        }

        if (rotateProfile != null)
        {
            rotateProfile.start(rotateStart, rotateStartVel, rotateTarget);
        }
        profileStartTime = currTime;
        // setTarget restarts the PID's derivative and integral, so the target step doesn't kick the D term.
        tiltPidCtrl.setTarget(tiltProfile != null? tiltStart: tiltTarget);
        rotatePidCtrl.setTarget(rotateProfile != null? rotateStart: rotateTarget);
        tiltInHoldDeadband = rotateInHoldDeadband = false;
        completionEvent = actionParams.event;
        expiredTime = actionParams.timeout > 0.0? currTime + actionParams.timeout: 0.0;
        tracer.traceDebug(
            instanceName, "tilt=%.2f->%.2f, rotate=%.2f->%.2f, tiltProfile=%s, rotateProfile=%s",
            currTilt, tiltTarget, currRotate, rotateTarget, tiltProfile, rotateProfile);
    }   //startPositionControl

    /**
     * This method runs the wrist control on every output loop while the wrist is in power or position control: it
     * reads the motors, computes the axis powers, mixes them into the motor powers and signals completion.
     *
     * @param taskType specifies the type of task being run.
     * @param runMode specifies the competition mode that is running.
     * @param slowPeriodicLoop specifies true if it is running the slow periodic loop on the main robot thread,
     *        false otherwise.
     */
    private void controlTask(TrcTaskMgr.TaskType taskType, TrcRobot.RunMode runMode, boolean slowPeriodicLoop)
    {
        TrcEvent event = null;
        double motor1Power, motor2Power;

        synchronized (this)
        {
            if (controlMode == ControlMode.Off)
            {
                // Stopped while this loop was waiting for the lock: stop leaves the motors at zero power.
                return;
            }

            double m1 = motor1.getPosition();
            double m2 = motor2.getPosition();
            double currTilt = getTiltPosition(m1, m2);
            double currRotate = getRotatePosition(m1, m2);

            if (controlMode == ControlMode.Position)
            {
                double profileTime = TrcTimer.getCurrentTime() - profileStartTime;
                boolean tiltOnTarget = false, rotateOnTarget = false;

                tiltPower = runAxisPid(tiltPidCtrl, tiltProfile, tiltTarget, currTilt, profileTime);
                if (tiltProfile == null || tiltProfile.isFinished(profileTime))
                {
                    tiltOnTarget = tiltPidCtrl.isOnTarget(
                        wristParams.tiltPidParams.pidTolerance, wristParams.tiltPidParams.pidSettling);
                    tiltInHoldDeadband = checkHoldDeadband(
                        tiltPidCtrl, wristParams.tiltPidParams, tiltInHoldDeadband, tiltOnTarget);
                    if (tiltInHoldDeadband)
                    {
                        tiltPower = 0.0;
                    }
                }

                rotatePower = runAxisPid(rotatePidCtrl, rotateProfile, rotateTarget, currRotate, profileTime);
                if (rotateProfile == null || rotateProfile.isFinished(profileTime))
                {
                    rotateOnTarget = rotatePidCtrl.isOnTarget(
                        wristParams.rotatePidParams.pidTolerance, wristParams.rotatePidParams.pidSettling);
                    rotateInHoldDeadband = checkHoldDeadband(
                        rotatePidCtrl, wristParams.rotatePidParams, rotateInHoldDeadband, rotateOnTarget);
                    if (rotateInHoldDeadband)
                    {
                        rotatePower = 0.0;
                    }
                }

                if (completionEvent != null)
                {
                    boolean expired = expiredTime > 0.0 && TrcTimer.getCurrentTime() >= expiredTime;

                    if (tiltOnTarget && rotateOnTarget || expired)
                    {
                        event = completionEvent;
                        completionEvent = null;
                        tracer.traceInfo(
                            instanceName, "Done: expired=%s, tilt=%.2f/%.2f, rotate=%.2f/%.2f",
                            expired, currTilt, tiltTarget, currRotate, rotateTarget);
                    }
                }
            }
            else
            {
                // Power control: stop an axis that is past its limit and still pushing outward.
                tiltPower =
                    tiltCommand > 0.0 && currTilt >= wristParams.tiltPosHighLimit ||
                    tiltCommand < 0.0 && currTilt <= wristParams.tiltPosLowLimit? 0.0: tiltCommand;
                rotatePower =
                    rotateCommand > 0.0 && currRotate >= wristParams.rotatePosHighLimit ||
                    rotateCommand < 0.0 && currRotate <= wristParams.rotatePosLowLimit? 0.0: rotateCommand;
            }
            // Gravity on tilt applies in both modes (holding in the hold deadband too), then the power limits.
            tiltPower = TrcUtil.clipRange(
                tiltPower + getTiltGravityPower(currTilt), -wristParams.tiltPowerLimit, wristParams.tiltPowerLimit);
            rotatePower = TrcUtil.clipRange(rotatePower, -wristParams.rotatePowerLimit, wristParams.rotatePowerLimit);
            // Mix, keeping the direction of motion if a motor would saturate.
            motor1Power = tiltPower + rotatePower;
            motor2Power = tiltPower - rotatePower;
            double maxMag = Math.max(Math.abs(motor1Power), Math.abs(motor2Power));
            if (maxMag > 1.0)
            {
                motor1Power /= maxMag;
                motor2Power /= maxMag;
            }
            tracer.traceDebug(
                instanceName, "mode=%s, tilt=%.2f, rotate=%.2f, tiltPwr=%.3f, rotatePwr=%.3f, m1Pwr=%.3f, m2Pwr=%.3f",
                controlMode, currTilt, currRotate, tiltPower, rotatePower, motor1Power, motor2Power);
        }
        motor1.setPower(motor1Power);
        motor2.setPower(motor2Power);

        if (event != null)
        {
            event.signal();
        }
    }   //controlTask

    /**
     * This method runs one axis PID for one loop: following the motion profile set points if there is a profile,
     * otherwise straight to the target (zero velocity set point, so the static friction window applies).
     *
     * @param pidCtrl specifies the axis PID controller.
     * @param profile specifies the axis motion profile, null if none.
     * @param target specifies the axis target.
     * @param currPos specifies the current axis position.
     * @param profileTime specifies the time since the profile started in seconds.
     * @return axis PID power.
     */
    private double runAxisPid(
        TrcPidController pidCtrl, TrcTrapezoidProfile profile, double target, double currPos, double profileTime)
    {
        double output;

        if (profile != null)
        {
            output = pidCtrl.calculate(
                currPos, profile.getPosition(profileTime), profile.getVelocity(profileTime),
                profile.getAcceleration(profileTime));
        }
        else
        {
            output = pidCtrl.calculate(currPos, target, 0.0, 0.0);
        }

        return output;
    }   //runAxisPid

    /**
     * This method updates the hold deadband state of an axis, as TrcMotor's position hold: once on target, the axis
     * PID output is turned off (and its integral cleared) until the error grows past the deadband.
     *
     * @param pidCtrl specifies the axis PID controller.
     * @param pidParams specifies the axis PID parameters.
     * @param inHoldDeadband specifies the current hold deadband state.
     * @param onTarget specifies true if the axis is on target.
     * @return new hold deadband state.
     */
    private static boolean checkHoldDeadband(
        TrcPidController pidCtrl, TrcMotor.PidParams pidParams, boolean inHoldDeadband, boolean onTarget)
    {
        boolean inDeadband = false;

        if (pidParams.holdDeadband != null)
        {
            inDeadband = inHoldDeadband? Math.abs(pidCtrl.getError()) <= pidParams.holdDeadband: onTarget;
            if (inDeadband)
            {
                pidCtrl.resetIntegral();
            }
        }

        return inDeadband;
    }   //checkHoldDeadband

    /**
     * This method returns the tilt gravity compensation power at a tilt position.
     *
     * @param tiltPos specifies the tilt position in degrees.
     * @return gravity compensation power, 0 without gravity compensation.
     */
    private double getTiltGravityPower(double tiltPos)
    {
        double power = 0.0;

        if (wristParams.tiltGravityKG != 0.0)
        {
            double baseAngle =
                wristParams.baseAngleSupplier != null? wristParams.baseAngleSupplier.getAsDouble(): 0.0;
            power = wristParams.tiltGravityKG*
                    Math.cos(Math.toRadians(baseAngle + tiltPos - wristParams.tiltHorizontalPos));
            if (wristParams.tiltPidParams != null && wristParams.tiltPidParams.voltageGainEnabled)
            {
                // kG is in volts, like the tilt gains.
                Double voltage = TrcRobot.getBatteryVoltage();
                power /= voltage != null && voltage > 1.0? voltage: DEF_BATTERY_VOLTAGE;
            }
        }

        return power;
    }   //getTiltGravityPower

    /**
     * This method returns the tilt position.
     *
     * @return tilt position in degrees.
     */
    public double getTiltPosition()
    {
        return getTiltPosition(motor1.getPosition(), motor2.getPosition());
    }   //getTiltPosition

    /**
     * This method returns the rotate position.
     *
     * @return rotate position in degrees.
     */
    public double getRotatePosition()
    {
        return getRotatePosition(motor1.getPosition(), motor2.getPosition());
    }   //getRotatePosition

    /**
     * This method returns the tilt position from the motor positions.
     *
     * @param m1 specifies the motor 1 position.
     * @param m2 specifies the motor 2 position.
     * @return tilt position in degrees.
     */
    private double getTiltPosition(double m1, double m2)
    {
        return (m1 + m2)/2.0;
    }   //getTiltPosition

    /**
     * This method returns the rotate position from the motor positions.
     *
     * @param m1 specifies the motor 1 position.
     * @param m2 specifies the motor 2 position.
     * @return rotate position in degrees.
     */
    private double getRotatePosition(double m1, double m2)
    {
        return wristParams.rotateScale*(m1 - m2)/2.0;
    }   //getRotatePosition

    /**
     * This method returns the motor 1 position for a wrist pose, e.g. to sync an absolute encoder at a known pose.
     *
     * @param tiltPos specifies the tilt position in degrees.
     * @param rotatePos specifies the rotate position in degrees.
     * @return motor 1 position.
     */
    public double getMotor1Position(double tiltPos, double rotatePos)
    {
        return tiltPos + rotatePos/wristParams.rotateScale;
    }   //getMotor1Position

    /**
     * This method returns the motor 2 position for a wrist pose, e.g. to sync an absolute encoder at a known pose.
     *
     * @param tiltPos specifies the tilt position in degrees.
     * @param rotatePos specifies the rotate position in degrees.
     * @return motor 2 position.
     */
    public double getMotor2Position(double tiltPos, double rotatePos)
    {
        return tiltPos - rotatePos/wristParams.rotateScale;
    }   //getMotor2Position

    /**
     * This method returns the tilt target of position control.
     *
     * @return tilt target in degrees, null if not in position control.
     */
    public synchronized Double getTiltTarget()
    {
        return controlMode == ControlMode.Position? tiltTarget: null;
    }   //getTiltTarget

    /**
     * This method returns the rotate target of position control.
     *
     * @return rotate target in degrees, null if not in position control.
     */
    public synchronized Double getRotateTarget()
    {
        return controlMode == ControlMode.Position? rotateTarget: null;
    }   //getRotateTarget

    /**
     * This method returns the tilt power applied in the last control loop (gravity term included, before mixing).
     *
     * @return tilt power.
     */
    public synchronized double getTiltPower()
    {
        return tiltPower;
    }   //getTiltPower

    /**
     * This method returns the rotate power applied in the last control loop (before mixing).
     *
     * @return rotate power.
     */
    public synchronized double getRotatePower()
    {
        return rotatePower;
    }   //getRotatePower

    /**
     * This method checks if the wrist is in position control with both axes on target (and their profiles done).
     *
     * @return true if on target, false otherwise.
     */
    public synchronized boolean isOnTarget()
    {
        boolean onTarget = false;

        if (controlMode == ControlMode.Position)
        {
            double profileTime = TrcTimer.getCurrentTime() - profileStartTime;

            onTarget =
                (tiltProfile == null || tiltProfile.isFinished(profileTime)) &&
                (rotateProfile == null || rotateProfile.isFinished(profileTime)) &&
                Math.abs(tiltPidCtrl.getError()) <= wristParams.tiltPidParams.pidTolerance &&
                Math.abs(rotatePidCtrl.getError()) <= wristParams.rotatePidParams.pidTolerance;
        }

        return onTarget;
    }   //isOnTarget

    //
    // Tuning support.
    //

    /**
     * This method returns the tilt PID parameters, e.g. for a tune item to copy to the Dashboard.
     *
     * @return tilt PID parameters, null if none.
     */
    public TrcMotor.PidParams getTiltPidParams()
    {
        return wristParams.tiltPidParams;
    }   //getTiltPidParams

    /**
     * This method returns the rotate PID parameters, e.g. for a tune item to copy to the Dashboard.
     *
     * @return rotate PID parameters, null if none.
     */
    public TrcMotor.PidParams getRotatePidParams()
    {
        return wristParams.rotatePidParams;
    }   //getRotatePidParams

    /**
     * This method applies new tilt PID parameters (e.g. from a tune item), effective from the next control loop.
     *
     * @param pidParams specifies the tilt PID parameters.
     * @throws IllegalStateException if the wrist was created without tilt PID parameters.
     */
    public synchronized void setTiltPidParams(TrcMotor.PidParams pidParams)
    {
        if (tiltPidCtrl == null)
        {
            throw new IllegalStateException(instanceName + ": created without tilt PID params.");
        }
        wristParams.tiltPidParams = pidParams;
        applyPidParams(tiltPidCtrl, pidParams);
    }   //setTiltPidParams

    /**
     * This method applies new rotate PID parameters (e.g. from a tune item), effective from the next control loop.
     *
     * @param pidParams specifies the rotate PID parameters.
     * @throws IllegalStateException if the wrist was created without rotate PID parameters.
     */
    public synchronized void setRotatePidParams(TrcMotor.PidParams pidParams)
    {
        if (rotatePidCtrl == null)
        {
            throw new IllegalStateException(instanceName + ": created without rotate PID params.");
        }
        wristParams.rotatePidParams = pidParams;
        applyPidParams(rotatePidCtrl, pidParams);
    }   //setRotatePidParams

    /**
     * This method returns the tilt gravity compensation kG.
     *
     * @return tilt kG (0 if none).
     */
    public double getTiltGravityKG()
    {
        return wristParams.tiltGravityKG;
    }   //getTiltGravityKG

    /**
     * This method sets the tilt gravity compensation kG (e.g. from a tune item), keeping the horizontal position and
     * base angle supplier of WristParams.setTiltGravityComp.
     *
     * @param kG specifies the tilt kG.
     */
    public synchronized void setTiltGravityKG(double kG)
    {
        wristParams.tiltGravityKG = kG;
    }   //setTiltGravityKG

    //
    // Presets.
    //

    /**
     * This method moves the tilt to a preset position, keeping the rotate target.
     *
     * @param owner specifies the owner ID to check if the caller has ownership of the subsystem.
     * @param delay specifies the delay in seconds before moving, 0 for no delay.
     * @param presetIndex specifies the tilt preset index.
     * @param event specifies the event to signal when done, null if none.
     * @param timeout specifies the timeout in seconds, 0 for none.
     */
    public void setTiltPresetPosition(String owner, double delay, int presetIndex, TrcEvent event, double timeout)
    {
        if (tiltPosPresets != null && tiltPosPresets.validatePresetIndex(presetIndex))
        {
            setPosition(owner, delay, tiltPosPresets.getPresetValue(presetIndex), null, event, timeout);
        }
    }   //setTiltPresetPosition

    /**
     * This method moves the rotate to a preset position, keeping the tilt target.
     *
     * @param owner specifies the owner ID to check if the caller has ownership of the subsystem.
     * @param delay specifies the delay in seconds before moving, 0 for no delay.
     * @param presetIndex specifies the rotate preset index.
     * @param event specifies the event to signal when done, null if none.
     * @param timeout specifies the timeout in seconds, 0 for none.
     */
    public void setRotatePresetPosition(String owner, double delay, int presetIndex, TrcEvent event, double timeout)
    {
        if (rotatePosPresets != null && rotatePosPresets.validatePresetIndex(presetIndex))
        {
            setPosition(owner, delay, null, rotatePosPresets.getPresetValue(presetIndex), event, timeout);
        }
    }   //setRotatePresetPosition

    /**
     * This method moves the tilt to the next preset position up from the current position.
     *
     * @param owner specifies the owner ID to check if the caller has ownership of the subsystem.
     */
    public void tiltPresetPositionUp(String owner)
    {
        setNextTiltPresetPosition(owner, true);
    }   //tiltPresetPositionUp

    /**
     * This method moves the tilt to the next preset position down from the current position.
     *
     * @param owner specifies the owner ID to check if the caller has ownership of the subsystem.
     */
    public void tiltPresetPositionDown(String owner)
    {
        setNextTiltPresetPosition(owner, false);
    }   //tiltPresetPositionDown

    /**
     * This method moves the rotate to the next preset position up from the current position.
     *
     * @param owner specifies the owner ID to check if the caller has ownership of the subsystem.
     */
    public void rotatePresetPositionUp(String owner)
    {
        setNextRotatePresetPosition(owner, true);
    }   //rotatePresetPositionUp

    /**
     * This method moves the rotate to the next preset position down from the current position.
     *
     * @param owner specifies the owner ID to check if the caller has ownership of the subsystem.
     */
    public void rotatePresetPositionDown(String owner)
    {
        setNextRotatePresetPosition(owner, false);
    }   //rotatePresetPositionDown

    /**
     * This method moves the tilt to the next preset position up or down from the current position.
     *
     * @param owner specifies the owner ID to check if the caller has ownership of the subsystem.
     * @param presetUp specifies true to go to the next preset up, false to go down.
     */
    private void setNextTiltPresetPosition(String owner, boolean presetUp)
    {
        if (tiltPosPresets != null)
        {
            double currValue = getTiltPosition();
            int index = presetUp?
                tiltPosPresets.nextPresetIndexUp(currValue): tiltPosPresets.nextPresetIndexDown(currValue);

            if (index != -1)
            {
                setTiltPresetPosition(owner, 0.0, index, null, 0.0);
            }
        }
    }   //setNextTiltPresetPosition

    /**
     * This method moves the rotate to the next preset position up or down from the current position.
     *
     * @param owner specifies the owner ID to check if the caller has ownership of the subsystem.
     * @param presetUp specifies true to go to the next preset up, false to go down.
     */
    private void setNextRotatePresetPosition(String owner, boolean presetUp)
    {
        if (rotatePosPresets != null)
        {
            double currValue = getRotatePosition();
            int index = presetUp?
                rotatePosPresets.nextPresetIndexUp(currValue): rotatePosPresets.nextPresetIndexDown(currValue);

            if (index != -1)
            {
                setRotatePresetPosition(owner, 0.0, index, null, 0.0);
            }
        }
    }   //setNextRotatePresetPosition

}   //class TrcDifferentialMotorWrist
