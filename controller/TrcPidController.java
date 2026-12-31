/*
 * Copyright (c) 2015 Titan Robotics Club (http://www.titanrobotics.com)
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

package trclib.controller;

import java.util.function.DoubleSupplier;

import trclib.dataprocessor.TrcUtil;
import trclib.dataprocessor.TrcWarpSpace;
import trclib.driverio.TrcDashboard;
import trclib.robotcore.TrcDbgTrace;
import trclib.robotcore.TrcRobot;
import trclib.sensor.TrcRobotBattery;
import trclib.timer.TrcTimer;

/**
 * This class implements a PIDF controller with FeedForward. A PIDF controller takes a target set point and an input
 * from a feedback device to calculate the output power of an effector usually a motor or a set of motors. It also
 * supports Feed Forward if provided. Feed Forward control does not rely on any feedback devices, it derives its
 * output from velocity and/or acceleration set points.
 * <p>
 * Position control: the set point is a position. FFCoefficients use the velocity and acceleration set points of a
 * motion profile (calculates velSetpoint and accelSetpoint). Leave kF at zero. With a static friction window
 * (setStaticFrictionWindow), kS also applies while the velocity set point is zero (no motion profile, or holding at
 * its end): in the direction of the position error, phased in past the window start.
 * <p>
 * Velocity control: the set point is a velocity. The caller passes the target velocity as both the position set
 * point and the velocity set point, and the rate of change of the target velocity as the acceleration set point. So,
 * FFCoefficients give kS*sign(v) + kV*v + kA*a. kF*setpoint is the same as kV and is kept for compatibility.
 * <p>
 * With voltage gain enabled (setVoltageGainEnabled), the gains scale the error into volts instead of power, and the
 * sum of the terms is divided by the battery voltage to get power, so the result doesn't change as the battery
 * drains. This is what characterized feedforward gains (in volts) need. The returned output is power either way.
 */
public class TrcPidController
{
    public static final double DEF_SETTLING_TIME = 0.2;
    public static final double DEF_NOMINAL_VOLTAGE = 12.0;
    private static final double BATTERY_READ_INTERVAL = 0.5;    // in seconds
    private static final double DEF_STALL_DETECTION_DELAY = 0.5;
    private static final double DEF_STALL_DETECTION_TIMEOUT = 0.2;
    private static final double DEF_STALL_ERR_RATE_THRESHOLD = 0.1;
    // A setpoint that is calculated again in every loop changes by a rounding error. That isn't a new target.
    private static final double SETPOINT_ROUNDING_TOLERANCE = 1e-6;

    /**
     * This class encapsulates all the PIDF coefficients into a single object and makes it more efficient to pass
     * them around. The coefficients can be changed in place (e.g. by Dashboard tuning, or setAs); a PID controller
     * using this object sees the change at its next calculation.
     */
    public static class PidCoefficients
    {
        public double kP;
        public double kI;
        public double kD;
        public double kF;
        public double iZone;

        /**
         * Constructor: Create an instance of the object.
         *
         * @param kP specifies the Proportional coefficient.
         * @param kI specifies the Integral coefficient.
         * @param kD specifies the Differential coefficient.
         * @param kF specifies the Feed forward coefficient applied to the set point. Only meaningful for velocity
         *        control (same as FFCoefficients.kV), keep zero for position control.
         * @param iZone specifies the maximum magnitude of error to allow integral control.
         */
        public PidCoefficients(double kP, double kI, double kD, double kF, double iZone)
        {
            this.kP = Math.abs(kP);
            this.kI = Math.abs(kI);
            this.kD = Math.abs(kD);
            this.kF = Math.abs(kF);
            this.iZone = Math.abs(iZone);
        }   //PidCoefficients

        /**
         * Constructor: Create an instance of the object.
         *
         * @param kP specifies the Proportional coefficient.
         * @param kI specifies the Integral coefficient.
         * @param kD specifies the Differential coefficient.
         * @param kF specifies the Feed forward coefficient applied to the set point. Only meaningful for velocity
         *        control (same as FFCoefficients.kV), keep zero for position control.
         */
        public PidCoefficients(double kP, double kI, double kD, double kF)
        {
            this(kP, kI, kD, kF, 0.0);
        }   //PidCoefficients

        /**
         * Constructor: Create an instance of the object.
         *
         * @param kP specifies the Proportional coefficient.
         * @param kI specifies the Integral coefficient.
         * @param kD specifies the Differential coefficient.
         */
        public PidCoefficients(double kP, double kI, double kD)
        {
            this(kP, kI, kD, 0.0, 0.0);
        }   //PidCoefficients

        /**
         * This method returns all PID coefficients in string form.
         *
         * @return PID coefficients string.
         */
        @Override
        public String toString()
        {
            return "(PIDFZ:" + kP + "," + kI + "," + kD + "," + kF + "," + iZone + ")";
        }   //toString

        /**
         * This method copies the other PidCoefficients object to this one.
         *
         * @param other specifies the other PidCoefficients object.
         */
        public void setAs(PidCoefficients other)
        {
            this.kP = other.kP;
            this.kI = other.kI;
            this.kD = other.kD;
            this.kF = other.kF;
            this.iZone = other.iZone;
        }   //setAs
    }   //class PidCoefficients

    /**
     * This class encapsulates all the FeedForward coefficients into a single object and makes it more efficient to
     * pass them around. The model is output = kS*sign(velocity) + kV*velocity + kA*acceleration, using the velocity
     * and acceleration set points. The coefficients can be changed in place.
     */
    public static class FFCoefficients
    {
        public double kS;
        public double kV;
        public double kA;

        /**
         * Constructor: Create an instance of the object.
         *
         * @param kS specifies the Static gain (output to overcome static friction).
         * @param kV specifies the Velocity gain (output per unit of velocity).
         * @param kA specifies the Acceleration gain (output per unit of acceleration).
         */
        public FFCoefficients(double kS, double kV, double kA)
        {
            this.kS = Math.abs(kS);
            this.kV = Math.abs(kV);
            this.kA = Math.abs(kA);
        }   //FFCoefficients

        /**
         * This method returns all FeedForward coefficients in string form.
         *
         * @return FeedForward coefficients string.
         */
        @Override
        public String toString()
        {
            return "(SVA:" + kS + "," + kV + "," + kA + ")";
        }   //toString

        /**
         * This method copies the other FFCoefficients object to this one.
         *
         * @param other specifies the other FFCoefficients object.
         */
        public void setAs(FFCoefficients other)
        {
            this.kS = other.kS;
            this.kV = other.kV;
            this.kA = other.kA;
        }   //setAs

    }   //class FFCoefficients

    /**
     * This class stores the PID controller state.
     */
    private static class PidCtrlState
    {
        PidCoefficients pidCoeffs = null;
        FFCoefficients ffCoeffs = null;
        Double inputMin = null;
        Double inputMax = null;

        double input = 0.0;
        double posSetpoint = 0.0;
        double velSetpoint = 0.0;
        double accelSetpoint = 0.0;

        Double timestamp = null;
        double deltaTime = 0.0;
        double posError = 0.0;
        double velError = 0.0;
        double totalPosError = 0.0;

        double pTerm = 0.0;
        double iTerm = 0.0;
        double dTerm = 0.0;
        double fTerm = 0.0;
        double sTerm = 0.0;
        double vTerm = 0.0;
        double aTerm = 0.0;
        double output = 0.0;

        double settlingStartTime = 0.0;
        // The side of the target (sign of the error) seen outside of the tolerance, 0 if not outside yet.
        double setPointSign = 0.0;
        double stallDetectionDelay = 0.0;
        double stallDetectionTimeout = 0.0;
        double stallErrorRateThreshold = 0.0;
        Double stallDetectionStartTime = null;
        // Result of the last isStalled call, so that a stall is only traced when it starts.
        boolean stalled = false;
        Double lowBangBangPower = null;
        Double highBangBangPower = null;
        Double bangBangExitError = null;
        // Tracing Config.
        boolean verbosePidInfo = false;
        TrcRobotBattery battery = null;

        /**
         * This method resets the PID controller state.
         */
        void reset()
        {
            settlingStartTime = 0.0;
            posSetpoint = 0.0;
            setPointSign = 0.0;
            timestamp = null;
            deltaTime = 0.0;
            input = 0.0;
            posError = 0.0;
            velError = 0.0;
            totalPosError = 0.0;
            pTerm = 0.0;
            iTerm = 0.0;
            dTerm = 0.0;
            fTerm = 0.0;
            sTerm = 0.0;
            vTerm = 0.0;
            aTerm = 0.0;
            output = 0.0;
            stallDetectionStartTime = null;
        }   //reset

        /**
         * This method resets the error integral to clear any integral wind-up without changing the set point.
         */
        void resetIntegral()
        {
            totalPosError = 0.0;
            iTerm = 0.0;
        }   //resetIntegral
    }   //class PidCtrlState

    private final TrcDashboard dashboard = TrcDashboard.getInstance();
    public final TrcDbgTrace tracer;
    private final String instanceName;
    private final DoubleSupplier pidInput;

    private boolean inverted = false;
    private boolean absSetPoint = false;
    private boolean noOscillation = false;
    private boolean squidModeEnabled = false;
    private boolean resetIntegralOnSignChange = false;
    private boolean voltageGainEnabled = false;
    private double minOutput = -1.0;
    private double maxOutput = 1.0;
    private double minIntegral = -1.0;
    private double maxIntegral = 1.0;
    private double outputLimit = 1.0;
    private Double rampRate = null;
    // Static friction window: kS follows the error past staticFrictionStart, phased in over staticFrictionRamp (null
    // = off).
    private double staticFrictionStart = 0.0;
    private Double staticFrictionRamp = null;
    // Battery voltage shared by all PID controllers, read at most every BATTERY_READ_INTERVAL.
    private static final Object batteryLock = new Object();
    private static double batteryVoltage = DEF_NOMINAL_VOLTAGE;
    private static Double batteryReadTime = null;
    private final PidCtrlState pidCtrlState = new PidCtrlState();

    /**
     * Constructor: Create an instance of the object.
     *
     * @param instanceName specifies the instance name.
     * @param pidCoeffs specifies the PIDF coefficients.
     * @param ffCoeffs specifies the FeedForward coefficients.
     * @param pidInput specifies the method to call for getting input.
     */
    public TrcPidController(
        String instanceName, PidCoefficients pidCoeffs, FFCoefficients ffCoeffs, DoubleSupplier pidInput)
    {
        this.tracer = new TrcDbgTrace();
        this.instanceName = instanceName;
        this.pidInput = pidInput;
        synchronized (pidCtrlState)
        {
            pidCtrlState.pidCoeffs = pidCoeffs;
            pidCtrlState.ffCoeffs = ffCoeffs;
        }
    }   //TrcPidController

    /**
     * Constructor: Create an instance of the object.
     *
     * @param instanceName specifies the instance name.
     * @param pidCoeffs specifies the PID coefficients.
     * @param pidInput specifies the method to call to get PID sensor input.
     */
    public TrcPidController(String instanceName, PidCoefficients pidCoeffs, DoubleSupplier pidInput)
    {
        this(instanceName, pidCoeffs, null, pidInput);
    }   //TrcPidController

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
     * This method sets the message trace level for the tracer.
     *
     * @param msgLevel specifies the message level.
     * @param verbosePidInfo specifies true to trace verbose PID info, false otherwise.
     * @param battery specifies the battery object to get battery info for the message.
     */
    public void setTraceLevel(TrcDbgTrace.MsgLevel msgLevel, boolean verbosePidInfo, TrcRobotBattery battery)
    {
        synchronized (pidCtrlState)
        {
            tracer.setTraceLevel(msgLevel);
            pidCtrlState.verbosePidInfo = verbosePidInfo;
            pidCtrlState.battery = battery;
        }
    }   //setTraceLevel

    /**
     * This method sets the message trace level for the tracer.
     *
     * @param msgLevel specifies the message level.
     * @param verbosePidInfo specifies true to trace verbose PID info, false otherwise.
     */
    public void setTraceLevel(TrcDbgTrace.MsgLevel msgLevel, boolean verbosePidInfo)
    {
        setTraceLevel(msgLevel, verbosePidInfo, null);
    }   //setTraceLevel

    /**
     * This method sets the message trace level for the tracer.
     *
     * @param msgLevel specifies the message level.
     */
    public void setTraceLevel(TrcDbgTrace.MsgLevel msgLevel)
    {
        setTraceLevel(msgLevel, false, null);
    }   //setTraceLevel

    /**
     * This method inverts the sign of the calculated error. Normally, the calculated error starts with a large
     * positive number and goes down. However, in some sensors such as the ultrasonic sensor, the target is a small
     * number and the error starts with a negative value and increases. In order to calculate a correct output which
     * will go towards the target, the error sign must be inverted.
     *
     * @param inverted specifies true to invert the sign of the calculated error, false otherwise.
     */
    public void setInverted(boolean inverted)
    {
        synchronized (pidCtrlState)
        {
            this.inverted = inverted;
        }
    }   //setInverted

    /**
     * This method sets the set point mode to be absolute. PID controller always calculates the output with an
     * absolute set point comparing to a sensor value representing an absolute input. But by default, it will
     * treat the set point as a value relative to its current input. So it will add the relative set point value
     * to the current input as the absolute set point in its calculation. This method allows the caller to treat
     * the set point as absolute set point.
     *
     * @param absolute specifies true if set point is absolute, false otherwise.
     */
    public void setAbsoluteSetPoint(boolean absolute)
    {
        synchronized (pidCtrlState)
        {
            this.absSetPoint = absolute;
        }
    }   //setAbsoluteSetPoint

    /**
     * This method returns true if setpoints are absolute, false otherwise.
     *
     * @return true if setpoints are absolute, false otherwise.
     */
    public boolean hasAbsoluteSetPoint()
    {
        return absSetPoint;
    }   //hasAbsoluteSetPoint

    /**
     * This method enables/disables NoOscillation mode. In PID control, if the PID constants are not tuned quite
     * correctly, it may cause oscillation that could waste a lot of time. In some scenarios, passing the target
     * beyond the tolerance may be acceptable. This method allows the PID controller to declare "On Target" even
     * though it passes the target beyond tolerance so it doesn't oscillate.
     *
     * @param noOscillation specifies true to enable no oscillation, false to disable.
     */
    public void setNoOscillation(boolean noOscillation)
    {
        synchronized (pidCtrlState)
        {
            this.noOscillation = noOscillation;
        }
    }   //setNoOscillation

    /**
     * This method enables/disables SQUID mode.
     *
     * @param enable specifies true to enable and false to disable.
     */
    public void setSquidModeEnabled(boolean enable)
    {
        synchronized (pidCtrlState)
        {
            this.squidModeEnabled = enable;
        }
    }   //setSquidModeEnabled

    /**
     * This method enables/disables resetting the error integral when the error changes sign (i.e. the input crosses
     * the set point). This prevents integral wind-up from overshooting the target. It is generally useful for
     * position control dominated by friction, but should not be used where the integral term is needed to sustain a
     * steady load such as velocity control or holding against gravity without power compensation.
     *
     * @param enable specifies true to enable and false to disable.
     */
    public void setResetIntegralOnSignChange(boolean enable)
    {
        synchronized (pidCtrlState)
        {
            this.resetIntegralOnSignChange = enable;
        }
    }   //setResetIntegralOnSignChange

    /**
     * This method enables/disables voltage gain. When enabled, the PID and FeedForward gains scale the error into
     * volts instead of power, and the sum of the terms is divided by the battery voltage (TrcRobot.getBatteryVoltage,
     * DEF_NOMINAL_VOLTAGE if not available) to get power. Use it with gains in volts (e.g. characterized feedforward
     * gains) so the output does not change as the battery drains. The output, output range, integral range and ramp
     * rate stay in power units.
     *
     * @param enabled specifies true if the gains are in volts, false if they are in power.
     */
    public void setVoltageGainEnabled(boolean enabled)
    {
        synchronized (pidCtrlState)
        {
            this.voltageGainEnabled = enabled;
        }
    }   //setVoltageGainEnabled

    /**
     * This method checks if voltage gain is enabled (the gains are in volts).
     *
     * @return true if voltage gain is enabled, false otherwise.
     */
    public boolean isVoltageGainEnabled()
    {
        synchronized (pidCtrlState)
        {
            return voltageGainEnabled;
        }
    }   //isVoltageGainEnabled

    /**
     * This method sets the static friction window of position control. While the velocity set point is zero (no
     * motion profile, or holding at its end), the FeedForward kS applies in the direction of the position error,
     * phased in over a ramp: kS*sign(error)*min(1, (|error| - start)/ramp), 0 within start. This overcomes static
     * friction near the target, where kP*error alone is too small to move the mechanism. Not for velocity control.
     *
     * @param start specifies the error below which kS is not applied (e.g. the hold deadband), in input units.
     * @param ramp specifies the error range over which kS is phased in past start, in input units (0 for no ramp),
     *        null to turn the static friction window off.
     */
    public void setStaticFrictionWindow(double start, Double ramp)
    {
        synchronized (pidCtrlState)
        {
            this.staticFrictionStart = start;
            this.staticFrictionRamp = ramp;
        }
    }   //setStaticFrictionWindow

    /**
     * This method returns the battery voltage for voltage gain. All PID controllers share one reading, taken
     * at most every BATTERY_READ_INTERVAL because reading the battery can be slow on some platforms.
     *
     * @return battery voltage, DEF_NOMINAL_VOLTAGE if not available.
     */
    private static double getBatteryVoltage()
    {
        synchronized (batteryLock)
        {
            double currTime = TrcTimer.getCurrentTime();

            if (batteryReadTime == null || currTime - batteryReadTime >= BATTERY_READ_INTERVAL)
            {
                Double voltage = TrcRobot.getBatteryVoltage();
                // A dead reading (e.g. 0 V) would blow up the division: keep the nominal voltage instead.
                batteryVoltage = voltage != null && voltage > 1.0? voltage: DEF_NOMINAL_VOLTAGE;
                batteryReadTime = currTime;
            }

            return batteryVoltage;
        }
    }   //getBatteryVoltage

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
        synchronized (pidCtrlState)
        {
            pidCtrlState.stallDetectionDelay = Math.abs(stallDetectionDelay);
            pidCtrlState.stallDetectionTimeout = Math.abs(stallDetectionTimeout);
            pidCtrlState.stallErrorRateThreshold = Math.abs(stallErrorRateThreshold);
        }
    }   //setStallDetectionEnabled

    /**
     * This method enables/disables stall detection.
     *
     * @param enabled specifies true to enable stall detection, false to disable.
     */
    public void setStallDetectionEnabled(boolean enabled)
    {
        if (enabled)
        {
            setStallDetectionEnabled(
                DEF_STALL_DETECTION_DELAY, DEF_STALL_DETECTION_TIMEOUT, DEF_STALL_ERR_RATE_THRESHOLD);
        }
        else
        {
            setStallDetectionEnabled(0.0, 0.0, 0.0);
        }
    }   //setStallDetectionEnabled

    /**
     * This method starts stall detection.
     */
    public void startStallDetection()
    {
        synchronized (pidCtrlState)
        {
            // Start stall detection only if it's not already started.
            if (pidCtrlState.stallDetectionStartTime == null)
            {
                pidCtrlState.stallDetectionStartTime =
                    pidCtrlState.stallDetectionTimeout == 0.0 ?
                        null : TrcTimer.getCurrentTime() + pidCtrlState.stallDetectionDelay;
            }
        }
    }   //startStallDetection

    /**
     * This method ends stall detection.
     */
    public void endStallDetection()
    {
        synchronized (pidCtrlState)
        {
            pidCtrlState.stallDetectionStartTime = null;
        }
    }   //endStallDetection

    /**
     * This method returns the current PID coefficients.
     *
     * @return current PID coefficients.
     */
    public PidCoefficients getPidCoefficients()
    {
        synchronized (pidCtrlState)
        {
            return pidCtrlState.pidCoeffs;
        }
    }   //getPidCoefficients

    /**
     * This method sets new PID coefficients.
     *
     * @param pidCoeffs specifies new PID coefficients.
     */
    public void setPidCoefficients(PidCoefficients pidCoeffs)
    {
        synchronized (pidCtrlState)
        {
            pidCtrlState.pidCoeffs = pidCoeffs;
        }
    }   //setPidCoefficients

    /**
     * This method returns the current FF coefficients.
     *
     * @return current FF coefficients.
     */
    public FFCoefficients getFFCoefficients()
    {
        synchronized (pidCtrlState)
        {
            return pidCtrlState.ffCoeffs;
        }
    }   //getFFCoefficients

    /**
     * This method sets new FF coefficients.
     *
     * @param ffCoeffs specifies new FF coefficients.
     */
    public void setFFCoefficients(FFCoefficients ffCoeffs)
    {
        synchronized (pidCtrlState)
        {
            pidCtrlState.ffCoeffs = ffCoeffs;
        }
    }   //setFFCoefficients

    /**
     * This method sets the ramp rate of the PID controller output. It is sometimes useful to limit the acceleration
     * of the output of the PID controller. For example, the strafing PID controller on a mecanum drive base may
     * benefit from a lower acceleration to minimize wheel slippage.
     *
     * @param rampRate specifies the ramp rate in output units (power) per second, null to disable.
     */
    public void setRampRate(Double rampRate)
    {
        synchronized (pidCtrlState)
        {
            this.rampRate = rampRate;
        }
    }   //setRampRate

    /**
     * This method sets a range limit on the calculated output. It is very useful to limit the output range to
     * less than full power for scenarios such as using mecanum wheels on a drive train to prevent wheel slipping
     * or slow down a PID drive in order to detect a line etc.
     *
     * @param minOutput specifies the PID output lower range limit.
     * @param maxOutput specifies the PID output higher range limit.
     */
    public void setOutputRange(double minOutput, double maxOutput)
    {
        if (maxOutput <= minOutput)
        {
            throw new IllegalArgumentException(instanceName + ": maxOutput must be greater than minOutput");
        }

        synchronized (pidCtrlState)
        {
            this.minOutput = minOutput;
            this.maxOutput = maxOutput;
            outputLimit = Math.max(Math.abs(minOutput), Math.abs(maxOutput));
        }
    }   //setOutputRange

    /**
     * This method sets a range limit on the integral output. The limits are in power units (like the output range),
     * even when the gains produce volts (voltage gain enabled).
     *
     * @param minIntegral specifies the integral output lower limit in power units.
     * @param maxIntegral specifies the integral output higher limit in power units.
     */
    public void setIntegralRange(double minIntegral, double maxIntegral)
    {
        if (maxIntegral <= minIntegral)
        {
            throw new IllegalArgumentException(instanceName + ": maxIntegral must be greater than minIntegral.");
        }

        synchronized (pidCtrlState)
        {
            this.minIntegral = minIntegral;
            this.maxIntegral = maxIntegral;
        }
    }   //setIntegralRange

    /**
     * This method sets the output to the range -limit to +limit. It calls setOutputRange. If the caller wants
     * to limit the output power symmetrically, this is the method to call, not setOutputRange.
     *
     * @param limit specifies the output limit as a positive number.
     */
    public void setOutputLimit(double limit)
    {
        synchronized (pidCtrlState)
        {
            limit = Math.abs(limit);
            setOutputRange(-limit, limit);
        }
    }   //setOutputLimit

    /**
     * This method returns the last set output limit. It is sometimes useful to temporarily change the output
     * range of the PID controller for an operation and restore it afterward. This method allows the caller to
     * save the last set output limit and restore it later on. For an asymmetric output range, it is the larger of
     * the two magnitudes.
     *
     * @return last set output limit.
     */
    public double getOutputLimit()
    {
        synchronized (pidCtrlState)
        {
            return outputLimit;
        }
    }   //getOutputLimit

    /**
     * This method returns the position set point value.
     *
     * @return position set point.
     */
    public double getPositionSetpoint()
    {
        synchronized (pidCtrlState)
        {
            return pidCtrlState.posSetpoint;
        }
    }   //getPositionSetpoint

    /**
     * This method returns the velocity set point value.
     *
     * @return velocity set point.
     */
    public double getVelocitySetpoint()
    {
        synchronized (pidCtrlState)
        {
            return pidCtrlState.velSetpoint;
        }
    }   //getVelocitySetpoint

    /**
     * This method returns the acceleration set point value.
     *
     * @return acceleration set point.
     */
    public double getAccelerationSetpoint()
    {
        synchronized (pidCtrlState)
        {
            return pidCtrlState.accelSetpoint;
        }
    }   //getAccelerationSetpoint

    /**
     * This method sets the target set point.
     *
     * @param target specifies the target set point.
     * @param warpSpace specifies the warp space object if the target is in one, null if not.
     */
    public void setTarget(double target, TrcWarpSpace warpSpace)
    {
        // Read from input device without holding a lock on this object, since this could be a long-running call.
        final double input = pidInput.getAsDouble();

        synchronized (pidCtrlState)
        {
            double error;

            pidCtrlState.input = input;
            if (!absSetPoint)
            {
                //
                // Set point is relative, add target to current input to get absolute set point.
                //
                pidCtrlState.posSetpoint = pidCtrlState.input + target;
                error = target;
            }
            else
            {
                //
                // Set point is absolute, use as is but optimize it if it is in warp space.
                //
                pidCtrlState.posSetpoint = target;
                if (warpSpace != null)
                {
                    pidCtrlState.posSetpoint = warpSpace.getOptimizedTarget(
                        pidCtrlState.posSetpoint, pidCtrlState.input);
                }
                error = pidCtrlState.posSetpoint - pidCtrlState.input;
            }

            if (inverted)
            {
                error *= -1.0;
            }

            pidCtrlState.velSetpoint = 0.0;
            pidCtrlState.accelSetpoint = 0.0;
            pidCtrlState.posError = error;
            pidCtrlState.velError = 0.0;
            pidCtrlState.totalPosError = 0.0;
            pidCtrlState.setPointSign = 0.0;
            // No timestamp: the first calculate after a new target has no delta time, so it doesn't compute a
            // derivative over the few milliseconds since this call (a spike) or integrate.
            pidCtrlState.timestamp = null;
            pidCtrlState.settlingStartTime = TrcTimer.getCurrentTime();
        }
    }   //setTarget

    /**
     * This method sets the target set point.
     *
     * @param target specifies the target set point.
     */
    public void setTarget(double target)
    {
        setTarget(target, null);
    }   //setTarget

    /**
     * This method returns the error of a previous output calculation.
     *
     * @return previous error.
     */
    public double getError()
    {
        synchronized (pidCtrlState)
        {
            return pidCtrlState.posError;
        }
    }   //getError

    /**
     * This method returns the output of a previous output calculation.
     *
     * @return previous output.
     */
    public double getOutput()
    {
        synchronized (pidCtrlState)
        {
            return pidCtrlState.output;
        }
    }   //getOutput

    /**
     * This method returns the error rate.
     *
     * @return error rate.
     */
    public double getErrorRate()
    {
        synchronized (pidCtrlState)
        {
            return pidCtrlState.velError;
        }
    }   //getErrorRate

    /**
     * This method resets the PID controller clearing the set point, error, total error and output.
     */
    public void reset()
    {
        synchronized (pidCtrlState)
        {
            pidCtrlState.reset();
        }
    }   //reset

    /**
     * This method resets the error integral to clear any integral wind-up without changing the set point.
     */
    public void resetIntegral()
    {
        synchronized (pidCtrlState)
        {
            pidCtrlState.resetIntegral();
        }
    }   //resetIntegral

    /**
     * This method detects if PID is stalled.
     *
     * @return true if PID is stalled, false otherwise.
     */
    public boolean isStalled()
    {
        boolean stalled = false;

        synchronized (pidCtrlState)
        {
            double currTime = TrcTimer.getCurrentTime();

            if (pidCtrlState.stallDetectionStartTime != null && currTime > pidCtrlState.stallDetectionStartTime)
            {
                if (Math.abs(pidCtrlState.velError) > pidCtrlState.stallErrorRateThreshold)
                {
                    // reset stall start time to current time if it has movement.
                    pidCtrlState.stallDetectionStartTime = currTime;
                }
                else
                {
                    stalled = currTime > pidCtrlState.stallDetectionStartTime + pidCtrlState.stallDetectionTimeout;
                    if (stalled && !pidCtrlState.stalled)
                    {
                        tracer.traceInfo(
                            instanceName,
                            "PID stalled (stallTime=" + (currTime - pidCtrlState.stallDetectionStartTime) +
                            "/" + pidCtrlState.stallDetectionTimeout +
                            ", error=" + pidCtrlState.posError +
                            ", errorRate=" + pidCtrlState.velError +
                            "/" + pidCtrlState.stallErrorRateThreshold + ").");
                    }
                }
            }
            pidCtrlState.stalled = stalled;
        }

        return stalled;
    }   //isStalled

    /**
     * This method enables continuous input.
     * <p>Rather than using the max and min input range as constraints, it considers them to be the same point and
     * automatically calculates the shortest route to the setpoint (this is equivalent to TrcWarpSpace).
     *
     * @param inputMin specifies the minimum value of input range.
     * @param inputMax specifies the maximum value of input range.
     */
    public void enableContinuousInput(double inputMin, double inputMax)
    {
        if (inputMin >= inputMax)
        {
            throw new IllegalArgumentException(instanceName + ": inputMax must be greater than inputMin.");
        }

        synchronized (pidCtrlState)
        {
            pidCtrlState.inputMin = inputMin;
            pidCtrlState.inputMax = inputMax;
        }
    }   //enableContinuousInput

    /**
     * This method disables continuous input.
     */
    public void disableContinuousInput()
    {
        synchronized (pidCtrlState)
        {
            pidCtrlState.inputMin = pidCtrlState.inputMax = null;
        }
    }   //disableContinuousInput

    /**
     * This method enables Bang Bang mode in which it will return high power if input is below target and low power
     * if input is above target. If exitError is not null, Bang Bang mode is automatically disabled the first time the
     * error drops to or below exitError, and PID control takes over from there.
     *
     * @param lowPower specifies the power to apply when input is above target.
     * @param highPower specifies the power to apply when input is below target.
     * @param exitError specifies the error at or below which Bang Bang mode is disabled, null to stay in Bang Bang
     *        mode until disableBangBangMode is called.
     */
    public void enableBangBangMode(double lowPower, double highPower, Double exitError)
    {
        if (highPower < lowPower)
        {
            throw new IllegalArgumentException(instanceName + ": highPower must be higher than lowPower");
        }

        synchronized (pidCtrlState)
        {
            pidCtrlState.lowBangBangPower = lowPower;
            pidCtrlState.highBangBangPower = highPower;
            pidCtrlState.bangBangExitError = exitError;
            pidCtrlState.totalPosError = 0.0;
        }
    }   //enableBangBangMode

    /**
     * This method enables Bang Bang mode in which it will return high power if input is below target and low power
     * if input is above target. It stays in Bang Bang mode until disableBangBangMode is called.
     *
     * @param lowPower specifies the power to apply when input is above target.
     * @param highPower specifies the power to apply when input is below target.
     */
    public void enableBangBangMode(double lowPower, double highPower)
    {
        enableBangBangMode(lowPower, highPower, null);
    }   //enableBangBangMode

    /**
     * This method disables Bang Bang mode.
     */
    public void disableBangBangMode()
    {
        synchronized (pidCtrlState)
        {
            pidCtrlState.lowBangBangPower = null;
            pidCtrlState.highBangBangPower = null;
            pidCtrlState.bangBangExitError = null;
            pidCtrlState.totalPosError = 0.0;
        }
    }   //disableBangBangMode

    /**
     * This method checks if Bang Bang mode is enabled.
     *
     * @return true if bang bang is enabled, false if disabled.
     */
    public boolean isBangBangModeEnabled()
    {
        synchronized (pidCtrlState)
        {
            return pidCtrlState.lowBangBangPower != null;
        }
    }   //isBangBangModeEnabled

    /**
     * This method determines if we have reached the set point target. It is considered on target if the previous
     * error is smaller than the tolerance and there is no movement for at least settling time. If NoOscillation mode
     * is set, it is considered on target if we are within tolerance or pass target regardless of setting time.
     *
     * @param tolerance specifies the PID error tolerance.
     * @param settlingTime specifies the minimum on target settling time.
     * @return true if we reached target, false otherwise.
     */
    public boolean isOnTarget(double tolerance, double settlingTime)
    {
        boolean onTarget = false;

        synchronized (pidCtrlState)
        {
            double currTime = TrcTimer.getCurrentTime();
            double absErr = Math.abs(pidCtrlState.posError);

            if (noOscillation)
            {
                //
                // Don't allow oscillation, so if we are within tolerance or we pass target, just quit.
                // We have passed the target if the error is outside of the tolerance on the other side of the target
                // than it was before.
                //
                double errorSign = Math.signum(pidCtrlState.posError);

                if (absErr <= tolerance)
                {
                    onTarget = true;
                }
                else if (pidCtrlState.setPointSign == 0.0)
                {
                    pidCtrlState.setPointSign = errorSign;
                }
                else
                {
                    onTarget = errorSign != pidCtrlState.setPointSign;
                }
                tracer.traceDebug(
                    instanceName,
                    "NoOscillation: err=%f, errRate=%f, tolerance=%f, setPointSign=%f, onTarget=%s",
                    pidCtrlState.posError, pidCtrlState.velError, tolerance, pidCtrlState.setPointSign, onTarget);
            }
            //
            // We consider it on-target if error is within tolerance for the settling period.
            //
            else if (absErr > tolerance)
            {
                pidCtrlState.settlingStartTime = TrcTimer.getCurrentTime();
                tracer.traceDebug(
                    instanceName,
                    "InProgress: err=%f, errRate=%f, tolerance=%f",
                    pidCtrlState.posError, pidCtrlState.velError, tolerance);
            }
            else if (settlingTime == 0.0 || currTime >= pidCtrlState.settlingStartTime + settlingTime)
            {
                tracer.traceDebug(
                    instanceName,
                    "OnTarget: err=%f, errRate=%f, tolerance=%f",
                    pidCtrlState.posError, pidCtrlState.velError, tolerance);
                onTarget = true;
            }
            else
            {
                tracer.traceDebug(
                    instanceName,
                    "Settling: err=%f, errRate=%f, tolerance=%f, currTime=%f, expiredTime=%f",
                    pidCtrlState.posError, pidCtrlState.velError, tolerance, currTime,
                    pidCtrlState.settlingStartTime + settlingTime);
            }
        }

        return onTarget;
    }   //isOnTarget

    /**
     * This method determines if we have reached the set point target. It is considered on target if the previous
     * error is smaller than the tolerance and there is no movement for at least settling time. If NoOscillation mode
     * is set, it is considered on target if we are within tolerance or pass target regardless of setting time.
     *
     * @param tolerance specifies the tolerance.
     * @return true if we reached target, false otherwise.
     */
    public boolean isOnTarget(double tolerance)
    {
        return isOnTarget(tolerance, DEF_SETTLING_TIME);
    }   //isOnTarget

    /**
     * This method returns the current PID input value.
     *
     * @return current PID input value.
     */
    public double getCurrentInput()
    {
        return pidInput != null? pidInput.getAsDouble(): pidCtrlState.input;
    }   //getCurrentInput

    /**
     * This method calculates the PID output applying the PID equation to the given set point targets and current
     * input value. It also applies FeedForward if provided.
     *
     * @param input specifies the current input value from the feedback device, null if not provided in which case
     *        pidInput is called to get the current input value.
     * @param posSetpoint specifies the position setpoint, null if not provided in which case the previous setpoint is
     *        used unchanged.
     * @param velSetpoint specifies the velocity setpoint, null if not provided in which case the previous setpoint is
     *        used unchanged (could be null).
     * @param accelSetpoint specifies the acceleration setpoint, null if not provided in which case the previous
     *        setpoint is used unchanged (could be null).
     * @return calculated PID output value.
     */
    public double calculate(Double input, Double posSetpoint, Double velSetpoint, Double accelSetpoint)
    {
        if (input == null)
        {
            input = pidInput.getAsDouble();
        }

        synchronized (pidCtrlState)
        {
            pidCtrlState.input = input;
            // If posSetPoint parameter is null, setpoints were set by setTarget call and have not changed.
            if (posSetpoint != null)
            {
                // Relative setpoint is only applicable for position setpoint, all other setpoints are absolute.
                double newSetpoint = absSetPoint ? posSetpoint : pidCtrlState.input + posSetpoint;

                if (Math.abs(newSetpoint - pidCtrlState.posSetpoint) > SETPOINT_ROUNDING_TOLERANCE)
                {
                    // The target moved: which side we approach it from must be determined again.
                    pidCtrlState.setPointSign = 0.0;
                }
                pidCtrlState.posSetpoint = newSetpoint;
            }

            if (velSetpoint != null)
            {
                pidCtrlState.velSetpoint = velSetpoint;
            }

            if (accelSetpoint != null)
            {
                pidCtrlState.accelSetpoint = accelSetpoint;
            }
            // Calculate delta time.
            Double prevTimestamp = pidCtrlState.timestamp;
            pidCtrlState.timestamp = TrcTimer.getCurrentTime();
            pidCtrlState.deltaTime = prevTimestamp != null? pidCtrlState.timestamp - prevTimestamp: 0.0;

            // Calculate position error.
            double prevPosError = pidCtrlState.posError;
            pidCtrlState.posError = inverted? input - pidCtrlState.posSetpoint: pidCtrlState.posSetpoint - input;
            // For continuous input, calculate shortest route to setPoint.
            if (pidCtrlState.inputMin != null && pidCtrlState.inputMax != null)
            {
                double errorBound = (pidCtrlState.inputMax - pidCtrlState.inputMin) / 2.0;
                pidCtrlState.posError = inputMod(pidCtrlState.posError, -errorBound, errorBound);
            }

            // Calculate velocity error (differential error).
            // If deltaTime is zero, this is the first call to pid-calculate or the posSetpoint has changed.
            // In this case, we don't have velocity error (aka error rate). We also reset error integral.
            pidCtrlState.velError =
                pidCtrlState.deltaTime > 0.0? (pidCtrlState.posError - prevPosError)/pidCtrlState.deltaTime: 0.0;

            // Divisor that converts the sum of the terms to power: the battery voltage if the gains produce volts,
            // 1.0 otherwise.
            double outputScale = voltageGainEnabled? getBatteryVoltage(): 1.0;

            // Calculate integral error.
            // Only allow integration if error is within iZone. If enabled, also reset the integral when the error
            // changes sign (crossed the set point) to prevent wind-up overshoot.
            double absPosError = Math.abs(pidCtrlState.posError);
            boolean crossedSetpoint = resetIntegralOnSignChange && prevPosError*pidCtrlState.posError < 0.0;
            if (!crossedSetpoint && pidCtrlState.deltaTime > 0.0 && pidCtrlState.pidCoeffs.kI != 0.0 &&
                (pidCtrlState.pidCoeffs.iZone == 0.0 || absPosError <= pidCtrlState.pidCoeffs.iZone))
            {
                // Make sure the total error doesn't get wound up too much exceeding the Integral range.
                // This is essentially capping the I-term to within the range of minIntegral and maxIntegral, which
                // are in power units (hence the outputScale when the gains produce volts).
                pidCtrlState.totalPosError = TrcUtil.clipRange(
                    pidCtrlState.totalPosError + pidCtrlState.posError * pidCtrlState.deltaTime,
                    minIntegral * outputScale / pidCtrlState.pidCoeffs.kI,
                    maxIntegral * outputScale / pidCtrlState.pidCoeffs.kI);
            }
            else
            {
                pidCtrlState.totalPosError = 0.0;
            }

            // One-shot Bang Bang: hand over to PID control the first time the error reaches the exit threshold.
            if (pidCtrlState.lowBangBangPower != null && pidCtrlState.bangBangExitError != null &&
                pidCtrlState.posError <= pidCtrlState.bangBangExitError)
            {
                pidCtrlState.lowBangBangPower = null;
                pidCtrlState.highBangBangPower = null;
                pidCtrlState.bangBangExitError = null;
                pidCtrlState.totalPosError = 0.0;
            }

            double output;
            if (pidCtrlState.lowBangBangPower != null)
            {
                // Bang Bang powers are already in power units: no voltage gain conversion.
                pidCtrlState.pTerm = pidCtrlState.iTerm = pidCtrlState.dTerm = pidCtrlState.fTerm = 0.0;
                pidCtrlState.sTerm = pidCtrlState.vTerm = pidCtrlState.aTerm = 0.0;
                output = TrcUtil.clipRange(
                    pidCtrlState.posError > 0.0? pidCtrlState.highBangBangPower: pidCtrlState.lowBangBangPower,
                    minOutput, maxOutput);
            }
            else
            {
                // Calculate PIDF output. SQUID mode only changes the P term (square root of the error).
                pidCtrlState.pTerm =
                    squidModeEnabled?
                        pidCtrlState.pidCoeffs.kP*Math.sqrt(absPosError)*Math.signum(pidCtrlState.posError):
                        pidCtrlState.pidCoeffs.kP*pidCtrlState.posError;
                pidCtrlState.iTerm = pidCtrlState.pidCoeffs.kI*pidCtrlState.totalPosError;
                pidCtrlState.dTerm = pidCtrlState.pidCoeffs.kD*pidCtrlState.velError;
                pidCtrlState.fTerm = pidCtrlState.pidCoeffs.kF*pidCtrlState.posSetpoint;
                output = pidCtrlState.pTerm + pidCtrlState.iTerm + pidCtrlState.dTerm + pidCtrlState.fTerm;

                // Calculate FeedForward if any.
                if (pidCtrlState.ffCoeffs != null)
                {
                    if (staticFrictionRamp != null && pidCtrlState.velSetpoint == 0.0)
                    {
                        // Position control with no moving set point: kS in the direction of the error.
                        double ffErr = absPosError - staticFrictionStart;
                        pidCtrlState.sTerm =
                            ffErr <= 0.0? 0.0:
                            pidCtrlState.ffCoeffs.kS*Math.signum(pidCtrlState.posError)*
                            (staticFrictionRamp > 0.0? Math.min(1.0, ffErr/staticFrictionRamp): 1.0);
                    }
                    else
                    {
                        pidCtrlState.sTerm = pidCtrlState.ffCoeffs.kS*Math.signum(pidCtrlState.velSetpoint);
                    }
                    pidCtrlState.vTerm = pidCtrlState.ffCoeffs.kV*pidCtrlState.velSetpoint;
                    pidCtrlState.aTerm = pidCtrlState.ffCoeffs.kA*pidCtrlState.accelSetpoint;
                    output += pidCtrlState.sTerm + pidCtrlState.vTerm + pidCtrlState.aTerm;
                }
                else
                {
                    pidCtrlState.sTerm = pidCtrlState.vTerm = pidCtrlState.aTerm = 0.0;
                }

                // Convert to power (no-op unless the gains produce volts), then clip to the output range.
                output = TrcUtil.clipRange(output / outputScale, minOutput, maxOutput);
            }

            // Apply Ramp Rate limit if any.
            if (rampRate != null)
            {
                double maxChange = rampRate * pidCtrlState.deltaTime;
                double change = TrcUtil.clipRange(output - pidCtrlState.output, -maxChange, maxChange);
                output = pidCtrlState.output + change;
            }
            pidCtrlState.output = output;

            if (tracer.isMsgLevelEnabled(TrcDbgTrace.MsgLevel.DEBUG))
            {
                printPidInfo(tracer, pidCtrlState.verbosePidInfo, pidCtrlState.battery);
            }

            return pidCtrlState.output;
        }
    }   //calculate

    /**
     * This method calculates the PID output applying the PID equation to the given set point targets and current
     * input value.
     *
     * @param input specifies the current input value from the feedback device.
     * @param posSetpoint specifies the position setpoint.
     * @return calculated PID output value.
     */
    public double calculate(double input, double posSetpoint)
    {
        return calculate(input, posSetpoint, null, null);
    }   //calculate

    /**
     * This method calculates the PID output applying the PID equation to the given set point targets and current
     * input value.
     *
     * @param input specifies the current input value from the feedback device.
     * @return calculated PID output value.
     */
    public double calculate(double input)
    {
        return calculate(input, null, null, null);
    }   //calculate

    /**
     * This method calculates the PID output applying the PID equation to the given set point targets and current
     * input value.
     *
     * @return calculated PID output value.
     */
    public double calculate()
    {
        return calculate(pidInput.getAsDouble(), null, null, null);
    }   //calculate

    /**
     * This method converts a continuous input value to a wrap value by performing a modulus operation.
     *
     * @param input specifies the input value to wrap.
     * @param lowerBound specifies the lower bound of the wrap value.
     * @param upperBound specifies the upper bound of the wrap value.
     * @return wrapped value.
     */
    private double inputMod(double input, double lowerBound, double upperBound)
    {
        double modulus = upperBound - lowerBound;
        // Wrap input if it's above the maximum input
        int numMax = (int) ((input - lowerBound) / modulus);
        input -= numMax * modulus;
        // Wrap input if it's below the minimum input
        int numMin = (int) ((input - upperBound) / modulus);
        input -= numMin * modulus;

        return input;
    }   //inputMod

    /**
     * This method displays the PID information on the dashboard for debugging and tuning purpose. Note that the
     * PID info occupies two dashboard lines.
     *
     * @param lineNum specifies the starting line number of the dashboard to display the info.
     */
    public void displayPidInfo(int lineNum)
    {
        synchronized (pidCtrlState)
        {
            dashboard.displayPrintf(
                lineNum,
                instanceName +
                ":Target=" + pidCtrlState.posSetpoint +
                ",Input=" + pidCtrlState.input +
                ",Error=" + pidCtrlState.posError);
            dashboard.displayPrintf(
                lineNum + 1,
                "minOutput=" + minOutput +
                ",Output=" + pidCtrlState.output +
                ",maxOutput=" + maxOutput);
        }
    }   //displayPidInfo

    /**
     * This method prints the PID information to the tracer console. If no tracer is provided, it will attempt to
     * use the debug tracer in this module but if the debug tracer is not enabled, no output will be produced.
     *
     * @param msgTracer specifies the tracer object to print the PID info to.
     * @param verbose specifies true to print verbose info, false to print summary info.
     * @param battery specifies the battery object to get battery info, can be null if not provided.
     */
    public void printPidInfo(TrcDbgTrace msgTracer, boolean verbose, TrcRobotBattery battery)
    {
        if (msgTracer == null)
        {
            msgTracer = tracer;
        }

        synchronized (pidCtrlState)
        {
            if (verbose)
            {
                if (battery != null)
                {
                    msgTracer.traceInfo(
                        instanceName,
                        "Target=" + pidCtrlState.posSetpoint +
                        ", Input=" + pidCtrlState.input +
                        ", dT=" + pidCtrlState.deltaTime +
                        ", CurrErr=" + pidCtrlState.posError +
                        ", ErrRate=" + pidCtrlState.velError +
                        ", lowBangBangPower=" + pidCtrlState.lowBangBangPower +
                        ", highBangBangPower=" + pidCtrlState.highBangBangPower +
                        ", bangBangExitError=" + pidCtrlState.bangBangExitError +
                        ", Output=" + pidCtrlState.output + "(" + minOutput + "/" + maxOutput +
                        "), PIDFTerms=" + pidCtrlState.pTerm +
                        "/" + pidCtrlState.iTerm +
                        "/" + pidCtrlState.dTerm +
                        "/" + pidCtrlState.fTerm +
                        ", FFTerms=" + pidCtrlState.sTerm +
                        "/" + pidCtrlState.vTerm +
                        "/" + pidCtrlState.aTerm +
                        ", Volt=" + battery.getVoltage() +
                        "(" + battery.getLowestVoltage() + ")");
                }
                else
                {
                    msgTracer.traceInfo(
                        instanceName,
                        "Target=" + pidCtrlState.posSetpoint +
                        ", Input=" + pidCtrlState.input +
                        ", dT=" + pidCtrlState.deltaTime +
                        ", CurrErr=" + pidCtrlState.posError +
                        ", ErrRate=" + pidCtrlState.velError +
                        ", lowBangBangPower=" + pidCtrlState.lowBangBangPower +
                        ", highBangBangPower=" + pidCtrlState.highBangBangPower +
                        ", bangBangExitError=" + pidCtrlState.bangBangExitError +
                        ", Output=" + pidCtrlState.output + "(" + minOutput + "/" + maxOutput +
                        "), PIDFTerms=" + pidCtrlState.pTerm +
                        "/" + pidCtrlState.iTerm +
                        "/" + pidCtrlState.dTerm +
                        "/" + pidCtrlState.fTerm +
                        ", FFTerms=" + pidCtrlState.sTerm +
                        "/" + pidCtrlState.vTerm +
                        "/" + pidCtrlState.aTerm);
                }
            }
            else
            {
                if (battery != null)
                {
                    msgTracer.traceInfo(
                        instanceName,
                        "Target=" + pidCtrlState.posSetpoint +
                        ", Input=" + pidCtrlState.input +
                        ", dT=" + pidCtrlState.deltaTime +
                        ", CurrErr=" + pidCtrlState.posError +
                        ", ErrRate=" + pidCtrlState.velError +
                        ", lowBangBangPower=" + pidCtrlState.lowBangBangPower +
                        ", highBangBangPower=" + pidCtrlState.highBangBangPower +
                        ", bangBangExitError=" + pidCtrlState.bangBangExitError +
                        ", Output=" + pidCtrlState.output + "(" + minOutput + "/" + maxOutput +
                        "), Volt=" + battery.getVoltage() +
                        "(" + battery.getLowestVoltage() + ")");
                }
                else
                {
                    msgTracer.traceInfo(
                        instanceName,
                        "Target=" + pidCtrlState.posSetpoint +
                        ", Input=" + pidCtrlState.input +
                        ", dT=" + pidCtrlState.deltaTime +
                        ", CurrErr=" + pidCtrlState.posError +
                        ", ErrRate=" + pidCtrlState.velError +
                        ", lowBangBangPower=" + pidCtrlState.lowBangBangPower +
                        ", highBangBangPower=" + pidCtrlState.highBangBangPower +
                        ", bangBangExitError=" + pidCtrlState.bangBangExitError +
                        ", Output=" + pidCtrlState.output + "(" + minOutput + "/" + maxOutput + ")");
                }
            }
        }
    }   //printPidInfo

    /**
     * This method prints the PID information to the default debug tracer.
     */
    public void printPidInfo()
    {
        printPidInfo(null, false, null);
    }   //printPidInfo

}   //class TrcPidController
