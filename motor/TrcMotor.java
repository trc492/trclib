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

package trclib.motor;

import java.util.ArrayList;
import java.util.Objects;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.function.DoubleSupplier;

import trclib.controller.TrcPidController;
import trclib.controller.TrcTrapezoidProfile;
import trclib.dataprocessor.TrcUtil;
import trclib.robotcore.TrcDbgTrace;
import trclib.robotcore.TrcEvent;
import trclib.robotcore.TrcExclusiveSubsystem;
import trclib.robotcore.TrcPresets;
import trclib.robotcore.TrcRobot;
import trclib.robotcore.TrcTaskMgr;
import trclib.robotcore.TrcTaskMgr.TaskType;
import trclib.sensor.TrcDigitalInput;
import trclib.sensor.TrcEncoder;
import trclib.sensor.TrcMotorLimitSwitch;
import trclib.sensor.TrcOdometrySensor;
import trclib.sensor.TrcRobotBattery;
import trclib.sensor.TrcTriggerDigitalInput;
import trclib.sensor.TrcTrigger.TriggerMode;
import trclib.timer.TrcElapsedTimer;
import trclib.timer.TrcPerformanceTimer;
import trclib.timer.TrcTimer;

/**
 * This class implements a platform independent generic motor controller. Typically, this class is extended by a
 * platform dependent motor controller class. Not all motor controllers are created equal. Some have more features
 * than the others. This class attempts to simulate some of the features in software. If the platform dependent motor
 * controller supports those features in hardware it should override the corresponding methods and call the hardware
 * directly. For some features that there is no software emulation, this class will throw an
 * UnsupportedOperationException.
 */
public abstract class TrcMotor implements TrcMotorController, TrcExclusiveSubsystem, TrcOdometrySensor
{
    private static final String moduleName = TrcMotor.class.getSimpleName();

    /**
     * This class contains tunable parameters of the motor.
     */
    public static class PidParams
    {
        public TrcPidController.PidCoefficients pidCoeffs = null;
        public TrcPidController.FFCoefficients ffCoeffs = null;
        public double pidTolerance = 1.0;
        public double pidSettling = 0.0;
        public boolean useSoftwarePid = true;
        public boolean enableSquid = false;
        public boolean enableIntegralReset = false;
        public boolean voltageGainEnabled = false;
        public Double holdDeadband = null;
        public Double staticFrictionRamp = null;
        public double pidTarget = 0.0;

        /**
         * This method sets the PID Coefficients of the motor. The PID Coefficients could be for position control,
         * velocity control or current control.
         *
         * @param pidCoeffs specifies the PID Coefficients.
         * @return this object for chaining.
         */
        public PidParams setPidCoefficients(TrcPidController.PidCoefficients pidCoeffs)
        {
            this.pidCoeffs = pidCoeffs;
            return this;
        }   //setPidCoefficients

        /**
         * This method sets the PID Coefficients of the motor. The PID Coefficients could be for position control,
         * velocity control or current control.
         *
         * @param kP specifies Kp value.
         * @param kI specifies Ki value.
         * @param kD specifies Kd value.
         * @param kF specifies Kf value.
         * @param iZone specifies iZone value.
         * @return this object for chaining.
         */
        public PidParams setPidCoefficients(double kP, double kI, double kD, double kF, double iZone)
        {
            this.pidCoeffs = new TrcPidController.PidCoefficients(kP, kI, kD, kF, iZone);
            return this;
        }   //setPidCoefficients

        /**
         * This method sets the PID Coefficients of the motor. The PID Coefficients could be for position control,
         * velocity control or current control.
         *
         * @param kP specifies Kp value.
         * @param kI specifies Ki value.
         * @param kD specifies Kd value.
         * @param kF specifies Kf value.
         * @return this object for chaining.
         */
        public PidParams setPidCoefficients(double kP, double kI, double kD, double kF)
        {
            this.pidCoeffs = new TrcPidController.PidCoefficients(kP, kI, kD, kF, 0.0);
            return this;
        }   //setPidCoefficients

        /**
         * This method sets the PID Coefficients of the motor. The PID Coefficients could be for position control,
         * velocity control or current control.
         *
         * @param kP specifies Kp value.
         * @param kI specifies Ki value.
         * @param kD specifies Kd value.
         * @return this object for chaining.
         */
        public PidParams setPidCoefficients(double kP, double kI, double kD)
        {
            this.pidCoeffs = new TrcPidController.PidCoefficients(kP, kI, kD, 0.0, 0.0);
            return this;
        }   //setPidCoefficients

        /**
         * This method sets the FeedForward Coefficients of the motor.
         *
         * @param ffCoeffs specifies FeedFprward Coefficients.
         * @return this object for chaining.
         */
        public PidParams setFFCoefficients(TrcPidController.FFCoefficients ffCoeffs)
        {
            this.ffCoeffs = ffCoeffs;
            return this;
        }   //setFFCoefficients

        /**
         * This method sets the FeedForward Coefficients of the motor.
         *
         * @param kS specifies Ks value.
         * @param kV specifies Kv value.
         * @param kA specifies Ka value.
         * @return this object for chaining.
         */
        public PidParams setFFCoefficients(double kS, double kV, double kA)
        {
            this.ffCoeffs = new TrcPidController.FFCoefficients(kS, kV ,kA);
            return this;
        }   //setFFCoefficients

        /**
         * This method sets parameters related to PID control.
         *
         * @param pidTolerance specifies PID tolerance.
         * @param pidSettling specifies PID settling time in seconds.
         * @param useSoftwarePid specifies true to use software PID control, false to use motor native PID control.
         * @param enableSquid specifies true to enable SQUID, false to disable.
         * @return this object for chaining.
         */
        public PidParams setPidControlParams(
            double pidTolerance, double pidSettling, boolean useSoftwarePid, boolean enableSquid)
        {
            if (this.holdDeadband != null && this.holdDeadband <= pidTolerance)
            {
                throw new IllegalStateException("PidTolerance must be smaller than HoldDeadband.");
            }

            this.pidTolerance = pidTolerance;
            this.pidSettling = pidSettling;
            this.useSoftwarePid = useSoftwarePid;
            this.enableSquid = enableSquid;
            return this;
        }   //setPidControlParams

        /**
         * This method sets parameters related to PID control.
         *
         * @param pidTolerance specifies PID tolerance.
         * @param pidSettling specifies PID settling time in seconds.
         * @param useSoftwarePid specifies true to use software PID control, false to use motor native PID control.
         * @return this object for chaining.
         */
        public PidParams setPidControlParams(double pidTolerance, double pidSettling, boolean useSoftwarePid)
        {
            return setPidControlParams(pidTolerance, pidSettling, useSoftwarePid, false);
        }   //setPidControlParams

        /**
         * This method sets parameters related to PID control.
         *
         * @param pidTolerance specifies PID tolerance.
         * @param useSoftwarePid specifies true to use software PID control, false to use motor native PID control.
         * @return this object for chaining.
         */
        public PidParams setPidControlParams(double pidTolerance, boolean useSoftwarePid)
        {
            return setPidControlParams(pidTolerance, 0.0, useSoftwarePid, false);
        }   //setPidControlParams

        /**
         * This method sets parameters related to PID control.
         *
         * @param useSoftwarePid specifies true to use software PID control, false to use motor native PID control.
         * @return this object for chaining.
         */
        public PidParams setPidControlParams(boolean useSoftwarePid)
        {
            return setPidControlParams(0.0, 0.0, useSoftwarePid, false);
        }   //setPidControlParams

        /**
         * This method enables/disables resetting the PID integral when the error changes sign.
         * Note: IntegralReset does not apply to velocity and current PID control.
         *
         * @param enable specifies true to enable integral reset, false to disable.
         * @return this object for chaining.
         */
        public PidParams setIntegralResetEnabled(boolean enable)
        {
            this.enableIntegralReset = enable;
            return this;
        }   //setIntegralResetEnabled

        /**
         * This method enables/disables voltage gain of software PID control: the PID and FeedForward gains scale the
         * error into volts, and the sum is divided by the battery voltage to get power (see
         * TrcPidController.setVoltageGainEnabled). Use it with gains in volts, e.g. characterized drive velocity
         * feedforward gains. Not applicable to motor native PID control.
         *
         * @param enable specifies true if the gains are in volts, false if they are in power.
         * @return this object for chaining.
         */
        public PidParams setVoltageGainEnabled(boolean enable)
        {
            this.voltageGainEnabled = enable;
            return this;
        }   //setVoltageGainEnabled

        /**
         * This method sets the hold deadband. When holding target, once the motor is on target (within pidTolerance
         * for pidSettling), the motor output is turned off and the integral is cleared. It re-engages PID control
         * when the error grows beyond the deadband. This prevents the motor from hunting within mechanical backlash.
         * Note: this is only applicable for software position PID control.
         *
         * @param deadband specifies the re-engage tolerance, must be greater than pidTolerance.
         * @return this object for chaining.
         */
        public PidParams setHoldDeadband(double deadband)
        {
            if (deadband <= this.pidTolerance)
            {
                throw new IllegalStateException(
                    "Must set PidTolerance first and deadband value must be greater than PidTolerance.");
            }

            this.holdDeadband = deadband;
            return this;
        }   //setHoldDeadband

        /**
         * This method sets the error range over which the FeedForward kS is phased in when position control has no
         * moving velocity set point (no motion profile, or holding at its end): kS applies in the direction of the
         * error, starting at the hold deadband (0 without one) and reaching full kS after this range (see
         * TrcPidController.setStaticFrictionWindow). Default is pidTolerance. Only applicable for software position
         * PID control with FeedForward coefficients.
         *
         * @param ramp specifies the ramp range in position units (0 for no ramp).
         * @return this object for chaining.
         */
        public PidParams setStaticFrictionRamp(double ramp)
        {
            this.staticFrictionRamp = ramp;
            return this;
        }   //setStaticFrictionRamp

        /**
         * This method sets parameters related to tuning.
         *
         * @param pidTarget specifies PID control target value.
         */
        public PidParams setTuningParams(double pidTarget)
        {
            this.pidTarget = pidTarget;
            return this;
        }   //setTuningParams

        @Override
        public String toString()
        {
            return "(pidCoeffs=" + pidCoeffs +
                   ",ffCoeffs=" + ffCoeffs +
                   ",pidTolerance=" + pidTolerance +
                   ",pidSettling=" + pidSettling +
                   ",useSoftwarePid=" + useSoftwarePid +
                   ",enableSquid=" + enableSquid +
                   ",enableIntegralReset=" + enableIntegralReset +
                   ",voltageGainEnabled=" + voltageGainEnabled +
                   ",holdDeadband=" + holdDeadband +
                   ",staticFrictionRamp=" + staticFrictionRamp +
                   ",pidTarget=" + pidTarget + ")";
        }   //toString
    }   //PidParams

    /**
     * This class contains the parameters for waiting for a valid absolute encoder reading and syncing the motor
     * position to it (see waitForValidPosition and syncPosition). The defaults assume positions in degrees.
     */
    public static class SyncParams
    {
        private double settleTolerance = 1.0;
        private double settleTime = 0.1;
        private double timeout = 1.0;
        private double verifyTolerance = 1.0;
        private double verifyTime = 0.1;
        private Double minValidRawReading = null;

        /**
         * This method returns the string form of the params.
         *
         * @return string form of the params.
         */
        @Override
        public String toString()
        {
            return "(settle=" + settleTolerance + "/" + settleTime + "/" + timeout +
                   ",verify=" + verifyTolerance + "/" + verifyTime +
                   ",minValidRaw=" + minValidRawReading + ")";
        }   //toString

        /**
         * This method sets when an absolute encoder reading is settled: it stays within settleTolerance for
         * settleTime.
         *
         * @param settleTolerance specifies the tolerance in scaled units.
         * @param settleTime specifies the settle time in seconds.
         * @param timeout specifies how long to wait for a settled reading in seconds.
         * @return this object for chaining.
         */
        public SyncParams setSettling(double settleTolerance, double settleTime, double timeout)
        {
            this.settleTolerance = settleTolerance;
            this.settleTime = settleTime;
            this.timeout = timeout;
            return this;
        }   //setSettling

        /**
         * This method sets how the sync is verified: after the reset, the motor position must match the absolute
         * position within verifyTolerance, read back for up to verifyTime (a hardware reset over CAN takes a frame or
         * two to report).
         *
         * @param verifyTolerance specifies the tolerance in scaled units.
         * @param verifyTime specifies how long to read back in seconds.
         * @return this object for chaining.
         */
        public SyncParams setVerify(double verifyTolerance, double verifyTime)
        {
            this.verifyTolerance = verifyTolerance;
            this.verifyTime = verifyTime;
            return this;
        }   //setVerify

        /**
         * This method sets the minimum valid raw reading, for encoders that read near 0 when unpowered (e.g. Axon
         * servo analog encoders read 0 V until the servo is powered).
         *
         * @param minValidRawReading specifies a raw reading at or below which the reading is not valid.
         * @return this object for chaining.
         */
        public SyncParams setMinValidRawReading(double minValidRawReading)
        {
            this.minValidRawReading = minValidRawReading;
            return this;
        }   //setMinValidRawReading

    }   //class SyncParams

    public static class ExternalSensors
    {
        private TrcDigitalInput lowerLimitSwitch = null;
        private boolean lowerLimitSwitchInverted = false;
        private TrcDigitalInput upperLimitSwitch = null;
        private boolean upperLimitSwitchInverted = false;
        private TrcEncoder encoder = null;
        private boolean encoderInverted = false;

        /**
         * This method sets the lower limit switch properties.
         *
         * @param limitSwitch specifies the lower limit switch object if there is one, null otherwise.
         * @param inverted specifies true if the limit switch is normally open, false if normally close.
         * @return this object for chaining.
         */
        public ExternalSensors setLowerLimitSwitch(TrcDigitalInput limitSwitch, boolean inverted)
        {
            this.lowerLimitSwitch = limitSwitch;
            this.lowerLimitSwitchInverted = inverted;
            return this;
        }   //setLowerLimitSwitch

        /**
         * This method sets the upper limit switch properties.
         *
         * @param limitSwitch specifies the upper limit switch object if there is one, null otherwise.
         * @param inverted specifies true if the limit switch is normally open, false if normally close.
         * @return this object for chaining.
         */
        public ExternalSensors setUpperLimitSwitch(TrcDigitalInput limitSwitch, boolean inverted)
        {
            this.upperLimitSwitch = limitSwitch;
            this.upperLimitSwitchInverted = inverted;
            return this;
        }   //setUpperLimitSwitch

        /**
         * This method sets whether the actuator has an external encoder.
         *
         * @param encoder specifies the external encoder if there is one, null otherwise.
         * @param inverted specifies true if the encoder is inverted, false otherwise.
         * @return this object for chaining.
         */
        public ExternalSensors setEncoder(TrcEncoder encoder, boolean inverted)
        {
            this.encoder = encoder;
            this.encoderInverted = inverted;
            return this;
        }   //setEncoder

        /**
         * This method returns the string format of the Params info.
         *
         * @return string format of the params info.
         */
        @Override
        public String toString()
        {
            return "lowerLimitSwitch=" + lowerLimitSwitch +
                   ",lowerLimitInverted=" + lowerLimitSwitchInverted +
                   ",upperLimitSwitch=" + upperLimitSwitch +
                   ",upperLimitInverted=" + upperLimitSwitchInverted +
                   ",encoder=" + encoder +
                   ",encoderInverted=" + encoderInverted;
        }   //toString

    }   //class ExternalSensors

    /**
     * This class encapsulates a follower motor with the associated scale factor.
     */
    protected static class FollowerMotor
    {
        TrcMotor motor;
        double valueScale;
        boolean nativeFollower;

        /**
         * Constructor: Create an instance of the object.
         *
         * @param motor specifies the follower motor.
         * @param scale specifies the value scale for the follower motor, 1.0 by default.
         * @param nativeFollower specifies true if the motor supports following natively, false otherwise.
         */
        FollowerMotor(TrcMotor motor, double scale, boolean nativeFollower)
        {
            this.motor = motor;
            this.valueScale = scale;
            this.nativeFollower = nativeFollower;
        }   //FollowerMotor
    }   //class FollowerMotor

    /**
     * Some actuators are non-linear. The load may vary depending on the position. For example, raising an arm
     * against gravity will have the maximum load when the arm is horizontal and zero load when vertical. This
     * caused problem when applying PID control on this kind of actuator because PID controller is only good at
     * controlling linear actuators. To make PID controller works for non-linear actuators, we need to add power
     * compensation that counteracts the non-linear component of the load so that PID only deals with the resulting
     * linear load. However, a generic PID controller doesn't understand the actuator and has no way to come up
     * with the compensation. Therefore, it is up to the user of the TrcMotor to provide this interface for
     * computing the output compensation.
     * <p>
     * It also works with the motor controller's own position and velocity PID control if the motor controller supports
     * feedforward (e.g. TalonFX, SPARK MAX): the compensation is sent to it together with the target, and the motor
     * controller adds it to its PID output all the time. It is only sent again when it has changed.
     * </p>
     */
    public interface PowerCompensation
    {
        /**
         * This method is called to compute the power compensation to counteract the varying non-linear load. If the
         * compensation depends on the direction, use the sign of the motor velocity (the way it is moving) or of the
         * PID target minus the motor position (the way it has to go). Don't use the motor power for that: it changes
         * sign when the motor slows down and it includes the last compensation.
         *
         * @param motor specifies the motor object the compensation is for.
         * @return compensation value of the actuator: in motor power with software PID control. With the motor
         *         controller's own PID control, in volts if voltage compensation is enabled, in motor power otherwise.
         */
        double getCompensation(TrcMotor motor);

    }   //interface PowerCompensation

    private enum ControlMode
    {
        Power,
        Velocity,
        Position,
        Current
    }   //enum ControlMode

    /**
     * This class encapsulates all the parameters required to perform an operation. The operation can be a setPower,
     * setVelocity, setPosition or setCurrent.
     */
    private static class TaskParams
    {
        ControlMode currControlMode = ControlMode.Power;
        ControlMode setToControlMode = ControlMode.Power;
        // If softwarePidCtrl is not null, the operation is a software PID control using this PID controller.
        TrcPidController softwarePidCtrl = null;
        Double softwarePidTolerance = null;
        PowerCompensation powerComp = null;
        // motorValue can be power, velocity, position or current depending on controlMode.
        double motorValue = 0.0;
        // duration is only applicable for Power, Velocity and Current.
        double duration = 0.0;
        TrcEvent notifyEvent = null;
        // holdTarget is only applicable for Position.
        boolean holdTarget = false;
        boolean inHoldDeadband = false;
        // powerLimit is only applicable for Position.
        Double powerLimit = 1.0;
        // timeout is only applicable for Position.
        double timeout = 0.0;
        // prevPosTarget is used for setPidPower.
        Double prevPosTarget = null;
        double calPower;
        boolean calibrating = false;
        TrcEvent zeroCalCallbackEvent = null;
        double zeroCalTimeout = 0.0;
        Double zeroCalExpiredTime = null;
        // Stall protection.
        double stallMinPower = 0.0;
        double stallTolerance = 0.0;
        double stallTimeout = 0.0;
        double resetTimeout = 0.0;
        boolean stalled = false;
        double prevPos = 0.0;
        Double prevTime = null;
    }   //class TaskParams

    //
    // Global objects.
    //
    private static final ArrayList<TrcMotor> odometryMotors = new ArrayList<>();
    private static TrcTaskMgr.TaskObject odometryTaskObj;
    protected static TrcElapsedTimer motorGetPositionElapsedTimer;
    protected static TrcElapsedTimer motorSetPowerElapsedTimer;
    protected static TrcElapsedTimer motorSetVelocityElapsedTimer;
    protected static TrcElapsedTimer motorSetPositionElapsedTimer;
    protected static TrcElapsedTimer motorSetCurrentElapsedTimer;

    private final ArrayList<FollowerMotor> followingMotorsList = new ArrayList<>();
    private final TaskParams taskParams = new TaskParams();

    public final TrcDbgTrace tracer;
    protected final String instanceName;
    private final TrcDigitalInput lowerLimitSwitch; // for software simulation
    private final TrcDigitalInput upperLimitSwitch; // for software simulation
    private final TrcEncoder encoder;               // for software simulation
    private final TrcOdometrySensor.Odometry odometry;
    private final TrcTimer timer;
    private TrcPerformanceTimer pidCtrlTaskPerformanceTimer = null;
    private boolean odometryEnabled = false;
    // Configurations for software simulation of motor controller features.
    private boolean softwarePidEnabled = false;
    private Double batteryNominalVoltage = null;
    // Software position motion profile (null if none), and the start time of the profiled move it is running (null
    // when not in software position control with the profile).
    private TrcTrapezoidProfile motionProfile = null;
    private Double profileStartTime = null;
    // True while the motion profile is suspended (kept, but not used by new position targets).
    private boolean profileSuspended = false;
    private boolean limitSwitchesSwapped = false;
    private boolean lowerLimitSwitchEnabled = false;
    private boolean upperLimitSwitchEnabled = false;
    private Double softLowerLimit = null;   // in scaled units.
    private Double softUpperLimit = null;   // in scaled units.
    private boolean softLimitsSwapped = false;
    // True if the motor controller enforces the soft limits, false if this class does.
    private boolean nativeSoftLimits = false;
    // Soft limits the motor controller has, in sensor units.
    private Double nativeRevSoftLimit = null;
    private Double nativeFwdSoftLimit = null;
    private double sensorScale = 1.0;
    private double sensorOffset = 0.0;
    private double sensorZeroOffset = 0.0;
    private double zeroPosition = 0.0;      // in scaled units.
    private double currMotorPower = 0.0;
    // Used to remember previous set values so to optimize if value set is the same as previous set values.
    private Double profiledVelocity;
    private Double controllerPower;
    private Double controllerVelocity;
    private Double controllerPosition;
    private Double controllerPowerLimit;
    private Double controllerFeedforward;
    private Double controllerCurrent;
    // Software PID controllers.
    private TrcPidController velPidCtrl = null;
    // Previous software velocity PID target, to compute the target acceleration for the feedforward.
    private Double prevVelTarget = null;
    private double prevVelTargetTime = 0.0;
    private PidParams velPidParams = null;
    private PowerCompensation velPowerComp = null;
    private TrcPidController posPidCtrl = null;
    private PidParams posPidParams = null;
    private PowerCompensation posPowerComp = null;
    private TrcPidController currentPidCtrl = null;
    private PidParams currentPidParams = null;
    private PowerCompensation currentPowerComp = null;
    private Double closeLoopControlTarget = null;
    // Tracer config.
    private boolean tracePidInfo = false;
    private boolean verbosePidInfo = false;
    private TrcRobotBattery battery = null;
    // Reset position on digital trigger support.
    private TrcTriggerDigitalInput digitalTrigger;
    private TrcEvent.Callback triggerCallback;
    private AtomicBoolean triggerCallbackContext;
    private TrcEvent triggerCallbackEvent;
    // Presets.
    private boolean velocityPresets = false;
    private TrcPresets presets;

    /**
     * Constructor: Create an instance of the object.
     *
     * @param instanceName specifies the instance name.
     * @param sensors specifies external sensors, can be null if none.
     * @param pidCtrlInterval specifies how fast to run the PID control loop in msec, null if running at default rate
     *        of the OUTPUT_TASK.
     */
    public TrcMotor(String instanceName, ExternalSensors sensors, Long pidCtrlInterval)
    {
        this.tracer = new TrcDbgTrace();
        this.instanceName = instanceName;
        if (sensors != null)
        {
            lowerLimitSwitch = sensors.lowerLimitSwitch;
            if (lowerLimitSwitch != null)
            {
                lowerLimitSwitch.setInverted(sensors.lowerLimitSwitchInverted);
            }

            upperLimitSwitch = sensors.upperLimitSwitch;
            if (upperLimitSwitch != null)
            {
                upperLimitSwitch.setInverted(sensors.upperLimitSwitchInverted);
            }

            encoder = sensors.encoder;
            if (encoder != null)
            {
                encoder.setInverted(sensors.encoderInverted);
            }
       }
        else
        {
            lowerLimitSwitch = null;
            upperLimitSwitch = null;
            encoder = null;
        }

        odometry = new TrcOdometrySensor.Odometry(this);
        timer = new TrcTimer(instanceName);
        TrcTaskMgr.TaskObject pidCtrlTaskObj = TrcTaskMgr.createTask(instanceName + ".pidCtrlTask", this::pidCtrlTask);
        if (pidCtrlInterval != null)
        {
            pidCtrlTaskObj.registerTask(TaskType.STANDALONE_TASK, pidCtrlInterval);
        }
        else
        {
            pidCtrlTaskObj.registerTask(TaskType.OUTPUT_TASK);
        }

        if (odometryTaskObj == null)
        {
            // Odometry task is a singleton that manages odometry of all motors. The task reads the odometry of all
            // motors periodically.
            // This will be a STANDALONE_TASK so that it won't degrade the host task with long delay waiting for the
            // hardware. If we create individual task for each motor, moving them to STANDALONE_TASK will create too
            // many threads.
            odometryTaskObj = TrcTaskMgr.createTask(moduleName + ".odometryTask", TrcMotor::odometryTask);
            TrcTaskMgr.TaskObject odometryCleanupTaskObj = TrcTaskMgr.createTask(
                instanceName + ".odometryCleanupTask", this::odometryCleanupTask);
            odometryCleanupTaskObj.registerTask(TaskType.STOP_TASK);
        }
    }   //TrcMotor

    /**
     * Constructor: Create an instance of the object.
     *
     * @param instanceName specifies the instance name.
     * @param sensors specifies external sensors, can be null if none.
     */
    public TrcMotor(String instanceName, ExternalSensors sensors)
    {
        this(instanceName, sensors, null);
    }   //TrcMotor

    /**
     * Constructor: Create an instance of the object.
     *
     * @param instanceName specifies the instance name.
     */
    public TrcMotor(String instanceName)
    {
        this(instanceName, null);
    }   //TrcMotor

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
     * This method enables/disables performance monitoring of the PID control task.
     *
     * @param enabled specifies true to enable, false to disable.
     */
    public void setPerformanceMonitorEnabled(boolean enabled)
    {
        if (!enabled)
        {
            pidCtrlTaskPerformanceTimer = null;
        }
        else if (pidCtrlTaskPerformanceTimer == null)
        {
            pidCtrlTaskPerformanceTimer = new TrcPerformanceTimer("pidCtrlTask");
        }
    }   //setPerformanceMonitorEnabled

    /**
     * This method sets the message trace level for the tracer.
     *
     * @param msgLevel specifies the message level.
     * @param tracePidInfo specifies true to enable tracing of PID info, false otherwise.
     * @param verbosePidInfo specifies true to trace verbose PID info, false otherwise.
     * @param battery specifies the battery object to get battery info for the message.
     */
    public void setTraceLevel(
        TrcDbgTrace.MsgLevel msgLevel, boolean tracePidInfo, boolean verbosePidInfo, TrcRobotBattery battery)
    {
        tracer.setTraceLevel(msgLevel);
        this.tracePidInfo = tracePidInfo;
        this.verbosePidInfo = verbosePidInfo;
        this.battery = battery;
    }   //setTraceLevel

    /**
     * This method converts position sensor units to scaled units.
     *
     * @param pos specifies position in sensor units.
     * @return position in scaled units.
     */
    public double convertPositionToScaledUnits(double pos)
    {
        return (pos - sensorZeroOffset)*sensorScale - zeroPosition + sensorOffset;
    }   //convertPositionToScaledUnits

    /**
     * This method converts position scaled units to sensor units.
     *
     * @param pos specifies position in scaled units.
     * @return position in sensor units.
     */
    public double convertPositionToSensorUnits(double pos)
    {
        return (pos - sensorOffset + zeroPosition)/sensorScale + sensorZeroOffset;
    }   //convertPositionToSensorUnits

    //
    // Implements TrcMotorController interface simulating features that the motor controller does not have support
    // for. If the motor controller does support any of these features, it should override these methods and provide
    // direct support in hardware.
    //

    /**
     * This method enables/disables voltage compensation so that it will maintain the motor output regardless of
     * battery voltage.
     *
     * @param batteryNominalVoltage specifies the nominal voltage of the battery to enable, null to disable.
     */
    @Override
    public void setVoltageCompensationEnabled(Double batteryNominalVoltage)
    {
        this.batteryNominalVoltage = batteryNominalVoltage;
    }   //setVoltageCompensationEnabled

    /**
     * This method checks if voltage compensation is enabled.
     *
     * @return true if voltage compensation is enabled, false if disabled.
     */
    @Override
    public boolean isVoltageCompensationEnabled()
    {
        return batteryNominalVoltage != null;
    }   //isVoltageCompensationEnabled

    /**
     * This method enables the motor controller's own (native) motion profile. TrcMotor has none: a motor controller
     * class that has one overrides this. For software PID control, use enableMotionProfile(TrcTrapezoidProfile).
     *
     * @param velocity specifies the cruise velocity in the controller's units per second.
     * @param acceleration specifies the acceleration in the controller's units per second squared.
     * @param jerk specifies the jerk in the controller's units per second cubed.
     * @param tolerance specifies the allowed profile error in the controller's units.
     * @throws UnsupportedOperationException always (no native motion profile).
     */
    @Override
    public void enableNativeMotionProfile(double velocity, double acceleration, double jerk, double tolerance)
    {
        throw new UnsupportedOperationException(
            instanceName + ": no native motion profile, use enableMotionProfile(TrcTrapezoidProfile).");
    }   //enableNativeMotionProfile

    /**
     * This method disables the motor controller's own (native) motion profile. TrcMotor has none: nothing to do.
     */
    @Override
    public void disableNativeMotionProfile()
    {
    }   //disableNativeMotionProfile

    /**
     * This method enables software motion profile support: software position PID control then follows the trapezoid
     * profile to the target, its position set point moving along the profile with velocity and acceleration
     * FeedForward, instead of aiming at the target directly. The profile can have a deceleration different from its
     * acceleration and direction-dependent limits (TrcTrapezoidProfile.setNegativeDirectionLimits). The profile
     * belongs to this motor from then on.
     *
     * @param profile specifies the profile, in scaled units.
     */
    public void enableMotionProfile(TrcTrapezoidProfile profile)
    {
        synchronized (taskParams)
        {
            motionProfile = profile;
            profileStartTime = null;
        }
    }   //enableMotionProfile

    /**
     * This method suspends or resumes the software motion profile, keeping it configured: while suspended, new
     * position targets go straight to the target (plain PID), e.g. while following a target that moves every loop,
     * where restarting a profile each loop would only add lag. It takes effect from the next setPosition.
     *
     * @param suspend specifies true to suspend the profile, false to resume it.
     */
    public void suspendMotionProfile(boolean suspend)
    {
        synchronized (taskParams)
        {
            profileSuspended = suspend;
        }
    }   //suspendMotionProfile

    /**
     * This method checks if the software motion profile is suspended (see suspendMotionProfile).
     *
     * @return true if suspended, false otherwise.
     */
    public boolean isMotionProfileSuspended()
    {
        synchronized (taskParams)
        {
            return profileSuspended;
        }
    }   //isMotionProfileSuspended

    /**
     * This method disables software motion profile support.
     */
    public void disableMotionProfile()
    {
        synchronized (taskParams)
        {
            motionProfile = null;
            profileStartTime = null;
        }
    }   //disableMotionProfile

    /**
     * This method returns the current profiled velocity when running to the set position target.
     *
     * @return profiled velocity at the current position (signed toward the target), 0 without a motion profile.
     */
    public double getProfiledPositionVelocity()
    {
        return profiledVelocity != null? profiledVelocity: 0.0;
    }   //getProfiledPositionVelocity

    /**
     * This method adds the given motor to the list that will follow this motor. It should only be called by the
     * given motor to add it to the follower list of the motor it wants to follow.
     *
     * @param motor specifies the motor that will follow this motor.
     * @param scale specifies the value scale for the follower motor, 1.0 by default.
     * @param nativeFollower specifies true if the motor supports following natively, false otherwise.
     */
    protected void addFollower(TrcMotor motor, double scale, boolean nativeFollower)
    {
        synchronized (followingMotorsList)
        {
            for (FollowerMotor follower: followingMotorsList)
            {
                if (motor == follower.motor)
                {
                    // Motor is already in the list, do nothing.
                    return;
                }
            }
            followingMotorsList.add(new FollowerMotor(motor, scale, nativeFollower));
        }
    }   //addFollower

    /**
     * This method sets this motor to follow another motor.
     *
     * @param motor specifies the motor to follow.
     * @param inverted specifies true if this motor is inverted from the motor it is following, false otherwise.
     * @param scale specifies the value scale for the follower motor, 1.0 by default.
     */
    @Override
    public void follow(TrcMotor motor, boolean inverted, double scale)
    {
        motor.addFollower(this, scale, false);
        setMotorInverted(motor.isMotorInverted() ^ inverted);
    }   //follow

    /**
     * This method sets this motor to follow another motor.
     *
     * @param motor specifies the motor to follow.
     * @param inverted specifies true if this motor is inverted from the motor it is following, false otherwise.
     */
    public void follow(TrcMotor motor, boolean inverted)
    {
        follow(motor, inverted, 1.0);
    }   //follow

    /**
     * This method returns the follower with the specified index.
     *
     * @param index specifies the follower index.
     * @return follower.
     */
    @Override
    public TrcMotor getFollower(int index)
    {
        TrcMotor follower = null;

        synchronized (followingMotorsList)
        {
            if (index < followingMotorsList.size())
            {
                follower = followingMotorsList.get(index).motor;
            }
        }

        return follower;
    }   //getFollower

    //
    // TrcMotor only methods. Subclass should not override these methods unless you know what you are doing.
    //

    /**
     * This method sets stall protection. When stall protection is turned ON, it will monitor the motor movement for
     * stalled condition. A motor is considered stalled if:
     * - the power applied to the motor is above or equal to stallMinPower.
     * - the motor has not moved or movement stayed within stallTolerance for at least stallTimeout.
     * Note: By definition, holding target position doing software PID control is stalling. If you decide to enable
     *       stall protection while holding target, please make sure to set a stallMinPower much greater than the
     *       power necessary to hold position against gravity, for example. However, if you want to zero calibrate
     *       on motor stall (e.g. don't have lower limit switch), you want to make sure calPower is at least
     *       stallMinPower.
     *
     * @param stallMinPower specifies the minimum motor power to detect stalled condition. If the motor power is
     *                      below stallMinPower, it won't consider it as a stalled condition even if the motor does
     *                      not move.
     * @param stallTolerance specifies the movement tolerance within which is still considered stalled.
     * @param stallTimeout specifies the time in seconds that the motor must stopped before it is declared stalled.
     * @param resetTimeout specifies the time in seconds the motor must be set to zero power after it is declared
     *                     stalled will the stalled condition be reset. If this is set to zero, the stalled condition
     *                     won't be cleared.
     */
    public void setStallProtection(
        double stallMinPower, double stallTolerance, double stallTimeout, double resetTimeout)
    {
        synchronized (taskParams)
        {
            taskParams.stallMinPower = Math.abs(stallMinPower);
            taskParams.stallTolerance = Math.abs(stallTolerance);
            taskParams.stallTimeout = Math.abs(stallTimeout);
            taskParams.resetTimeout = Math.abs(resetTimeout);
        }
    }   //setStallProtection

    /**
     * This method enables/disables PID stall detection.
     *
     * @param stallDetectionDelay specifies stall detection start delay in seconds, zero to disable stall detection.
     * @param stallDetectionTimeout specifies stall timeout in seconds which is the minimum elapsed time for the
     *        motor to be motionless to be considered stalled.
     * @param stallErrorRateThreshold specifies the error rate threshold below which it will consider stalling.
     */
    public void setPidStallDetectionEnabled(
        double stallDetectionDelay, double stallDetectionTimeout, double stallErrorRateThreshold)
    {
        if (posPidCtrl != null)
        {
            posPidCtrl.setStallDetectionEnabled(stallDetectionDelay, stallDetectionTimeout, stallErrorRateThreshold);
        }

        if (velPidCtrl != null)
        {
            velPidCtrl.setStallDetectionEnabled(stallDetectionDelay, stallDetectionTimeout, stallErrorRateThreshold);
        }

        if (currentPidCtrl != null)
        {
            currentPidCtrl.setStallDetectionEnabled(
                stallDetectionDelay, stallDetectionTimeout, stallErrorRateThreshold);
        }
    }   //setPidStallDetectionEnabled

    /**
     * This method enables/disables PID stall detection.
     *
     * @param enabled specifies true to enable stall detection, false to disable.
     */
    public void setPidStallDetectionEnabled(boolean enabled)
    {
        if (posPidCtrl != null)
        {
            posPidCtrl.setStallDetectionEnabled(enabled);
        }

        if (velPidCtrl != null)
        {
            velPidCtrl.setStallDetectionEnabled(enabled);
        }

        if (currentPidCtrl != null)
        {
            currentPidCtrl.setStallDetectionEnabled(enabled);
        }
    }   //setPidStallDetectionEnabled

    /**
     * This method swaps the forward and reverse limit switches. By default, the lower limit switch is associated
     * with the reverse limit switch and the upper limit switch is associated with the forward limit switch. This
     * method will swap the association. Note: if you need to configure the lower and upper limit switches, you must
     * configure them after this call.
     *
     * @param swapped specifies true to swap the limit switches, false otherwise.
     */
    public void setLimitSwitchesSwapped(boolean swapped)
    {
        limitSwitchesSwapped = swapped;
    }   //setLimitSwitchesSwapped

    /**
     * This method enables the lower limit switch and configures it to the specified type.
     *
     * @param normalClose specifies true as the normal close switch type, false as normal open.
     */
    public void enableLowerLimitSwitch(boolean normalClose)
    {
        if (lowerLimitSwitch != null)
        {
            lowerLimitSwitchEnabled = true;
            lowerLimitSwitch.setInverted(normalClose);
        }
        else if (limitSwitchesSwapped)
        {
            enableMotorFwdLimitSwitch(normalClose);
        }
        else
        {
            enableMotorRevLimitSwitch(normalClose);
        }
    }   //enableLowerLimitSwitch

    /**
     * This method enables the upper limit switch and configures it to the specified type.
     *
     * @param normalClose specifies true as the normal close switch type, false as normal open.
     */
    public void enableUpperLimitSwitch(boolean normalClose)
    {
        if (upperLimitSwitch != null)
        {
            upperLimitSwitchEnabled = true;
            upperLimitSwitch.setInverted(normalClose);
        }
        else if (limitSwitchesSwapped)
        {
            enableMotorRevLimitSwitch(normalClose);
        }
        else
        {
            enableMotorFwdLimitSwitch(normalClose);
        }
    }   //enableUpperLimitSwitch

    /**
     * This method disables the lower limit switch.
     */
    public void disableLowerLimitSwitch()
    {
        if (lowerLimitSwitch != null)
        {
            lowerLimitSwitchEnabled = false;
        }
        else if (limitSwitchesSwapped)
        {
            disableMotorFwdLimitSwitch();
        }
        else
        {
            disableMotorRevLimitSwitch();
        }
    }   //disableLowerLimitSwitch

    /**
     * This method disables the upper limit switch.
     */
    public void disableUpperLimitSwitch()
    {
        if (upperLimitSwitch != null)
        {
            upperLimitSwitchEnabled = false;
        }
        else if (limitSwitchesSwapped)
        {
            disableMotorRevLimitSwitch();
        }
        else
        {
            disableMotorFwdLimitSwitch();
        }
    }   //disableUpperLimitSwitch

    /**
     * This method inverts the active state of the lower limit switch, typically reflecting whether the switch is
     * wired normally open or normally close.
     *
     * @param inverted specifies true to invert the limit switch to normal close, false to normal open.
     */
    public void setLowerLimitSwitchInverted(boolean inverted)
    {
        if (lowerLimitSwitch != null)
        {
            lowerLimitSwitch.setInverted(inverted);
        }
        else if (limitSwitchesSwapped)
        {
            setMotorFwdLimitSwitchInverted(inverted);
        }
        else
        {
            setMotorRevLimitSwitchInverted(inverted);
        }
    }   //setLowerLimitSwitchInverted

    /**
     * This method inverts the active state of the upper limit switch, typically reflecting whether the switch is
     * wired normally open or normally close.
     *
     * @param inverted specifies true to invert the limit switch to normal close, false to normal open.
     */
    public void setUpperLimitSwitchInverted(boolean inverted)
    {
        if (upperLimitSwitch != null)
        {
            upperLimitSwitch.setInverted(inverted);
        }
        else if (limitSwitchesSwapped)
        {
            setMotorRevLimitSwitchInverted(inverted);
        }
        else
        {
            setMotorFwdLimitSwitchInverted(inverted);
        }
    }   //setUpperLimitSwitchInverted

    /**
     * This method checks if the lower limit switch is enabled.
     *
     * @return true if enabled, false if disabled.
     */
    public boolean isLowerLimitSwitchEnabled()
    {
        return lowerLimitSwitch != null? lowerLimitSwitchEnabled:
               limitSwitchesSwapped? isMotorFwdLimitSwitchEnabled(): isMotorRevLimitSwitchEnabled();
    }   //isLowerLimitSwitchEnabled

    /**
     * This method checks if the upper limit switch is enabled.
     *
     * @return true if enabled, false if disabled.
     */
    public boolean isUpperLimitSwitchEnabled()
    {
        return upperLimitSwitch != null? upperLimitSwitchEnabled:
               limitSwitchesSwapped? isMotorRevLimitSwitchEnabled(): isMotorFwdLimitSwitchEnabled();
    }   //isUpperLimitSwitchEnabled

    /**
     * This method returns the state of the lower limit switch.
     *
     * @return true if lower limit switch is active, false otherwise.
     */
    public boolean isLowerLimitSwitchActive()
    {
        boolean limitSwitchActive;

        try
        {
            limitSwitchActive =
                lowerLimitSwitch != null? lowerLimitSwitch.isActive():
                limitSwitchesSwapped? isMotorFwdLimitSwitchActive(): isMotorRevLimitSwitchActive();
        }
        catch (UnsupportedOperationException e)
        {
            limitSwitchActive = false;
        }

        return limitSwitchActive;
    }   //isLowerLimitSwitchActive

    /**
     * This method returns the state of the upper limit switch.
     *
     * @return true if upper limit switch is active, false otherwise.
     */
    public boolean isUpperLimitSwitchActive()
    {
        boolean limitSwitchActive;

        try
        {
            limitSwitchActive =
                upperLimitSwitch != null? upperLimitSwitch.isActive():
                limitSwitchesSwapped? isMotorRevLimitSwitchActive(): isMotorFwdLimitSwitchActive();
        }
        catch (UnsupportedOperationException e)
        {
            limitSwitchActive = false;
        }

        return limitSwitchActive;
    }   //isUpperLimitSwitchActive

    /**
     * This method sets the lower and upper soft position limits. The motor controller enforces them if it can, unless
     * the motor has an external encoder, which the motor controller doesn't know. Otherwise, this class does. They
     * stay right when the position sensor is reset, and they don't stop a zero calibration.
     *
     * @param lowerLimit specifies the position of the lower limit in scaled units, null to disable lower limit.
     * @param upperLimit specifies the position of the upper limit in scaled units, null to disable upper limit.
     * @param swapped specifies true to swap the direction (lowerLimit is forward and upperLimit is reverse), false
     *        otherwise. This is only applicable for motor controller soft limits.
     */
    public void setSoftPositionLimits(Double lowerLimit, Double upperLimit, boolean swapped)
    {
        tracer.traceDebug(
            instanceName, "setSoftLimits(lower=%f, upper=%f, swapped=%s)", lowerLimit, upperLimit, swapped);
        softLowerLimit = lowerLimit;
        softUpperLimit = upperLimit;
        softLimitsSwapped = swapped;
        nativeSoftLimits = false;
        if (encoder == null)
        {
            try
            {
                setNativeSoftLimits(true, true);
                nativeSoftLimits = true;
            }
            catch (UnsupportedOperationException e)
            {
                tracer.traceDebug(instanceName, "Motor controller does not support soft limits.");
            }
        }
    }   //setSoftPositionLimits

    /**
     * This method gives the soft position limits to the motor controller. They are in sensor units there, so this must
     * be done again when the position sensor is reset.
     *
     * @param enabled specifies true to set the limits, false to turn them off.
     * @param always specifies true to send them always, false to send them only if they have changed.
     */
    private void setNativeSoftLimits(boolean enabled, boolean always)
    {
        Double lowerLimit =
            enabled && softLowerLimit != null? (Double) convertPositionToSensorUnits(softLowerLimit): null;
        Double upperLimit =
            enabled && softUpperLimit != null? (Double) convertPositionToSensorUnits(softUpperLimit): null;
        Double revLimit = softLimitsSwapped? upperLimit: lowerLimit;
        Double fwdLimit = softLimitsSwapped? lowerLimit: upperLimit;

        if (always || !Objects.equals(revLimit, nativeRevSoftLimit))
        {
            setMotorRevSoftPositionLimit(revLimit);
            nativeRevSoftLimit = revLimit;
        }

        if (always || !Objects.equals(fwdLimit, nativeFwdSoftLimit))
        {
            setMotorFwdSoftPositionLimit(fwdLimit);
            nativeFwdSoftLimit = fwdLimit;
        }
    }   //setNativeSoftLimits

    /**
     * This method updates the soft position limits of the motor controller after the position sensor was reset.
     */
    private void updateNativeSoftLimits()
    {
        if (nativeSoftLimits)
        {
            setNativeSoftLimits(true, false);
        }
    }   //updateNativeSoftLimits

    /**
     * This method checks if a limit switch stops the motor from turning in the direction of the given power. A limit
     * switch wired to the motor controller is not checked here, the motor controller does it.
     *
     * @param power specifies the motor power.
     * @return true if the motor must not turn in this direction, false otherwise.
     */
    private boolean isStoppedByLimitSwitch(double power)
    {
        return power < 0.0 && lowerLimitSwitch != null && lowerLimitSwitchEnabled && lowerLimitSwitch.isActive() ||
               power > 0.0 && upperLimitSwitch != null && upperLimitSwitchEnabled && upperLimitSwitch.isActive();
    }   //isStoppedByLimitSwitch

    /**
     * This method checks if a soft position limit stops the motor from turning in the direction of the given power.
     * It is not checked here if the motor controller does it.
     *
     * @param power specifies the motor power.
     * @return true if the motor must not turn in this direction, false otherwise.
     */
    private boolean isStoppedBySoftLimit(double power)
    {
        return !nativeSoftLimits &&
               (power < 0.0 && softLowerLimit != null && getPosition() <= softLowerLimit ||
                power > 0.0 && softUpperLimit != null && getPosition() >= softUpperLimit);
    }   //isStoppedBySoftLimit

    /**
     * This method inverts the position sensor direction. This may be rare but there are scenarios where the motor
     * encoder may be mounted somewhere in the power train that it rotates opposite to the motor rotation. This will
     * cause the encoder reading to go down when the motor is receiving positive power. This method can correct this
     * situation.
     *
     * @param inverted specifies true to invert position sensor direction, false otherwise.
     */
    public void setPositionSensorInverted(boolean inverted)
    {
        if (encoder != null)
        {
            encoder.setInverted(inverted);
        }
        else
        {
            setMotorPositionSensorInverted(inverted);
        }
    }   //setPositionSensorInverted

    /**
     * This method returns the state of the position sensor direction.
     *
     * @return true if the motor direction is inverted, false otherwise.
     */
    public boolean isPositionSensorInverted()
    {
        if (encoder != null)
        {
            return encoder.isInverted();
        }
        else
        {
            return isMotorPositionSensorInverted();
        }
    }   //isPositionSensorInverted

    /**
     * This method sets the position sensor scale and offset for translating sensor units to real world units.
     *
     * @param scale specifies scale factor to multiply the position sensor reading.
     * @param offset specifies offset added to the scaled sensor reading.
     * @param zeroOffset specifies the zero offset for absolute encoder.
     */
    public void setPositionSensorScaleAndOffset(double scale, double offset, double zeroOffset)
    {
        if (encoder != null)
        {
            encoder.setScaleAndOffset(scale, offset, zeroOffset);
        }
        else
        {
            setMotorSensorScaleAndOffset(scale, offset, zeroOffset);
            updateNativeSoftLimits();
        }
    }   //setPositionSensorScaleAndOffset

    /**
     * This method sets the position sensor scale and offset for translating sensor units to real world units.
     *
     * @param scale specifies scale factor to multiply the position sensor reading.
     * @param offset specifies offset added to the scaled sensor reading.
     */
    public void setPositionSensorScaleAndOffset(double scale, double offset)
    {
        setPositionSensorScaleAndOffset(scale, offset, 0.0);
    }   //setPositionSensorScaleAndOffset

    /**
     * This method sets the scale and offset for translating the motor controller's own position units to real world
     * units. Unlike setPositionSensorScaleAndOffset, it always applies to the motor controller even when an external
     * encoder exists. This is for motors that do native position control in their own units while an external
     * encoder provides position feedback (e.g. a positional servo with an external encoder), so that position
     * targets are converted to the motor's native units. The external encoder must be scaled to the same real world
     * units with setPositionSensorScaleAndOffset.
     *
     * @param scale specifies scale factor to multiply the motor position.
     * @param offset specifies offset added to the scaled motor position.
     * @param zeroOffset specifies the zero offset in motor units.
     */
    public void setMotorSensorScaleAndOffset(double scale, double offset, double zeroOffset)
    {
        // Motor controllers do support scale but not offset. It's easier for us to just simulate it here.
        this.sensorScale = scale;
        this.sensorOffset = offset;
        this.sensorZeroOffset = zeroOffset;
    }   //setMotorSensorScaleAndOffset

    /**
     * This method returns the scale for translating the motor controller's own position units to real world units.
     *
     * @return real world units per motor controller unit.
     */
    public double getMotorSensorScale()
    {
        return sensorScale;
    }   //getMotorSensorScale

    /**
     * This method sets the scale and offset for translating the motor controller's own position units to real world
     * units, even when an external encoder exists.
     *
     * @param scale specifies scale factor to multiply the motor position.
     * @param offset specifies offset added to the scaled motor position.
     */
    public void setMotorSensorScaleAndOffset(double scale, double offset)
    {
        setMotorSensorScaleAndOffset(scale, offset, 0.0);
    }   //setMotorSensorScaleAndOffset

    /**
     * This method returns the external encoder used by the motor.
     *
     * @return external encoder, null if there is none.
     */
    public TrcEncoder getEncoder()
    {
        return encoder;
    }   //getEncoder

    /**
     * This method waits for the absolute encoder to report a valid reading that stays within the settle tolerance for
     * the settle time. It blocks (yielding) for up to the timeout, and gives up if the robot program is being stopped.
     * It is meant for init.
     *
     * @param absEncoder specifies the absolute encoder.
     * @param params specifies the sync parameters, null for the defaults.
     * @return true if the reading settled, false otherwise.
     */
    private boolean waitForValidReading(TrcEncoder absEncoder, SyncParams params)
    {
        if (params == null)
        {
            // Caller did not provide sync params, create default params.
            params = new SyncParams();
        }

        double currTime = TrcTimer.getCurrentTime();
        double expiredTime = currTime + params.timeout;
        double settleStartTime = currTime;
        Double refPos = null;
        double rawPos = 0.0;
        boolean settled = false;

        while (!settled && currTime < expiredTime && !TrcRobot.isStopRequested())
        {
            TrcRobot.refreshSensorCache();
            rawPos = absEncoder.getRawPosition();
            double pos = absEncoder.getScaledPosition();
            boolean valid = params.minValidRawReading == null || rawPos > params.minValidRawReading;
            currTime = TrcTimer.getCurrentTime();

            if (!valid || refPos == null || Math.abs(pos - refPos) > params.settleTolerance)
            {
                // Not valid yet or still changing, restart the settle window from this reading.
                refPos = valid? pos: null;
                settleStartTime = currTime;
            }
            else if (currTime - settleStartTime >= params.settleTime)
            {
                settled = true;
            }

            if (!settled)
            {
                Thread.yield();
            }
        }

        if (!settled)
        {
            if (TrcRobot.isStopRequested())
            {
                tracer.traceInfo(instanceName, "Absolute encoder wait canceled by Stop.");
            }
            else
            {
                tracer.traceWarn(
                    instanceName, "Absolute encoder not settled after %.1f sec (raw=%f).", params.timeout, rawPos);
            }
        }

        return settled;
    }   //waitForValidReading

    /**
     * This method waits for the motor's external absolute encoder (its position sensor) to report a valid, settled
     * reading, e.g. an Axon servo encoder that reads 0 until powered. It blocks (yielding) for up to the timeout and
     * is meant for init.
     *
     * @param params specifies the sync parameters, null for the defaults.
     * @return true if the reading settled, false otherwise (or if the motor has no external encoder).
     */
    public boolean waitForValidPosition(SyncParams params)
    {
        boolean valid = false;

        if (encoder != null)
        {
            valid = waitForValidReading(encoder, params);
        }
        else
        {
            tracer.traceWarn(instanceName, "waitForValidPosition: motor has no external encoder.");
        }

        return valid;
    }   //waitForValidPosition

    /**
     * This method waits for the motor's external absolute encoder to report a valid, settled reading, with the default
     * parameters.
     *
     * @return true if the reading settled, false otherwise.
     */
    public boolean waitForValidPosition()
    {
        return waitForValidPosition(null);
    }   //waitForValidPosition

    /**
     * This method syncs the motor position (e.g. a quadrature or built-in motor encoder) to an absolute encoder: it
     * waits for a valid, settled absolute reading, resets the motor position to it, and verifies that the motor
     * position matches. Both must be scaled to the same units. It blocks (yielding) and is meant for init. A failed
     * sync is logged as an error.
     *
     * @param absEncoder specifies the absolute encoder.
     * @param params specifies the sync parameters, null for the defaults.
     * @return true if the sync is verified, false otherwise.
     */
    public boolean syncPosition(TrcEncoder absEncoder, SyncParams params)
    {
        SyncParams syncParams = params != null? params: new SyncParams();
        boolean synced = false;

        if (waitForValidReading(absEncoder, syncParams))
        {
            double absPos = absEncoder.getScaledPosition();
            double expiredTime = TrcTimer.getCurrentTime() + syncParams.verifyTime;
            double motorPos;

            resetScaledPosition(absPos);
            // Read back: a hardware reset over CAN takes a frame or two to report.
            while (true)
            {
                TrcRobot.refreshSensorCache();
                motorPos = getPosition();
                synced = Math.abs(motorPos - absPos) <= syncParams.verifyTolerance;
                if (synced || TrcTimer.getCurrentTime() >= expiredTime || TrcRobot.isStopRequested())
                {
                    break;
                }
                Thread.yield();
            }

            if (synced)
            {
                tracer.traceInfo(
                    instanceName, "Synced to absolute encoder: absPos=%f, motorPos=%f.", absPos, motorPos);
            }
            else
            {
                tracer.traceErr(
                    instanceName, "Sync to absolute encoder failed: absPos=%f, motorPos=%f (tolerance=%f).",
                    absPos, motorPos, syncParams.verifyTolerance);
            }
        }

        return synced;
    }   //syncPosition

    /**
     * This method syncs the motor position to an absolute encoder with the default parameters.
     *
     * @param absEncoder specifies the absolute encoder.
     * @return true if the sync is verified, false otherwise.
     */
    public boolean syncPosition(TrcEncoder absEncoder)
    {
        return syncPosition(absEncoder, null);
    }   //syncPosition

    /**
     * This method returns the normalized raw position of the external encoder if one is provided.
     *
     * @return external encoder normalized raw position.
     */
    public double getEncoderRawPosition()
    {
        return encoder != null? encoder.getRawPosition(): 0.0;
    }   //getEncoderRawPosition

    /**
     * This method gets the scaled position from an external position sensor if provided. Otherwise, it gets it from
     * motor controller if it supports one.
     *
     * @param zeroAdjust specifies true to zero adjust the position, false otherwise.
     */
    private double getControllerPosition(boolean zeroAdjust)
    {
        double currPos;

        if (motorGetPositionElapsedTimer != null) motorGetPositionElapsedTimer.recordStartTime();
        if (encoder != null)
        {
            // This is scaled position (i.e. encoder is responsible for scaling).
            currPos = encoder.getScaledPosition();
        }
        else
        {
            // Motor controller position sensor is not scaled, we will do scaling here.
            double motorPos = getMotorPosition();

            currPos = (motorPos - sensorZeroOffset)*sensorScale;
            if (zeroAdjust)
            {
                currPos = currPos - zeroPosition + sensorOffset;
            }

            tracer.traceDebug(
                instanceName, "motorPos=%f, zeroOffset=%f, scale=%f, posOffset=%f, zeroPos=%f",
                motorPos, sensorZeroOffset, sensorScale, sensorOffset, zeroPosition);
        }
        if (motorGetPositionElapsedTimer != null) motorGetPositionElapsedTimer.recordEndTime();

        return currPos;
    }   //getControllerPosition

    /**
     * This method resets the motor position so that getPosition() returns the given position. The position is in
     * scaled units, so the caller doesn't need to know the platform's sensor units. This is a software reset.
     *
     * @param position specifies the position to reset to in scaled units.
     */
    public void resetScaledPosition(double position)
    {
        if (encoder != null)
        {
            encoder.resetScaledPosition(position);
        }
        else
        {
            zeroPosition = getControllerPosition(false) + sensorOffset - position;
            updateNativeSoftLimits();
        }

        if (odometryEnabled)
        {
            synchronized (odometry)
            {
                // Keep cached odometry consistent so getPosition() isn't stale and velocity doesn't see the jump.
                odometry.prevTimestamp = odometry.currTimestamp = TrcTimer.getCurrentTime();
                odometry.prevPos = odometry.currPos = position;
                odometry.velocity = 0.0;
            }
        }
    }   //resetScaledPosition

    /**
     * This method resets the motor position sensor to the given position if provided, typically an encoder.
     * Otherwise, it resets the one on the motor controller if it supports one. If hardware is false, it simulates
     * the reset by reading the current position as the zero position.
     *
     * @param position specifies the position to reset to in sensor units (the motor controller's native position
     *        unit, e.g. encoder counts on FTC, rotations on most FRC controllers). After the reset, getPosition()
     *        returns position * scale + offset.
     * @param hardware specifies true for resetting hardware position, false for resetting software position.
     */
    public void resetPosition(double position, boolean hardware)
    {
        if (encoder != null)
        {
            // External encoder doesn't support soft reset.
            encoder.reset(position);
        }
        else
        {
            if (hardware)
            {
                resetMotorPosition(position);
                // Hardware now holds the position. Cancel sensorZeroOffset so both branches give position*scale +
                // offset.
                zeroPosition = -sensorZeroOffset*sensorScale;
            }
            else
            {
                zeroPosition = getControllerPosition(false) - position*sensorScale;
            }
            updateNativeSoftLimits();
        }
    }   //resetPosition

    /**
     * This method resets the motor position sensor, typically an encoder. This method emulates a reset for a
     * potentiometer by doing a soft reset.
     *
     * @param position specifies the position to reset to in sensor units (the motor controller's native position
     *        unit, e.g. encoder counts on FTC, rotations on most FRC controllers). After the reset, getPosition()
     *        returns position * scale + offset.
     */
    public void resetPosition(double position)
    {
        resetPosition(position, false);
    }   //resetPosition

    /**
     * This method returns the PID control target. It could be a position, velocity or current depending on the
     * current active PID controller.
     *
     * @return PID control target, zero if no active PID controller.
     */
    public double getPidTarget()
    {
        double target;

        synchronized (taskParams)
        {
            if (softwarePidEnabled)
            {
                // With a motion profile, the PID set point moves along the profile: return the final target.
                target = taskParams.softwarePidCtrl == posPidCtrl && motionProfile != null && profileStartTime != null?
                             taskParams.motorValue:
                         taskParams.softwarePidCtrl != null? taskParams.softwarePidCtrl.getPositionSetpoint(): 0.0;
            }
            else
            {
                switch (taskParams.currControlMode)
                {
                    case Velocity:
                        target = controllerVelocity;
                        break;

                    case Position:
                        target = controllerPosition;
                        break;

                    case Current:
                        target = controllerCurrent;
                        break;

                    default:
                        // Not in PID control mode.
                        target = 0.0;
                        break;
                }
            }
        }

        return target;
    }   //getPidTarget

    /**
     * This method checks which PID controller to use for close-loop control.
     *
     * @param controlMode specifies the control mode.
     * @param useSoftwarePid specifies true to use software PID control, false otherwise.
     * @return the PID controller to used for close-loop control.
     */
    private TrcPidController pidCtrlToUse(ControlMode controlMode, boolean useSoftwarePid)
    {
        return !useSoftwarePid? null:
               controlMode == ControlMode.Velocity? velPidCtrl:
               controlMode == ControlMode.Position? posPidCtrl:
               controlMode == ControlMode.Current? currentPidCtrl: null;
    }   //pidCtrlToUse

    /**
     * This method checks which PID error tolerance to use for close-loop control.
     *
     * @param controlMode specifies the control mode.
     * @param useSoftwarePid specifies true to use software PID control, false otherwise.
     * @return the PID error tolerance to used for close-loop control.
     */
    private Double pidToleranceToUse(ControlMode controlMode, boolean useSoftwarePid)
    {
        return !useSoftwarePid? (Double) 0.0:
               controlMode == ControlMode.Velocity? (Double) velPidParams.pidTolerance:
               controlMode == ControlMode.Position? (Double) posPidParams.pidTolerance:
               controlMode == ControlMode.Current? (Double) currentPidParams.pidTolerance: null;
    }   //pidToleranceToUse

    /**
     * This method checks which PID Power Compensation callback to use for close-loop control.
     *
     * @param controlMode specifies the control mode.
     * @return the Power Compensation callback to used for close-loop control.
     */
    private PowerCompensation powerCompToUse(ControlMode controlMode)
    {
        return controlMode == ControlMode.Velocity? velPowerComp:
               controlMode == ControlMode.Position? posPowerComp:
               controlMode == ControlMode.Current? currentPowerComp: null;
    }   //powerCompToUse

    /**
     * This method calls the Power Compensation callback for the motor controller's own PID control.
     *
     * @param powerComp specifies the callback, can be null if there is none.
     * @return feedforward to send to the motor controller with the target, 0.0 without a callback.
     */
    private double getNativeFeedforward(PowerCompensation powerComp)
    {
        return powerComp != null? powerComp.getCompensation(this): 0.0;
    }   //getNativeFeedforward

    /**
     * This method sets the motor control mode and initializes ActionParams appropriately for the control mode.
     *
     * @param controlMode specifies the motor control mode.
     * @param useSoftwarePid specifies true to use software PID control, false to use motor built-in PID.
     */
    private void setMotorControlMode(ControlMode controlMode, boolean useSoftwarePid)
    {
        synchronized (taskParams)
        {
            if (controlMode != taskParams.currControlMode)
            {
                // We are changing control mode, clear all previous remembered values.
                profileStartTime = null;
                controllerPower = null;
                controllerVelocity = null;
                controllerPosition = null;
                controllerPowerLimit = null;
                controllerFeedforward = null;
                controllerCurrent = null;
            }
            taskParams.currControlMode = controlMode;
            taskParams.softwarePidCtrl = pidCtrlToUse(controlMode, useSoftwarePid);
            taskParams.softwarePidTolerance = pidToleranceToUse(controlMode, useSoftwarePid);
            taskParams.powerComp = powerCompToUse(controlMode);
        }
    }   //setMotorControlMode

    /**
     * This method sets the motor power and will do the same to the followers. This method should be used instead of
     * setMotorPower because this will set the correct control mode and will do the optimization of not sending same
     * value to the motor repeatedly and also will take care of the followers.
     *
     * @param power specifies the percentage power (range -1.0 to 1.0) to be set.
     * @param changeControlMode specifies true to change control mode, false otherwise.
     * @param optimize specifies true to not set power when it has not changed since last setPower, false otherwise.
     */
    private void setControllerMotorPower(double power, boolean changeControlMode, boolean optimize)
    {
        // Optimization: Only do this if we are not already in power control mode or power is different from
        // last time.
        if (!optimize || controllerPower == null || power != controllerPower)
        {
            // In most cases, changeControlMode should be true. In rare cases where we want to set motor power while
            // running a close loop control mode, then we don't want to disturb the close loop control mode. This is
            // typically used to stop the motor (set motor power to zero) before enabling a close loop control mode.
            if (changeControlMode)
            {
                setMotorControlMode(ControlMode.Power, false);
                controllerPower = power;
            }
            else
            {
                controllerPower = null;
            }

            currMotorPower = power;
            if (motorSetPowerElapsedTimer != null) motorSetPowerElapsedTimer.recordStartTime();
            setMotorPower(currMotorPower);
            if (motorSetPowerElapsedTimer != null) motorSetPowerElapsedTimer.recordEndTime();
            // Take care of motor followers.
            synchronized (followingMotorsList)
            {
                for (FollowerMotor follower : followingMotorsList)
                {
                    if (!follower.nativeFollower)
                    {
                        if (motorSetPowerElapsedTimer != null) motorSetPowerElapsedTimer.recordStartTime();
                        follower.motor.setMotorPower(currMotorPower * follower.valueScale);
                        if (motorSetPowerElapsedTimer != null) motorSetPowerElapsedTimer.recordEndTime();
                    }
                }
            }
        }
    }   //setControllerMotorPower

    /**
     * This method sets the motor velocity and will do the same to the followers. This method should be used instead
     * of setMotorVelocity because this will set the correct control mode and do the optimization of not sending same
     * value to the motor repeatedly and also will take care of the followers.
     *
     * @param velocity specifies the velocity in scaled units/sec.
     * @param feedforward specifies the feedforward value
     * @param optimize specifies true to not set power when it has not changed since last setPower, false otherwise.
     */
    private void setControllerMotorVelocity(double velocity, double feedforward, boolean optimize)
    {
        // Optimization: Only do this if we are not already in velocity control mode or velocity is different from
        // last time.
        if (!optimize || controllerVelocity == null || velocity != controllerVelocity ||
            controllerFeedforward == null || feedforward != controllerFeedforward)
        {
            setMotorControlMode(ControlMode.Velocity, false);
            controllerVelocity = velocity;
            controllerFeedforward = feedforward;

            if (motorSetVelocityElapsedTimer != null) motorSetVelocityElapsedTimer.recordStartTime();
            setMotorVelocity(velocity/sensorScale, 0.0, feedforward);
            if (motorSetVelocityElapsedTimer != null) motorSetVelocityElapsedTimer.recordEndTime();
            // pidCtrlTask will take care of followers.
        }
    }   //setControllerMotorVelocity

    /**
     * This method sets the motor position and will do the same to the followers. This method should be used instead
     * of setMotorPosition because this will set the correct control mode and will take care of the followers.
     *
     * @param position specifies the position in scaled units.
     * @param powerLimit specifies the maximum power output limits, can be null if not provided.
     * @param feedforward specifies the feedforward value.
     * @param optimize specifies true to not set power when it has not changed since last setPower, false otherwise.
     */
    private void setControllerMotorPosition(double position, Double powerLimit, double feedforward, boolean optimize)
    {
        // Optimization: Only do this if we are not already in position control mode or position is different from
        // last time.
        if (!optimize || controllerPosition == null || position != controllerPosition ||
            controllerPowerLimit == null || powerLimit != controllerPowerLimit ||
            controllerFeedforward == null || feedforward != controllerFeedforward)
        {
            // Position mode doesn't have the same optimization as the other control modes.
            setMotorControlMode(ControlMode.Position, false);
            controllerPosition = position;
            controllerPowerLimit = powerLimit;
            controllerFeedforward = feedforward;

            if (motorSetPositionElapsedTimer != null) motorSetPositionElapsedTimer.recordStartTime();
            setMotorPosition(convertPositionToSensorUnits(position), powerLimit, 0.0, feedforward);
            if (motorSetPositionElapsedTimer != null) motorSetPositionElapsedTimer.recordEndTime();
            // pidCtrlTask will take care of followers.
        }
    }   //setControllerMotorPosition

    /**
     * This method sets the motor current and will do the same to the followers. This method should be used instead
     * of setMotorCurrent because this will set the correct control mode and do the optimization of not sending same
     * value to the motor repeatedly and also will take care of the followers.
     *
     * @param current specifies the current in amperes.
     * @param optimize specifies true to not set power when it has not changed since last setPower, false otherwise.
     */
    private void setControllerMotorCurrent(double current, boolean optimize)
    {
        // Optimization: Only do this if we are not already in power control mode or power is different from
        // last time.
        if (!optimize || controllerCurrent == null || current != controllerCurrent)
        {
            setMotorControlMode(ControlMode.Current, false);
            controllerCurrent = current;

            if (motorSetCurrentElapsedTimer != null) motorSetCurrentElapsedTimer.recordStartTime();
            setMotorCurrent(current);
            if (motorSetCurrentElapsedTimer != null) motorSetCurrentElapsedTimer.recordEndTime();
            // pidCtrlTask will take care of followers.
        }
    }   //setControllerMotorCurrent

    /**
     * This method commands the motor to run at the given velocity using software PID control.
     *
     * @param velocity specifies the velocity in scaled units/sec.
     */
    private void setSoftwarePidVelocity(double velocity)
    {
        if (velPidCtrl != null)
        {
            if (taskParams.currControlMode != ControlMode.Velocity)
            {
                // Entering velocity control: start from a clean state. While already in velocity control (e.g. a
                // new target every loop from the drive base), don't reset: pidCtrlTask picks up the new target and
                // keeps the integral and output history.
                velPidCtrl.reset();
                velPidCtrl.setTarget(velocity);
                velPidCtrl.startStallDetection();
                prevVelTarget = null;
            }
            setMotorControlMode(ControlMode.Velocity, true);
        }
        else
        {
            throw new IllegalStateException("Software velocity PID coefficients have not been set.");
        }
    }   //setSoftwarePidVelocity

    /**
     * This method commands the motor to run to the given position using software PID control.
     *
     * @param position specifies the position in scaled units.
     */
    private void setSoftwarePidPosition(double position)
    {
        if (posPidCtrl != null)
        {
            posPidCtrl.reset();
            posPidCtrl.setTarget(position);
            posPidCtrl.startStallDetection();
            setMotorControlMode(ControlMode.Position, true);
        }
        else
        {
            throw new IllegalStateException("Software position PID coefficients have not been set.");
        }
    }   //setSoftwarePidPosition

    /**
     * This method commands the motor to run at the given current using software PID control.
     *
     * @param current specifies the current in amperes.
     */
    private void setSoftwarePidCurrent(double current)
    {
        if (currentPidCtrl != null)
        {
            currentPidCtrl.reset();
            currentPidCtrl.setTarget(current);
            currentPidCtrl.startStallDetection();
            setMotorControlMode(ControlMode.Current, true);
        }
        else
        {
            throw new IllegalStateException("Software current PID coefficients have not been set.");
        }
    }   //setSoftwarePidCurrent

    /**
     * This method cancels a previous operation by resetting the state set by the previous operation. Note: cancel
     * does not stop the motor and therefore it will still hold its position. If you want to stop the motor, call
     * the stop method instead. If releaseOwnership is false, it is called internally to cancel a previous operation
     * either has no owner or by the same owner in which case we do not want to release the ownership.
     *
     * @param releaseOwnership specifies true to release ownership, false otherwise.
     */
    private void cancelTask(boolean releaseOwnership)
    {
        tracer.traceDebug(instanceName, "canelTask(releaseOwnership=%s)", releaseOwnership);
        if (releaseOwnership)
        {
            cancelExclusiveAccess();
        }
        timer.cancel();

        synchronized (taskParams)
        {
            if (taskParams.calibrating)
            {
                // Zero calibration turned them off.
                updateNativeSoftLimits();
            }
            taskParams.calibrating = false;
            taskParams.zeroCalTimeout = 0.0;
            taskParams.zeroCalExpiredTime = null;

            if (taskParams.zeroCalCallbackEvent != null)
            {
                taskParams.zeroCalCallbackEvent.cancel();
                taskParams.zeroCalCallbackEvent = null;
            }

            if (taskParams.notifyEvent != null)
            {
                taskParams.notifyEvent.cancel();
                taskParams.notifyEvent = null;
            }
        }
    }   //cancelTask

    /**
     * This method cancels the operation and stops the motor regardless of the control mode and resets it to power
     * control mode. If releaseOwnership is false, it is called internally to stop a previous operation either has
     * no owner or by the same owner in which case we do not want to release the ownership.
     *
     * @param releaseOwnership specifies true to release ownership, false otherwise.
     * @param stopMotor specifies true to stop the motor, false otherwise.
     */
    private void cancel(boolean releaseOwnership, boolean stopMotor)
    {
        tracer.traceDebug(instanceName, "canel(releaseOwnership=%s, stopMotor=%s)", releaseOwnership, stopMotor);
        cancelTask(releaseOwnership);
        if (stopMotor)
        {
            // In addition to canceling the previous operation states, stop the physical motor.
            tracer.traceInfo(instanceName, "Cancel: stopping motor.");
            setControllerMotorPower(0.0, true, false);
        }
    }   //cancel

    /**
     * This method cancels the operation and optionally stops the motor.
     *
     * @param stopMotor specifies true to stop the motor, false otherwise.
     */
    public void cancel(boolean stopMotor)
    {
        cancel(true, stopMotor);
    }   //cancel

    /**
     * This method cancels a previous operation by resetting the state set by the previous operation. Note: cancel
     * does not stop the motor and therefore it will still hold its position. If you want to stop the motor, call
     * the stop method instead. This could be called by an external caller who may not have ownership.
     */
    public void cancel()
    {
        cancel(true, true);
    }   //cancel

    /**
     * This method is called when set motor value delay timer has expired. It will set the specified motor value.
     *
     * @param context specifies the TaskParams object.
     * @param canceled specifies true if delay timer was canceled.
     */
    private void delayValueExpiredCallback(Object context, boolean canceled)
    {
        if (!canceled)
        {
            // Delay timer has expired, set the motor value now.
            // Note: if delay timer is canceled, there is no callback.
            TaskParams params = (TaskParams) context;

            synchronized (params)
            {
                switch (params.setToControlMode)
                {
                    case Power:
                        setControllerMotorPower(params.motorValue, true, true);
                        break;

                    case Velocity:
                        closeLoopControlTarget = params.motorValue;
                        if (softwarePidEnabled)
                        {
                            setSoftwarePidVelocity(params.motorValue);
                        }
                        else
                        {
                            setControllerMotorVelocity(
                                params.motorValue, getNativeFeedforward(params.powerComp), true);
                        }
                        break;

                    case Current:
                        closeLoopControlTarget = params.motorValue;
                        if (softwarePidEnabled)
                        {
                            setSoftwarePidCurrent(params.motorValue);
                        }
                        else
                        {
                            setControllerMotorCurrent(params.motorValue, true);
                        }
                        break;

                    default:
                        break;
                }

                if (params.duration > 0.0)
                {
                    // We have set a duration, set up a timer for it.
                    timer.set(params.duration, this::durationExpiredCallback, params);
                }
            }
        }
    }   //delayValueExpiredCallback

    /**
     * This method is called when set motor power duration timer has expired. It will turn the motor off.
     *
     * @param context specifies the TaskParams object.
     * @param canceled specifies true if duration timer was canceled.
     */
    private void durationExpiredCallback(Object context, boolean canceled)
    {
        // If the timer was canceled, whoever did it took care of this operation. The motor may be running the next one
        // already.
        if (!canceled)
        {
            // The duration timer has expired, turn everything off and clean up.
            TaskParams params = (TaskParams) context;

            synchronized (params)
            {
                params.duration = 0.0;
                params.motorValue = 0.0;
                setControllerMotorPower(0.0, true, true);
                if (params.notifyEvent != null)
                {
                    params.notifyEvent.signal();
                    params.notifyEvent = null;
                }
            }
        }
    }   //durationExpiredCallback

    /**
     * This method performs voltage compensation. If motor controller supports this natively, batteryNominalVoltage
     * will be zero and therefore a no-op.
     *
     * @param power specifies the power to be compensated.
     * @return compensated value.
     */
    private double voltageCompensation(double power)
    {
        if (power != 0.0 && batteryNominalVoltage != null && batteryNominalVoltage > 0.0)
        {
            // Only do this if motor controller supports getBusVoltage.
            try
            {
                power *= batteryNominalVoltage / getBusVoltage();
                power = TrcUtil.clipRange(power);
            }
            catch (UnsupportedOperationException e)
            {
                tracer.traceWarn(instanceName, "Motor controller does not support getBusVoltage.");
            }
        }

        return power;
    }   //voltageCompensation

    /**
     * This method is called to set task parameters in an atomic operation.
     *
     * @param controlMode specifies motor control mode.
     * @param motorValue specifies motor value (can be power, velocity, position or current depending on controlMode).
     * @param duration specifies duration to run the motor in seconds.
     * @param completionEvent specifies the event to signal when completed.
     * @param holdTarget specifies true to hold target (applicable for Position mode only).
     * @param powerLimit specifies the max power applied to the motor (applicable for Position mode only).
     * @param timeout specifies timeout in seconds for the operation (applicable for Position mode only).
     */
    private void setTaskParams(
        ControlMode controlMode, double motorValue, double duration, TrcEvent completionEvent, boolean holdTarget,
        Double powerLimit, double timeout)
    {
        synchronized (taskParams)
        {
            taskParams.setToControlMode = controlMode;
            taskParams.softwarePidCtrl = pidCtrlToUse(controlMode, softwarePidEnabled);
            taskParams.softwarePidTolerance = pidToleranceToUse(controlMode, softwarePidEnabled);
            taskParams.powerComp = powerCompToUse(controlMode);
            taskParams.motorValue = motorValue;
            taskParams.duration = duration;
            taskParams.notifyEvent = completionEvent;
            taskParams.holdTarget = holdTarget;
            taskParams.inHoldDeadband = false;
            taskParams.powerLimit = powerLimit;
            taskParams.timeout = timeout != 0.0? timeout + TrcTimer.getCurrentTime(): 0.0;
        }
    }   //setTaskParams

    /**
     * This method checks if the PID parameters needed for a closed-loop control mode have been set. Without them, the
     * PID control task would fail on its own thread and stop all the tasks running on it.
     *
     * @param controlMode specifies the control mode to be used.
     */
    private void checkPidParameters(ControlMode controlMode)
    {
        if (controlMode == ControlMode.Velocity && velPidParams == null ||
            controlMode == ControlMode.Position && posPidParams == null ||
            controlMode == ControlMode.Current && currentPidParams == null)
        {
            throw new IllegalStateException(
                instanceName + ": " + controlMode + " control needs " + controlMode + " PID parameters to be set.");
        }
    }   //checkPidParameters

    /**
     * This method sets the motor value. The value can be power, velocity or current. If the motor is not in the
     * correct control mode, it will stop the motor and set it to the appropriate mode for the value.
     * Optionally, you can specify a delay before running the motor and a duration for which the motor will be
     * turned off afterwards.
     *
     * @param owner specifies the ID string of the caller for taking ownership, can be null if caller does not
     *        require ownership.
     * @param controlMode specifies the motor control mode (Power, Velocity, Current).
     * @param delay specifies the time in seconds to delay before setting the value, 0.0 if no delay.
     * @param value specifies the percentage power (range -1.0 to 1.0) or velocity (scaled units/sec).
     * @param duration specifies the duration in seconds to run the motor and turns it off afterwards, 0.0 if not
     *        turning off.
     * @param completionEvent specifies the event to signal when the motor operation is completed.
     */
    private void setMotorValue(
        String owner, ControlMode controlMode, double delay, double value, double duration, TrcEvent completionEvent)
    {
        tracer.traceDebug(
            instanceName, "owner=%s, controlMode=%s, delay=%f, value=%f, duration=%f, event=%s",
            owner, controlMode, delay, value, duration, completionEvent);
        checkPidParameters(controlMode);
        if (completionEvent != null)
        {
            completionEvent.clear();
        }

        // Running with constant power has no end, unless it has a duration.
        TrcEvent releaseOwnershipEvent = acquireOwnership(
            owner, completionEvent, controlMode != ControlMode.Power || duration > 0.0, tracer);
        if (releaseOwnershipEvent != null) completionEvent = releaseOwnershipEvent;

        if (validateOwnership(owner))
        {
            // Cancel previous operation if there is one but keep the physical motor running for a smoother transition.
            cancelTask(false);
            // Canceling the previous operation also canceled the event if it is the same one.
            if (completionEvent != null)
            {
                completionEvent.clear();
            }
            // Perform voltage compensation only on power control.
            // If motor controller supports voltage compensation, voltageCompensation will not change the value and
            // therefore a no-op.
            if (controlMode == ControlMode.Power)
            {
                value = voltageCompensation(value);
            }
            if (isStoppedByLimitSwitch(value) || isStoppedBySoftLimit(value))
            {
                value = 0.0;
            }

            // Hold target for velocity and current control modes.
            setTaskParams(
                controlMode, value, duration, completionEvent, controlMode != ControlMode.Power, null, 0.0);

            if (delay > 0.0)
            {
                // The motor may be spinning, let's stop it but don't change the control mode we already set in
                // setTaskParams above.
                setControllerMotorPower(0.0, false, true);
                timer.set(delay, this::delayValueExpiredCallback, taskParams);
            }
            else
            {
                delayValueExpiredCallback(taskParams, false);
            }
        }
    }   //setMotorValue

    /**
     * This method sets the motor power. If the motor is not in the correct control mode, it will stop the motor
     * and set it to power control mode. Optionally, you can specify a delay before running the motor and a duration
     * for which the motor will be turned off afterwards.
     *
     * @param owner specifies the ID string of the caller for checking ownership, can be null if caller is not
     *        ownership aware.
     * @param delay specifies the time in seconds to delay before setting the value, 0.0 if no delay.
     * @param power specifies the percentage power (range -1.0 to 1.0).
     * @param duration specifies the duration in seconds to run the motor and turns it off afterwards, 0.0 if not
     *        turning off.
     * @param event specifies the event to signal when the motor operation is completed
     */
    public void setPower(String owner, double delay, double power, double duration, TrcEvent event)
    {
        setMotorValue(owner, ControlMode.Power, delay, power, duration, event);
    }   //setPower

    /**
     * This method sets the motor power. If the motor is not in the correct control mode, it will stop the motor
     * and set it to power control mode. Optionally, you can specify a delay before running the motor and a duration
     * for which the motor will be turned off afterwards.
     *
     * @param delay specifies the time in seconds to delay before setting the value, 0.0 if no delay.
     * @param power specifies the percentage power (range -1.0 to 1.0).
     * @param duration specifies the duration in seconds to run the motor and turns it off afterwards, 0.0 if not
     *        turning off.
     * @param event specifies the event to signal when the motor operation is completed
     */
    public void setPower(double delay, double power, double duration, TrcEvent event)
    {
        setMotorValue(null, ControlMode.Power, delay, power, duration, event);
    }   //setPower

    /**
     * This method sets the motor power. If the motor is not in the correct control mode, it will stop the motor
     * and set it to power control mode. Optionally, you can specify a delay before running the motor and a duration
     * for which the motor will be turned off afterwards.
     *
     * @param delay specifies the time in seconds to delay before setting the value, 0.0 if no delay.
     * @param power specifies the percentage power (range -1.0 to 1.0).
     * @param duration specifies the duration in seconds to run the motor and turns it off afterwards, 0.0 if not
     *        turning off.
     */
    public void setPower(double delay, double power, double duration)
    {
        setMotorValue(null, ControlMode.Power, delay, power, duration, null);
    }   //setPower

    /**
     * This method sets the motor power. If the motor is not in the correct control mode, it will stop the motor
     * and set it to power control mode.
     *
     * @param power specifies the percentage power (range -1.0 to 1.0).
     */
    public void setPower(double power)
    {
        setMotorValue(null, ControlMode.Power, 0.0, power, 0.0, null);
    }   //setPower

    /**
     * This method returns the motor power.
     *
     * @return current motor percentage power (range -1.0 to 1.0).
     */
    private double getPower(boolean cached)
    {
        return cached? currMotorPower: getMotorPower();
    }   //getPower

    /**
     * This method returns the motor power.
     *
     * @return current motor percentage power (range -1.0 to 1.0).
     */
    public double getPower()
    {
        return getPower(false);
    }   //getPower

    /**
     * This method sets the motor velocity. If the motor is not in the correct control mode, it will stop the motor
     * and set it to velocity control mode. Optionally, you can specify a delay before running the motor and a duration
     * for which the motor will be turned off afterwards.
     *
     * @param owner specifies the ID string of the caller for checking ownership, can be null if caller is not
     *        ownership aware.
     * @param delay specifies the time in seconds to delay before setting the value, 0.0 if no delay.
     * @param velocity specifies velocity in scaled units/sec.
     * @param duration specifies the duration in seconds to run the motor and turns it off afterwards, 0.0 if not
     *        turning off.
     * @param event specifies the event to signal when the motor operation is completed
     */
    public void setVelocity(String owner, double delay, double velocity, double duration, TrcEvent event)
    {
        setMotorValue(owner, ControlMode.Velocity, delay, velocity, duration, event);
    }   //setVelocity

    /**
     * This method sets the motor velocity. If the motor is not in the correct control mode, it will stop the motor
     * and set it to velocity control mode. Optionally, you can specify a delay before running the motor and a duration
     * for which the motor will be turned off afterwards.
     *
     * @param delay specifies the time in seconds to delay before setting the value, 0.0 if no delay.
     * @param velocity specifies velocity in scaled units/sec.
     * @param duration specifies the duration in seconds to run the motor and turns it off afterwards, 0.0 if not
     *        turning off.
     * @param event specifies the event to signal when the motor operation is completed
     */
    public void setVelocity(double delay, double velocity, double duration, TrcEvent event)
    {
        setMotorValue(null, ControlMode.Velocity, delay, velocity, duration, event);
    }   //setVelocity

    /**
     * This method sets the motor velocity. If the motor is not in the correct control mode, it will stop the motor
     * and set it to power control mode. Optionally, you can specify a delay before running the motor and a duration
     * for which the motor will be turned off afterwards.
     *
     * @param delay specifies the time in seconds to delay before setting the value, 0.0 if no delay.
     * @param velocity specifies velocity in scaled units/sec.
     * @param duration specifies the duration in seconds to run the motor and turns it off afterwards, 0.0 if not
     *        turning off.
     */
    public void setVelocity(double delay, double velocity, double duration)
    {
        setMotorValue(null, ControlMode.Velocity, delay, velocity, duration, null);
    }   //setVelocity

    /**
     * This method sets the motor velocity. If the motor is not in the correct control mode, it will stop the motor
     * and set it to power control mode.
     *
     * @param velocity specifies velocity in scaled units/sec.
     */
    public void setVelocity(double velocity)
    {
        setMotorValue(null, ControlMode.Velocity, 0.0, velocity, 0.0, null);
    }   //setVelocity

    /**
     * This method returns the motor velocity. Velocity could either be obtained by calling the motor hardware if
     * it supports it or using the odometry task to monitor the position sensor value. However, accessing hardware
     * may impact performance because it may involve initiating USB/CAN/I2C bus cycles. Therefore, it may be
     * beneficial to enable the odometry task to calculate the velocity value.
     *
     * @return motor velocity in scaled units/sec.
     */
    public double getVelocity()
    {
        final double currVel;

        if (odometryEnabled)
        {
            synchronized (odometry)
            {
                // Don't read from motor hardware directly, get it from odometry instead.
                currVel = odometry.velocity;
            }
        }
        else if (encoder != null)
        {
            // Same as position: an external encoder is responsible for scaling. It throws
            // UnsupportedOperationException if it doesn't support velocity.
            currVel = encoder.getScaledVelocity();
        }
        else
        {
            currVel = getMotorVelocity()*sensorScale;
        }

        return currVel;
    }   //getVelocity

    /**
     * This method is called when set motor position delay timer has expired. It will set the specified motor position.
     *
     * @param context specifies the timer object (not used).
     * @param canceled specifies true if delay timer was canceled.
     */
    private void delayPositionExpiredCallback(Object context, boolean canceled)
    {
        if (!canceled)
        {
            // Delay timer has expired, set the motor value now.
            TaskParams params = (TaskParams) context;

            synchronized (params)
            {
                closeLoopControlTarget = params.motorValue;
                if (softwarePidEnabled)
                {
                    // Doing software PID control.
                    // powerLimit is already set in taskParams.
                    double currTime = TrcTimer.getCurrentTime();
                    double profileStartPos = getPosition();
                    double profileStartVel = 0.0;

                    boolean useProfile = motionProfile != null && !profileSuspended;

                    if (useProfile && profileStartTime != null && taskParams.currControlMode == ControlMode.Position)
                    {
                        // New target in the middle of a profiled move (or hold): start from the current set points
                        // so the motion stays smooth.
                        double profileTime = currTime - profileStartTime;
                        profileStartPos = motionProfile.getPosition(profileTime);
                        profileStartVel = motionProfile.getVelocity(profileTime);
                    }
                    setSoftwarePidPosition(params.motorValue);
                    profiledVelocity = null;
                    profileStartTime = null;
                    if (useProfile)
                    {
                        motionProfile.start(profileStartPos, profileStartVel, params.motorValue);
                        profileStartTime = currTime;
                        profiledVelocity = profileStartVel;
                    }
                }
                else
                {
                    setControllerMotorPosition(
                        params.motorValue, params.powerLimit, getNativeFeedforward(params.powerComp), true);
                }
            }
        }
    }   //delayPositionExpiredCallback

    /**
     * This method sets the motor position. If the motor is not in the correct control mode, it will stop the motor
     * and set it to power control mode.
     *
     * @param owner specifies the ID string of the caller for checking ownership, can be null if caller is not
     *        ownership aware.
     * @param delay specifies the time in seconds to delay before setting the value, 0.0 if no delay.
     * @param position specifies the position in scaled units to be set.
     * @param holdTarget specifies true to hold position target, false otherwise.
     * @param powerLimit specifies the maximum power output limits, can be null if not provided.
     * @param completionEvent specifies the event to signal when the motor operation is completed.
     * @param timeout specifies timeout in seconds.
     */
    public void setPosition(
        String owner, double delay, double position, boolean holdTarget, Double powerLimit, TrcEvent completionEvent,
        double timeout)
    {
        tracer.traceDebug(
            instanceName, "owner=%s, delay=%f, pos=%f, holdTarget=%s, powerLimit=%f, event=%s, timeout=%f",
            owner, delay, position, holdTarget, powerLimit, completionEvent, timeout);
        checkPidParameters(ControlMode.Position);
        if (completionEvent != null)
        {
            completionEvent.clear();
        }

        TrcEvent releaseOwnershipEvent = acquireOwnership(owner, completionEvent, tracer);
        if (releaseOwnershipEvent != null) completionEvent = releaseOwnershipEvent;

        if (validateOwnership(owner))
        {
            boolean stopIt = false;
            double currPos = getPosition();
            // Stop previous operation if there is one.
            cancelTask(false);
            // Canceling the previous operation also canceled the event if it is the same one.
            if (completionEvent != null)
            {
                completionEvent.clear();
            }
            // Perform hardware limit switch check.
            // If motor controller supports hardware limit switches, both lowerLimitSwitch and upperLimitSwitch should
            // be null and therefore a no-op.
            boolean forward = position > currPos;
            if (!forward && lowerLimitSwitch != null && lowerLimitSwitchEnabled && lowerLimitSwitch.isActive() ||
                forward && upperLimitSwitch != null && upperLimitSwitchEnabled && upperLimitSwitch.isActive())
            {
                stopIt = true;
            }
            // Perform soft limit check.
            // If the motor controller enforces the soft limits, it stops the motor there.
            if (!stopIt && !nativeSoftLimits &&
                (softLowerLimit != null && position < softLowerLimit ||
                 softUpperLimit != null && position > softUpperLimit))
            {
                stopIt = true;
            }

            if (!stopIt)
            {
                setTaskParams(
                    ControlMode.Position, position, 0.0, completionEvent, holdTarget, powerLimit, timeout);

                if (delay > 0.0)
                {
                    // The motor may be spinning, let's stop it but don't change the control mode we already set in
                    // setTaskParams above. A motion profile then starts from rest after the delay.
                    setControllerMotorPower(0.0, false, true);
                    profileStartTime = null;
                    timer.set(delay, this::delayPositionExpiredCallback, taskParams);
                }
                else
                {
                    delayPositionExpiredCallback(taskParams, false);
                }
            }
            else
            {
                tracer.traceWarn(instanceName, "Move to %f refused: the motor is at a limit or beyond.", position);
                if (completionEvent != null)
                {
                    completionEvent.cancel();
                }
            }
        }
    }   //setPosition

    /**
     * This method sets the motor position. If the motor is not in the correct control mode, it will stop the motor
     * and set it to power control mode.
     *
     * @param delay specifies the time in seconds to delay before setting the value, 0.0 if no delay.
     * @param position specifies the position in scaled units to be set.
     * @param holdTarget specifies true to hold position target, false otherwise.
     * @param powerLimit specifies the maximum power output limits, can be null if not provided.
     * @param completionEvent specifies the event to signal when the motor operation is completed.
     * @param timeout specifies timeout in seconds.
     */
    public void setPosition(
        double delay, double position, boolean holdTarget, Double powerLimit, TrcEvent completionEvent, double timeout)
    {
        setPosition(null, delay, position, holdTarget, powerLimit, completionEvent, timeout);
    }   //setPosition

    /**
     * This method sets the motor position. If the motor is not in the correct control mode, it will stop the motor
     * and set it to power control mode.
     *
     * @param delay specifies the time in seconds to delay before setting the value, 0.0 if no delay.
     * @param position specifies the position in scaled units to be set.
     * @param holdTarget specifies true to hold position target, false otherwise.
     * @param powerLimit specifies the maximum power output limits, can be null if not provided.
     * @param completionEvent specifies the event to signal when the motor operation is completed.
     */
    public void setPosition(
        double delay, double position, boolean holdTarget, Double powerLimit, TrcEvent completionEvent)
    {
        setPosition(null, delay, position, holdTarget, powerLimit, completionEvent, 0.0);
    }   //setPosition

    /**
     * This method sets the motor position. If the motor is not in the correct control mode, it will stop the motor
     * and set it to power control mode.
     *
     * @param delay specifies the time in seconds to delay before setting the value, 0.0 if no delay.
     * @param position specifies the position in scaled units to be set.
     * @param holdTarget specifies true to hold position target, false otherwise.
     * @param powerLimit specifies the maximum power output limits, can be null if not provided.
     */
    public void setPosition(double delay, double position, boolean holdTarget, Double powerLimit)
    {
        setPosition(null, delay, position, holdTarget, powerLimit, null, 0.0);
    }   //setPosition

    /**
     * This method sets the motor position. If the motor is not in the correct control mode, it will stop the motor
     * and set it to power control mode.
     *
     * @param position specifies the position in scaled units to be set.
     * @param holdTarget specifies true to hold position target, false otherwise.
     * @param powerLimit specifies the maximum power output limits, can be null if not provided.
     */
    public void setPosition(double position, boolean holdTarget, Double powerLimit)
    {
        setPosition(null, 0.0, position, holdTarget, powerLimit, null, 0.0);
    }   //setPosition

    /**
     * This method sets the motor position. If the motor is not in the correct control mode, it will stop the motor
     * and set it to power control mode.
     *
     * @param position specifies the position in scaled units to be set.
     * @param holdTarget specifies true to hold position target, false otherwise.
     */
    public void setPosition(double position, boolean holdTarget)
    {
        setPosition(null, 0.0, position, holdTarget, null, null, 0.0);
    }   //setPosition

    /**
     * This method sets the motor position. If the motor is not in the correct control mode, it will stop the motor
     * and set it to power control mode.
     *
     * @param position specifies the position in scaled units to be set.
     */
    public void setPosition(double position)
    {
        setPosition(null, 0.0, position, true, null, null, 0.0);
    }   //setPosition

    /**
     * This method returns the motor position by reading the position sensor. As a performance optimization, it gets
     * the position from cached odometry if odometry is enabled.
     *
     * @return current motor position in scaled units.
     */
    public double getPosition()
    {
        double currPos;

        if (odometryEnabled)
        {
            synchronized (odometry)
            {
                // Don't read from motor hardware directly, get it from odometry instead.
                // Odometry already took care of zeroPosition adjustment.
                currPos = odometry.currPos;
            }
        }
        else
        {
            currPos = getControllerPosition(true);
        }

        return currPos;
    }   //getPosition

    /**
     * This method sets the motor power with PID control. This is basically the same as setPosition but with
     * dynamically changing powerLimit. The motor will be under position PID control and the power specifies the
     * maximum limit of how fast the motor can go. The actual motor power is controlled by a PID controller with
     * the target either set to minPos or maxPos depending on the direction of the motor. This is very useful in
     * scenarios such as an elevator where you want to have the elevator controlled by a joystick but would like PID
     * control to pay attention to the upper and lower limits and slow down when approaching those limits. The joystick
     * value will specify the maximum limit of the elevator power. So if the joystick is only pushed half way, the
     * elevator will only go half power even though it is far away from the target.
     *
     * @param owner specifies the owner ID to check if the caller has ownership of the motor.
     * @param power specifies the upper bound power of the motor.
     * @param powerLimit specifies the maximum power limit of the motor.
     * @param minPos specifies the minimum of the position range.
     * @param maxPos specifies the maximum of the position range.
     * @param holdTarget specifies true to hold target when speed is set to 0, false otherwise.
     */
    public void setPidPower(
        String owner, double power, double powerLimit, double minPos, double maxPos, boolean holdTarget)
    {
        if (validateOwnership(owner))
        {
            power = TrcUtil.clipRange(power, powerLimit);
            // If power is negative, set the target to minPos. If power is positive, set the target to maxPos. We
            // only set a new target if the target has changed. (i.e. either the motor changes direction, starting
            // or stopping).
            double currPos = getPosition();
            // currTarget is undetermined if the motor is stop.
            Double currTarget = power < 0.0? (Double)minPos: power > 0.0? (Double)maxPos: null;
            tracer.traceDebug(
                instanceName,
                "power=%f, minPos=%f, maxPos=%f, holdTarget=%s, currPos=%f, currTarget=%s, prevTarget=%s",
                power, minPos, maxPos, holdTarget, currPos, currTarget, taskParams.prevPosTarget);
            power = Math.abs(power);
            synchronized (taskParams)
            {
                // Target position changes when:
                // - Starting: Change target position according to power sign.
                // - Stopping: Change target position to undetermined and hold current position if necessary.
                // - Changing direction.
                if (currTarget != null ^ taskParams.prevPosTarget != null ||            // Starting or stopping.
                    currTarget != null && !currTarget.equals(taskParams.prevPosTarget)) // Changing direction.
                {
                    if (currTarget == null)
                    {
                        // We are stopping, Relax the power range to power limit range so we have enough power to
                        // hold target if necessary.
                        if (holdTarget)
                        {
                            // Hold target at current position.
                            tracer.traceDebug(
                                instanceName, "Holding: power=%f, currPos=%f, prevTarget=%f",
                                power, currPos, taskParams.prevPosTarget);
                            setPosition(0.0, currPos, true, powerLimit, null, 0.0);
                        }
                        else
                        {
                            tracer.traceDebug(
                                instanceName, "Stopping: power=%f, currPos=%f, prevTarget=%f",
                                power, currPos, taskParams.prevPosTarget);
                            setControllerMotorPower(0.0, true, true);
                        }
                    }
                    else
                    {
                        // We are starting or changing direction.
                        tracer.traceDebug(
                            instanceName, "Start/ChangeDir: power=%f, currPos=%f, target=%f, prevTarget=%f",
                            power, currPos, currTarget, taskParams.prevPosTarget);
                        setPosition(0.0, currTarget, holdTarget, power, null, 0.0);
                    }
                    taskParams.prevPosTarget = currTarget;
                }
                else if (power == 0.0)
                {
                    // We remain stopping, keep the power range relaxed in case we are holding previous target.
                    taskParams.powerLimit = powerLimit;
                }
                else
                {
                    // Direction did not change but we need to update the power range.
                    taskParams.powerLimit = TrcUtil.clipRange(power, powerLimit);
                    tracer.traceDebug(
                        instanceName, "UpdatePower: power=%f, currPos=%f, target=%f, prevTarget=%f",
                        power, currPos, currTarget, taskParams.prevPosTarget);
                }
            }
        }
    }   //setPidPower

    /**
     * This method sets the motor power with PID control. The motor will be under PID control and the power specifies
     * the upper bound of how fast the motor will spin. The actual motor power is controlled by a PID controller with
     * the target either set to minPos or maxPos depending on the direction of the motor. This is very useful in
     * scenarios such as an elevator where you want to have the elevator controlled by a joystick but would like PID
     * control to pay attention to the upper and lower limits and slow down when approaching those limits. The joystick
     * value will specify the upper bound of the elevator power. So if the joystick is only pushed half way, the
     * elevator will only go half power even though it is far away from the target.
     *
     * @param power specifies the upper bound power of the motor.
     * @param powerLimit specifies the maximum power limit of the motor.
     * @param minPos specifies the minimum of the position range.
     * @param maxPos specifies the maximum of the position range.
     * @param holdTarget specifies true to hold target when speed is set to 0, false otherwise.
     */
    public void setPidPower(double power, double powerLimit, double minPos, double maxPos, boolean holdTarget)
    {
        setPidPower(null, power, powerLimit, minPos, maxPos, holdTarget);
    }   //setPidPower

    /**
     * This method sets the motor current. If the motor is not in the correct control mode, it will stop the motor
     * and set it to current control mode. Optionally, you can specify a delay before running the motor and a duration
     * for which the motor will be turned off afterwards.
     *
     * @param owner specifies the ID string of the caller for checking ownership, can be null if caller is not
     *        ownership aware.
     * @param delay specifies the time in seconds to delay before setting the value, 0.0 if no delay.
     * @param current specifies the current in amperes.
     * @param duration specifies the duration in seconds to run the motor and turns it off afterwards, 0.0 if not
     *        turning off.
     * @param event specifies the event to signal when the motor operation is completed
     */
    public void setCurrent(String owner, double delay, double current, double duration, TrcEvent event)
    {
        setMotorValue(owner, ControlMode.Current, delay, current, duration, event);
    }   //setCurrent

    /**
     * This method sets the motor current. If the motor is not in the correct control mode, it will stop the motor
     * and set it to current control mode. Optionally, you can specify a delay before running the motor and a duration
     * for which the motor will be turned off afterwards.
     *
     * @param delay specifies the time in seconds to delay before setting the value, 0.0 if no delay.
     * @param current specifies the current in amperes.
     * @param duration specifies the duration in seconds to run the motor and turns it off afterwards, 0.0 if not
     *        turning off.
     * @param event specifies the event to signal when the motor operation is completed
     */
    public void setCurrent(double delay, double current, double duration, TrcEvent event)
    {
        setMotorValue(null, ControlMode.Current, delay, current, duration, event);
    }   //setCurrent

    /**
     * This method sets the motor current. If the motor is not in the correct control mode, it will stop the motor
     * and set it to current control mode. Optionally, you can specify a delay before running the motor and a duration
     * for which the motor will be turned off afterwards.
     *
     * @param delay specifies the time in seconds to delay before setting the value, 0.0 if no delay.
     * @param current specifies the current in amperes.
     * @param duration specifies the duration in seconds to run the motor and turns it off afterwards, 0.0 if not
     *        turning off.
     */
    public void setCurrent(double delay, double current, double duration)
    {
        setMotorValue(null, ControlMode.Current, delay, current, duration, null);
    }   //setCurrent

    /**
     * This method sets the motor current. If the motor is not in the correct control mode, it will stop the motor
     * and set it to current control mode.
     *
     * @param current specifies the current in amperes.
     */
    public void setCurrent(double current)
    {
        setMotorValue(null, ControlMode.Current, 0.0, current, 0.0, null);
    }   //setCurrent

    /**
     * This method returns the motor current.
     *
     * @return current motor current in amperes.
     */
    public double getCurrent()
    {
        return getMotorCurrent();
    }   //getCurrent

    /**
     * This method returns the PidParams object for the velocity PID controller.
     *
     * @return velocity PID parameters.
     */
    public PidParams getVelocityPidParameters()
    {
        return velPidParams;
    }   //getVelocityPidParameters

    /**
     * This method sets the PID parameters of the motor's velocity PID controller. Note that PID coefficients are
     * different for software PID and controller built-in PID. If you enable/disable software PID, you need to set
     * the appropriate PID coefficients accordingly.
     * Note: IntegralReset does not apply to velocity PID control.
     *
     * @param pidParams specifies the PID parameters.
     * @param pidInput specifies the method to call to get Velocity PID input, can be null to use built-in getVelocity.
     */
    public void setVelocityPidParameters(PidParams pidParams, DoubleSupplier pidInput)
    {
        velPidParams = pidParams;
        softwarePidEnabled = pidParams.useSoftwarePid;
        if (softwarePidEnabled)
        {
            if (velPidCtrl != null)
            {
                velPidCtrl.setPidCoefficients(pidParams.pidCoeffs);
                velPidCtrl.setFFCoefficients(pidParams.ffCoeffs);
            }
            else
            {
                velPidCtrl = new TrcPidController(
                    instanceName + ".velPidCtrl", pidParams.pidCoeffs, pidParams.ffCoeffs,
                    pidInput != null? pidInput: this::getVelocity);
                // Set to absolute setpoint because velocity PID control is generally absolute.
                velPidCtrl.setAbsoluteSetPoint(true);
            }
            velPidCtrl.setSquidModeEnabled(pidParams.enableSquid);
            velPidCtrl.setVoltageGainEnabled(pidParams.voltageGainEnabled);
        }
        else
        {
            setMotorVelocityPidCoefficients(pidParams.pidCoeffs);
            if (pidParams.ffCoeffs != null)
            {
                try
                {
                    setMotorVelocityFFCoefficients(getMotorFFCoefficients(pidParams));
                }
                catch (UnsupportedOperationException e)
                {
                    tracer.traceWarn(instanceName, "Motor does not support FeedForward.");
                }
            }
        }
    }   //setVelocityPidParameters

    /**
     * This method returns the FeedForward coefficients for the motor controller's own PID control. A motor controller
     * has one velocity coefficient for both kF and kV, so kF is used if kV isn't set.
     *
     * @param pidParams specifies the PID parameters, with FeedForward coefficients.
     * @return FeedForward coefficients.
     */
    private static TrcPidController.FFCoefficients getMotorFFCoefficients(PidParams pidParams)
    {
        TrcPidController.FFCoefficients ffCoeffs = pidParams.ffCoeffs;

        return ffCoeffs.kV == 0.0 && pidParams.pidCoeffs.kF != 0.0?
            new TrcPidController.FFCoefficients(ffCoeffs.kS, pidParams.pidCoeffs.kF, ffCoeffs.kA): ffCoeffs;
    }   //getMotorFFCoefficients

    /**
     * This method returns how many volts the motor controller applies when the output of its own PID controller is 1.
     * It depends on the motor controller: some have PID gains in volts, others in motor power. A motor controller class
     * overrides it if its PID gains work with the motor position in rotations and time in seconds.
     *
     * @return volts per unit of PID output, null if gains can't be converted for this motor controller.
     */
    protected Double getMotorPidOutputVolts()
    {
        return null;
    }   //getMotorPidOutputVolts

    /**
     * This method returns how many volts the motor controller applies when the output of its own FeedForward is 1. The
     * default is the same as for its PID controller.
     *
     * @return volts per unit of FeedForward output, null if gains can't be converted for this motor controller.
     */
    protected Double getMotorFFOutputVolts()
    {
        return getMotorPidOutputVolts();
    }   //getMotorFFOutputVolts

    /**
     * This method converts gains from volts and the motor's scaled units (e.g. the ones measured by
     * CmdMechanismCharacterization) to the units of the motor controller's own PID control. Software PID control
     * doesn't need this: it works in scaled units, and in volts with setVoltageGainEnabled.
     *
     * @param pidCoeffs specifies the PID coefficients in volts and scaled units.
     * @param ffCoeffs specifies the FeedForward coefficients in volts and scaled units.
     * @return PID parameters with the converted coefficients and software PID control off, null if this motor can't
     *         convert them (e.g. its position comes from an external encoder the motor controller doesn't know).
     */
    public PidParams convertToMotorGains(
        TrcPidController.PidCoefficients pidCoeffs, TrcPidController.FFCoefficients ffCoeffs)
    {
        Double pidOutputVolts = getMotorPidOutputVolts();
        Double ffOutputVolts = getMotorFFOutputVolts();

        if (encoder != null || pidOutputVolts == null || ffOutputVolts == null)
        {
            return null;
        }

        // Scaled units per rotation of the motor controller's position sensor.
        double scale = Math.abs(sensorScale);
        double pidScale = scale/pidOutputVolts;
        double ffScale = scale/ffOutputVolts;

        return new PidParams()
            .setPidCoefficients(
                pidCoeffs.kP*pidScale, pidCoeffs.kI*pidScale, pidCoeffs.kD*pidScale, pidCoeffs.kF*ffScale,
                pidCoeffs.iZone/scale)
            .setFFCoefficients(ffCoeffs.kS/ffOutputVolts, ffCoeffs.kV*ffScale, ffCoeffs.kA*ffScale)
            .setPidControlParams(false);
    }   //convertToMotorGains

    /**
     * This method returns the PID coefficients of the motor's velocity PID controller.
     *
     * @return PID coefficients of the motor's velocity PID controller.
     */
    public TrcPidController.PidCoefficients getVelocityPidCoefficients()
    {
        TrcPidController.PidCoefficients pidCoeffs;

        if (softwarePidEnabled)
        {
            if (velPidCtrl != null)
            {
                pidCoeffs = velPidCtrl.getPidCoefficients();
            }
            else
            {
                throw new IllegalStateException("Software Velocity PID coefficients have not been set.");
            }
        }
        else
        {
            pidCoeffs = getMotorVelocityPidCoefficients();
        }

        return pidCoeffs;
    }   //getVelocityPidCoefficients

    /**
     * This method returns the FeedForward coefficients of the motor's velocity FF controller.
     *
     * @return FeedForward coefficients of the motor's velocity FF controller.
     */
    public TrcPidController.FFCoefficients getVelocityFFCoefficients()
    {
        TrcPidController.FFCoefficients ffCoeffs = null;

        if (softwarePidEnabled)
        {
            if (velPidCtrl != null)
            {
                ffCoeffs = velPidCtrl.getFFCoefficients();
            }
            else
            {
                throw new IllegalStateException("Software Velocity FeedForward coefficients have not been set.");
            }
        }
        else
        {
            try
            {
                ffCoeffs = getMotorVelocityFFCoefficients();
            }
            catch (UnsupportedOperationException e)
            {
                tracer.traceWarn(instanceName, "Motor does not support FeedForward.");
            }
        }

        return ffCoeffs;
    }   //getVelocityFFCoefficients

    /**
     * This method checks if velocity PID control has reached target.
     *
     * @return true if velocity has reached target, false otherwise.
     */
    public boolean isVelocityOnTarget()
    {
        boolean onTarget = false;

        if (softwarePidEnabled)
        {
            if (velPidCtrl != null)
            {
                onTarget = velPidCtrl.isOnTarget(velPidParams.pidTolerance, velPidParams.pidSettling);
            }
            else
            {
                throw new IllegalStateException("Software Velocity PID coefficients have not been set.");
            }
        }
        else if (controllerVelocity != null)
        {
            onTarget = Math.abs(controllerVelocity - getVelocity()) <= velPidParams.pidTolerance;
        }

        return onTarget;
    }   //isVelocityOnTarget

    /**
     * This method sets the power compensation callback of the motor's velocity PID controller. It works with both
     * software PID control and the motor controller's own PID control (see PowerCompensation for the unit).
     *
     * @param powerComp specifies the power compensation callback.
     */
    public void setVelocityPidPowerComp(PowerCompensation powerComp)
    {
        velPowerComp = powerComp;
    }   //setVelocityPidPowerComp

    /**
     * This method returns the software velocity PID controller if one was created by enabling software PID control.
     * It does not mean software PID control is current enable. It just means software PID control was enabled at
     * one point. This allows you to configure the software PID controller. For example, whether the target is absolute
     * or relative, specifying noOscillation etc.
     *
     * @return software velocity PID controller.
     */
    public TrcPidController getVelocityPidController()
    {
        return velPidCtrl;
    }   //getVelocityPidController

    /**
     * This method returns the PidParams object for the position PID controller.
     *
     * @return position PID parameters.
     */
    public PidParams getPositionPidParameters()
    {
        return posPidParams;
    }   //getPositionPidParameters

    /**
     * This method sets the PID parameters of the motor's position PID controller. Note that PID coefficients are
     * different for software PID and controller built-in PID. If you enable/disable software PID, you need to set
     * the appropriate PID coefficients accordingly.
     *
     * @param pidParams specifies the PID parameters.
     * @param pidInput specifies the method to call to get Position PID input, can be null to use built-in getPosition.
     */
    public void setPositionPidParameters(PidParams pidParams, DoubleSupplier pidInput)
    {
        posPidParams = pidParams;
        softwarePidEnabled = pidParams.useSoftwarePid;
        if (softwarePidEnabled)
        {
            if (posPidCtrl != null)
            {
                posPidCtrl.setPidCoefficients(pidParams.pidCoeffs);
                posPidCtrl.setFFCoefficients(pidParams.ffCoeffs);
            }
            else
            {
                posPidCtrl = new TrcPidController(
                    instanceName + ".posPidCtrl", pidParams.pidCoeffs, pidParams.ffCoeffs,
                    pidInput != null? pidInput: this::getPosition);
                // Set to absolute setpoint because position PID control is generally absolute.
                posPidCtrl.setAbsoluteSetPoint(true);
            }
            posPidCtrl.setSquidModeEnabled(pidParams.enableSquid);
            posPidCtrl.setResetIntegralOnSignChange(pidParams.enableIntegralReset);
            posPidCtrl.setVoltageGainEnabled(pidParams.voltageGainEnabled);
            posPidCtrl.setStaticFrictionWindow(
                pidParams.holdDeadband != null? pidParams.holdDeadband: 0.0,
                pidParams.staticFrictionRamp != null? pidParams.staticFrictionRamp: pidParams.pidTolerance);
        }
        else
        {
            setMotorPositionPidCoefficients(pidParams.pidCoeffs);
            if (pidParams.ffCoeffs != null)
            {
                try
                {
                    setMotorPositionFFCoefficients(getMotorFFCoefficients(pidParams));
                }
                catch (UnsupportedOperationException e)
                {
                    tracer.traceWarn(instanceName, "Motor does not support FeedForward.");
                }
            }
        }
    }   //setPositionPidParameters

    /**
     * This method returns the PID coefficients of the motor's position PID controller.
     *
     * @return PID coefficients of the motor's position PID controller.
     */
    public TrcPidController.PidCoefficients getPositionPidCoefficients()
    {
        TrcPidController.PidCoefficients pidCoeffs;

        if (softwarePidEnabled)
        {
            if (posPidCtrl != null)
            {
                pidCoeffs = posPidCtrl.getPidCoefficients();
            }
            else
            {
                throw new IllegalStateException("Software Position PID coefficients have not been set.");
            }
        }
        else
        {
            pidCoeffs = getMotorPositionPidCoefficients();
        }

        return pidCoeffs;
    }   //getPositionPidCoefficients

    /**
     * This method returns the FeedForward coefficients of the motor's position FF controller.
     *
     * @return FeedForward coefficients of the motor's position FF controller.
     */
    public TrcPidController.FFCoefficients getPositionFFCoefficients()
    {
        TrcPidController.FFCoefficients ffCoeffs = null;

        if (softwarePidEnabled)
        {
            if (posPidCtrl != null)
            {
                ffCoeffs = posPidCtrl.getFFCoefficients();
            }
            else
            {
                throw new IllegalStateException("Software Position FeedForward coefficients have not been set.");
            }
        }
        else
        {
            try
            {
                ffCoeffs = getMotorPositionFFCoefficients();
            }
            catch (UnsupportedOperationException e)
            {
                tracer.traceWarn(instanceName, "Motor does not support FeedForward.");
            }
        }

        return ffCoeffs;
    }   //getPositionFFCoefficients

    /**
     * This method checks if position PID control has reached target.
     *
     * @return true if position has reached target, false otherwise.
     */
    public boolean isPositionOnTarget()
    {
        boolean onTarget = false;

        if (softwarePidEnabled)
        {
            if (posPidCtrl != null)
            {
                onTarget = posPidCtrl.isOnTarget(posPidParams.pidTolerance, posPidParams.pidSettling);
                // posTolerance = tolerance;
            }
            else
            {
                throw new IllegalStateException("Software Position PID coefficients have not been set.");
            }
        }
        else if (controllerPosition != null)
        {
            onTarget = Math.abs(controllerPosition - getPosition()) <= posPidParams.pidTolerance;
            // posTolerance = tolerance;
        }

        return onTarget;
    }   //isPositionOnTarget

    /**
     * This method sets the power compensation callback of the motor's position PID controller. It works with both
     * software PID control and the motor controller's own PID control (see PowerCompensation for the unit).
     *
     * @param powerComp specifies the power compensation callback.
     */
    public void setPositionPidPowerComp(PowerCompensation powerComp)
    {
        posPowerComp = powerComp;
    }   //setPositionPidPowerComp

    /**
     * This method returns the software position PID controller if one was created by enabling software PID control.
     * It does not mean software PID control is current enable. It just means software PID control was enabled at
     * one point. This allows you to configure the software PID controller. For example, whether the target is absolute
     * or relative, specifying noOscillation etc.
     *
     * @return software position PID controller.
     */
    public TrcPidController getPositionPidController()
    {
        return posPidCtrl;
    }   //getPositionPidController

    /**
     * This method returns the PidParams object for the current PID controller.
     *
     * @return current PID parameters.
     */
    public PidParams getCurrentPidParameters()
    {
        return currentPidParams;
    }   //getCurrentPidParameters

    /**
     * This method sets the PID parameters of the motor's current PID controller. Note that PID coefficients are
     * different for software PID and controller built-in PID. If you enable/disable software PID, you need to set
     * the appropriate PID coefficients accordingly.
     * Note: IntegralReset does not apply to current PID control.
     *
     * @param pidParams specifies the PID parameters.
     * @param pidInput specifies the method to call to get Curret PID input, can be null to use built-in getCurrent.
     */
    public void setCurrentPidParameters(PidParams pidParams, DoubleSupplier pidInput)
    {
        currentPidParams = pidParams;
        softwarePidEnabled = pidParams.useSoftwarePid;
        if (softwarePidEnabled)
        {
            if (currentPidCtrl != null)
            {
                currentPidCtrl.setPidCoefficients(pidParams.pidCoeffs);
            }
            else
            {
                currentPidCtrl = new TrcPidController(
                    instanceName + ".currentPidCtrl", pidParams.pidCoeffs,
                    pidInput != null? pidInput: this::getCurrent);
                // Set to absolute setpoint because current PID control is generally absolute.
                currentPidCtrl.setAbsoluteSetPoint(true);
            }
            currentPidCtrl.setSquidModeEnabled(pidParams.enableSquid);
            currentPidCtrl.setVoltageGainEnabled(pidParams.voltageGainEnabled);
        }
        else
        {
            setMotorCurrentPidCoefficients(pidParams.pidCoeffs);
            if (pidParams.ffCoeffs != null)
            {
                try
                {
                    setMotorCurrentFFCoefficients(getMotorFFCoefficients(pidParams));
                }
                catch (UnsupportedOperationException e)
                {
                    tracer.traceWarn(instanceName, "Motor does not support FeedForward.");
                }
            }
        }
    }   //setCurrentPidParameters

    /**
     * This method returns the PID coefficients of the motor's current PID controller.
     *
     * @return PID coefficients of the motor's current PID controller.
     */
    public TrcPidController.PidCoefficients getCurrentPidCoefficients()
    {
        TrcPidController.PidCoefficients pidCoeffs;

        if (softwarePidEnabled)
        {
            if (currentPidCtrl != null)
            {
                pidCoeffs = currentPidCtrl.getPidCoefficients();
            }
            else
            {
                throw new IllegalStateException("Software Current PID coefficients have not been set.");
            }
        }
        else
        {
            pidCoeffs = getMotorCurrentPidCoefficients();
        }

        return pidCoeffs;
    }   //getCurrentPidCoefficients

    /**
     * This method returns the FeedForward coefficients of the motor's current FF controller.
     *
     * @return FeedForward coefficients of the motor's current FF controller.
     */
    public TrcPidController.FFCoefficients getCurrentFFCoefficients()
    {
        TrcPidController.FFCoefficients ffCoeffs = null;

        if (softwarePidEnabled)
        {
            if (currentPidCtrl != null)
            {
                ffCoeffs = currentPidCtrl.getFFCoefficients();
            }
            else
            {
                throw new IllegalStateException("Software Current FeedForward coefficients have not been set.");
            }
        }
        else
        {
            try
            {
                ffCoeffs = getMotorCurrentFFCoefficients();
            }
            catch (UnsupportedOperationException e)
            {
                tracer.traceWarn(instanceName, "Motor does not support FeedForward.");
            }
        }

        return ffCoeffs;
    }   //getCurrentFFCoefficients

    /**
     * This method checks if current PID control has reached target.
     *
     * @return true if current has reached target, false otherwise.
     */
    public boolean isCurrentOnTarget()
    {
        boolean onTarget = false;

        if (softwarePidEnabled)
        {
            if (currentPidCtrl != null)
            {
                onTarget = currentPidCtrl.isOnTarget(currentPidParams.pidTolerance, currentPidParams.pidSettling);
                // currentTolerance = tolerance;
            }
            else
            {
                throw new IllegalStateException("Software Current PID coefficients have not been set.");
            }
        }
        else if (controllerCurrent != null)
        {
            onTarget = Math.abs(controllerCurrent - getCurrent()) <= currentPidParams.pidTolerance;
            // currentTolerance = tolerance;
        }

        return onTarget;
    }   //isCurrentOnTarget

    /**
     * This method sets the power compensation callback of the motor's current PID controller. It is only used by
     * software PID control.
     *
     * @param powerComp specifies the power compensation callback.
     */
    public void setCurrentPidPowerComp(PowerCompensation powerComp)
    {
        currentPowerComp = powerComp;
    }   //setCurrentPidPowerComp

    /**
     * This method returns the software current PID controller if one was created by enabling software PID control.
     * It does not mean software PID control is current enable. It just means software PID control was enabled at
     * one point. This allows you to configure the software PID controller. For example, whether the target is absolute
     * or relative, specifying noOscillation etc.
     *
     * @return software current PID controller.
     */
    public TrcPidController getCurrentPidController()
    {
        return currentPidCtrl;
    }   //getCurrentPidController

    //
    // Stall detection.
    //

    /**
     * This method performs motor stall detection to protect the motor from burning out. A motor is considered stalled
     * when at least stallMinPower is applied to the motor and the motor is not turning for at least stallTimeout.
     * This assumes the caller has acquired the taskParams lock.
     *
     * @param power specifies the current motor power.
     * @return true if the motor is stalled, false otherwise.
     */
    private boolean isMotorStalled(double power)
    {
        boolean stalled = false;

        if (taskParams.stallMinPower > 0.0 && taskParams.stallTimeout > 0.0)
        {
            // Stall protection is ON, check for stall condition.
            // - power is above stallMinPower
            // - motor has not moved for at least stallTimeout.
            double currTime = TrcTimer.getCurrentTime();
            double currPos = getPosition();
            double deltaTime = taskParams.prevTime != null? currTime - taskParams.prevTime: 0.0;
            double deltaPos = Math.abs(currPos - taskParams.prevPos);
            if (Math.abs(power) < taskParams.stallMinPower ||
                deltaPos > taskParams.stallTolerance ||
                taskParams.prevTime == null)
            {
                tracer.traceDebug(
                    instanceName, "pos=%f/%f, time=%f/%f",
                    taskParams.prevPos, currPos, taskParams.prevTime, currTime);
                taskParams.prevPos = currPos;
                taskParams.prevTime = currTime;
            }
            tracer.traceDebug(
                instanceName,
                "power=%f/%f, deltaPos=%f/%f, deltaTime=%f/%f",
                power, taskParams.stallMinPower, currPos - taskParams.prevPos, taskParams.stallTolerance,
                currTime - taskParams.prevTime, taskParams.stallTimeout);

            if (deltaTime > taskParams.stallTimeout)
            {
                // We have detected a stalled condition for at least stallTimeout.
                stalled = true;
                tracer.traceInfo(instanceName, "Stall detection triggered.");
            }
        }

        return stalled;
    }   //isMotorStalled

    /**
     * This method checks if the motor was stalled and if power has been removed for at least resetTimeout, the
     * stalled condition is then cleared. This assumes the caller has acquired the taskParams lock.
     *
     * @param power specifies the power applying to the motor.
     * @return cleared motor power if motor was stalled and power was still applied, unchanged motor power otherwise.
     */
    private double checkStallReset(double power)
    {
        if (taskParams.stalled)
        {
            double currTime = TrcTimer.getCurrentTime();
            if (power == 0.0)
            {
                // We had a stalled condition but if power is removed for at least reset timeout, we clear the
                // stalled condition.
                if (taskParams.resetTimeout == 0.0 ||
                    currTime - taskParams.prevTime >= taskParams.resetTimeout)
                {
                    taskParams.prevPos = getPosition();
                    taskParams.prevTime = currTime;
                    taskParams.stalled = false;
                    tracer.traceInfo(instanceName, "Resetting stall.");
                }
            }
            else
            {
                // If motor is stalled and we are still applying power, remove power.
                taskParams.prevTime = currTime;
                power = 0.0;
                tracer.traceWarn(instanceName, "Stall detected, removing power to protect motor.");
            }
        }

        return power;
    }   //checkStallReset

    //
    // Zero calibration.
    //

    /**
     * This method is called by the calibration task to zero calibrate a motor. This assumes the caller has acquired
     * the taskParams lock. This method will update currPower and stalled in taskParams.
     *
     * @param calPower specifies the zero calibration power applied to the motor.
     * @return true if calibration is done, false otherwise.
     */
    private boolean zeroCalibratingMotor(double calPower)
    {
        // zeroCalibrate may be called before periodic tasks run, e.g. in robotInit. Therefore, don't start the
        // timeout clock until we are actually starting zero calibrating.
        if (taskParams.zeroCalExpiredTime == null && taskParams.zeroCalTimeout > 0.0)
        {
            taskParams.zeroCalExpiredTime = TrcTimer.getCurrentTime() + taskParams.zeroCalTimeout;
        }

        boolean timedout =
            taskParams.zeroCalExpiredTime != null && TrcTimer.getCurrentTime() > taskParams.zeroCalExpiredTime;
        boolean done = isLowerLimitSwitchActive() || taskParams.stalled || timedout;

        if (done)
        {
            // Done with zero calibration of the motor. Call the motor directly to stop, do not call any of
            // the setPower or setMotorPower because they do not handle zero calibration mode.
            if (taskParams.stalled)
            {
                tracer.traceWarn(instanceName, "Stalled, lower limit switch may not exist or might have failed!");
            }
            else if (timedout)
            {
                tracer.traceInfo(instanceName, "Timed out, zero calibration done.");
            }
            else
            {
                tracer.traceInfo(instanceName, "Limit switch triggered, zero calibration done.");
            }

            if (timedout)
            {
                tracer.traceWarn(instanceName, "Zero calibration timed out.");
            }

            setControllerMotorPower(0.0, true, true);
            resetPosition(0.0, false);
            taskParams.stalled = false;
            taskParams.zeroCalExpiredTime = null;
            taskParams.zeroCalTimeout = 0.0;
        }
        else
        {
            taskParams.stalled = isMotorStalled(calPower);
            setControllerMotorPower(calPower, true, true);
        }

        return done;
    }   //zeroCalibratingMotor

    //
    // Close-loop Control Task.
    //

    /**
     * This method performs software PID control or monitors completion of motor controller PID control. It is
     * called periodically to check if PID control is on target. If it is not on target and we are doing software
     * control, it will calculate the power applying to the motor to get it there. If we reached target in doing
     * software control and we are holding target, it will maintain target until software control is turned off.
     * If performing motor controller PID control, this task only monitors progress and sync followers. If it has
     * reached target, it will signal completion event.
     *
     * @param taskType specifies the type of task being run.
     * @param runMode  specifies the competition mode that is running.
     * @param slowPeriodicLoop specifies true if it is running the slow periodic loop on the main robot thread,
     *        false otherwise.
     */
    private void pidCtrlTask(TaskType taskType, TrcRobot.RunMode runMode, boolean slowPeriodicLoop)
    {
        synchronized (taskParams)
        {
            TrcEvent completionEvent = null;
            boolean onTarget = false;
            boolean stalled = false;
            boolean expired = false;
            Double target = null;

            if (pidCtrlTaskPerformanceTimer != null)
            {
                pidCtrlTaskPerformanceTimer.recordStartTime();
            }

            if (taskParams.calibrating)
            {
                // We are in zero calibration mode.
                if (zeroCalibratingMotor(taskParams.calPower))
                {
                    // Done with zero calibration.
                    taskParams.calibrating = false;
                    if (taskParams.zeroCalCallbackEvent != null)
                    {
                        taskParams.zeroCalCallbackEvent.signal();
                        taskParams.zeroCalCallbackEvent = null;
                    }
                    completionEvent = taskParams.notifyEvent;
                    taskParams.notifyEvent = null;
                    tracer.traceInfo(instanceName, "Zero calibration done, event=" + completionEvent);
                }
            }
            else
            {
                // Do stall detection.
                taskParams.stalled = isMotorStalled(currMotorPower);
                currMotorPower = checkStallReset(currMotorPower);
                if (taskParams.currControlMode == ControlMode.Power)
                {
                    if (isStoppedByLimitSwitch(currMotorPower) || isStoppedBySoftLimit(currMotorPower))
                    {
                        // The motor has reached a limit while running with constant power.
                        setControllerMotorPower(0.0, true, true);
                    }
                }
                else
                {
                    // Closed-loop control modes.
                    expired = taskParams.timeout > 0.0 && TrcTimer.getCurrentTime() >= taskParams.timeout;
                    if (taskParams.softwarePidCtrl != null)
                    {
                        // Do Software PID control.
                        // Time into the software position motion profile, null without one.
                        Double profileTime =
                            taskParams.softwarePidCtrl == posPidCtrl && motionProfile != null &&
                            profileStartTime != null? TrcTimer.getCurrentTime() - profileStartTime: null;
                        // With a motion profile, on target only once the profile has reached the target.
                        onTarget = taskParams.softwarePidCtrl.isOnTarget(taskParams.softwarePidTolerance) &&
                                   (profileTime == null || motionProfile.isFinished(profileTime));
                        stalled = taskParams.softwarePidCtrl.isStalled();

                        if (!taskParams.holdTarget && (onTarget || expired || stalled))
                        {
                            // We are stopping motor but control mode is not Power, so don't overwrite it.
                            setControllerMotorPower(0.0, false, true);
                        }
                        else
                        {
                            // We are either holding target or we are not yet onTarget or stalled or timed out,
                            // keep applying PID calculated power.
                            double pidPower;
                            if (taskParams.softwarePidCtrl == velPidCtrl)
                            {
                                // Velocity control: the target velocity is the set point and the feedforward
                                // velocity, its rate of change is the feedforward acceleration.
                                double velTarget = taskParams.motorValue;
                                double currTime = TrcTimer.getCurrentTime();
                                double accelTarget =
                                    prevVelTarget != null && currTime > prevVelTargetTime?
                                        (velTarget - prevVelTarget)/(currTime - prevVelTargetTime): 0.0;
                                prevVelTarget = velTarget;
                                prevVelTargetTime = currTime;
                                pidPower = velPidCtrl.calculate(null, velTarget, velTarget, accelTarget);
                            }
                            else
                            {
                                if (profileTime != null)
                                {
                                    // Follow the motion profile: its position set point, with its velocity and
                                    // acceleration as FeedForward.
                                    profiledVelocity = motionProfile.getVelocity(profileTime);
                                    pidPower = taskParams.softwarePidCtrl.calculate(
                                        null, motionProfile.getPosition(profileTime), profiledVelocity,
                                        motionProfile.getAcceleration(profileTime));
                                }
                                else
                                {
                                    // Straight to the target (set by setTarget, zero velocity set point).
                                    profiledVelocity = null;
                                    pidPower = taskParams.softwarePidCtrl.calculate(null, null, null, null);
                                }
                            }
                            if (taskParams.holdTarget && taskParams.softwarePidCtrl == posPidCtrl &&
                                posPidParams.holdDeadband != null)
                            {
                                // Hold deadband: stop driving once on target, resume when the error exceeds the
                                // deadband. calculate() still runs so the error and isOnTarget stay live.
                                taskParams.inHoldDeadband =
                                    taskParams.inHoldDeadband?
                                        Math.abs(posPidCtrl.getError()) <= posPidParams.holdDeadband:
                                        onTarget;
                                if (taskParams.inHoldDeadband)
                                {
                                    posPidCtrl.resetIntegral();
                                    pidPower = 0.0;
                                }
                            }
                            else
                            {
                                taskParams.inHoldDeadband = false;
                            }
                            // Apply power limit to the calculated PID power.
                            // Only applicable for Position control mode.
                            double limitedPower = taskParams.powerLimit != null?
                                TrcUtil.clipRange(pidPower, taskParams.powerLimit): pidPower;
                            double power = taskParams.powerComp != null?
                                TrcUtil.clipRange(
                                    limitedPower + taskParams.powerComp.getCompensation(this)):
                                limitedPower;
                            tracer.traceDebug(
                                instanceName,
                                "\n\tonTarget=%s(%f/%f)\n\texpired=%s, stalled=%s, inHoldDeadband=%s, powerLimit=%f" +
                                "\n\tpidPower=%f, limitedPower=%f, power=%f",
                                onTarget,
                                taskParams.softwarePidCtrl == posPidCtrl ? getPosition() :
                                    taskParams.softwarePidCtrl == velPidCtrl ? getVelocity() : getCurrent(),
                                taskParams.softwarePidCtrl.getPositionSetpoint(),
                                expired, stalled, taskParams.inHoldDeadband, taskParams.powerLimit, pidPower,
                                limitedPower, power);
                            if (tracePidInfo)
                            {
                                taskParams.softwarePidCtrl.printPidInfo(tracer, verbosePidInfo, battery);
                            }
                            // Software PID control sets motor power but control mode is not Power, so don't
                            // overwrite it. Soft limits don't matter here, the target is within them.
                            setControllerMotorPower(isStoppedByLimitSwitch(power)? 0.0: power, false, true);
                        }
                    }
                    else
                    {
                        // Do motor controller closed-loop control.
                        onTarget =
                            taskParams.currControlMode == ControlMode.Velocity? isVelocityOnTarget():
                            taskParams.currControlMode == ControlMode.Position? isPositionOnTarget():
                            taskParams.currControlMode == ControlMode.Current && isCurrentOnTarget();
                        // If we have powerLimit or powerComp, we need to update closed-loop control with them.
                        if (taskParams.powerLimit != null || taskParams.powerComp != null)
                        {
                            if (taskParams.currControlMode == ControlMode.Position)
                            {
                                // Set the same target position but change powerLimit and powerComp if necessary.
                                // If powerLimit and powerComp did not change from last time,
                                // setControllerMotorPosition is a no-op.
                                double powerComp = getNativeFeedforward(taskParams.powerComp);
                                setControllerMotorPosition(controllerPosition, taskParams.powerLimit, powerComp, true);
                                tracer.traceDebug(
                                    instanceName,
                                    "PositionControl: pos=%f, powerLimit=%f, powerComp=%f, onTarget=%s",
                                    controllerPosition, taskParams.powerLimit, powerComp, onTarget);
                            }
                            else if (taskParams.currControlMode == ControlMode.Velocity)
                            {
                                // Set the same target velocity but change powerComp if necessary.
                                // If powerComp did not change from last time, setControllerMotorVelocity is a
                                // no-op.
                                double powerComp = getNativeFeedforward(taskParams.powerComp);
                                setControllerMotorVelocity(controllerVelocity, powerComp, true);
                                tracer.traceDebug(
                                    instanceName, "VelocityControl: vel=%f, powerComp=%f, onTarget=%s",
                                    controllerVelocity, powerComp, onTarget);
                            }
                        }
                        // We are monitoring for completion and sync the followers if motor controller does not
                        // support motor following.
                        synchronized (followingMotorsList)
                        {
                            if (!followingMotorsList.isEmpty())
                            {
                                // Get the power of the master motor.
                                double power = getPower(false);

                                for (FollowerMotor follower : followingMotorsList)
                                {
                                    if (!follower.nativeFollower)
                                    {
                                        switch (taskParams.currControlMode)
                                        {
                                            case Velocity:
                                                // Since this is running in a task loop and if the velocity did not
                                                // change, we will be setting the same velocity over and over again.
                                                // So, instead of calling setMotorVelocity, we call
                                                // setControllerMotorVelocity which has optimization to not sending
                                                // same velocity if it hasn't change.
                                                follower.motor.setControllerMotorVelocity(
                                                    taskParams.motorValue * follower.valueScale,
                                                    controllerFeedforward, true);
                                                break;

                                            case Position:
                                                // What does it mean to have position followers?
                                                // If we are performing position control on followers, the
                                                // followers must have their own position sensors and they must
                                                // be synchronized. Even so, it's not guaranteed the movement of
                                                // the followers are synchronized. Some may move faster than the
                                                // others. It doesn't make much sense. It only makes sense if the
                                                // motors are driving the same mechanism and are mechanically
                                                // linked so you don't need to synchronize them. The motors are
                                                // just sharing the load. In this case, all the followers should
                                                // just mimic the power output of the master.
                                                follower.motor.setControllerMotorPower(
                                                    power * follower.valueScale, true, true);
                                                break;

                                            case Current:
                                                // Since this is running in a task loop and if the current did not
                                                // change, we will be setting the same current over and over again.
                                                // So, instead of calling setMotorCurrent, we call
                                                // setControllerMotorCurrent which has optimization to not sending
                                                // same current if it hasn't change.
                                                follower.motor.setControllerMotorCurrent(
                                                    taskParams.motorValue * follower.valueScale, true);
                                                break;

                                            default:
                                                // If we come here, it's power control mode which we excluded from
                                                // the above code. So we should never come here.
                                                throw new IllegalStateException("Should never come here.");
                                        }
                                    }
                                }
                            }
                        }
                    }

                    if (onTarget || stalled || expired)
                    {
                        if (taskParams.softwarePidCtrl != null)
                        {
                            taskParams.softwarePidCtrl.endStallDetection();
                        }
                        completionEvent = taskParams.notifyEvent;
                        target = closeLoopControlTarget;
                        taskParams.notifyEvent = null;
                        closeLoopControlTarget = null;
                    }
                }
            }

            if (pidCtrlTaskPerformanceTimer != null)
            {
                pidCtrlTaskPerformanceTimer.recordEndTime();
            }

            if (completionEvent != null)
            {
                double currValue;

                completionEvent.signal();
                // Only print this once to reduce clutter.
                switch (taskParams.currControlMode)
                {
                    case Velocity:
                        currValue = getVelocity();
                        break;
                    case Position:
                        currValue = getPosition();
                        break;
                    case Current:
                        currValue = getCurrent();
                        break;
                    default:
                        // Should never come here but do it to make compiler happy.
                        currValue = getPower();
                        break;
                }
                tracer.traceInfo(
                    instanceName,
                    "controlMode: " + taskParams.currControlMode +
                    ",onTarget=" + onTarget +
                    "(" + currValue + "/" + target +
                    "), stalled=" + stalled +
                    ", expired=" + expired +
                    ", event=" + completionEvent);
            }
        }
    }   //pidCtrlTask

    //
    // Reset position on digital trigger support.
    //

    /**
     * This method creates a digital trigger on the motor's lower limit switch. It resets the position sensor
     * reading when the digital input is triggered. This is intended to be called as part of motor initialization.
     * Therefore, it is not designed to be ownership-aware.
     *
     * @param triggerMode specifies the trigger mode.
     * @param triggerCallback specifies an event callback if the trigger occurred, null if none specified.
     */
    public void resetPositionOnLowerLimitSwitch(TriggerMode triggerMode, TrcEvent.Callback triggerCallback)
    {
        tracer.traceDebug(instanceName, "triggerMode=%s, callback=%s", triggerMode, triggerCallback != null);
        digitalTrigger = new TrcTriggerDigitalInput(
            instanceName + ".digitalTrigger", new TrcMotorLimitSwitch(instanceName + ".lowerLimit", this, false));
        this.triggerCallback = triggerCallback;

        if (triggerCallback != null)
        {
            triggerCallbackContext = new AtomicBoolean();
            triggerCallbackEvent = new TrcEvent(instanceName + ".triggerCallbackEvent");
        }

        digitalTrigger.enableTrigger(triggerMode, this::resetTriggerCallback);
    }   //resetPositionOnLowerLimitSwitch

    /**
     * This method creates a digital trigger on the motor's lower limit switch. It resets the position sensor
     * reading when the digital input is triggered. This is intended to be called as part of motor initialization.
     * Therefore, it is not designed to be ownership-aware.
     *
     * @param triggerMode specifies the trigger mode.
     */
    public void resetPositionOnLowerLimitSwitch(TriggerMode triggerMode)
    {
        resetPositionOnLowerLimitSwitch(triggerMode, null);
    }   //resetPositionOnLowerLimitSwitch

    /**
     * This method creates a digital trigger on the motor's lower limit switch. It resets the position sensor
     * reading when the digital input is triggered. This is intended to be called as part of motor initialization.
     * Therefore, it is not designed to be ownership-aware.
     *
     * @param triggerCallback specifies an event callback if the trigger occurred, null if none specified.
     */
    public void resetPositionOnLowerLimitSwitch(TrcEvent.Callback triggerCallback)
    {
        resetPositionOnLowerLimitSwitch(TriggerMode.OnActive, triggerCallback);
    }   //resetPositionOnLowerLimitSwitch

    /**
     * This method creates a digital trigger on the motor's lower limit switch. It resets the position sensor
     * reading when the digital input is triggered. This is intended to be called as part of motor initialization.
     * Therefore, it is not designed to be ownership-aware.
     */
    public void resetPositionOnLowerLimitSwitch()
    {
        resetPositionOnLowerLimitSwitch(TriggerMode.OnActive, null);
    }   //resetPositionOnLowerLimitSwitch

    /**
     * This method is called when the digital input device has changed state.
     *
     * @param context specifies true if the digital device state is active, false otherwise.
     * @param canceled specifies true if trigger was disabled.
     */
    private void resetTriggerCallback(Object context, boolean canceled)
    {
        if (!canceled)
        {
            boolean active = ((AtomicBoolean) context).get();

            tracer.traceDebug(instanceName, "trigger=%s, active=%s", digitalTrigger, active);
            tracer.traceInfo(instanceName, "Reset position on digital trigger! (BeforePos=" + getPosition() + ")");
            resetPosition(0.0, false);

            if (triggerCallbackEvent != null)
            {
                triggerCallbackContext.set(active);
                triggerCallbackEvent.setCallback(triggerCallback, triggerCallbackContext);
                triggerCallbackEvent.signal();
            }
        }
    }   //resetTriggerCallback

    /**
     * This method checks if the PID motor is in the middle of zero calibration.
     *
     * @return true if zero calibrating, false otherwise.
     */
    public boolean isCalibrating()
    {
        return taskParams.calibrating;
    }   //isCalibrating

    /**
     * This method starts zero calibration mode by moving the motor with specified calibration power until a limit
     * switch is hit or the motor is stalled.
     * Generally, calibration power should be negative so that the motor will move towards the lower limit switch.
     * However, in some scenarios such as a turret that can turn all the way around and has only one limit switch,
     * it may be necessary to use a positive calibration power to move it towards the limit switch instead of using
     * negative calibration power and turning the long way around that may cause wires to entangle.
     * If this method specifies an owner and the subsystem was not owned by it, it will acquire exclusive ownership
     * on its behalf and release ownership after the operation is completed.
     *
     * @param owner specifies the owner ID to to claim subsystem ownership, can be null if ownership not required.
     * @param calPower specifies the motor power for the zero calibration, can be positive or negative depending on
     *        the desire direction of movement.
     * @param completionEvent specifies an event to signal when zero calibration is done, can be null if not provided.
     * @param timeout specifies timeout time in seconds, can be 0.0 if no timeout.
     * @param callback specifies a callback handler when zero calibration is done.
     * @param callbackContext specifies the context object pass to the callback, null if not provided.
     */
    private void zeroCalibrate(
        String owner, double calPower, TrcEvent completionEvent, double timeout,
        TrcEvent.Callback callback, Object callbackContext)
    {
        tracer.traceDebug(
            instanceName, "owner=%s, calPower=%f, event=%s, timeout=%f, callback=%s",
            owner, calPower, completionEvent, callback != null);
        if (completionEvent != null)
        {
            completionEvent.clear();
        }

        TrcEvent releaseOwnershipEvent = acquireOwnership(owner, completionEvent, tracer);
        if (releaseOwnershipEvent != null) completionEvent = releaseOwnershipEvent;

        if (validateOwnership(owner))
        {
            // Stop previous operation if there is one.
            cancelTask(false);
            // Canceling the previous operation also canceled the event if it is the same one.
            if (completionEvent != null)
            {
                completionEvent.clear();
            }
            synchronized (taskParams)
            {
                if (nativeSoftLimits)
                {
                    // The position is not known yet, so the limits may be anywhere. Resetting the position at the end
                    // turns them on again.
                    setNativeSoftLimits(false, false);
                }
                taskParams.calPower = calPower;
                taskParams.notifyEvent = completionEvent;
                taskParams.zeroCalTimeout = timeout;
                taskParams.zeroCalExpiredTime = null;
                taskParams.calibrating = true;
                taskParams.prevTime = null;
                if (callback != null)
                {
                    taskParams.zeroCalCallbackEvent = new TrcEvent(instanceName + ".zeroCalCallback");
                    taskParams.zeroCalCallbackEvent.setCallback(callback, callbackContext);
                }
                else
                {
                    taskParams.zeroCalCallbackEvent = null;
                }
            }
        }
    }   //zeroCalibrate

    /**
     * This method starts zero calibration mode by moving the motor with specified calibration power until a limit
     * switch is hit or the motor is stalled.
     * Generally, calibration power should be negative so that the motor will move towards the lower limit switch.
     * However, in some scenarios such as a turret that can turn all the way around and has only one limit switch,
     * it may be necessary to use a positive calibration power to move it towards the limit switch instead of using
     * negative calibration power and turning the long way around that may cause wires to entangle.
     * If this method specifies an owner and the subsystem was not owned by it, it will acquire exclusive ownership
     * on its behalf and release ownership after the operation is completed.
     *
     * @param owner specifies the owner ID to to claim subsystem ownership, can be null if ownership not required.
     * @param calPower specifies the motor power for the zero calibration, can be positive or negative depending on
     *        the desire direction of movement.
     * @param completionEvent specifies an event to signal when zero calibration is done, can be null if not provided.
     * @param timeout specifies timeout time in seconds, can be 0.0 if no timeout.
     */
    public void zeroCalibrate(String owner, double calPower, TrcEvent completionEvent, double timeout)
    {
        zeroCalibrate(owner, calPower, completionEvent, timeout, null, null);
    }   //zeroCalibrate

    /**
     * This method starts zero calibration mode by moving the motor with specified calibration power until a limit
     * switch is hit or the motor is stalled.
     * Generally, calibration power should be negative so that the motor will move towards the lower limit switch.
     * However, in some scenarios such as a turret that can turn all the way around and has only one limit switch,
     * it may be necessary to use a positive calibration power to move it towards the limit switch instead of using
     * negative calibration power and turning the long way around that may cause wires to entangle.
     *
     * @param calPower specifies the motor power for the zero calibration, can be positive or negative depending on
     *        the desire direction of movement.
     * @param completionEvent specifies an event to signal when zero calibration is done, can be null if not provided.
     * @param timeout specifies timeout time in seconds, can be 0.0 if no timeout.
     */
    public void zeroCalibrate(double calPower, TrcEvent completionEvent, double timeout)
    {
        zeroCalibrate(null, calPower, completionEvent, timeout, null, null);
    }   //zeroCalibrate

    /**
     * This method starts zero calibration mode by moving the motor with specified calibration power until a limit
     * switch is hit or the motor is stalled.
     * Generally, calibration power should be negative so that the motor will move towards the lower limit switch.
     * However, in some scenarios such as a turret that can turn all the way around and has only one limit switch,
     * it may be necessary to use a positive calibration power to move it towards the limit switch instead of using
     * negative calibration power and turning the long way around that may cause wires to entangle.
     * If this method specifies an owner and the subsystem was not owned by it, it will acquire exclusive ownership
     * on its behalf and release ownership after the operation is completed.
     *
     * @param owner specifies the owner ID to to claim subsystem ownership, can be null if ownership not required.
     * @param calPower specifies the motor power for the zero calibration, can be positive or negative depending on
     *        the desire direction of movement.
     * @param timeout specifies timeout time in seconds, can be 0.0 if no timeout.
     * @param callback specifies a callback handler when zero calibration is done.
     * @param callbackContext specifies the context object pass to the callback, null if not provided.
     */
    public void zeroCalibrate(
        String owner, double calPower, double timeout, TrcEvent.Callback callback, Object callbackContext)
    {
        zeroCalibrate(owner, calPower, null, timeout, callback, callbackContext);
    }   //zeroCalibrate

    /**
     * This method starts zero calibration mode by moving the motor with specified calibration power until a limit
     * switch is hit or the motor is stalled.
     * Generally, calibration power should be negative so that the motor will move towards the lower limit switch.
     * However, in some scenarios such as a turret that can turn all the way around and has only one limit switch,
     * it may be necessary to use a positive calibration power to move it towards the limit switch instead of using
     * negative calibration power and turning the long way around that may cause wires to entangle.
     *
     * @param calPower specifies the motor power for the zero calibration, can be positive or negative depending on
     *        the desire direction of movement.
     * @param timeout specifies timeout time in seconds, can be 0.0 if no timeout.
     * @param callback specifies a callback handler when zero calibration is done.
     * @param callbackContext specifies the context object pass to the callback, null if not provided.
     */
    public void zeroCalibrate(double calPower, double timeout, TrcEvent.Callback callback, Object callbackContext)
    {
        zeroCalibrate(null, calPower, null, timeout, callback, callbackContext);
    }   //zeroCalibrate

    /**
     * This method starts zero calibration mode by moving the motor with specified calibration power until a limit
     * switch is hit or the motor is stalled.
     * Generally, calibration power should be negative so that the motor will move towards the lower limit switch.
     * However, in some scenarios such as a turret that can turn all the way around and has only one limit switch,
     * it may be necessary to use a positive calibration power to move it towards the limit switch instead of using
     * negative calibration power and turning the long way around that may cause wires to entangle.
     *
     * @param owner specifies the owner ID to to claim subsystem ownership, can be null if ownership not required.
     * @param calPower specifies the motor power for the zero calibration, can be positive or negative depending on
     *        the desire direction of movement.
     */
    public void zeroCalibrate(String owner, double calPower)
    {
        zeroCalibrate(owner, calPower, null, 0.0, null, null);
    }   //zeroCalibrate

    /**
     * This method starts zero calibration mode by moving the motor with specified calibration power until a limit
     * switch is hit or the motor is stalled.
     * Generally, calibration power should be negative so that the motor will move towards the lower limit switch.
     * However, in some scenarios such as a turret that can turn all the way around and has only one limit switch,
     * it may be necessary to use a positive calibration power to move it towards the limit switch instead of using
     * negative calibration power and turning the long way around that may cause wires to entangle.
     *
     * @param calPower specifies the motor power for the zero calibration, can be positive or negative depending on
     *        the desire direction of movement.
     */
    public void zeroCalibrate(double calPower)
    {
        zeroCalibrate(null, calPower, null, 0.0, null, null);
    }   //zeroCalibrate

    //
    // Presets.
    //

    /**
     * This method sets an array of presets for the motor.
     *
     * @param velocityPresets specifies true for velocity presets, false for position presets.
     * @param tolerance specifies the preset tolerance.
     * @param presets specifies an array of presets in scaled unit.
     */
    public void setPresets(boolean velocityPresets, double tolerance, double... presets)
    {
        this.velocityPresets = velocityPresets;
        this.presets = new TrcPresets(instanceName + ".presets", tolerance, presets);
    }   //setPresets

    /**
     * This method sets the motor to the specified preset position.
     *
     * @param owner specifies the owner ID to check if the caller has ownership of the subsystem.
     * @param delay specifies delay time in seconds before setting position, can be zero if no delay.
     * @param presetIndex specifies the index to the preset position array.
     * @param holdTarget specifies true to hold target after PID operation is completed.
     * @param powerLimit specifies the maximum power limit, can be null if not provided.
     * @param event specifies the event to signal when target is reached, can be null if not provided.
     * @param timeout specifies a timeout value in seconds. If the operation is not completed without the specified
     *                timeout, the operation will be canceled and the event will be signaled. If no timeout is
     *                specified, it should be set to zero.
     * @return position value set, null if set failed.
     */
    public Double setPresetPosition(
        String owner, double delay, int presetIndex, boolean holdTarget, Double powerLimit, TrcEvent event,
        double timeout)
    {
        Double presetValue = null;

        if (!velocityPresets && presets != null && presets.validatePresetIndex(presetIndex))
        {
            presetValue = presets.getPresetValue(presetIndex);
            setPosition(owner, delay, presetValue, holdTarget, powerLimit, event, timeout);
        }

        return presetValue;
    }   //setPresetPosition

    /**
     * This method sets the motor to the next preset position up or down from the current position.
     *
     * @param owner specifies the owner ID that will acquire ownership before setting the preset position and will
     *        automatically release ownership when the motor movement is completed, can be null if no ownership
     *        is required.
     * @param presetUp specifies true to move to next preset up, false to move to next preset down.
     * @param powerLimit specifies the maximum power limit, can be null if not provided.
     * @return position value set, null if set failed.
     */
    private Double setNextPresetPosition(String owner, boolean presetUp, Double powerLimit)
    {
        Double presetValue = null;

        if (presets != null)
        {
            double currValue = getPosition();
            int index = presetUp ? presets.nextPresetIndexUp(currValue) : presets.nextPresetIndexDown(currValue);

            if (index != -1)
            {
                presetValue = setPresetPosition(owner, 0.0, index, true, powerLimit, null, 0.0);
            }
        }

        return presetValue;
    }   //setNextPresetPosition

    /**
     * This method sets the motor to the next preset position up from the current position.
     *
     * @param owner specifies the owner ID that will acquire ownership before setting the preset position and will
     *        automatically release ownership when the motor movement is completed, can be null if no ownership
     *        is required.
     * @param powerLimit specifies the maximum power limit, can be null if not provided.
     * @return position value set, null if set failed.
     */
    public Double presetPositionUp(String owner, Double powerLimit)
    {
        return setNextPresetPosition(owner, true, powerLimit);
    }   //presetPositionUp

    /**
     * This method sets the motor to the next preset position down from the current position.
     *
     * @param owner specifies the owner ID that will acquire ownership before setting the preset position and will
     *        automatically release ownership when the motor movement is completed, can be null if no ownership
     *        is required.
     * @param powerLimit specifies the maximum power limit, can be null if not provided.
     * @return position value set, null if set failed.
     */
    public Double presetPositionDown(String owner, Double powerLimit)
    {
        return setNextPresetPosition(owner, false, powerLimit);
    }   //presetPositionDown

    /**
     * This method returns the next preset position value up/down from the given value.
     *
     * @param value specifies the current position value.
     * @param presetUp specifies true for getting the next value up, false to get the next value down.
     * @return next preset position value, null if there is no preset position.
     */
    public Double getNextPresetPosition(double value, boolean presetUp)
    {
        return velocityPresets? null:
               presetUp? presets.nextPresetValueUp(value): presets.nextPresetValueDown(value);
    }   //getNextPresetPosition

    /**
     * This method sets the motor to the specified preset velocity.
     *
     * @param owner specifies the owner ID to check if the caller has ownership of the subsystem.
     * @param delay specifies delay time in seconds before setting velocity, can be zero if no delay.
     * @param presetIndex specifies the index to the preset velocity array.
     * @param duration specifies the duration in seconds to run the motor and turns it off afterwards, 0.0 if not
     *        turning off.
     * @param event specifies the event to signal when target is reached, can be null if not provided.
     * @return velocity value set, null if set failed.
     */
    public Double setPresetVelocity(String owner, double delay, int presetIndex, double duration, TrcEvent event)
    {
        Double presetValue = null;

        if (velocityPresets && presets != null && presets.validatePresetIndex(presetIndex))
        {
            presetValue = presets.getPresetValue(presetIndex);
            setVelocity(owner, delay, presetValue, duration, event);
        }

        return presetValue;
    }   //setPresetVelocity

    /**
     * This method sets the motor to the next preset velocity up or down from the current velocity.
     *
     * @param owner specifies the owner ID that will acquire ownership before setting the preset position and will
     *        automatically release ownership when the motor movement is completed, can be null if no ownership
     *        is required.
     * @param presetUp specifies true to move to next preset up, false to move to next preset down.
     * @return velocity value set, null if set failed.
     */
    private Double setNextPresetVelocity(String owner, boolean presetUp)
    {
        Double presetValue = null;

        if (presets != null)
        {
            double currValue = getVelocity();
            int index = presetUp ? presets.nextPresetIndexUp(currValue) : presets.nextPresetIndexDown(currValue);

            if (index != -1)
            {
                presetValue = setPresetVelocity(owner, 0.0, index, 0.0, null);
            }
        }

        return presetValue;
    }   //setNextPresetVelocity

    /**
     * This method sets the motor to the next preset velocity up from the current velocity.
     *
     * @param owner specifies the owner ID that will acquire ownership before setting the preset position and will
     *        automatically release ownership when the motor movement is completed, can be null if no ownership
     *        is required.
     * @return velocity value set, null if set failed.
     */
    public Double presetVelocityUp(String owner)
    {
        return setNextPresetVelocity(owner, true);
    }   //presetVelocityUp

    /**
     * This method sets the motor to the next preset velocity down from the current velocity.
     *
     * @param owner specifies the owner ID that will acquire ownership before setting the preset position and will
     *        automatically release ownership when the motor movement is completed, can be null if no ownership
     *        is required.
     * @return velocity value set, null if set failed.
     */
    public Double presetVelocityDown(String owner)
    {
        return setNextPresetVelocity(owner, false);
    }   //presetVelocityDown

    /**
     * This method returns the next preset velocity value up/down from the given value.
     *
     * @param value specifies the current velocity value.
     * @param presetUp specifies true for getting the next value up, false to get the next value down.
     * @return next preset velocity value, null if there is no preset velocity.
     */
    public Double getNextPresetVelocity(double value, boolean presetUp)
    {
        return !velocityPresets? null:
               presetUp? presets.nextPresetValueUp(value): presets.nextPresetValueDown(value);
    }   //getNextPresetVelocity

    //
    // Odometry.
    //

    /**
     * This method clears the list of motors that register for odometry monitoring. This method should only be called
     * by the task scheduler.
     *
     * @param removeOdometryTask specifies true to also remove the odometry task object, false to leave it alone.
     *        This is mainly for FTC, FRC should always set this to false.
     */
    public static void clearOdometryMotorsList(boolean removeOdometryTask)
    {
        synchronized (odometryMotors)
        {
            if (!odometryMotors.isEmpty())
            {
                odometryMotors.clear();
                odometryTaskObj.unregisterTask();
            }
            //
            // We must clear the task object because FTC opmode stuck around even after it has ended. So the task
            // object would have a stale odometryTask if we run the opmode again.
            //
            if (removeOdometryTask)
            {
                odometryTaskObj = null;
            }
        }
    }   //clearOdometryMotorsList

    /**
     * This method returns the number of motors in the list registered for odometry monitoring.
     *
     * @return number of motors in the list.
     */
    public static int getNumOdometryMotors()
    {
        int numMotors;

        synchronized (odometryMotors)
        {
            numMotors = odometryMotors.size();
        }

        return numMotors;
    }   //getNumOdometryMotors

    /**
     * This method enables/disables the task that monitors the motor odometry. Since odometry task takes up CPU cycle,
     * it should not be enabled if the user doesn't need motor odometry info.
     *
     * @param enabled specifies true to enable odometry task, disable otherwise.
     * @param resetOdometry specifies true to reset odometry, false otherwise.
     * @param resetHardware specifies true to reset odometry hardware, false otherwise. This is only applicable when
     *        enabling odometry, not used when disabling.
     */
    public void setOdometryEnabled(boolean enabled, boolean resetOdometry, boolean resetHardware)
    {
        tracer.traceDebug(instanceName, "enabled=%s, resetOd=%s, hwReset=%s", enabled, resetOdometry, resetHardware);
        if (enabled)
        {
            if (resetOdometry)
            {
                resetOdometry(resetHardware);
            }

            synchronized (odometryMotors)
            {
                //
                // Add only if this motor is not already on the list.
                //
                if (!odometryMotors.contains(this))
                {
                    odometryMotors.add(this);
                    if (odometryMotors.size() == 1)
                    {
                        //
                        // We are the first one on the list, start the task.
                        //
                        odometryTaskObj.registerTask(TaskType.STANDALONE_TASK);
                    }
                }
            }
        }
        else
        {
            synchronized (odometryMotors)
            {
                odometryMotors.remove(this);
                if (odometryMotors.isEmpty())
                {
                    //
                    // We were the only one on the list, stop the task.
                    //
                    odometryTaskObj.unregisterTask();
                }
            }
        }
        odometryEnabled = enabled;
    }   //setOdometryEnabled

    /**
     * This method checks if the odometry of this motor is enabled.
     *
     * @return true if odometry of this motor is enabled, false if disabled.
     */
    public boolean isOdometryEnabled()
    {
        return odometryEnabled;
    }   //isOdometryEnabled

    //
    // Implements TrcOdometrySensor interfaces.
    //

    /**
     * This method returns the instance name.
     *
     * @return instance name.
     */
    @Override
    public String getName()
    {
        return instanceName;
    }   //getName

    /**
     * This method resets the odometry data and sensor.
     *
     * @param resetHardware specifies true to do a hardware reset, false to do a software reset. Hardware reset may
     *        require some time to complete and will block this method from returning until finish.
     */
    @Override
    public void resetOdometry(boolean resetHardware)
    {
        resetPosition(0.0, resetHardware);
        synchronized (odometry)
        {
            odometry.prevTimestamp = odometry.currTimestamp = TrcTimer.getCurrentTime();
            // After resetPosition(0.0) the position reads sensorOffset, not 0, so cache the actual reading.
            odometry.prevPos = odometry.currPos = getControllerPosition(true);
            odometry.velocity = 0.0;
        }
    }   //resetOdometry

    /**
     * This method returns a copy of the odometry data of the specified axis. It must be a copy so it won't change
     * while the caller is accessing the data fields.
     *
     * @param axisIndex specifies the axis index if it is a multi-axes sensor, 0 if it is a single axis sensor
     *        (not used).
     * @return a copy of the odometry data of the specified axis.
     */
    @Override
    public Odometry getOdometry(int axisIndex)
    {
        Odometry odom;

        synchronized (odometry)
        {
            if (!odometryEnabled)
            {
                // Odometry is disabled, returned the last update.
                tracer.traceErr(instanceName, "Motor odometry is not enabled.");
            }

            odom = odometry.clone();
        }

        return odom;
    }   //getOdometry

    /**
     * This method is called periodically to update motor odometry data. Odometry data includes position and velocity
     * data. By using this task to update odometry at a periodic rate, it allows robot code to obtain odometry data
     * from the cached data maintained by this task instead of repeatedly reading it directly from the motor
     * controller which may impact performance because it may involve initiating USB/CAN/I2C bus cycles. So even
     * though some motor controller hardware may keep track of its own velocity, it may be beneficial to just let the
     * odometry task to calculate it.
     *
     * @param taskType specifies the type of task being run.
     * @param runMode  specifies the competition mode that is running.
     * @param slowPeriodicLoop specifies true if it is running the slow periodic loop on the main robot thread,
     *        false otherwise.
     */
    private static void odometryTask(TaskType taskType, TrcRobot.RunMode runMode, boolean slowPeriodicLoop)
    {
        synchronized (odometryMotors)
        {
            for (TrcMotor motor : odometryMotors)
            {
                synchronized (motor.odometry)
                {
                    motor.odometry.prevTimestamp = motor.odometry.currTimestamp;
                    motor.odometry.prevPos = motor.odometry.currPos;
                    motor.odometry.currTimestamp = TrcTimer.getCurrentTime();
                    motor.odometry.currPos = motor.getControllerPosition(true);

                    try
                    {
                        motor.odometry.velocity =
                            motor.encoder != null?
                                motor.encoder.getScaledVelocity(): motor.getMotorVelocity()*motor.sensorScale;
                    }
                    catch (UnsupportedOperationException e)
                    {
                        // It doesn't support velocity data so calculate it ourselves.
                        double timeDelta = motor.odometry.currTimestamp - motor.odometry.prevTimestamp;
                        motor.odometry.velocity =
                            timeDelta == 0.0 ? 0.0 : (motor.odometry.currPos - motor.odometry.prevPos) / timeDelta;
                    }
                    TrcDbgTrace.globalTraceDebug(motor.instanceName, "Odometry=%s", motor.odometry);
                }
            }
        }
    }   //odometryTask

    /**
     * This method is called before the runMode is about to stop so we can disable odometry.
     *
     * @param taskType specifies the type of task being run.
     * @param runMode  specifies the competition mode that is running.
     * @param slowPeriodicLoop specifies true if it is running the slow periodic loop on the main robot thread,
     *        false otherwise.
     */
    private void odometryCleanupTask(TaskType taskType, TrcRobot.RunMode runMode, boolean slowPeriodicLoop)
    {
        clearOdometryMotorsList(false);
    }   //odometryCleanupTask

    //
    // Performance monitoring.
    //

    /**
     * This method enables/disables the elapsed timers for performance monitoring.
     *
     * @param enabled specifies true to enable elapsed timers, false to disable.
     */
    public static void setElapsedTimerEnabled(boolean enabled)
    {
        if (enabled)
        {
            if (motorGetPositionElapsedTimer == null)
            {
                motorGetPositionElapsedTimer = new TrcElapsedTimer(moduleName + ".getPos", 2.0);
            }

            if (motorSetPowerElapsedTimer == null)
            {
                motorSetPowerElapsedTimer = new TrcElapsedTimer(moduleName + ".setPower", 2.0);
            }

            if (motorSetVelocityElapsedTimer == null)
            {
                motorSetVelocityElapsedTimer = new TrcElapsedTimer(moduleName + ".setVel", 2.0);
            }

            if (motorSetPositionElapsedTimer == null)
            {
                motorSetPositionElapsedTimer = new TrcElapsedTimer(moduleName + ".setPos", 2.0);
            }

            if (motorSetCurrentElapsedTimer == null)
            {
                motorSetCurrentElapsedTimer = new TrcElapsedTimer(moduleName + ".setCurrent", 2.0);
            }
        }
        else
        {
            motorGetPositionElapsedTimer = null;
            motorSetPowerElapsedTimer = null;
            motorSetVelocityElapsedTimer = null;
            motorSetPositionElapsedTimer = null;
            motorSetCurrentElapsedTimer = null;
        }
    }   //setElapsedTimerEnabled

    /**
     * This method prints the elapsed time info using the given tracer.
     *
     * @param tracer specifies the tracer to be used to print the info.
     */
    public static void printElapsedTime(TrcDbgTrace tracer)
    {
        if (motorGetPositionElapsedTimer != null)
        {
            motorGetPositionElapsedTimer.printElapsedTime(tracer);
        }

        if (motorSetPowerElapsedTimer != null)
        {
            motorSetPowerElapsedTimer.printElapsedTime(tracer);
        }

        if (motorSetVelocityElapsedTimer != null)
        {
            motorSetVelocityElapsedTimer.printElapsedTime(tracer);
        }

        if (motorSetPositionElapsedTimer != null)
        {
            motorSetPositionElapsedTimer.printElapsedTime(tracer);
        }

        if (motorSetCurrentElapsedTimer != null)
        {
            motorSetCurrentElapsedTimer.printElapsedTime(tracer);
        }
    }   //printElapsedTime

    /**
     * This method prints the PID control task performance info.
     */
    public void printPidControlTaskPerformance()
    {
        if (pidCtrlTaskPerformanceTimer != null)
        {
            tracer.traceInfo(instanceName, pidCtrlTaskPerformanceTimer.toString());
        }
    }   //printPidControlTaskPerformance

}   //class TrcMotor
