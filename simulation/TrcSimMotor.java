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


package trclib.simulation;

import java.util.Arrays;
import java.util.Random;

import org.wpilib.math.system.DCMotor;

import trclib.controller.TrcPidController;
import trclib.controller.TrcTrapezoidProfile;
import trclib.dataprocessor.TrcUtil;
import trclib.motor.TrcMotor;

/**
 * This class implements a simulated motor with a smart motor controller. Use it in place of the real motor when the
 * robot code runs in simulation: the rest of the code doesn't need to know. It moves a simulated mechanism
 * (TrcSimMechanism) and reports the position, velocity, current and limit switches of that mechanism.
 * <p>
 * The motor controller runs its velocity, position and current control at 1 kHz with the PID and FeedForward
 * coefficients set by the robot code, like a real one. Positions are in motor rotations and velocities in rotations per
 * second. The output of its PID control is in volts if voltage compensation is enabled, otherwise it is a fraction of
 * the battery voltage (-1.0 to 1.0). So the coefficients, including FeedForward, are in the same units as the ones of a
 * TalonFX.
 * <p>
 * Motor and sensor inversions are remembered but don't change the simulation: it assumes the robot code sets them to
 * match the way the motor is mounted. So a positive power always moves the mechanism in its positive direction. It
 * can't find a wrong inversion. The reverse limit switch is at the lower hard stop of the mechanism and the forward
 * limit switch at the upper one.
 * <p>
 * It also has what the firmware of the two smart motor controllers adds (see ControllerType): the current limits of
 * their factory defaults, how their current limits work, the delay of a command and the age of a reading.
 * <p>
 * The simulated firmware of a vendor can take the place of the motor controller (see setVoltageSource). FrcSimSparkMax
 * does that for a SPARK MAX, so use that one if the robot has it.
 * <p>
 * The simulation does not represent these:
 * - The filter of the velocity that a SPARK MAX measures: it has the 7 msec of the simulated firmware of REV. A real
 *   one reacts later, so don't tune its velocity control here.
 * - MAXMotion of a SPARK MAX plans its profile again if the motor is too far off.
 * - When the current limit of a TalonFX acts again after a pause, the current is up to 10% higher for about 100 msec.
 * - Talon SRX and PWM motor controllers: they behave like a SPARK MAX here, its current limits, delays and PID units
 *   included.
 */
public class TrcSimMotor extends TrcMotor
{
    /**
     * This interface is for the simulated firmware of a vendor.
     */
    @FunctionalInterface
    public interface VoltageSource
    {
        /**
         * This method is called in every step of the simulation, also while the robot is disabled.
         *
         * @param batteryVoltage specifies the battery voltage in volts.
         * @param position specifies the reading of the position sensor in rotations.
         * @param velocity specifies the velocity of the motor in rotations per second.
         * @param atRevLimit specifies true if the mechanism is at its lower hard stop.
         * @param atFwdLimit specifies true if the mechanism is at its upper hard stop.
         * @return voltage in volts that the firmware applies to the motor.
         */
        double step(
            double batteryVoltage, double position, double velocity, boolean atRevLimit, boolean atFwdLimit);

    }   //interface VoltageSource

    private enum RequestType
    {
        None,
        Power,
        Velocity,
        Position,
        Current
    }   //enum RequestType

    /**
     * This enum contains how the firmware of a motor controller behaves. The current limits are the factory defaults of
     * Phoenix 6 and REVLib. The times were measured with the simulated firmware of the vendors, in steps of 1 msec.
     */
    private enum ControllerType
    {
        TalonFx(120.0, 70.0, 40.0, 1.0, 2, 10, 48, 10, 2, 0),
        // It has no limit for the battery current: its smart current limit is for the motor current.
        SparkMax(80.0, Double.POSITIVE_INFINITY, Double.POSITIVE_INFINITY, 0.0, 1, 1, 1, 20, 2, 7);

        final double statorCurrentLimit;        //in amperes
        final double supplyCurrentLimit;        //in amperes
        final double supplyCurrentLowerLimit;   //in amperes
        final double supplyCurrentLowerTime;    //in seconds
        final int commandDelay;                 //in steps
        // A command with another value than the last one of the same type waits for the next of these frames.
        final int commandPeriod;                //in steps
        final int enableDelay;                  //in steps
        final int reportPeriod;                 //in steps
        final int reportDelay;                  //in steps
        // The filter of the velocity makes it this much older, also for the control in the motor controller.
        final int velocityDelay;                //in steps

        ControllerType(
            double statorCurrentLimit, double supplyCurrentLimit, double supplyCurrentLowerLimit,
            double supplyCurrentLowerTime, int commandDelay, int commandPeriod, int enableDelay, int reportPeriod,
            int reportDelay, int velocityDelay)
        {
            this.statorCurrentLimit = statorCurrentLimit;
            this.supplyCurrentLimit = supplyCurrentLimit;
            this.supplyCurrentLowerLimit = supplyCurrentLowerLimit;
            this.supplyCurrentLowerTime = supplyCurrentLowerTime;
            this.commandDelay = commandDelay;
            this.commandPeriod = commandPeriod;
            this.enableDelay = enableDelay;
            this.reportPeriod = reportPeriod;
            this.reportDelay = reportDelay;
            this.velocityDelay = velocityDelay;
        }   //ControllerType
    }   //enum ControllerType

    /**
     * This class contains the PID and FeedForward coefficients of a control mode.
     */
    private static class Gains
    {
        final TrcPidController.PidCoefficients pid = new TrcPidController.PidCoefficients(0.0, 0.0, 0.0);
        final TrcPidController.FFCoefficients ff = new TrcPidController.FFCoefficients(0.0, 0.0, 0.0);
    }   //class Gains

    // The current limits of a TalonFX start at this part of the limit and rise to the final part while they act. With
    // those of a SPARK MAX, the current approaches the limit with a time constant. Measured with the simulated firmware
    // of the vendors.
    private static final double TALON_START_LIMIT = 0.778;
    private static final double TALON_FINAL_LIMIT = 0.975;
    private static final int TALON_LIMIT_HOLD = 12;         //in steps
    private static final int TALON_LIMIT_RISE = 90;         //in steps
    private static final double SPARK_LIMIT_TIME = 10.0;    //in steps
    private static final double SPARK_LIMIT_RELEASE = 0.9;
    // Motion Magic and MAXMotion change their set points this often.
    private static final int PROFILE_PERIOD = 10;           //in steps
    // More than the longest delay of a reading.
    private static final int HISTORY_SIZE = 16;             //in steps

    // Timing variation of all motors, guarded by TrcSimulator.simLock (see setTimingVariation).
    private static Random timingRandom = null;
    private static int maxExtraDelay = 0;
    private static long reportPhase = 0;
    // Steps of the simulation. All motors run every step, so they all have the same number.
    private static long numSteps = 0;

    private final Gains velocityGains = new Gains();
    private final Gains positionGains = new Gains();
    private final Gains currentGains = new Gains();
    // The rest is guarded by TrcSimulator.simLock.
    private final TrcSimMechanism mechanism;
    // The motor this motor follows, null if none.
    private TrcSimMotor leader = null;
    // Replaces the motor controller, null if none.
    private VoltageSource voltageSource = null;
    // Motor position in rotations where the position sensor reads 0.
    private double sensorZeroPosition;
    // Configurations.
    private Double batteryNominalVoltage = null;
    private ControllerType controllerType = ControllerType.TalonFx;
    private boolean brakeModeEnabled = false;
    private boolean motorInverted = false;
    private boolean positionSensorInverted = false;
    private double openLoopRampTime = 0.0;
    private double closeLoopRampTime = 0.0;
    private double statorCurrentLimit;
    private double supplyCurrentLimit;
    private double supplyCurrentLowerLimit;
    private double supplyCurrentLowerTime;
    private boolean revLimitSwitchEnabled = false;
    private boolean fwdLimitSwitchEnabled = false;
    private Double revSoftLimit = null;
    private Double fwdSoftLimit = null;
    private TrcTrapezoidProfile motionProfile = null;
    private double profileAcceleration = 0.0;
    // The last request from the robot code.
    private RequestType requestType = RequestType.None;
    private double requestValue = 0.0;
    private double requestAcceleration = 0.0;
    private double requestVelocity = 0.0;
    private double requestFeedForward = 0.0;
    private double positionPowerLimit = 1.0;
    // A request on its way to the motor controller, None if there is none.
    private RequestType pendingType = RequestType.None;
    private double pendingValue = 0.0;
    private double pendingVelocity = 0.0;
    private double pendingAcceleration = 0.0;
    private double pendingFeedForward = 0.0;
    private double pendingPowerLimit = 1.0;
    private int pendingSteps = 0;
    // The last report of the motor controller, in rotations of the motor and rotations per second.
    private double reportedPosition;
    private double reportedVelocity;
    // Position and velocity of the last steps, in rotations of the motor and rotations per second.
    private final double[] positionHistory = new double[HISTORY_SIZE];
    private final double[] velocityHistory = new double[HISTORY_SIZE];
    private long motorSteps;
    private int enabledSteps = 0;
    // States of the control loop.
    private double profileTime = 0.0;
    private int profileSteps = 0;
    private double profiledVelocity = 0.0;
    private double integral = 0.0;
    private double prevVelocity = 0.0;
    private double prevPositionError = 0.0;
    private boolean outputSaturated = false;
    private double overCurrentTime = 0.0;
    private boolean supplyCurrentLowered = false;
    private double rampVoltage = 0.0;
    // Steps in which a current limit of a TalonFX has acted since the start of the program.
    private int limitSteps = 0;
    // Motor current that the limit of a SPARK MAX allows in amperes while it acts, null if it doesn't.
    private Double allowedCurrent = null;
    private double motorPower = 0.0;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param instanceName specifies the instance name.
     * @param mechanism specifies the mechanism the motor moves, null if none: the motor spins freely, or follows
     *        another motor.
     * @param sensors specifies external sensors, can be null if none.
     */
    public TrcSimMotor(String instanceName, TrcSimMechanism mechanism, ExternalSensors sensors)
    {
        super(instanceName, sensors);
        this.mechanism = mechanism != null? mechanism: TrcSimMechanism.createNoLoad();
        synchronized (TrcSimulator.simLock)
        {
            if (this.mechanism.getNumMotors() > 0)
            {
                throw new IllegalStateException(
                    instanceName + ": the mechanism already has a motor. Use the follow method to add another one.");
            }
            this.mechanism.addMotor();
            sensorZeroPosition = this.mechanism.getMotorPosition();
            motorSteps = numSteps;
            setDefaultCurrentLimits();
            Arrays.fill(positionHistory, sensorZeroPosition);
            report();
            TrcSimulator.addMotor(this);
        }
    }   //TrcSimMotor

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param instanceName specifies the instance name.
     * @param mechanism specifies the mechanism the motor moves, null if none: the motor spins freely, or follows
     *        another motor.
     */
    public TrcSimMotor(String instanceName, TrcSimMechanism mechanism)
    {
        this(instanceName, mechanism, null);
    }   //TrcSimMotor

    /**
     * This method returns the mechanism the motor moves.
     *
     * @return mechanism, the one of the other motor if this motor follows one.
     */
    public TrcSimMechanism getMechanism()
    {
        synchronized (TrcSimulator.simLock)
        {
            return leader != null? leader.getMechanism(): mechanism;
        }
    }   //getMechanism

    /**
     * This method returns the motor that moves the mechanism. The caller must hold TrcSimulator.simLock.
     *
     * @return motor, the one this motor follows if it follows one.
     */
    private TrcSimMotor getSource()
    {
        return leader != null? leader.getSource(): this;
    }   //getSource

    /**
     * This method sets the output unit of the PID and FeedForward coefficients. The default is as for a TalonFX: volts
     * with voltage compensation, motor power without it. A SPARK MAX is different: its PID coefficients are always for
     * motor power and its FeedForward coefficients (kF too) always for volts.
     * <p>
     * The unit tells which motor controller it is, so this also selects the rest of its behavior and sets the current
     * limits to the factory defaults of that motor controller. Call it before setting a current limit.
     *
     * @param inVolts specifies true if the units are as for a TalonFX, false if they are as for a SPARK MAX.
     */
    public void setPidOutputInVolts(boolean inVolts)
    {
        synchronized (TrcSimulator.simLock)
        {
            TrcSimulator.update();
            controllerType = inVolts? ControllerType.TalonFx: ControllerType.SparkMax;
            setDefaultCurrentLimits();
        }
    }   //setPidOutputInVolts

    /**
     * This method replaces the motor controller by the simulated firmware of a vendor. Only the current limit, the
     * brake mode, the motor to follow and a reset of the position sensor still have to be set here. All other methods
     * that configure or move this motor do nothing.
     *
     * @param voltageSource specifies the firmware.
     */
    public void setVoltageSource(VoltageSource voltageSource)
    {
        synchronized (TrcSimulator.simLock)
        {
            TrcSimulator.update();
            this.voltageSource = voltageSource;
        }
    }   //setVoltageSource

    /**
     * This method returns the data of the motor with the same resistance and back EMF as the simulated one, for the
     * simulated firmware of a vendor.
     *
     * @return data of the motor.
     */
    public DCMotor getMotorModel()
    {
        synchronized (TrcSimulator.simLock)
        {
            double position = mechanism.getPosition(), velocity = mechanism.getVelocity();

            // The mechanism only tells its back EMF, so spin it for a moment.
            mechanism.setState(position, 1.0);
            // In radians per second. The simulated motor has no free current, friction belongs to the mechanism.
            double freeSpeed =
                2.0*Math.PI*mechanism.getMotorVelocity()/mechanism.getBackEmf()*TrcUtil.BATTERY_NOMINAL_VOLTAGE;
            double stallCurrent = TrcUtil.BATTERY_NOMINAL_VOLTAGE/mechanism.getMotorResistance();
            double stallTorque = TrcUtil.BATTERY_NOMINAL_VOLTAGE*stallCurrent/freeSpeed;
            mechanism.setState(position, velocity);

            return new DCMotor(TrcUtil.BATTERY_NOMINAL_VOLTAGE, stallTorque, stallCurrent, 0.0, freeSpeed, 1);
        }
    }   //getMotorModel

    /**
     * This method varies the timing of all simulated motors without a vendor firmware, to find out if something only
     * works with perfect timing.
     * On a real robot, the motor controllers don't report in step with the robot code, and the loops of the robot code
     * are sometimes a little late. The same seed gives the same variation.
     *
     * @param seed specifies the seed of the variation, null for perfect timing.
     * @param maxDelay specifies the longest time that a command is late in seconds.
     */
    public static void setTimingVariation(Long seed, double maxDelay)
    {
        synchronized (TrcSimulator.simLock)
        {
            TrcSimulator.update();
            timingRandom = seed != null? new Random(seed): null;
            maxExtraDelay = (int) Math.round(maxDelay/TrcSimulator.STEP_TIME);
            // Starting at the present step makes the timing the same, no matter how long the simulation has run.
            reportPhase =
                (timingRandom != null? timingRandom.nextInt(ControllerType.SparkMax.reportPeriod): 0) - numSteps;
        }
    }   //setTimingVariation

    /**
     * This method checks if the CAN devices of the given report period report in the present step. The caller must hold
     * TrcSimulator.simLock.
     *
     * @param reportPeriod specifies the time between two reports in steps.
     * @return true if they report, false otherwise.
     */
    static boolean isReportStep(int reportPeriod)
    {
        return (numSteps + reportPhase)%reportPeriod == 0;
    }   //isReportStep

    //
    // Motor controller simulation. The caller must hold TrcSimulator.simLock.
    //

    /**
     * This method runs one step of the motor controller and the mechanism.
     *
     * @param batteryVoltage specifies the battery voltage in volts.
     * @param enabled specifies true if the robot is enabled, false if disabled. A disabled motor has no power.
     * @return battery current in amperes of all motors that drive the mechanism.
     */
    double step(double batteryVoltage, boolean enabled)
    {
        motorSteps++;
        numSteps = Math.max(numSteps, motorSteps);

        if (pendingType != RequestType.None && --pendingSteps <= 0)
        {
            positionPowerLimit = pendingPowerLimit;
            setRequest(pendingType, pendingValue, pendingVelocity, pendingAcceleration, pendingFeedForward);
            pendingType = RequestType.None;
        }
        enabledSteps = enabled? enabledSteps + 1: 0;

        double voltage = 0.0;
        if (voltageSource != null)
        {
            TrcSimMechanism source = getMechanism();
            voltage = voltageSource.step(
                batteryVoltage, source.getMotorPosition() - sensorZeroPosition, source.getMotorVelocity(),
                source.isAtLowerLimit(), source.isAtUpperLimit());
        }

        // The motor this one follows moves the mechanism.
        if (leader != null) return 0.0;

        if (voltageSource != null)
        {
            // The firmware has done all of the following.
        }
        else if (enabledSteps >= controllerType.enableDelay && requestType != RequestType.None)
        {
            voltage = limitRamp(calculateVoltage(batteryVoltage), batteryVoltage);
            rampVoltage = voltage;
            voltage = limitCurrent(limitTravel(voltage), batteryVoltage);
        }
        else
        {
            resetControlLoop();
            rampVoltage = 0.0;
            allowedCurrent = null;
        }

        prevVelocity = getMeasuredVelocity();
        mechanism.step(voltage, voltage == 0.0 && !brakeModeEnabled, statorCurrentLimit, TrcSimulator.STEP_TIME);
        if (Math.abs(mechanism.getMotorCurrent()) >= statorCurrentLimit)
        {
            // The motor controller limits the motor current by changing the voltage.
            voltage = TrcUtil.clipRange(
                mechanism.getBackEmf() + mechanism.getMotorCurrent()*mechanism.getMotorResistance(), batteryVoltage);
        }
        motorPower = batteryVoltage > 0.0? voltage/batteryVoltage: 0.0;

        positionHistory[getHistoryIndex(0)] = mechanism.getMotorPosition();
        velocityHistory[getHistoryIndex(0)] = mechanism.getMotorVelocity();
        if (isReportStep(controllerType.reportPeriod))
        {
            report();
        }

        return mechanism.getNumMotors()*mechanism.getMotorCurrent()*motorPower;
    }   //step

    /**
     * This method sets the current limits to the factory defaults of the motor controller.
     */
    private void setDefaultCurrentLimits()
    {
        statorCurrentLimit = controllerType.statorCurrentLimit;
        supplyCurrentLimit = controllerType.supplyCurrentLimit;
        supplyCurrentLowerLimit = controllerType.supplyCurrentLowerLimit;
        supplyCurrentLowerTime = controllerType.supplyCurrentLowerTime;
        overCurrentTime = 0.0;
        supplyCurrentLowered = false;
    }   //setDefaultCurrentLimits

    /**
     * This method sends a report: the robot code reads its position and velocity until the next one.
     */
    private void report()
    {
        reportedPosition = positionHistory[getHistoryIndex(controllerType.reportDelay)];
        reportedVelocity = velocityHistory[getHistoryIndex(controllerType.reportDelay + controllerType.velocityDelay)];
    }   //report

    /**
     * This method returns where the position and velocity of an earlier step are.
     *
     * @param age specifies how many steps ago, less than HISTORY_SIZE.
     * @return index of the history arrays.
     */
    private int getHistoryIndex(int age)
    {
        return Math.floorMod(motorSteps - age, HISTORY_SIZE);
    }   //getHistoryIndex

    /**
     * This method returns the velocity that the motor controller measures.
     *
     * @return velocity in rotations per second.
     */
    private double getMeasuredVelocity()
    {
        return controllerType.velocityDelay == 0?
            mechanism.getMotorVelocity(): velocityHistory[getHistoryIndex(controllerType.velocityDelay)];
    }   //getMeasuredVelocity

    /**
     * This method calculates the motor voltage for the last request.
     *
     * @param batteryVoltage specifies the battery voltage in volts.
     * @return motor voltage in volts, limited to what the battery and the power limit allow.
     */
    private double calculateVoltage(double batteryVoltage)
    {
        double fullVoltage = batteryNominalVoltage != null? batteryNominalVoltage: batteryVoltage;
        // Converts the output of PID and FeedForward to volts (see setPidOutputInVolts).
        boolean inVolts = controllerType == ControllerType.TalonFx;
        double pidToVoltage = batteryNominalVoltage != null && inVolts? 1.0: fullVoltage;
        double ffToVoltage = inVolts? pidToVoltage: 1.0;
        double maxVoltage = batteryVoltage;
        double voltage = 0.0;

        switch (requestType)
        {
            case Power:
                voltage = requestValue*fullVoltage;
                break;

            case Velocity:
                double targetVelocity = requestValue;
                double targetAcceleration = requestAcceleration;
                if (motionProfile != null && profiledVelocity != requestValue)
                {
                    // Approach the target velocity at the acceleration of the motion profile.
                    targetAcceleration = Math.copySign(profileAcceleration, requestValue - profiledVelocity);
                    if (++profileSteps >= PROFILE_PERIOD)
                    {
                        profileSteps = 0;
                        profiledVelocity += TrcUtil.clipRange(
                            requestValue - profiledVelocity,
                            profileAcceleration*PROFILE_PERIOD*TrcSimulator.STEP_TIME);
                    }
                    targetVelocity = profiledVelocity;
                }
                double velocity = getMeasuredVelocity();
                double acceleration = (velocity - prevVelocity)/TrcSimulator.STEP_TIME;
                voltage =
                    calculatePid(velocityGains, targetVelocity - velocity, targetAcceleration - acceleration)*
                    pidToVoltage +
                    calculateFeedForward(
                        velocityGains, targetVelocity, targetVelocity, targetAcceleration)*ffToVoltage;
                break;

            case Position:
                double positionSetPoint = requestValue;
                double velocitySetPoint = requestVelocity;
                double accelerationSetPoint = 0.0;
                if (motionProfile != null)
                {
                    if (++profileSteps >= PROFILE_PERIOD)
                    {
                        profileSteps = 0;
                        profileTime += PROFILE_PERIOD*TrcSimulator.STEP_TIME;
                    }
                    positionSetPoint = motionProfile.getPosition(profileTime);
                    velocitySetPoint = motionProfile.getVelocity(profileTime);
                    accelerationSetPoint = motionProfile.getAcceleration(profileTime);
                }
                maxVoltage = positionPowerLimit*batteryVoltage;
                double positionError = positionSetPoint - getSensorPosition();
                // A SPARK MAX uses the change of the error, so a new target gives kD a kick.
                double errorRate =
                    controllerType == ControllerType.SparkMax?
                        (positionError - prevPositionError)/TrcSimulator.STEP_TIME:
                        velocitySetPoint - mechanism.getMotorVelocity();
                prevPositionError = positionError;
                // Our TalonFX class makes kS follow the position error if there is no motion profile.
                double staticDirection =
                    controllerType == ControllerType.SparkMax || motionProfile != null?
                        velocitySetPoint: positionError;
                voltage =
                    calculatePid(positionGains, positionError, errorRate)*pidToVoltage +
                    calculateFeedForward(
                        positionGains, staticDirection, velocitySetPoint, accelerationSetPoint)*ffToVoltage;
                break;

            case Current:
                // The current loop of a motor controller is so fast that the current is at its target right away.
                voltage = requestValue*mechanism.getMotorResistance() + mechanism.getBackEmf();
                break;

            default:
                break;
        }
        outputSaturated = Math.abs(voltage) >= maxVoltage;

        return TrcUtil.clipRange(voltage, maxVoltage);
    }   //calculateVoltage

    /**
     * This method calculates the output of PID control without FeedForward.
     *
     * @param gains specifies the PID coefficients.
     * @param error specifies the error of the controlled value.
     * @param errorRate specifies the rate of change of the error.
     * @return output in volts or as motor power, whatever the coefficients are for.
     */
    private double calculatePid(Gains gains, double error, double errorRate)
    {
        if (gains.pid.iZone > 0.0 && Math.abs(error) > gains.pid.iZone)
        {
            integral = 0.0;
        }
        else if (!outputSaturated || error*integral < 0.0)
        {
            // Don't let the integral grow while the output is at its limit.
            integral += error*TrcSimulator.STEP_TIME;
        }

        return gains.pid.kP*error + gains.pid.kI*integral + gains.pid.kD*errorRate;
    }   //calculatePid

    /**
     * This method calculates the FeedForward.
     *
     * @param gains specifies the FeedForward coefficients.
     * @param staticDirection specifies a value with the sign of the direction of kS.
     * @param velocitySetPoint specifies the velocity set point.
     * @param accelerationSetPoint specifies the acceleration set point.
     * @return output in volts or as motor power, whatever the coefficients are for.
     */
    private double calculateFeedForward(
        Gains gains, double staticDirection, double velocitySetPoint, double accelerationSetPoint)
    {
        return gains.ff.kS*Math.signum(staticDirection) + gains.ff.kV*velocitySetPoint +
               gains.ff.kA*accelerationSetPoint + requestFeedForward;
    }   //calculateFeedForward

    /**
     * This method limits how fast the motor voltage changes.
     *
     * @param voltage specifies the motor voltage in volts.
     * @param batteryVoltage specifies the battery voltage in volts.
     * @return limited motor voltage in volts.
     */
    private double limitRamp(double voltage, double batteryVoltage)
    {
        double rampTime = requestType == RequestType.Power? openLoopRampTime: closeLoopRampTime;

        // FrcCANPhoenix6Controller only sets the ramps for duty cycle, but voltage compensation uses voltage control.
        boolean rampIgnored = controllerType == ControllerType.TalonFx && batteryNominalVoltage != null;
        if (rampTime > 0.0 && !rampIgnored)
        {
            voltage = rampVoltage +
                      TrcUtil.clipRange(voltage - rampVoltage, batteryVoltage*TrcSimulator.STEP_TIME/rampTime);
        }

        return voltage;
    }   //limitRamp

    /**
     * This method stops the motor from driving past an enabled limit switch or soft limit.
     *
     * @param voltage specifies the motor voltage in volts.
     * @return motor voltage in volts, 0.0 if it would drive past a limit.
     */
    private double limitTravel(double voltage)
    {
        double position = getSensorPosition();
        boolean atFwdLimit =
            fwdLimitSwitchEnabled && mechanism.isAtUpperLimit() || fwdSoftLimit != null && position >= fwdSoftLimit;
        boolean atRevLimit =
            revLimitSwitchEnabled && mechanism.isAtLowerLimit() || revSoftLimit != null && position <= revSoftLimit;

        return voltage > 0.0 && atFwdLimit || voltage < 0.0 && atRevLimit? 0.0: voltage;
    }   //limitTravel

    /**
     * This method reduces the motor voltage if the motor would draw more current than its limits.
     *
     * @param voltage specifies the motor voltage in volts.
     * @param batteryVoltage specifies the battery voltage in volts.
     * @return limited motor voltage in volts.
     */
    private double limitCurrent(double voltage, double batteryVoltage)
    {
        return batteryVoltage <= 0.0? voltage:
               controllerType == ControllerType.TalonFx?
                   limitTalonCurrent(voltage, batteryVoltage): limitSparkCurrent(voltage);
    }   //limitCurrent

    /**
     * This method reduces the motor voltage like a TalonFX: when a limit acts for the first time, it cuts the current
     * at once to a part of the limit, then lets it rise slowly. The next time, it goes on from there.
     *
     * @param voltage specifies the motor voltage in volts.
     * @param batteryVoltage specifies the battery voltage in volts.
     * @return limited motor voltage in volts.
     */
    private double limitTalonCurrent(double voltage, double batteryVoltage)
    {
        double resistance = mechanism.getMotorResistance();
        double backEmf = mechanism.getBackEmf();
        double motorCurrent = (voltage - backEmf)/resistance;
        // A motor that brakes gives current back, or takes little of it.
        boolean driving = motorCurrent*voltage > 0.0 && backEmf*voltage >= 0.0;
        double limitedCurrent = TrcUtil.clipRange(motorCurrent, statorCurrentLimit);
        double supplyCurrent =
            driving? limitedCurrent*(backEmf + limitedCurrent*resistance)/batteryVoltage: 0.0;
        double currentLimit = supplyCurrentLimit;

        // The limit acts at once. If it had to act for too long, the lower limit replaces it until the motor needs less
        // than that.
        overCurrentTime = supplyCurrent > supplyCurrentLimit? overCurrentTime + TrcSimulator.STEP_TIME: 0.0;
        supplyCurrentLowered =
            supplyCurrent > supplyCurrentLowerLimit &&
            (supplyCurrentLowered || supplyCurrentLowerTime > 0.0 && overCurrentTime >= supplyCurrentLowerTime);
        if (supplyCurrentLowered)
        {
            currentLimit = Math.min(currentLimit, supplyCurrentLowerLimit);
        }

        double limitPart =
            TALON_START_LIMIT + (TALON_FINAL_LIMIT - TALON_START_LIMIT)*
            Math.max(limitSteps - TALON_LIMIT_HOLD, 0)/TALON_LIMIT_RISE;
        if (Math.abs(motorCurrent) <= limitPart*statorCurrentLimit && supplyCurrent <= limitPart*currentLimit)
        {
            return voltage;
        }

        limitSteps = Math.min(limitSteps + 1, TALON_LIMIT_HOLD + TALON_LIMIT_RISE);
        voltage = backEmf + TrcUtil.clipRange(motorCurrent, limitPart*statorCurrentLimit)*resistance;
        if (driving)
        {
            // Solve supply limit = (v - emf)/resistance*v/batteryVoltage for the voltage v.
            double emf = Math.abs(backEmf);
            voltage = TrcUtil.clipRange(
                voltage,
                (emf + Math.sqrt(emf*emf + 4.0*limitPart*currentLimit*batteryVoltage*resistance))/2.0);
        }

        return voltage;
    }   //limitTalonCurrent

    /**
     * This method reduces the motor voltage like a SPARK MAX: it lets the motor current approach the limit from what it
     * was before.
     *
     * @param voltage specifies the motor voltage in volts.
     * @return limited motor voltage in volts.
     */
    private double limitSparkCurrent(double voltage)
    {
        double resistance = mechanism.getMotorResistance();
        double backEmf = mechanism.getBackEmf();
        double motorCurrent = (voltage - backEmf)/resistance;

        if (allowedCurrent == null && Math.abs(motorCurrent) > statorCurrentLimit)
        {
            // The current that already flows in this direction.
            allowedCurrent = TrcUtil.clipRange(
                mechanism.getMotorCurrent()*Math.signum(motorCurrent), 0.0, statorCurrentLimit);
        }

        if (allowedCurrent != null)
        {
            allowedCurrent += (statorCurrentLimit - allowedCurrent)/SPARK_LIMIT_TIME;
            if (Math.abs(motorCurrent) <= Math.min(allowedCurrent, SPARK_LIMIT_RELEASE*statorCurrentLimit))
            {
                allowedCurrent = null;
            }
            else
            {
                voltage = backEmf + TrcUtil.clipRange(motorCurrent, allowedCurrent)*resistance;
            }
        }

        return voltage;
    }   //limitSparkCurrent

    /**
     * This method resets the states of the control loop, so a new request doesn't start with the ones of an old
     * request.
     */
    private void resetControlLoop()
    {
        integral = 0.0;
        outputSaturated = false;
        prevPositionError = 0.0;
        profiledVelocity = mechanism.getMotorVelocity();
        profileSteps = 0;
        if (motionProfile != null && requestType == RequestType.Position)
        {
            startMotionProfile(getSensorPosition(), mechanism.getMotorVelocity());
        }
    }   //resetControlLoop

    /**
     * This method starts the motion profile to the requested position.
     *
     * @param startPosition specifies the start position in rotations.
     * @param startVelocity specifies the start velocity in rotations per second.
     */
    private void startMotionProfile(double startPosition, double startVelocity)
    {
        motionProfile.start(startPosition, startVelocity, requestValue);
        profileTime = 0.0;
        profileSteps = 0;
    }   //startMotionProfile

    /**
     * This method returns the reading of the position sensor.
     *
     * @return position in rotations.
     */
    private double getSensorPosition()
    {
        return mechanism.getMotorPosition() - sensorZeroPosition;
    }   //getSensorPosition

    /**
     * This method sends a request from the robot code to the motor controller, which gets it after a delay. A request
     * of another type than the last one is sent at once, otherwise it waits for the next frame. A request that is still
     * on its way is replaced, but the delay doesn't start again.
     *
     * @param type specifies the type of the request.
     * @param value specifies the requested value.
     * @param velocity specifies the velocity for a position request.
     * @param acceleration specifies the acceleration for a velocity request.
     * @param feedForward specifies the output to add to the PID control.
     */
    private void sendRequest(
        RequestType type, double value, double velocity, double acceleration, double feedForward)
    {
        if (pendingType == RequestType.None)
        {
            pendingSteps =
                controllerType.commandDelay + (timingRandom != null? timingRandom.nextInt(maxExtraDelay + 1): 0);
            if (type == requestType)
            {
                // The motors send their frames at different times, the name gives each one its own.
                pendingSteps += Math.floorMod(
                    instanceName.hashCode() - numSteps - reportPhase, controllerType.commandPeriod);
            }
        }
        pendingType = type;
        pendingValue = value;
        pendingVelocity = velocity;
        pendingAcceleration = acceleration;
        pendingFeedForward = feedForward;
    }   //sendRequest

    /**
     * This method starts a request in the motor controller, from the present step on.
     *
     * @param type specifies the type of the request.
     * @param value specifies the requested value.
     * @param velocity specifies the velocity for a position request.
     * @param acceleration specifies the acceleration for a velocity request.
     * @param feedForward specifies the output to add to the PID control.
     */
    private void setRequest(
        RequestType type, double value, double velocity, double acceleration, double feedForward)
    {
        boolean typeChanged = type != requestType;
        boolean valueChanged = value != requestValue;

        requestType = type;
        requestValue = value;
        requestVelocity = velocity;
        requestAcceleration = acceleration;
        requestFeedForward = feedForward;
        if (typeChanged)
        {
            resetControlLoop();
        }
        else if (valueChanged && type == RequestType.Position && motionProfile != null)
        {
            // Continue from the set points of the previous profile, so the motion stays smooth.
            startMotionProfile(motionProfile.getPosition(profileTime), motionProfile.getVelocity(profileTime));
        }
    }   //setRequest

    //
    // Implements TrcMotorController interface.
    //

    /**
     * This method resets the motor controller configurations to factory default so that everything is at known state.
     */
    @Override
    public void resetFactoryDefault()
    {
        synchronized (TrcSimulator.simLock)
        {
            TrcSimulator.update();
            batteryNominalVoltage = null;
            brakeModeEnabled = false;
            motorInverted = false;
            positionSensorInverted = false;
            openLoopRampTime = 0.0;
            closeLoopRampTime = 0.0;
            setDefaultCurrentLimits();
            revLimitSwitchEnabled = false;
            fwdLimitSwitchEnabled = false;
            revSoftLimit = null;
            fwdSoftLimit = null;
            motionProfile = null;
            positionPowerLimit = 1.0;
            pendingPowerLimit = 1.0;
            setPidCoefficients(velocityGains, new TrcPidController.PidCoefficients(0.0, 0.0, 0.0));
            setPidCoefficients(positionGains, new TrcPidController.PidCoefficients(0.0, 0.0, 0.0));
            setPidCoefficients(currentGains, new TrcPidController.PidCoefficients(0.0, 0.0, 0.0));
            setFFCoefficients(velocityGains, new TrcPidController.FFCoefficients(0.0, 0.0, 0.0));
            setFFCoefficients(positionGains, new TrcPidController.FFCoefficients(0.0, 0.0, 0.0));
            setFFCoefficients(currentGains, new TrcPidController.FFCoefficients(0.0, 0.0, 0.0));
        }
    }   //resetFactoryDefault

    /**
     * This method returns the bus voltage of the motor controller.
     *
     * @return bus voltage of the motor controller.
     */
    @Override
    public double getBusVoltage()
    {
        return TrcSimulator.getBatteryVoltage();
    }   //getBusVoltage

    /**
     * This method sets the current limit of the motor.
     *
     * @param currentLimit specifies the current limit in amperes: of the battery current for a TalonFX, of the motor
     *        current for a SPARK MAX.
     * @param triggerThresholdCurrent specifies the lower limit in amperes that replaces the current limit if the motor
     *        needs more than that for too long. A SPARK MAX doesn't support this.
     * @param triggerThresholdTime specifies how long that is in seconds, 0.0 to disable the lower limit.
     */
    @Override
    public void setCurrentLimit(double currentLimit, double triggerThresholdCurrent, double triggerThresholdTime)
    {
        synchronized (TrcSimulator.simLock)
        {
            TrcSimulator.update();
            if (controllerType == ControllerType.SparkMax)
            {
                statorCurrentLimit = Math.abs(currentLimit);
            }
            else
            {
                supplyCurrentLimit = Math.abs(currentLimit);
                supplyCurrentLowerLimit = Math.abs(triggerThresholdCurrent);
                supplyCurrentLowerTime = triggerThresholdTime;
                overCurrentTime = 0.0;
                supplyCurrentLowered = false;
            }
        }
    }   //setCurrentLimit

    /**
     * This method sets the stator current limit of the motor.
     *
     * @param currentLimit specifies the stator current limit in amperes.
     */
    @Override
    public void setStatorCurrentLimit(double currentLimit)
    {
        synchronized (TrcSimulator.simLock)
        {
            TrcSimulator.update();
            statorCurrentLimit = Math.abs(currentLimit);
        }
    }   //setStatorCurrentLimit

    /**
     * This method sets the close loop ramp rate.
     *
     * @param rampTime specifies the ramp time in seconds from neutral to full speed.
     */
    @Override
    public void setCloseLoopRampRate(double rampTime)
    {
        synchronized (TrcSimulator.simLock)
        {
            TrcSimulator.update();
            closeLoopRampTime = rampTime;
        }
    }   //setCloseLoopRampRate

    /**
     * This method sets the open loop ramp rate.
     *
     * @param rampTime specifies the ramp time in seconds from neutral to full speed.
     */
    @Override
    public void setOpenLoopRampRate(double rampTime)
    {
        synchronized (TrcSimulator.simLock)
        {
            TrcSimulator.update();
            openLoopRampTime = rampTime;
        }
    }   //setOpenLoopRampRate

    /**
     * This method enables/disables motor brake mode. In motor brake mode, set power to 0 would stop the motor very
     * abruptly by shorting the motor wires together using the generated back EMF to stop the motor. When not enabled,
     * (i.e. float/coast mode), the motor wires are just disconnected from the motor controller so the motor will
     * stop gradually.
     *
     * @param enabled specifies true to enable brake mode, false otherwise.
     */
    @Override
    public void setBrakeModeEnabled(boolean enabled)
    {
        synchronized (TrcSimulator.simLock)
        {
            TrcSimulator.update();
            brakeModeEnabled = enabled;
        }
    }   //setBrakeModeEnabled

    /**
     * This method enables the reverse limit switch. The switch type makes no difference: the simulation assumes it is
     * the type of the real switch.
     *
     * @param normalClose specifies true as the normal close switch type, false as normal open.
     */
    @Override
    public void enableMotorRevLimitSwitch(boolean normalClose)
    {
        synchronized (TrcSimulator.simLock)
        {
            TrcSimulator.update();
            revLimitSwitchEnabled = true;
        }
    }   //enableMotorRevLimitSwitch

    /**
     * This method enables the forward limit switch. The switch type makes no difference: the simulation assumes it is
     * the type of the real switch.
     *
     * @param normalClose specifies true as the normal close switch type, false as normal open.
     */
    @Override
    public void enableMotorFwdLimitSwitch(boolean normalClose)
    {
        synchronized (TrcSimulator.simLock)
        {
            TrcSimulator.update();
            fwdLimitSwitchEnabled = true;
        }
    }   //enableMotorFwdLimitSwitch

    /**
     * This method disables the reverse limit switch.
     */
    @Override
    public void disableMotorRevLimitSwitch()
    {
        synchronized (TrcSimulator.simLock)
        {
            TrcSimulator.update();
            revLimitSwitchEnabled = false;
        }
    }   //disableMotorRevLimitSwitch

    /**
     * This method disables the forward limit switch.
     */
    @Override
    public void disableMotorFwdLimitSwitch()
    {
        synchronized (TrcSimulator.simLock)
        {
            TrcSimulator.update();
            fwdLimitSwitchEnabled = false;
        }
    }   //disableMotorFwdLimitSwitch

    /**
     * This method checks if the reverse limit switch is enabled.
     *
     * @return true if enabled, false if disabled.
     */
    @Override
    public boolean isMotorRevLimitSwitchEnabled()
    {
        synchronized (TrcSimulator.simLock)
        {
            return revLimitSwitchEnabled;
        }
    }   //isMotorRevLimitSwitchEnabled

    /**
     * This method checks if the forward limit switch is enabled.
     *
     * @return true if enabled, false if disabled.
     */
    @Override
    public boolean isMotorFwdLimitSwitchEnabled()
    {
        synchronized (TrcSimulator.simLock)
        {
            return fwdLimitSwitchEnabled;
        }
    }   //isMotorFwdLimitSwitchEnabled

    /**
     * This method inverts the active state of the reverse limit switch. It makes no difference: the simulation assumes
     * it matches the wiring of the real switch.
     *
     * @param inverted specifies true to invert the limit switch to normal close, false to normal open.
     */
    @Override
    public void setMotorRevLimitSwitchInverted(boolean inverted)
    {
    }   //setMotorRevLimitSwitchInverted

    /**
     * This method inverts the active state of the forward limit switch. It makes no difference: the simulation assumes
     * it matches the wiring of the real switch.
     *
     * @param inverted specifies true to invert the limit switch to normal close, false to normal open.
     */
    @Override
    public void setMotorFwdLimitSwitchInverted(boolean inverted)
    {
    }   //setMotorFwdLimitSwitchInverted

    /**
     * This method returns the state of the reverse limit switch.
     *
     * @return true if reverse limit switch is active, false otherwise.
     */
    @Override
    public boolean isMotorRevLimitSwitchActive()
    {
        synchronized (TrcSimulator.simLock)
        {
            TrcSimulator.update();
            return getMechanism().isAtLowerLimit();
        }
    }   //isMotorRevLimitSwitchActive

    /**
     * This method returns the state of the forward limit switch.
     *
     * @return true if forward limit switch is active, false otherwise.
     */
    @Override
    public boolean isMotorFwdLimitSwitchActive()
    {
        synchronized (TrcSimulator.simLock)
        {
            TrcSimulator.update();
            return getMechanism().isAtUpperLimit();
        }
    }   //isMotorFwdLimitSwitchActive

    /**
     * This method sets the soft position limit for the reverse direction.
     *
     * @param limit specifies the limit in sensor units, null to disable.
     */
    @Override
    public void setMotorRevSoftPositionLimit(Double limit)
    {
        synchronized (TrcSimulator.simLock)
        {
            TrcSimulator.update();
            revSoftLimit = limit;
        }
    }   //setMotorRevSoftPositionLimit

    /**
     * This method sets the soft position limit for the forward direction.
     *
     * @param limit specifies the limit in sensor units, null to disable.
     */
    @Override
    public void setMotorFwdSoftPositionLimit(Double limit)
    {
        synchronized (TrcSimulator.simLock)
        {
            TrcSimulator.update();
            fwdSoftLimit = limit;
        }
    }   //setMotorFwdSoftPositionLimit

    /**
     * This method inverts the position sensor direction. The simulation remembers it but it makes no difference.
     *
     * @param inverted specifies true to invert position sensor direction, false otherwise.
     */
    @Override
    public void setMotorPositionSensorInverted(boolean inverted)
    {
        synchronized (TrcSimulator.simLock)
        {
            positionSensorInverted = inverted;
        }
    }   //setMotorPositionSensorInverted

    /**
     * This method returns the state of the position sensor direction.
     *
     * @return true if the motor direction is inverted, false otherwise.
     */
    @Override
    public boolean isMotorPositionSensorInverted()
    {
        synchronized (TrcSimulator.simLock)
        {
            return positionSensorInverted;
        }
    }   //isMotorPositionSensorInverted

    /**
     * This method resets the motor position sensor, typically an encoder to the given position.
     *
     * @param position specifies the motor position in rotations.
     */
    @Override
    public void resetMotorPosition(double position)
    {
        synchronized (TrcSimulator.simLock)
        {
            TrcSimulator.update();
            getSource().reportedPosition = getMechanism().getMotorPosition();
            sensorZeroPosition = getMechanism().getMotorPosition() - position;
        }
    }   //resetMotorPosition

    /**
     * This method inverts the spinning direction of the motor. The simulation remembers it but it makes no difference.
     *
     * @param inverted specifies true to invert motor direction, false otherwise.
     */
    @Override
    public void setMotorInverted(boolean inverted)
    {
        synchronized (TrcSimulator.simLock)
        {
            motorInverted = inverted;
        }
    }   //setMotorInverted

    /**
     * This method checks if the motor direction is inverted.
     *
     * @return true if motor direction is inverted, false otherwise.
     */
    @Override
    public boolean isMotorInverted()
    {
        synchronized (TrcSimulator.simLock)
        {
            return motorInverted;
        }
    }   //isMotorInverted

    /**
     * This method sets the percentage motor power.
     *
     * @param power specifies the percentage power (range -1.0 to 1.0).
     */
    @Override
    public void setMotorPower(double power)
    {
        synchronized (TrcSimulator.simLock)
        {
            TrcSimulator.update();
            sendRequest(RequestType.Power, TrcUtil.clipRange(power), 0.0, 0.0, 0.0);
        }
    }   //setMotorPower

    /**
     * This method gets the current motor power.
     *
     * @return current motor power.
     */
    @Override
    public double getMotorPower()
    {
        synchronized (TrcSimulator.simLock)
        {
            TrcSimulator.update();
            return leader != null? leader.motorPower: motorPower;
        }
    }   //getMotorPower

    /**
     * This method commands the motor to spin at the given velocity using close loop control.
     *
     * @param velocity specifies the motor velocity in rotations per second.
     * @param acceleration specifies the motor acceleration in rotations per second square for FeedForward, can be 0 if
     *        not provided.
     * @param feedForward specifies feedforward in the unit of the PID control output (see the class description).
     */
    @Override
    public void setMotorVelocity(double velocity, double acceleration, double feedForward)
    {
        synchronized (TrcSimulator.simLock)
        {
            TrcSimulator.update();
            sendRequest(RequestType.Velocity, velocity, 0.0, acceleration, feedForward);
        }
    }   //setMotorVelocity

    /**
     * This method returns the current motor velocity.
     *
     * @return current motor velocity in rotations per second.
     */
    @Override
    public double getMotorVelocity()
    {
        synchronized (TrcSimulator.simLock)
        {
            TrcSimulator.update();
            return getSource().reportedVelocity;
        }
    }   //getMotorVelocity

    /**
     * This method commands the motor to go to the given position using close loop control and optionally limits the
     * power of the motor movement.
     *
     * @param position specifies the position in rotations.
     * @param powerLimit specifies the maximum power output limits, can be null if not provided. If not provided, the
     *        previous set limit is applied.
     * @param velocity specifies the motor velocity in rotations per second for FeedForward, can be 0 if not provided.
     *        It is ignored if the native motion profile is enabled.
     * @param feedForward specifies feedforward in the unit of the PID control output (see the class description).
     */
    @Override
    public void setMotorPosition(double position, Double powerLimit, double velocity, double feedForward)
    {
        synchronized (TrcSimulator.simLock)
        {
            TrcSimulator.update();
            if (powerLimit != null)
            {
                pendingPowerLimit = Math.min(Math.abs(powerLimit), 1.0);
            }
            sendRequest(RequestType.Position, position, velocity, 0.0, feedForward);
        }
    }   //setMotorPosition

    /**
     * This method returns the motor position by reading the position sensor.
     *
     * @return current motor position in rotations.
     */
    @Override
    public double getMotorPosition()
    {
        synchronized (TrcSimulator.simLock)
        {
            TrcSimulator.update();
            return getSource().reportedPosition - sensorZeroPosition;
        }
    }   //getMotorPosition

    /**
     * This method commands the motor to spin at the given current value using close loop control. The PID coefficients
     * are not used: the current is at its target right away.
     *
     * @param current specifies current in amperes.
     */
    @Override
    public void setMotorCurrent(double current)
    {
        synchronized (TrcSimulator.simLock)
        {
            TrcSimulator.update();
            sendRequest(RequestType.Current, current, 0.0, 0.0, 0.0);
        }
    }   //setMotorCurrent

    /**
     * This method returns the motor current.
     *
     * @return motor (stator) current in amperes, negative if its torque is in the reverse direction.
     */
    @Override
    public double getMotorCurrent()
    {
        synchronized (TrcSimulator.simLock)
        {
            TrcSimulator.update();
            return getMechanism().getMotorCurrent();
        }
    }   //getMotorCurrent

    /**
     * This method sets the PID coefficients of a control mode. As in a TalonFX, kF is the FeedForward coefficient kV.
     *
     * @param gains specifies the coefficients of the control mode.
     * @param pidCoeffs specifies the PID coefficients to set.
     */
    private void setPidCoefficients(Gains gains, TrcPidController.PidCoefficients pidCoeffs)
    {
        synchronized (TrcSimulator.simLock)
        {
            TrcSimulator.update();
            gains.pid.setAs(pidCoeffs);
            gains.ff.kV = pidCoeffs.kF;
        }
    }   //setPidCoefficients

    /**
     * This method returns the PID coefficients of a control mode.
     *
     * @param gains specifies the coefficients of the control mode.
     * @return copy of the PID coefficients.
     */
    private TrcPidController.PidCoefficients getPidCoefficients(Gains gains)
    {
        synchronized (TrcSimulator.simLock)
        {
            return new TrcPidController.PidCoefficients(
                gains.pid.kP, gains.pid.kI, gains.pid.kD, gains.ff.kV, gains.pid.iZone);
        }
    }   //getPidCoefficients

    /**
     * This method sets the FeedForward coefficients of a control mode.
     *
     * @param gains specifies the coefficients of the control mode.
     * @param ffCoeffs specifies the FeedForward coefficients to set.
     */
    private void setFFCoefficients(Gains gains, TrcPidController.FFCoefficients ffCoeffs)
    {
        synchronized (TrcSimulator.simLock)
        {
            TrcSimulator.update();
            gains.ff.setAs(ffCoeffs);
        }
    }   //setFFCoefficients

    /**
     * This method returns the FeedForward coefficients of a control mode.
     *
     * @param gains specifies the coefficients of the control mode.
     * @return copy of the FeedForward coefficients.
     */
    private TrcPidController.FFCoefficients getFFCoefficients(Gains gains)
    {
        synchronized (TrcSimulator.simLock)
        {
            return new TrcPidController.FFCoefficients(gains.ff.kS, gains.ff.kV, gains.ff.kA);
        }
    }   //getFFCoefficients

    /**
     * This method sets the PID coefficients of the motor controller's velocity PID controller.
     *
     * @param pidCoeffs specifies the PID coefficients to set.
     */
    @Override
    public void setMotorVelocityPidCoefficients(TrcPidController.PidCoefficients pidCoeffs)
    {
        setPidCoefficients(velocityGains, pidCoeffs);
    }   //setMotorVelocityPidCoefficients

    /**
     * This method returns the PID coefficients of the motor controller's velocity PID controller.
     *
     * @return PID coefficients of the motor's velocity PID controller.
     */
    @Override
    public TrcPidController.PidCoefficients getMotorVelocityPidCoefficients()
    {
        return getPidCoefficients(velocityGains);
    }   //getMotorVelocityPidCoefficients

    /**
     * This method sets the FeedForward coefficients of the motor controller's velocity PID controller.
     *
     * @param ffCoeffs specifies the FeedForward coefficients to set.
     */
    @Override
    public void setMotorVelocityFFCoefficients(TrcPidController.FFCoefficients ffCoeffs)
    {
        setFFCoefficients(velocityGains, ffCoeffs);
    }   //setMotorVelocityFFCoefficients

    /**
     * This method returns the FeedForward coefficients of the motor controller's velocity PID controller.
     *
     * @return FeedForward coefficients of the motor's velocity PID controller.
     */
    @Override
    public TrcPidController.FFCoefficients getMotorVelocityFFCoefficients()
    {
        return getFFCoefficients(velocityGains);
    }   //getMotorVelocityFFCoefficients

    /**
     * This method sets the PID coefficients of the motor controller's position PID controller.
     *
     * @param pidCoeffs specifies the PID coefficients to set.
     */
    @Override
    public void setMotorPositionPidCoefficients(TrcPidController.PidCoefficients pidCoeffs)
    {
        setPidCoefficients(positionGains, pidCoeffs);
    }   //setMotorPositionPidCoefficients

    /**
     * This method returns the PID coefficients of the motor controller's position PID controller.
     *
     * @return PID coefficients of the motor's position PID controller.
     */
    @Override
    public TrcPidController.PidCoefficients getMotorPositionPidCoefficients()
    {
        return getPidCoefficients(positionGains);
    }   //getMotorPositionPidCoefficients

    /**
     * This method sets the FeedForward coefficients of the motor controller's position PID controller.
     *
     * @param ffCoeffs specifies the FeedForward coefficients to set.
     */
    @Override
    public void setMotorPositionFFCoefficients(TrcPidController.FFCoefficients ffCoeffs)
    {
        setFFCoefficients(positionGains, ffCoeffs);
    }   //setMotorPositionFFCoefficients

    /**
     * This method returns the FeedForward coefficients of the motor controller's position PID controller.
     *
     * @return FeedForward coefficients of the motor's position PID controller.
     */
    @Override
    public TrcPidController.FFCoefficients getMotorPositionFFCoefficients()
    {
        return getFFCoefficients(positionGains);
    }   //getMotorPositionFFCoefficients

    /**
     * This method sets the PID coefficients of the motor controller's current PID controller.
     *
     * @param pidCoeffs specifies the PID coefficients to set.
     */
    @Override
    public void setMotorCurrentPidCoefficients(TrcPidController.PidCoefficients pidCoeffs)
    {
        setPidCoefficients(currentGains, pidCoeffs);
    }   //setMotorCurrentPidCoefficients

    /**
     * This method returns the PID coefficients of the motor controller's current PID controller.
     *
     * @return PID coefficients of the motor's current PID controller.
     */
    @Override
    public TrcPidController.PidCoefficients getMotorCurrentPidCoefficients()
    {
        return getPidCoefficients(currentGains);
    }   //getMotorCurrentPidCoefficients

    /**
     * This method sets the FeedForward coefficients of the motor controller's current PID controller.
     *
     * @param ffCoeffs specifies the FeedForward coefficients to set.
     */
    @Override
    public void setMotorCurrentFFCoefficients(TrcPidController.FFCoefficients ffCoeffs)
    {
        setFFCoefficients(currentGains, ffCoeffs);
    }   //setMotorCurrentFFCoefficients

    /**
     * This method returns the FeedForward coefficients of the motor controller's current PID controller.
     *
     * @return FeedForward coefficients of the motor's current PID controller.
     */
    @Override
    public TrcPidController.FFCoefficients getMotorCurrentFFCoefficients()
    {
        return getFFCoefficients(currentGains);
    }   //getMotorCurrentFFCoefficients

    /**
     * This method enables/disables voltage compensation so that it will maintain the motor output regardless of
     * battery voltage. It also changes the unit of the PID control output to volts (see the class description).
     *
     * @param batteryNominalVoltage specifies the nominal voltage of the battery to enable, null to disable.
     */
    @Override
    public void setVoltageCompensationEnabled(Double batteryNominalVoltage)
    {
        synchronized (TrcSimulator.simLock)
        {
            TrcSimulator.update();
            this.batteryNominalVoltage = batteryNominalVoltage;
        }
    }   //setVoltageCompensationEnabled

    /**
     * This method checks if voltage compensation is enabled.
     *
     * @return true if voltage compensation is enabled, false if disabled.
     */
    @Override
    public boolean isVoltageCompensationEnabled()
    {
        synchronized (TrcSimulator.simLock)
        {
            return batteryNominalVoltage != null;
        }
    }   //isVoltageCompensationEnabled

    /**
     * This method returns how many volts the motor controller applies when the output of its own PID controller is 1
     * (see setPidOutputInVolts).
     *
     * @return volts per unit of PID output.
     */
    @Override
    protected Double getMotorPidOutputVolts()
    {
        synchronized (TrcSimulator.simLock)
        {
            return batteryNominalVoltage == null? TrcUtil.BATTERY_NOMINAL_VOLTAGE:
                   controllerType == ControllerType.TalonFx? 1.0: batteryNominalVoltage;
        }
    }   //getMotorPidOutputVolts

    /**
     * This method returns how many volts the motor controller applies when the output of its own FeedForward is 1 (see
     * setPidOutputInVolts).
     *
     * @return volts per unit of FeedForward output.
     */
    @Override
    protected Double getMotorFFOutputVolts()
    {
        synchronized (TrcSimulator.simLock)
        {
            return controllerType == ControllerType.TalonFx? getMotorPidOutputVolts(): (Double) 1.0;
        }
    }   //getMotorFFOutputVolts

    /**
     * This method enables the motor controller's own (native) motion profile for position and velocity control.
     *
     * @param velocity specifies the cruise velocity in rotations per second.
     * @param acceleration specifies the acceleration in rotations per second squared.
     * @param jerk specifies the jerk, ignored: the profile is a trapezoid.
     * @param tolerance specifies the allowed profile error in rotations, ignored like in a TalonFX.
     */
    @Override
    public void enableNativeMotionProfile(double velocity, double acceleration, double jerk, double tolerance)
    {
        TrcTrapezoidProfile profile = new TrcTrapezoidProfile(velocity, acceleration);

        synchronized (TrcSimulator.simLock)
        {
            TrcSimulator.update();
            motionProfile = profile;
            profileAcceleration = acceleration;
            resetControlLoop();
        }
    }   //enableNativeMotionProfile

    /**
     * This method disables the motor controller's own (native) motion profile.
     */
    @Override
    public void disableNativeMotionProfile()
    {
        synchronized (TrcSimulator.simLock)
        {
            TrcSimulator.update();
            motionProfile = null;
        }
    }   //disableNativeMotionProfile

    /**
     * This method sets this motor to follow another motor. If that is a simulated motor and the scale is 1.0, this
     * motor drives the mechanism of the other motor with it, instead of its own.
     *
     * @param otherMotor specifies the other motor to follow.
     * @param inverted specifies true if this motor is inverted from the motor it is following, false otherwise.
     * @param scale specifies the value scale for the follower motor, 1.0 by default.
     */
    @Override
    public void follow(TrcMotor otherMotor, boolean inverted, double scale)
    {
        if (scale == 1.0 && otherMotor instanceof TrcSimMotor && otherMotor != this)
        {
            TrcSimMotor leaderMotor = (TrcSimMotor) otherMotor;

            leaderMotor.addFollower(this, scale, true);
            setMotorInverted(leaderMotor.isMotorInverted() ^ inverted);
            synchronized (TrcSimulator.simLock)
            {
                TrcSimulator.update();
                if (leader == null)
                {
                    leader = leaderMotor;
                    leaderMotor.getMechanism().addMotor();
                    sensorZeroPosition = leaderMotor.getMechanism().getMotorPosition();
                }
            }
        }
        else
        {
            super.follow(otherMotor, inverted, scale);
        }
    }   //follow

}   //class TrcSimMotor
