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

package trclib.motor;

import java.util.ArrayList;
import java.util.function.DoubleSupplier;

import trclib.controller.TrcPidController;
import trclib.robotcore.TrcRobot;
import trclib.robotcore.TrcTaskMgr;
import trclib.timer.TrcTimer;

/**
 * This class implements a platform independent positional (standard) servo as a TrcMotor so it can be used anywhere a
 * TrcMotor is expected (e.g. TrcShooter pan/tilt). The servo has its own internal position loop, so this class only
 * supports native position control (useSoftwarePid must be false).
 * <p>
 * Units: the native unit of the servo is its logical position in the range of 0.0 to 1.0. The scaled unit is the
 * physical unit (e.g. degrees). Scaling follows TrcMotor:
 * <ul>
 * <li>Without an external encoder, setPositionSensorScaleAndOffset scales the logical position to the physical
 *     position. A positional servo has no position feedback, so getPosition returns the last commanded position.</li>
 * <li>With an external encoder, setPositionSensorScaleAndOffset scales the encoder and getPosition returns the
 *     encoder position. Position targets still have to be converted to the servo's logical position, so also call
 *     setMotorSensorScaleAndOffset to scale the logical position to the same physical unit. The two calibrations are
 *     independent (the servo and the encoder have their own zeros and ranges) and must agree within the on-target
 *     tolerance.</li>
 * </ul>
 * </p>
 * <p>
 * Speed: the servo always moves at its own full speed. If maxSpeed is set, a power limit below 1.0 is simulated by
 * stepping the commanded position at powerLimit*maxSpeed, and setMotorPower is simulated as a CR servo
 * (power*maxSpeed toward the soft limit). Followers must be TrcServoMotors on the same mechanism with identically
 * programmed servos; they receive the master's logical position.
 * </p>
 */
public abstract class TrcServoMotor extends TrcMotor
{
    /**
     * This method sets the logical position of the servo hardware.
     *
     * @param position specifies the logical position in the range of 0.0 to 1.0.
     */
    public abstract void setLogicalPosition(double position);

    /**
     * This method returns the logical position last set on the servo hardware.
     *
     * @return logical position in the range of 0.0 to 1.0.
     */
    public abstract double getLogicalPosition();

    private static final double LOGICAL_MIN = 0.0;
    private static final double LOGICAL_MAX = 1.0;

    private final Object servoLock = new Object();
    private final ArrayList<TrcServoMotor> servoFollowers = new ArrayList<>();
    private final TrcTaskMgr.TaskObject stepTaskObj;
    private Double maxSpeed = null;         //in scaled units per second.
    private Double revSoftLimit = null;     //in logical units.
    private Double fwdSoftLimit = null;     //in logical units.
    private Double commandedPos = null;     //in logical units, last position sent to the hardware.
    private double stepTarget = 0.0;        //in logical units.
    private double stepRate = 0.0;          //in logical units per second.
    private double simPower = 0.0;
    private Double prevStepTime = null;
    private boolean stepping = false;
    private TrcPidController.PidCoefficients posPidCoeffs = null;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param instanceName specifies the instance name of the servo.
     * @param sensors specifies external sensors, can be null if none.
     */
    public TrcServoMotor(String instanceName, ExternalSensors sensors)
    {
        super(instanceName, sensors);
        stepTaskObj = TrcTaskMgr.createTask(instanceName + ".stepTask", this::stepTask);
        TrcTaskMgr.createTask(instanceName + ".stopTask", this::stopTask)
            .registerTask(TrcTaskMgr.TaskType.STOP_TASK);
    }   //TrcServoMotor

    /**
     * This method sets the maximum speed of the servo used to simulate power limits and setMotorPower.
     *
     * @param maxSpeed specifies the maximum speed in scaled units per second, null to disable simulation.
     */
    public void setMaxSpeed(Double maxSpeed)
    {
        if (maxSpeed != null && maxSpeed <= 0.0)
        {
            throw new IllegalArgumentException(instanceName + ": maxSpeed must be positive.");
        }

        synchronized (servoLock)
        {
            this.maxSpeed = maxSpeed;
        }
    }   //setMaxSpeed

    /**
     * This method sets the position PID parameters. A positional servo supports native position control only.
     *
     * @param pidParams specifies the position PID parameters, useSoftwarePid must be false.
     * @param pidInput specifies the method to call to get Position PID input, can be null to use built-in getPosition.
     */
    @Override
    public void setPositionPidParameters(PidParams pidParams, DoubleSupplier pidInput)
    {
        if (pidParams.useSoftwarePid)
        {
            throw new UnsupportedOperationException(instanceName + " supports native position control only.");
        }
        super.setPositionPidParameters(pidParams, pidInput);
    }   //setPositionPidParameters

    /**
     * This method sets this motor to follow another motor. A servo motor can only follow another servo motor on the
     * same mechanism. It follows natively by receiving the master's logical position.
     *
     * @param motor specifies the motor to follow.
     * @param inverted specifies true if this motor is inverted from the motor it is following, false otherwise.
     * @param scale specifies the value scale for the follower motor, must be 1.0.
     */
    @Override
    public void follow(TrcMotor motor, boolean inverted, double scale)
    {
        if (!(motor instanceof TrcServoMotor))
        {
            throw new UnsupportedOperationException(instanceName + " can only follow a TrcServoMotor.");
        }

        if (scale != 1.0)
        {
            throw new UnsupportedOperationException(instanceName + " does not support follower scale.");
        }

        TrcServoMotor master = (TrcServoMotor) motor;
        // Native follower: TrcMotor will not sync it, the master sends it the logical position.
        master.addFollower(this, 1.0, true);
        synchronized (master.servoLock)
        {
            if (!master.servoFollowers.contains(this))
            {
                master.servoFollowers.add(this);
            }
        }
        setMotorInverted(master.isMotorInverted() ^ inverted);
    }   //follow

    /**
     * This method returns the lower bound of the logical travel, combining the logical range and the soft limits.
     * The soft limits may be swapped if the scale is negative. Must be called with servoLock held.
     *
     * @return lower bound in logical units.
     */
    private double getLowerBound()
    {
        double lower = LOGICAL_MIN;

        if (revSoftLimit != null && fwdSoftLimit != null)
        {
            lower = Math.max(lower, Math.min(revSoftLimit, fwdSoftLimit));
        }
        else if (revSoftLimit != null)
        {
            lower = Math.max(lower, revSoftLimit);
        }

        return lower;
    }   //getLowerBound

    /**
     * This method returns the upper bound of the logical travel, combining the logical range and the soft limits.
     * The soft limits may be swapped if the scale is negative. Must be called with servoLock held.
     *
     * @return upper bound in logical units.
     */
    private double getUpperBound()
    {
        double upper = LOGICAL_MAX;

        if (revSoftLimit != null && fwdSoftLimit != null)
        {
            upper = Math.min(upper, Math.max(revSoftLimit, fwdSoftLimit));
        }
        else if (fwdSoftLimit != null)
        {
            upper = Math.min(upper, fwdSoftLimit);
        }

        return upper;
    }   //getUpperBound

    /**
     * This method clips a logical position to the logical range and the soft limits. Must be called with servoLock
     * held.
     *
     * @param logicalPos specifies the logical position.
     * @return clipped logical position.
     */
    private double clipPosition(double logicalPos)
    {
        return Math.min(Math.max(logicalPos, getLowerBound()), getUpperBound());
    }   //clipPosition

    /**
     * This method converts a speed in scaled units per second to logical units per second.
     *
     * @param scaledSpeed specifies the speed in scaled units per second.
     * @return speed in logical units per second.
     */
    private double toLogicalSpeed(double scaledSpeed)
    {
        return Math.abs(convertPositionToSensorUnits(scaledSpeed) - convertPositionToSensorUnits(0.0));
    }   //toLogicalSpeed

    /**
     * This method sends a logical position to the servo and its followers. Must be called with servoLock held.
     *
     * @param logicalPos specifies the logical position, already clipped.
     */
    private void sendPosition(double logicalPos)
    {
        setLogicalPosition(logicalPos);
        for (TrcServoMotor follower: servoFollowers)
        {
            follower.setLogicalPosition(logicalPos);
        }
        commandedPos = logicalPos;
    }   //sendPosition

    /**
     * This method returns the position to start stepping from. Must be called with servoLock held.
     *
     * @return start position in logical units, null if unknown.
     */
    private Double getStepStartPosition()
    {
        Double startPos = commandedPos;

        if (startPos == null && getEncoder() != null)
        {
            // First command: start from the measured position so the servo doesn't jump at full speed.
            startPos = clipPosition(convertPositionToSensorUnits(getEncoder().getScaledPosition()));
        }

        return startPos;
    }   //getStepStartPosition

    /**
     * This method starts stepping the commanded position toward the target. Must be called with servoLock held.
     *
     * @param startPos specifies the start position in logical units.
     * @param target specifies the target position in logical units.
     * @param rate specifies the stepping rate in logical units per second.
     */
    private void startStepping(double startPos, double target, double rate)
    {
        commandedPos = startPos;
        stepTarget = target;
        stepRate = rate;
        prevStepTime = null;
        if (!stepping)
        {
            stepping = true;
            stepTaskObj.registerTask(TrcTaskMgr.TaskType.OUTPUT_TASK);
        }
    }   //startStepping

    /**
     * This method stops stepping and holds the last commanded position. Must be called with servoLock held.
     */
    private void stopStepping()
    {
        if (stepping)
        {
            stepping = false;
            stepTaskObj.unregisterTask();
        }
        simPower = 0.0;
    }   //stopStepping

    /**
     * This method is called periodically to step the commanded position toward the target.
     *
     * @param taskType specifies the type of task being run.
     * @param runMode specifies the competition mode that is running. (e.g. Autonomous, TeleOp, Test).
     * @param slowPeriodicLoop specifies true if it is running the slow periodic loop on the main robot thread,
     *        false otherwise.
     */
    private void stepTask(TrcTaskMgr.TaskType taskType, TrcRobot.RunMode runMode, boolean slowPeriodicLoop)
    {
        synchronized (servoLock)
        {
            if (stepping && commandedPos != null)
            {
                double currTime = TrcTimer.getCurrentTime();
                double maxDelta = prevStepTime != null? stepRate*(currTime - prevStepTime): 0.0;
                double error = stepTarget - commandedPos;
                double nextPos = Math.abs(error) <= maxDelta? stepTarget: commandedPos + Math.signum(error)*maxDelta;

                prevStepTime = currTime;
                sendPosition(clipPosition(nextPos));
                if (nextPos == stepTarget)
                {
                    stopStepping();
                }
            }
        }
    }   //stepTask

    /**
     * This method is called when the competition mode is about to end to stop stepping.
     *
     * @param taskType specifies the type of task being run.
     * @param runMode specifies the competition mode that is running. (e.g. Autonomous, TeleOp, Test).
     * @param slowPeriodicLoop specifies true if it is running the slow periodic loop on the main robot thread,
     *        false otherwise.
     */
    private void stopTask(TrcTaskMgr.TaskType taskType, TrcRobot.RunMode runMode, boolean slowPeriodicLoop)
    {
        synchronized (servoLock)
        {
            stopStepping();
        }
    }   //stopTask

    //
    // Implements TrcMotorController interface.
    //

    /**
     * This method sets the servo position. If maxSpeed is set and powerLimit is less than 1.0, the position is
     * stepped at powerLimit*maxSpeed, otherwise it is sent directly and the servo moves at full speed.
     *
     * @param position specifies the position in logical units (0.0 to 1.0).
     * @param powerLimit specifies the maximum power output limits, can be null if not provided.
     * @param velocity specifies the velocity of the motor, ignored.
     * @param feedForward specifies feedforward, ignored.
     */
    @Override
    public void setMotorPosition(double position, Double powerLimit, double velocity, double feedForward)
    {
        synchronized (servoLock)
        {
            double target = clipPosition(position);
            Double startPos = getStepStartPosition();

            if (maxSpeed != null && powerLimit != null && Math.abs(powerLimit) < 1.0 && startPos != null)
            {
                simPower = 0.0;
                startStepping(startPos, target, Math.abs(powerLimit)*toLogicalSpeed(maxSpeed));
            }
            else
            {
                stopStepping();
                sendPosition(target);
            }
        }
    }   //setMotorPosition

    /**
     * This method returns the last commanded position. A positional servo has no position feedback.
     *
     * @return last commanded position in logical units (0.0 to 1.0).
     */
    @Override
    public double getMotorPosition()
    {
        synchronized (servoLock)
        {
            return commandedPos != null? commandedPos: getLogicalPosition();
        }
    }   //getMotorPosition

    /**
     * This method simulates CR servo power by stepping the position at power*maxSpeed toward the soft limit. Positive
     * power moves toward increasing scaled position. Zero power holds the current commanded position.
     *
     * @param power specifies the percentage power (range -1.0 to 1.0).
     */
    @Override
    public void setMotorPower(double power)
    {
        synchronized (servoLock)
        {
            if (power == 0.0)
            {
                stopStepping();
            }
            else
            {
                Double startPos = getStepStartPosition();

                if (maxSpeed == null)
                {
                    throw new UnsupportedOperationException(instanceName + ": setMotorPower requires maxSpeed.");
                }
                else if (startPos == null)
                {
                    throw new IllegalStateException(instanceName + ": position unknown, set a position first.");
                }

                // A negative scale makes increasing scaled position decreasing logical position.
                double logicalDir = Math.signum(convertPositionToSensorUnits(1.0) - convertPositionToSensorUnits(0.0));
                double target = power*logicalDir > 0.0? getUpperBound(): getLowerBound();

                startStepping(startPos, target, Math.abs(power)*toLogicalSpeed(maxSpeed));
                simPower = power;
            }
        }
    }   //setMotorPower

    /**
     * This method returns the simulated motor power.
     *
     * @return simulated power, 0.0 when holding position.
     */
    @Override
    public double getMotorPower()
    {
        synchronized (servoLock)
        {
            return simPower;
        }
    }   //getMotorPower

    /**
     * This method sets the reverse soft position limit, enforced on every position sent to the servo.
     *
     * @param limit specifies the limit in logical units, null to disable.
     */
    @Override
    public void setMotorRevSoftPositionLimit(Double limit)
    {
        synchronized (servoLock)
        {
            revSoftLimit = limit;
        }
    }   //setMotorRevSoftPositionLimit

    /**
     * This method sets the forward soft position limit, enforced on every position sent to the servo.
     *
     * @param limit specifies the limit in logical units, null to disable.
     */
    @Override
    public void setMotorFwdSoftPositionLimit(Double limit)
    {
        synchronized (servoLock)
        {
            fwdSoftLimit = limit;
        }
    }   //setMotorFwdSoftPositionLimit

    /**
     * This method stores the position PID coefficients. The servo's internal position loop is not tunable, so the
     * coefficients are not used. Position PidParams for a servo motor only need the on-target tolerance and
     * useSoftwarePid set to false; a warning is logged if coefficients are provided because they have no effect.
     *
     * @param pidCoeffs specifies the PID coefficients to set, should be null.
     */
    @Override
    public void setMotorPositionPidCoefficients(TrcPidController.PidCoefficients pidCoeffs)
    {
        if (pidCoeffs != null)
        {
            tracer.traceWarn(
                instanceName, "Servo has internal position control, PID coefficients are ignored (%s).", pidCoeffs);
        }
        posPidCoeffs = pidCoeffs;
    }   //setMotorPositionPidCoefficients

    /**
     * This method returns the stored position PID coefficients.
     *
     * @return position PID coefficients.
     */
    @Override
    public TrcPidController.PidCoefficients getMotorPositionPidCoefficients()
    {
        return posPidCoeffs;
    }   //getMotorPositionPidCoefficients

    /**
     * This method enables voltage compensation. Not supported: servo power is regulated and voltage compensation
     * would distort the simulated speed.
     *
     * @param batteryNominalVoltage specifies the nominal voltage of the battery, null to disable.
     */
    @Override
    public void setVoltageCompensationEnabled(Double batteryNominalVoltage)
    {
        if (batteryNominalVoltage != null)
        {
            throw new UnsupportedOperationException(instanceName + " does not support voltage compensation.");
        }
    }   //setVoltageCompensationEnabled

    //
    // Unsupported TrcMotorController features.
    //

    /**
     * This method resets the motor controller configurations to factory default. Not supported.
     */
    @Override
    public void resetFactoryDefault()
    {
        throw new UnsupportedOperationException(instanceName + " does not support resetFactoryDefault.");
    }   //resetFactoryDefault

    /**
     * This method sets the current limit. Not supported.
     *
     * @param currentLimit specifies the current limit (holding current) in amperes when feature is activated.
     * @param triggerThresholdCurrent specifies threshold current in amperes to be exceeded before limiting occurs.
     * @param triggerThresholdTime specifies time in seconds that current must exceed the trigger threshold.
     */
    @Override
    public void setCurrentLimit(double currentLimit, double triggerThresholdCurrent, double triggerThresholdTime)
    {
        throw new UnsupportedOperationException(instanceName + " does not support setCurrentLimit.");
    }   //setCurrentLimit

    /**
     * This method sets the stator current limit. Not supported.
     *
     * @param currentLimit specifies the current limit in amperes.
     */
    @Override
    public void setStatorCurrentLimit(double currentLimit)
    {
        throw new UnsupportedOperationException(instanceName + " does not support setStatorCurrentLimit.");
    }   //setStatorCurrentLimit

    /**
     * This method sets the close loop ramp rate. Not supported.
     *
     * @param rampTime specifies the ramp time in seconds from neutral to full speed.
     */
    @Override
    public void setCloseLoopRampRate(double rampTime)
    {
        throw new UnsupportedOperationException(instanceName + " does not support setCloseLoopRampRate.");
    }   //setCloseLoopRampRate

    /**
     * This method sets the open loop ramp rate. Not supported.
     *
     * @param rampTime specifies the ramp time in seconds from neutral to full speed.
     */
    @Override
    public void setOpenLoopRampRate(double rampTime)
    {
        throw new UnsupportedOperationException(instanceName + " does not support setOpenLoopRampRate.");
    }   //setOpenLoopRampRate

    /**
     * This method enables/disables motor brake mode. Not supported.
     *
     * @param enabled specifies true to enable brake mode, false otherwise.
     */
    @Override
    public void setBrakeModeEnabled(boolean enabled)
    {
        throw new UnsupportedOperationException(instanceName + " does not support setBrakeModeEnabled.");
    }   //setBrakeModeEnabled

    /**
     * This method enables the reverse limit switch. Not supported.
     *
     * @param normalClose specifies true as the normal close switch type, false as normal open.
     */
    @Override
    public void enableMotorRevLimitSwitch(boolean normalClose)
    {
        throw new UnsupportedOperationException(instanceName + " does not support limit switches.");
    }   //enableMotorRevLimitSwitch

    /**
     * This method enables the forward limit switch. Not supported.
     *
     * @param normalClose specifies true as the normal close switch type, false as normal open.
     */
    @Override
    public void enableMotorFwdLimitSwitch(boolean normalClose)
    {
        throw new UnsupportedOperationException(instanceName + " does not support limit switches.");
    }   //enableMotorFwdLimitSwitch

    /**
     * This method disables the reverse limit switch. Not supported.
     */
    @Override
    public void disableMotorRevLimitSwitch()
    {
        throw new UnsupportedOperationException(instanceName + " does not support limit switches.");
    }   //disableMotorRevLimitSwitch

    /**
     * This method disables the forward limit switch. Not supported.
     */
    @Override
    public void disableMotorFwdLimitSwitch()
    {
        throw new UnsupportedOperationException(instanceName + " does not support limit switches.");
    }   //disableMotorFwdLimitSwitch

    /**
     * This method checks if the reverse limit switch is enabled. Not supported.
     *
     * @return true if enabled, false if disabled.
     */
    @Override
    public boolean isMotorRevLimitSwitchEnabled()
    {
        throw new UnsupportedOperationException(instanceName + " does not support limit switches.");
    }   //isMotorRevLimitSwitchEnabled

    /**
     * This method checks if the forward limit switch is enabled. Not supported.
     *
     * @return true if enabled, false if disabled.
     */
    @Override
    public boolean isMotorFwdLimitSwitchEnabled()
    {
        throw new UnsupportedOperationException(instanceName + " does not support limit switches.");
    }   //isMotorFwdLimitSwitchEnabled

    /**
     * This method inverts the active state of the reverse limit switch. Not supported.
     *
     * @param inverted specifies true if inverting the limit switch to active low, false otherwise.
     */
    @Override
    public void setMotorRevLimitSwitchInverted(boolean inverted)
    {
        throw new UnsupportedOperationException(instanceName + " does not support limit switches.");
    }   //setMotorRevLimitSwitchInverted

    /**
     * This method inverts the active state of the forward limit switch. Not supported.
     *
     * @param inverted specifies true if inverting the limit switch to active low, false otherwise.
     */
    @Override
    public void setMotorFwdLimitSwitchInverted(boolean inverted)
    {
        throw new UnsupportedOperationException(instanceName + " does not support limit switches.");
    }   //setMotorFwdLimitSwitchInverted

    /**
     * This method returns the state of the reverse limit switch. Not supported.
     *
     * @return true if reverse limit switch is active, false otherwise.
     */
    @Override
    public boolean isMotorRevLimitSwitchActive()
    {
        throw new UnsupportedOperationException(instanceName + " does not support limit switches.");
    }   //isMotorRevLimitSwitchActive

    /**
     * This method returns the state of the forward limit switch. Not supported.
     *
     * @return true if forward limit switch is active, false otherwise.
     */
    @Override
    public boolean isMotorFwdLimitSwitchActive()
    {
        throw new UnsupportedOperationException(instanceName + " does not support limit switches.");
    }   //isMotorFwdLimitSwitchActive

    /**
     * This method inverts the position sensor direction. Not supported: a positional servo has no position sensor.
     *
     * @param inverted specifies true to invert position sensor direction, false otherwise.
     */
    @Override
    public void setMotorPositionSensorInverted(boolean inverted)
    {
        throw new UnsupportedOperationException(instanceName + " does not support position sensor.");
    }   //setMotorPositionSensorInverted

    /**
     * This method returns the position sensor direction. Not supported: a positional servo has no position sensor.
     *
     * @return true if the position sensor direction is inverted, false otherwise.
     */
    @Override
    public boolean isMotorPositionSensorInverted()
    {
        throw new UnsupportedOperationException(instanceName + " does not support position sensor.");
    }   //isMotorPositionSensorInverted

    /**
     * This method resets the motor position sensor. Not supported: a positional servo is absolute.
     *
     * @param position specifies the position to reset to.
     */
    @Override
    public void resetMotorPosition(double position)
    {
        throw new UnsupportedOperationException(instanceName + " does not support resetMotorPosition.");
    }   //resetMotorPosition

    /**
     * This method commands the motor to spin at the given velocity. Not supported.
     *
     * @param velocity specifies the motor velocity in sensor units per second.
     * @param acceleration specifies the max motor acceleration in sensor units per second square.
     * @param feedForward specifies feedforward in volts.
     */
    @Override
    public void setMotorVelocity(double velocity, double acceleration, double feedForward)
    {
        throw new UnsupportedOperationException(instanceName + " does not support setMotorVelocity.");
    }   //setMotorVelocity

    /**
     * This method returns the motor velocity. Not supported: a positional servo has no velocity feedback.
     *
     * @return current motor velocity in sensor units per second.
     */
    @Override
    public double getMotorVelocity()
    {
        throw new UnsupportedOperationException(instanceName + " does not support getMotorVelocity.");
    }   //getMotorVelocity

    /**
     * This method commands the motor to run at the given current. Not supported.
     *
     * @param current specifies current in amperes.
     */
    @Override
    public void setMotorCurrent(double current)
    {
        throw new UnsupportedOperationException(instanceName + " does not support setMotorCurrent.");
    }   //setMotorCurrent

    /**
     * This method returns the motor current. Not supported.
     *
     * @return motor current in amperes.
     */
    @Override
    public double getMotorCurrent()
    {
        throw new UnsupportedOperationException(instanceName + " does not support getMotorCurrent.");
    }   //getMotorCurrent

    /**
     * This method sets the velocity PID coefficients. Not supported.
     *
     * @param pidCoeffs specifies the PID coefficients to set.
     */
    @Override
    public void setMotorVelocityPidCoefficients(TrcPidController.PidCoefficients pidCoeffs)
    {
        throw new UnsupportedOperationException(instanceName + " does not support velocity control.");
    }   //setMotorVelocityPidCoefficients

    /**
     * This method returns the velocity PID coefficients. Not supported.
     *
     * @return PID coefficients.
     */
    @Override
    public TrcPidController.PidCoefficients getMotorVelocityPidCoefficients()
    {
        throw new UnsupportedOperationException(instanceName + " does not support velocity control.");
    }   //getMotorVelocityPidCoefficients

    /**
     * This method sets the current PID coefficients. Not supported.
     *
     * @param pidCoeffs specifies the PID coefficients to set.
     */
    @Override
    public void setMotorCurrentPidCoefficients(TrcPidController.PidCoefficients pidCoeffs)
    {
        throw new UnsupportedOperationException(instanceName + " does not support current control.");
    }   //setMotorCurrentPidCoefficients

    /**
     * This method returns the current PID coefficients. Not supported.
     *
     * @return PID coefficients.
     */
    @Override
    public TrcPidController.PidCoefficients getMotorCurrentPidCoefficients()
    {
        throw new UnsupportedOperationException(instanceName + " does not support current control.");
    }   //getMotorCurrentPidCoefficients

    /**
     * This method sets the velocity feedforward coefficients. Not supported.
     *
     * @param ffCoeffs specifies the FF coefficients to set.
     */
    @Override
    public void setMotorVelocityFFCoefficients(TrcPidController.FFCoefficients ffCoeffs)
    {
        throw new UnsupportedOperationException(instanceName + " does not support velocity control.");
    }   //setMotorVelocityFFCoefficients

    /**
     * This method returns the velocity feedforward coefficients. Not supported.
     *
     * @return FF coefficients.
     */
    @Override
    public TrcPidController.FFCoefficients getMotorVelocityFFCoefficients()
    {
        throw new UnsupportedOperationException(instanceName + " does not support velocity control.");
    }   //getMotorVelocityFFCoefficients

    /**
     * This method sets the position feedforward coefficients. Not supported.
     *
     * @param ffCoeffs specifies the FF coefficients to set.
     */
    @Override
    public void setMotorPositionFFCoefficients(TrcPidController.FFCoefficients ffCoeffs)
    {
        throw new UnsupportedOperationException(instanceName + " does not support position feedforward.");
    }   //setMotorPositionFFCoefficients

    /**
     * This method returns the position feedforward coefficients. Not supported.
     *
     * @return FF coefficients.
     */
    @Override
    public TrcPidController.FFCoefficients getMotorPositionFFCoefficients()
    {
        throw new UnsupportedOperationException(instanceName + " does not support position feedforward.");
    }   //getMotorPositionFFCoefficients

    /**
     * This method sets the current feedforward coefficients. Not supported.
     *
     * @param ffCoeffs specifies the FF coefficients to set.
     */
    @Override
    public void setMotorCurrentFFCoefficients(TrcPidController.FFCoefficients ffCoeffs)
    {
        throw new UnsupportedOperationException(instanceName + " does not support current control.");
    }   //setMotorCurrentFFCoefficients

    /**
     * This method returns the current feedforward coefficients. Not supported.
     *
     * @return FF coefficients.
     */
    @Override
    public TrcPidController.FFCoefficients getMotorCurrentFFCoefficients()
    {
        throw new UnsupportedOperationException(instanceName + " does not support current control.");
    }   //getMotorCurrentFFCoefficients
}   //class TrcServoMotor
