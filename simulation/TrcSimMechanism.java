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

import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.UnitConversions;

import trclib.dataprocessor.TrcUtil;

/**
 * This class simulates the physics of a mechanism driven by a simulated motor (TrcSimMotor): a flywheel, a rotary
 * mechanism (e.g. a turret), an elevator, an arm or a drive wheel. It has inertia, gravity, friction and hard stops at
 * the ends of its travel.
 * <p>
 * The motor data comes from WPILib's DCMotor. Always specify the data of a single motor: each motor that follows the
 * mechanism's motor adds its power. The gear ratio is the number of motor turns per turn of the mechanism (greater than
 * 1 slows the mechanism down). Positions are in degrees, or inches for an elevator or a drive wheel. Mass and inertia
 * are in WPILib's units: kg and kg*m^2.
 */
public class TrcSimMechanism
{
    // The voltage it takes to get a typical light mechanism moving.
    private static final double DEF_FRICTION_VOLTAGE = 0.1; //in volts
    // The load of a motor that is not connected to a mechanism.
    private static final double DEF_INERTIA = 0.0001;       //in kg*m^2

    private final DCMotor motor;
    // Motor angle in radians per position unit of the mechanism.
    private final double motorAnglePerUnit;
    // The following loads are at the motor shaft.
    private final double inertia;           //in kg*m^2
    private final double gravityTorque;     //in N*m, for an arm the torque when it is horizontal
    private final boolean isArm;
    private final Double lowerLimit;        //motor angle in radians
    private final Double upperLimit;        //motor angle in radians
    private double frictionVoltage = DEF_FRICTION_VOLTAGE;
    // The number of motors that drive this mechanism, 0 until it is connected to one.
    private int numMotors = 0;
    // The states are guarded by TrcSimulator.simLock.
    private double motorAngle = 0.0;        //in radians
    private double startAngle = 0.0;        //in radians, when the first motor was connected
    private double motorVelocity = 0.0;     //in radians per second
    private double motorCurrent = 0.0;      //in amperes, of each motor

    /**
     * Constructor: Creates an instance of the object. Use one of the create methods to create a mechanism.
     *
     * @param motor specifies the data of one motor.
     * @param motorAnglePerUnit specifies the motor angle in radians per position unit of the mechanism.
     * @param inertia specifies the inertia at the motor shaft in kg*m^2.
     * @param gravityTorque specifies the torque of gravity at the motor shaft in N*m, 0.0 if none.
     * @param isArm specifies true if the torque of gravity depends on the angle of the mechanism, false if constant.
     * @param lowerLimit specifies the position of the lower hard stop, null if none.
     * @param upperLimit specifies the position of the upper hard stop, null if none.
     */
    private TrcSimMechanism(
        DCMotor motor, double motorAnglePerUnit, double inertia, double gravityTorque, boolean isArm,
        Double lowerLimit, Double upperLimit)
    {
        if (!(motorAnglePerUnit > 0.0) || !(inertia > 0.0))
        {
            throw new IllegalArgumentException("Gear ratio, inertia, mass and drum radius must be greater than 0.");
        }

        if (lowerLimit != null && upperLimit != null && lowerLimit >= upperLimit)
        {
            throw new IllegalArgumentException(
                "Lower limit (" + lowerLimit + ") must be less than upper limit (" + upperLimit + ").");
        }

        this.motor = motor;
        this.motorAnglePerUnit = motorAnglePerUnit;
        this.inertia = inertia;
        this.gravityTorque = gravityTorque;
        this.isArm = isArm;
        this.lowerLimit = lowerLimit != null? lowerLimit*motorAnglePerUnit: null;
        this.upperLimit = upperLimit != null? upperLimit*motorAnglePerUnit: null;
        // Start inside the travel.
        this.motorAngle = limitAngle(0.0);
    }   //TrcSimMechanism

    /**
     * This method creates a mechanism that spins without limits (e.g. a flywheel or a roller).
     *
     * @param motor specifies the data of one motor.
     * @param gearRatio specifies the number of motor turns per turn of the mechanism.
     * @param inertia specifies the moment of inertia of the mechanism in kg*m^2.
     * @return created mechanism.
     */
    public static TrcSimMechanism createFlywheel(DCMotor motor, double gearRatio, double inertia)
    {
        return new TrcSimMechanism(
            motor, UnitConversions.degreesToRadians(gearRatio), inertia/(gearRatio*gearRatio), 0.0, false, null, null);
    }   //createFlywheel

    /**
     * This method creates a rotary mechanism that turns between two hard stops and is not affected by gravity (e.g. a
     * turret).
     *
     * @param motor specifies the data of one motor.
     * @param gearRatio specifies the number of motor turns per turn of the mechanism.
     * @param inertia specifies the moment of inertia of the mechanism in kg*m^2.
     * @param minAngle specifies the angle of the lower hard stop in degrees, null if none.
     * @param maxAngle specifies the angle of the upper hard stop in degrees, null if none.
     * @return created mechanism.
     */
    public static TrcSimMechanism createRotary(
        DCMotor motor, double gearRatio, double inertia, Double minAngle, Double maxAngle)
    {
        return new TrcSimMechanism(
            motor, UnitConversions.degreesToRadians(gearRatio), inertia/(gearRatio*gearRatio), 0.0, false, minAngle,
            maxAngle);
    }   //createRotary

    /**
     * This method creates an elevator that moves straight up and down.
     *
     * @param motor specifies the data of one motor.
     * @param gearRatio specifies the number of motor turns per turn of the drum.
     * @param mass specifies the mass of the carriage and its load in kg.
     * @param drumRadius specifies the radius of the drum or sprocket in inches.
     * @param minHeight specifies the lowest position in inches.
     * @param maxHeight specifies the highest position in inches.
     * @return created mechanism.
     */
    public static TrcSimMechanism createElevator(
        DCMotor motor, double gearRatio, double mass, double drumRadius, double minHeight, double maxHeight)
    {
        // Meters of travel per radian of the motor.
        double metersPerRadian = UnitConversions.inchesToMeters(drumRadius)/gearRatio;

        return new TrcSimMechanism(
            motor, gearRatio/drumRadius, mass*metersPerRadian*metersPerRadian,
            mass*TrcUtil.EARTH_GRAVITATIONAL_CONSTANT*metersPerRadian, false, minHeight, maxHeight);
    }   //createElevator

    /**
     * This method creates an arm that turns about a horizontal axis. Its angle is 0 when it is horizontal and 90 when
     * it points straight up.
     *
     * @param motor specifies the data of one motor.
     * @param gearRatio specifies the number of motor turns per turn of the arm.
     * @param inertia specifies the moment of inertia of the arm about its axis in kg*m^2.
     * @param mass specifies the mass of the arm in kg.
     * @param gravityCenter specifies the distance of the center of gravity from the axis in inches.
     * @param minAngle specifies the angle of the lower hard stop in degrees.
     * @param maxAngle specifies the angle of the upper hard stop in degrees.
     * @return created mechanism.
     */
    public static TrcSimMechanism createArm(
        DCMotor motor, double gearRatio, double inertia, double mass, double gravityCenter, double minAngle,
        double maxAngle)
    {
        return new TrcSimMechanism(
            motor, UnitConversions.degreesToRadians(gearRatio), inertia/(gearRatio*gearRatio),
            mass*TrcUtil.EARTH_GRAVITATIONAL_CONSTANT*UnitConversions.inchesToMeters(gravityCenter)/gearRatio, true,
            minAngle, maxAngle);
    }   //createArm

    /**
     * This method creates a drive wheel of a robot. Its position is how far the wheel has rolled in inches. Every wheel
     * carries the same part of the robot's mass.
     *
     * @param motor specifies the data of one motor.
     * @param inchesPerRotation specifies how far the wheel rolls in one motor rotation in inches.
     * @param mass specifies the part of the robot's mass on this wheel in kg.
     * @return created mechanism.
     */
    public static TrcSimMechanism createDriveWheel(DCMotor motor, double inchesPerRotation, double mass)
    {
        // Meters of travel per radian of the motor.
        double metersPerRadian = UnitConversions.inchesToMeters(inchesPerRotation)/(2.0*Math.PI);

        return new TrcSimMechanism(
            motor, 2.0*Math.PI/inchesPerRotation, mass*metersPerRadian*metersPerRadian, 0.0, false, null, null);
    }   //createDriveWheel

    /**
     * This method creates the load of a motor that is not connected to a mechanism: it spins freely.
     *
     * @return created mechanism.
     */
    static TrcSimMechanism createNoLoad()
    {
        return createFlywheel(DCMotor.getKrakenX60(1), 1.0, DEF_INERTIA);
    }   //createNoLoad

    /**
     * This method sets the friction of the mechanism.
     *
     * @param frictionVoltage specifies the motor voltage in volts it takes to overcome friction (the kS of the
     *        mechanism).
     * @return this object for chaining.
     */
    public TrcSimMechanism setFriction(double frictionVoltage)
    {
        synchronized (TrcSimulator.simLock)
        {
            this.frictionVoltage = Math.abs(frictionVoltage);
        }

        return this;
    }   //setFriction

    /**
     * This method puts the mechanism at the given position and velocity, e.g. to move it by hand or to slow down a
     * flywheel when it shoots. The motor's position sensor follows. Call it before creating the motor to set where the
     * mechanism is when the robot is turned on: the motor's position sensor starts at 0 there.
     *
     * @param position specifies the position in degrees, or inches for an elevator.
     * @param velocity specifies the velocity in position units per second.
     * @return this object for chaining.
     */
    public TrcSimMechanism setState(double position, double velocity)
    {
        synchronized (TrcSimulator.simLock)
        {
            TrcSimulator.update();
            motorAngle = limitAngle(position*motorAnglePerUnit);
            motorVelocity = velocity*motorAnglePerUnit;
        }

        return this;
    }   //setState

    /**
     * This method returns the true position of the mechanism.
     *
     * @return position in degrees, or inches for an elevator.
     */
    public double getPosition()
    {
        synchronized (TrcSimulator.simLock)
        {
            TrcSimulator.update();
            return motorAngle/motorAnglePerUnit;
        }
    }   //getPosition

    /**
     * This method returns the true velocity of the mechanism.
     *
     * @return velocity in degrees per second, or inches per second for an elevator.
     */
    public double getVelocity()
    {
        synchronized (TrcSimulator.simLock)
        {
            TrcSimulator.update();
            return motorVelocity/motorAnglePerUnit;
        }
    }   //getVelocity

    //
    // The following methods are for the other simulation classes. The caller must hold TrcSimulator.simLock.
    //

    /**
     * This method returns the position without advancing the simulation first.
     *
     * @return position in degrees, or inches for an elevator or a drive wheel.
     */
    double getCurrentPosition()
    {
        return motorAngle/motorAnglePerUnit;
    }   //getCurrentPosition

    /**
     * This method connects a motor to this mechanism.
     */
    void addMotor()
    {
        if (numMotors == 0)
        {
            startAngle = motorAngle;
        }
        numMotors++;
    }   //addMotor

    /**
     * This method stops the mechanism and puts it back where it was when its motor was created. A mechanism without
     * hard stops (e.g. a flywheel or a drive wheel) has no start position, so it is left alone.
     */
    void reset()
    {
        if (numMotors > 0 && (lowerLimit != null || upperLimit != null))
        {
            motorAngle = startAngle;
            motorVelocity = 0.0;
        }
    }   //reset

    /**
     * This method returns the number of motors that drive this mechanism.
     *
     * @return number of motors.
     */
    int getNumMotors()
    {
        return numMotors;
    }   //getNumMotors

    /**
     * This method returns the angle of the motor.
     *
     * @return motor angle in rotations.
     */
    double getMotorPosition()
    {
        return UnitConversions.radiansToRotations(motorAngle);
    }   //getMotorPosition

    /**
     * This method returns the velocity of the motor.
     *
     * @return motor velocity in rotations per second.
     */
    double getMotorVelocity()
    {
        return UnitConversions.radiansToRotations(motorVelocity);
    }   //getMotorVelocity

    /**
     * This method returns the current of each motor.
     *
     * @return motor current in amperes, negative if its torque is in the reverse direction.
     */
    double getMotorCurrent()
    {
        return motorCurrent;
    }   //getMotorCurrent

    /**
     * This method returns the voltage the spinning motor generates (back EMF).
     *
     * @return voltage in volts.
     */
    double getBackEmf()
    {
        return motorVelocity/motor.Kv;
    }   //getBackEmf

    /**
     * This method returns the resistance of the motor.
     *
     * @return resistance in ohms.
     */
    double getMotorResistance()
    {
        return motor.R;
    }   //getMotorResistance

    /**
     * This method checks if the mechanism is at its lower hard stop, where a reverse limit switch would be.
     *
     * @return true if it is at the lower hard stop, false otherwise.
     */
    boolean isAtLowerLimit()
    {
        return lowerLimit != null && motorAngle <= lowerLimit;
    }   //isAtLowerLimit

    /**
     * This method checks if the mechanism is at its upper hard stop, where a forward limit switch would be.
     *
     * @return true if it is at the upper hard stop, false otherwise.
     */
    boolean isAtUpperLimit()
    {
        return upperLimit != null && motorAngle >= upperLimit;
    }   //isAtUpperLimit

    /**
     * This method moves the mechanism for one step with the given motor voltage.
     *
     * @param voltage specifies the voltage at each motor in volts. 0.0 brakes the motor.
     * @param coast specifies true if the motors are disconnected so no current flows, the voltage is then ignored.
     * @param currentLimit specifies the maximum current of each motor in amperes, can be infinity.
     * @param dt specifies the time of the step in seconds.
     */
    void step(double voltage, boolean coast, double currentLimit, double dt)
    {
        double newVelocity = coast? calculateVelocity(0.0, 1.0, dt): calculateVelocity(
            // The motor torque drops as the motor speeds up. Using the velocity at the end of the step (implicit
            // integration) keeps a light mechanism stable: it may reach its final velocity within a step.
            voltage/motor.R, 1.0 + dt*numMotors*motor.Kt/(motor.R*motor.Kv*inertia), dt);
        double current = coast? 0.0: (voltage - newVelocity/motor.Kv)/motor.R;

        if (Math.abs(current) > currentLimit)
        {
            current = Math.copySign(currentLimit, current);
            newVelocity = calculateVelocity(current, 1.0, dt);
        }

        double newAngle = motorAngle + (motorVelocity + newVelocity)/2.0*dt;
        double limitedAngle = limitAngle(newAngle);
        if (limitedAngle != newAngle && (newAngle - limitedAngle)*newVelocity >= 0.0)
        {
            // It hit a hard stop: it stops without bouncing and the motor stalls.
            newVelocity = 0.0;
            if (!coast)
            {
                current = TrcUtil.clipRange(voltage/motor.R, currentLimit);
            }
        }

        motorAngle = limitedAngle;
        motorVelocity = newVelocity;
        motorCurrent = current;
    }   //step

    /**
     * This method calculates the velocity at the end of a step.
     *
     * @param current specifies the current of each motor in amperes, without the effect of the velocity at the end of
     *        the step.
     * @param damping specifies the factor by which the velocity at the end of the step reduces the velocity, 1.0 if
     *        none.
     * @param dt specifies the time of the step in seconds.
     * @return motor velocity in radians per second.
     */
    private double calculateVelocity(double current, double damping, double dt)
    {
        double gravity = isArm? gravityTorque*Math.cos(Math.toRadians(motorAngle/motorAnglePerUnit)): gravityTorque;
        double torque = numMotors*motor.Kt*current - gravity;
        double velocity = (motorVelocity + torque/inertia*dt)/damping;
        // Friction slows the mechanism down but can't reverse it. At rest, it holds it until the torque is larger.
        double frictionTorque = numMotors*motor.Kt*frictionVoltage/motor.R;
        double velocityLoss = frictionTorque/inertia*dt/damping;

        return Math.abs(velocity) <= velocityLoss? 0.0: velocity - Math.copySign(velocityLoss, velocity);
    }   //calculateVelocity

    /**
     * This method limits a motor angle to the travel of the mechanism.
     *
     * @param angle specifies the motor angle in radians.
     * @return limited motor angle in radians.
     */
    private double limitAngle(double angle)
    {
        if (lowerLimit != null && angle < lowerLimit) angle = lowerLimit;
        if (upperLimit != null && angle > upperLimit) angle = upperLimit;
        return angle;
    }   //limitAngle

}   //class TrcSimMechanism
