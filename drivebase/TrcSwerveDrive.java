/*
 * Copyright (c) 2018 Titan Robotics Club (http://www.titanrobotics.com)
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

package trclib.drivebase;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;

import trclib.robotcore.TrcEvent;
import trclib.motor.TrcMotor;
import trclib.timer.TrcTimer;
import trclib.dataprocessor.TrcUtil;

/**
 * This class implements a platform independent swerve drive base. A swerve drive base consists of 4 swerve modules
 * each of which consists of a driving motor and a PID controlled steering motor. It extends the
 * TrcDifferentialDrive class so it inherits all its methods and features. It uses the WPILib swerve kinematics.
 */
public class TrcSwerveDrive extends TrcDifferentialDrive
{
    private final String moduleName = getClass().getSimpleName();
    // Loop times outside of these are not used to compensate for the robot turning while it drives.
    private static final double MIN_DISCRETIZE_TIME = 1e-4;     //in seconds
    private static final double MAX_DISCRETIZE_TIME = 0.05;     //in seconds

    /**
     * This class contains tunable parameters of the Swerve Drive.
     */
    public static class SwerveParams
    {
        public TrcMotor.PidParams steerMotorPidParams = null;

        /**
         * This method sets the steer motor PID parameters.
         *
         * @param pidParams specifies the steer motor PID parameters.
         * @return this object for chaining.
         */
        public SwerveParams setSteerMotorPidParams(TrcMotor.PidParams pidParams)
        {
            this.steerMotorPidParams = pidParams;
            return this;
        }   //setSteerMotorPidParams
    }   //class SwerveParams

    /**
     * This class makes the wheel odometry more accurate while the wheels are steering. WPILib calculates as if a wheel
     * had rolled the whole loop at its steer angle of the end of the loop. The average of the angles at the start and
     * at the end is much closer to the way the wheel really rolled.
     */
    private static class OdometryKinematics extends SwerveDriveKinematics
    {
        /**
         * Constructor: Creates an instance of the object.
         *
         * @param wheelLocations specifies the wheel locations in inches from the robot center, X forward and Y left.
         */
        OdometryKinematics(Translation2d... wheelLocations)
        {
            super(wheelLocations);
        }   //OdometryKinematics

        /**
         * This method calculates the movement of the robot between two readings of the wheels.
         *
         * @param start specifies the module positions at the start.
         * @param end specifies the module positions at the end.
         * @return movement of the robot in inches and radians.
         */
        @Override
        public Twist2d toTwist2d(SwerveModulePosition[] start, SwerveModulePosition[] end)
        {
            SwerveModulePosition[] movements = new SwerveModulePosition[start.length];

            for (int i = 0; i < movements.length; i++)
            {
                movements[i] = new SwerveModulePosition(
                    end[i].distance - start[i].distance, start[i].angle.interpolate(end[i].angle, 0.5));
            }

            return toTwist2d(movements);
        }   //toTwist2d

    }   //class OdometryKinematics

    protected final TrcSwerveModule[] swerveModules;
    private final double wheelBaseLength;
    // WPILib uses meters, but any unit works for the kinematics. Everything here is in inches.
    private final SwerveDriveKinematics kinematics;
    private final double maxTurnVelocity;   //in degrees per second
    // Owner that got exclusive access when X mode was enabled, null if none.
    private String xModeOwner = null;
    private Double prevDriveTimestamp = null;

    /**
     * Constructor: Creates an instance of the 4-wheel swerve drive base.
     *
     * @param wheelBaseWidth specifies the width of the wheel base in inches.
     * @param wheelBaseLength specifies the length of the wheel base in inches.
     * @param maxWheelVelocity specifies the wheel velocity at full power in inches per second. It is also the robot
     *        velocity at full drive power.
     * @param maxTurnVelocity specifies the robot turn velocity at full turn power in degrees per second.
     * @param flModule specifies the front left swerve module of the drive base.
     * @param frModule specifies the front right swerve module of the drive base.
     * @param blModule specifies the back left swerve module of the drive base.
     * @param brModule specifies the back right swerve module of the drive base.
     */
    public TrcSwerveDrive(
        double wheelBaseWidth, double wheelBaseLength, double maxWheelVelocity, double maxTurnVelocity,
        TrcSwerveModule flModule, TrcSwerveModule frModule, TrcSwerveModule blModule, TrcSwerveModule brModule)
    {
        super(
            wheelBaseWidth, flModule.driveMotor, frModule.driveMotor, blModule.driveMotor, brModule.driveMotor);

        this.wheelBaseLength = wheelBaseLength;
        this.maxTurnVelocity = maxTurnVelocity;
        this.kinematics =
            new SwerveDriveKinematics(TrcWheelOdometry.getWheelLocations(wheelBaseWidth, wheelBaseLength));

        setMaxWheelVelocity(maxWheelVelocity);
        if (!(maxTurnVelocity > 0.0))
        {
            throw new IllegalArgumentException("Max turn velocity must be positive (" + maxTurnVelocity + ").");
        }

        swerveModules = new TrcSwerveModule[4];
        swerveModules[MotorIndex.FrontLeft.value] = flModule;
        swerveModules[MotorIndex.FrontRight.value] = frModule;
        swerveModules[MotorIndex.BackLeft.value] = blModule;
        swerveModules[MotorIndex.BackRight.value] = brModule;
    }   //TrcSwerveDrive

    /**
     * This method does zero calibration on the steer angle encoders.
     */
    public void zeroCalibrateSteering()
    {
        swerveModules[MotorIndex.FrontLeft.value].zeroCalibrateSteering();
        swerveModules[MotorIndex.FrontRight.value].zeroCalibrateSteering();
        swerveModules[MotorIndex.BackLeft.value].zeroCalibrateSteering();
        swerveModules[MotorIndex.BackRight.value].zeroCalibrateSteering();
    }   //zeroCalibrateSteering

    /**
     * This method returns the swerve modules, in MotorIndex order.
     *
     * @return array of swerve modules.
     */
    public TrcSwerveModule[] getSwerveModules()
    {
        return swerveModules;
    }   //getSwerveModules

    /**
     * This method returns the wheel base width.
     *
     * @return wheel base width.
     */
    public double getWheelBaseWidth()
    {
        return wheelBaseWidth;
    }   //getWheelBaseWidth

    /**
     * This method returns the wheel base length.
     *
     * @return wheel base length.
     */
    public double getWheelBaseLength()
    {
        return wheelBaseLength;
    }   //getWheelBaseLength

    /**
     * This method checks if it supports holonomic drive.
     *
     * @return true if this drive base supports holonomic drive, false otherwise.
     */
    @Override
    public boolean supportsHolonomicDrive()
    {
        return true;
    }   //supportsHolonomicDrive

    /**
     * This method stops all drive motors.
     */
    protected void stopDriveMotors()
    {
        for (TrcSwerveModule module: swerveModules)
        {
            module.driveMotor.setPower(0.0);
        }
    }   //stopDriveMotors

    /**
     * This method sets the steering angle of all four wheels. They stay there until the robot drives.
     *
     * @param owner    specifies the ID string of the caller for checking ownership, can be null if caller is not
     *                 ownership aware.
     * @param angle    specifies the steering angle to be set.
     * @param optimize specifies true to optimize steering angle to be no greater than 90 degrees, false otherwise.
     */
    public void setSteerAngle(String owner, double angle, boolean optimize)
    {
        tracer.traceDebug(
            moduleName,
            "owner=" + owner +
            ", angle=" + angle +
            ", optimize=" + optimize);
        if (validateOwnership(owner))
        {
            swerveModules[MotorIndex.FrontLeft.value].setSteerAngle(angle, optimize);
            swerveModules[MotorIndex.FrontRight.value].setSteerAngle(angle, optimize);
            swerveModules[MotorIndex.BackLeft.value].setSteerAngle(angle, optimize);
            swerveModules[MotorIndex.BackRight.value].setSteerAngle(angle, optimize);
            // While the robot isn't driving, holonomicDrive keeps the wheels at the angle they have here.
            Rotation2d heading = Rotation2d.fromDegrees(angle);
            kinematics.resetHeadings(heading, heading, heading, heading);
        }
    }   //setSteerAngle

    /**
     * This method sets the steering angle of all four wheels.
     *
     * @param angle    specifies the steering angle to be set.
     * @param optimize specifies true to optimize steering angle to be no greater than 90 degrees, false otherwise.
     */
    public void setSteerAngle(double angle, boolean optimize)
    {
        setSteerAngle(null, angle, optimize);
    }   //setSteerAngle

    /**
     * This method sets the steering angle of all four wheels.
     *
     * @param angle specifies the steering angle to be set.
     */
    public void setSteerAngle(double angle)
    {
        setSteerAngle(null, angle, true);
    }   //setSteerAngle

    /**
     * This method stops the drive base. If steerNeutral is true, it also sets all steering angles to zero.
     *
     * @param owner      specifies the ID string of the caller for checking ownership, can be null if caller is not
     *                   ownership aware.
     * @param resetSteer specifies true to set steering angle to zero.
     */
    public void stop(String owner, boolean resetSteer)
    {
        tracer.traceDebug(moduleName, "owner=" + owner + ", resetSteer=" + resetSteer);
        if (validateOwnership(owner))
        {
            super.stop(owner);

            if (resetSteer)
            {
                setSteerAngle(0.0, false);
            }
        }
    }   //stop

    /**
     * This method stops the drive base. If steerNeutral is true, it also sets all steering angles to zero.
     *
     * @param resetSteer specifies true to set steering angle to zero.
     */
    public void stop(boolean resetSteer)
    {
        stop(null, resetSteer);
    }   //stop

    /**
     * This method stops the drive base and reset the steering angle to zero.
     */
    @Override
    public void stop()
    {
        stop(null, false);
    }   //stop

    /**
     * This method implements tank drive where leftPower controls the left motors and right power controls the right
     * motors. It will set the steering angle to zero, but note that it will take time for the steering angles to
     * reach zero. Since we do not wait for the steering angle to reach neutral, it is possible the drive base will
     * move diagonally initially. If this is undesirable, the caller should make sure steering angles are already at
     * zero before calling this method.
     *
     * @param owner      specifies the ID string of the caller for checking ownership, can be null if caller is not
     *                   ownership aware.
     * @param leftPower  specifies left power value.
     * @param rightPower specifies right power value.
     * @param inverted   specifies true to invert control (i.e. robot front becomes robot back).
     * @param driveTime  specifies the amount of time in seconds after which the drive base will stop.
     * @param event      specifies the event to signal when driveTime has expired, can be null if not provided.
     */
    @Override
    public void tankDrive(
        String owner, double leftPower, double rightPower, boolean inverted, double driveTime, TrcEvent event)
    {
        setSteerAngle(owner, 0.0, false);
        super.tankDrive(owner, leftPower, rightPower, inverted, driveTime, event);
    }   //tankDrive

    /**
     * This method implements holonomic drive where x controls how fast the robot will go in the x direction, and y
     * controls how fast the robot will go in the y direction. Rotation controls how fast the robot rotates and
     * gyroAngle specifies the heading the robot should maintain.
     *
     * @param owner     specifies the ID string of the caller for checking ownership, can be null if caller is not
     *                  ownership aware.
     * @param xPower    specifies the x power (forward positive).
     * @param yPower    specifies the y power (left positive).
     * @param turnPower specifies the rotating power (counter-clockwise positive).
     * @param gyroAngle specifies the gyro angle to maintain for field relative drive. DO NOT use this with inverted.
     * @param driveTime specifies the amount of time in seconds after which the drive base will stop.
     * @param event     specifies the event to signal when driveTime has expired, can be null if not provided.
     */
    @Override
    public void holonomicDrive(
        String owner, double xPower, double yPower, double turnPower, Double gyroAngle, double driveTime,
        TrcEvent event)
    {
        tracer.traceDebug(
            moduleName,
            "owner=" + owner +
            ", x=" + xPower +
            ", y=" + yPower +
            ", turn=" + turnPower +
            ", gyroAngle=" + gyroAngle +
            ", driveTime=" + driveTime +
            ", event=" + event);
        if (validateOwnership(owner))
        {
            if (gyroAngle == null && isGyroAssistEnabled())
            {
                turnPower += getGyroAssistPower(turnPower);
            }

            Rotation2d heading = gyroAngle != null? Rotation2d.fromDegrees(gyroAngle): Rotation2d.ZERO;
            if (isAntiTippingEnabled())
            {
                // Anti-tipping power is robot relative, make it relative to the same direction as xPower and yPower.
                Translation2d antiTippingPower =
                    new Translation2d(getAntiTippingPower(true), getAntiTippingPower(false)).rotateBy(heading);
                xPower += antiTippingPower.getX();
                yPower += antiTippingPower.getY();
            }

            double maxWheelVelocity = getMaxWheelVelocity();
            ChassisVelocities robotVelocity =
                new ChassisVelocities(
                    TrcUtil.clipRange(xPower) * maxWheelVelocity, TrcUtil.clipRange(yPower) * maxWheelVelocity,
                    Math.toRadians(TrcUtil.clipRange(turnPower) * maxTurnVelocity))
                .toRobotRelative(heading);

            // Compensate for the robot turning while it drives until the next call.
            double currTime = TrcTimer.getCurrentTime();
            if (prevDriveTimestamp != null)
            {
                double loopTime = Math.min(currTime - prevDriveTimestamp, MAX_DISCRETIZE_TIME);
                if (loopTime > MIN_DISCRETIZE_TIME)
                {
                    robotVelocity = robotVelocity.discretize(loopTime);
                }
            }
            prevDriveTimestamp = currTime;

            SwerveModuleVelocity[] moduleVelocities = kinematics.toSwerveModuleVelocities(robotVelocity);
            for (int i = 0; i < swerveModules.length; i++)
            {
                Rotation2d steerAngle = Rotation2d.fromDegrees(swerveModules[i].getSteerAngle());
                // These methods return the result, they don't change the object.
                moduleVelocities[i] = moduleVelocities[i].optimize(steerAngle);
                // A timed drive is commanded only once: nothing would raise the speed again as the wheels turn.
                if (driveTime == 0.0)
                {
                    moduleVelocities[i] = moduleVelocities[i].cosineScale(steerAngle);
                }
            }
            moduleVelocities = SwerveDriveKinematics.desaturateWheelVelocities(moduleVelocities, maxWheelVelocity);

            for (int i = 0; i < swerveModules.length; i++)
            {
                // The angle is already optimized, but a module with steering limits may still turn the other way.
                swerveModules[i].setSteerAngle(moduleVelocities[i].angle.getDegrees(), false);
                setWheelPower(
                    swerveModules[i].driveMotor,
                    moduleVelocities[i].velocity / maxWheelVelocity * swerveModules[i].getWheelDirection());
            }

            if (xPower == 0.0 && yPower == 0.0 && turnPower == 0.0)
            {
                // reset stall start time to zero if drive base is stopped.
                stallStartTime = 0.0;
            }
            setDriveTime(owner, driveTime, event);
        }
    }   //holonomicDrive

    /**
     * This method set all the wheels into an X configuration so that nobody can bump us out of position.
     *
     * @param owner specifies the ID string of the caller for checking ownership, can be null if caller is not
     *        ownership aware.
     */
    public void setXMode(String owner)
    {
        if (validateOwnership(owner))
        {
            stopDriveMotors();
            swerveModules[MotorIndex.FrontLeft.value].setSteerAngle(45.0);
            swerveModules[MotorIndex.FrontRight.value].setSteerAngle(-45.0);
            swerveModules[MotorIndex.BackLeft.value].setSteerAngle(-45.0);
            swerveModules[MotorIndex.BackRight.value].setSteerAngle(45.0);
        }
    }   //setXMode

    /**
     * This method turns the wheels into an X, so that it is hard to push the robot away, or ends it. While enabled, the
     * owner has exclusive access to the drive base.
     *
     * @param owner specifies the ID string of the caller for checking ownership, can be null if caller is not
     *        ownership aware.
     * @param enabled specifies true to enable X mode, false to disable.
     * @return true if the wheels are in X mode, false if it was disabled or somebody else owns the drive base.
     */
    public boolean setXModeEnabled(String owner, boolean enabled)
    {
        boolean xModeEnabled = false;

        if (enabled)
        {
            if (owner != null && !hasOwnership(owner) && acquireExclusiveAccess(owner))
            {
                xModeOwner = owner;
            }

            xModeEnabled = validateOwnership(owner);
            setXMode(owner);
        }
        else if (xModeOwner != null)
        {
            releaseExclusiveAccess(xModeOwner);
            xModeOwner = null;
        }

        return xModeEnabled;
    }   //setXModeEnabled

    /**
     * This method creates the object that reads the wheels of a swerve drive base for the wheel odometry.
     *
     * @return created object with the WPILib kinematics of the drive base in inches.
     */
    @Override
    protected TrcWheelOdometry.Wheels<?, ?> createWheels()
    {
        return new TrcWheelOdometry.Wheels<>(
            new OdometryKinematics(TrcWheelOdometry.getWheelLocations(wheelBaseWidth, wheelBaseLength)),
            this::readModulePositions, this::readModuleVelocities);
    }   //createWheels

    /**
     * This method reads the swerve module positions.
     *
     * @return module positions in inches.
     */
    private SwerveModulePosition[] readModulePositions()
    {
        SwerveModulePosition[] positions = new SwerveModulePosition[swerveModules.length];

        for (int i = 0; i < positions.length; i++)
        {
            positions[i] = new SwerveModulePosition(
                swerveModules[i].driveMotor.getPosition(), Rotation2d.fromDegrees(swerveModules[i].getSteerAngle()));
        }

        return positions;
    }   //readModulePositions

    /**
     * This method reads the swerve module velocities.
     *
     * @return module velocities in inches per second.
     */
    private SwerveModuleVelocity[] readModuleVelocities()
    {
        SwerveModuleVelocity[] velocities = new SwerveModuleVelocity[swerveModules.length];

        for (int i = 0; i < velocities.length; i++)
        {
            velocities[i] = new SwerveModuleVelocity(
                swerveModules[i].driveMotor.getVelocity(), Rotation2d.fromDegrees(swerveModules[i].getSteerAngle()));
        }

        return velocities;
    }   //readModuleVelocities

}   //class TrcSwerveDrive
