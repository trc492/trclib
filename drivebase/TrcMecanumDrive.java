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

import org.wpilib.drive.MecanumDrive;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.MecanumDriveKinematics;
import org.wpilib.math.kinematics.MecanumDriveWheelPositions;
import org.wpilib.math.kinematics.MecanumDriveWheelVelocities;

import trclib.robotcore.TrcEvent;
import trclib.motor.TrcMotor;
import trclib.dataprocessor.TrcUtil;

/**
 * This class implements a platform independent mecanum drive base. A mecanum drive base consists of 4 motor driven
 * wheels. It extends the TrcDifferentialDrive class so it inherits all its methods and features.
 */
public class TrcMecanumDrive extends TrcDifferentialDrive
{
    private final String moduleName = getClass().getSimpleName();
    private final double wheelBaseLength;

    /**
     * Constructor: Creates an instance of the 4-wheel mecanum drive base.
     *
     * @param wheelBaseWidth specifies the distance between the left and right wheels in inches.
     * @param wheelBaseLength specifies the distance between the front and back wheels in inches.
     * @param flMotor specifies the front left motor of the drive base.
     * @param frMotor specifies the front right motor of the drive base.
     * @param blMotor specifies the back left motor of the drive base.
     * @param brMotor specifies the back right motor of the drive base.
     */
    public TrcMecanumDrive(
        double wheelBaseWidth, double wheelBaseLength,
        TrcMotor flMotor, TrcMotor frMotor, TrcMotor blMotor, TrcMotor brMotor)
    {
        super(wheelBaseWidth, flMotor, frMotor, blMotor, brMotor);
        this.wheelBaseLength = wheelBaseLength;
    }   //TrcMecanumDrive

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
            ",x=" + xPower +
            ",y=" + yPower +
            ",turn=" + turnPower +
            ",angle=" + gyroAngle +
            ",driveTime=" + driveTime +
            ",event=" + event);
        if (validateOwnership(owner))
        {
            xPower = TrcUtil.clipRange(xPower);
            yPower = TrcUtil.clipRange(yPower);
            turnPower = TrcUtil.clipRange(turnPower);

            Rotation2d heading = gyroAngle != null? Rotation2d.fromDegrees(gyroAngle): Rotation2d.ZERO;

            if (gyroAngle == null && isGyroAssistEnabled())
            {
                turnPower += getGyroAssistPower(turnPower);
            }

            if (isAntiTippingEnabled())
            {
                // Anti-tipping power is robot relative, make it relative to the same direction as xPower and yPower.
                Translation2d antiTippingPower =
                    new Translation2d(getAntiTippingPower(true), getAntiTippingPower(false)).rotateBy(heading);
                xPower += antiTippingPower.getX();
                yPower += antiTippingPower.getY();
            }

            MecanumDrive.WheelVelocities wheelPowers =
                MecanumDrive.driveCartesianIK(xPower, yPower, turnPower, heading);
            setWheelPower(motors[MotorIndex.FrontLeft.value], wheelPowers.frontLeft);
            setWheelPower(motors[MotorIndex.FrontRight.value], wheelPowers.frontRight);
            setWheelPower(motors[MotorIndex.BackLeft.value], wheelPowers.rearLeft);
            setWheelPower(motors[MotorIndex.BackRight.value], wheelPowers.rearRight);
            setDriveTime(owner, driveTime, event);

            if (xPower == 0.0 && yPower == 0.0 && turnPower == 0.0)
            {
                // reset stall start time to zero if drive base is stopped.
                stallStartTime = 0.0;
            }
        }
    }   //holonomicDrive

    /**
     * This method creates the object that reads the wheels of a mecanum drive base for the wheel odometry.
     *
     * @return created object with the WPILib kinematics of the drive base in inches.
     */
    @Override
    protected TrcWheelOdometry.Wheels<?, ?> createWheels()
    {
        Translation2d[] locations = TrcWheelOdometry.getWheelLocations(wheelBaseWidth, wheelBaseLength);
        TrcMotor fl = motors[MotorIndex.FrontLeft.value];
        TrcMotor fr = motors[MotorIndex.FrontRight.value];
        TrcMotor bl = motors[MotorIndex.BackLeft.value];
        TrcMotor br = motors[MotorIndex.BackRight.value];

        return new TrcWheelOdometry.Wheels<>(
            new MecanumDriveKinematics(locations[0], locations[1], locations[2], locations[3]),
            () -> new MecanumDriveWheelPositions(
                fl.getPosition(), fr.getPosition(), bl.getPosition(), br.getPosition()),
            () -> new MecanumDriveWheelVelocities(
                fl.getVelocity(), fr.getVelocity(), bl.getVelocity(), br.getVelocity()));
    }   //createWheels

}   //class TrcMecanumDrive
