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

import trclib.robotcore.TrcEvent;
import trclib.sensor.TrcGyro;
import trclib.motor.TrcMotor;
import trclib.sensor.TrcOdometrySensor;
import trclib.dataprocessor.TrcUtil;
import trclib.timer.TrcTimer;

/**
 * This class implements a platform independent mecanum drive base. A mecanum drive base consists of 4 motor driven
 * wheels. It extends the TrcSimpleDrive class so it inherits all the SimpleDriveBase methods and features.
 */
public class TrcMecanumDrive extends TrcSimpleDrive
{
    private final String moduleName = getClass().getSimpleName();

    /**
     * Constructor: Create an instance of the 4-wheel mecanum drive base.
     *
     * @param gyro specifies the gyro. If none, it can be set to null.
     * @param flMotor specifies the front left motor of the drive base.
     * @param frMotor specifies the front right motor of the drive base.
     * @param blMotor specifies the back left motor of the drive base.
     * @param brMotor specifies the back right motor of the drive base.
     */
    public TrcMecanumDrive(TrcGyro gyro, TrcMotor flMotor, TrcMotor frMotor, TrcMotor blMotor, TrcMotor brMotor)
    {
        super(gyro, flMotor, frMotor, blMotor, brMotor);
    }   //TrcMecanumDrive

    /**
     * Constructor: Create an instance of the 4-wheel mecanum drive base.
     *
     * @param flMotor specifies the front left motor of the drive base.
     * @param frMotor specifies the front right motor of the drive base.
     * @param blMotor specifies the back left motor of the drive base.
     * @param brMotor specifies the back right motor of the drive base.
     */
    public TrcMecanumDrive(TrcMotor flMotor, TrcMotor frMotor, TrcMotor blMotor, TrcMotor brMotor)
    {
        super(null, frMotor, frMotor, blMotor, brMotor);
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

            // Field relative: rotate the field direction into the robot frame (by -gyroAngle).
            double cosA = Math.cos(Math.toRadians(gyroAngle != null? gyroAngle: 0.0));
            double sinA = Math.sin(Math.toRadians(gyroAngle != null? gyroAngle: 0.0));
            double x1 = xPower*cosA + yPower*sinA;
            double y1 = -xPower*sinA + yPower*cosA;

            if (gyroAngle == null && isGyroAssistEnabled())
            {
                turnPower += getGyroAssistPower(turnPower);
            }

            if (isAntiTippingEnabled())
            {
                x1 += getAntiTippingPower(true);
                y1 += getAntiTippingPower(false);
            }

            double maxMag = Math.max(Math.abs(x1), Math.abs(y1));
            if (maxMag > 1.0)
            {
                x1 /= maxMag;
                y1 /= maxMag;
            }

            double[] wheelPowers = new double[4];
            // x1 forward, y1 left, turnPower counter-clockwise.
            wheelPowers[MotorIndex.FrontLeft.value] = x1 - y1 - turnPower;
            wheelPowers[MotorIndex.FrontRight.value] = x1 + y1 + turnPower;
            wheelPowers[MotorIndex.BackLeft.value] = x1 + y1 - turnPower;
            wheelPowers[MotorIndex.BackRight.value] = x1 - y1 + turnPower;
            TrcUtil.normalizeInPlace(wheelPowers);

            TrcMotor motor;
            double wheelPower;
            boolean wheelsPowered = false;

            motor = motors[MotorIndex.FrontLeft.value];
            wheelPower = wheelPowers[MotorIndex.FrontLeft.value];
            setWheelPower(motor, wheelPower);
            if (wheelPower != 0.0) wheelsPowered = true;

            motor = motors[MotorIndex.FrontRight.value];
            wheelPower = wheelPowers[MotorIndex.FrontRight.value];
            setWheelPower(motor, wheelPower);
            if (wheelPower != 0.0) wheelsPowered = true;

            motor = motors[MotorIndex.BackLeft.value];
            wheelPower = wheelPowers[MotorIndex.BackLeft.value];
            setWheelPower(motor, wheelPower);
            if (wheelPower != 0.0) wheelsPowered = true;

            motor = motors[MotorIndex.BackRight.value];
            wheelPower = wheelPowers[MotorIndex.BackRight.value];
            setWheelPower(motor, wheelPower);
            if (wheelPower != 0.0) wheelsPowered = true;

            setDriveTime(owner, driveTime, event);

            if (!wheelsPowered)
            {
                // reset stall start time to zero if drive base is stopped.
                stallStartTime = 0.0;
            }
        }
    }   //holonomicDrive

    /**
     * This method is called periodically to calculate the delta between the previous and current motor odometries.
     *
     * @param prevOdometries specifies the previous motor odometries.
     * @param currOdometries specifies the current motor odometries.
     * @return an Odometry object describing the odometry changes since the last update.
     */
    @Override
    protected Odometry getOdometryDelta(
        TrcOdometrySensor.Odometry[] prevOdometries, TrcOdometrySensor.Odometry[] currOdometries)
    {
        //
        // Call super class to get X (forward) and turn data.
        //
        Odometry delta = super.getOdometryDelta(prevOdometries, currOdometries);

        // Strafing left: front right and back left wheels forward, front left and back right wheels backward.
        delta.position.y = yScale * TrcUtil.average(
            currOdometries[MotorIndex.FrontRight.value].currPos
            - prevOdometries[MotorIndex.FrontRight.value].currPos,
            currOdometries[MotorIndex.BackLeft.value].currPos
            - prevOdometries[MotorIndex.BackLeft.value].currPos,
            -(currOdometries[MotorIndex.FrontLeft.value].currPos
                - prevOdometries[MotorIndex.FrontLeft.value].currPos),
            -(currOdometries[MotorIndex.BackRight.value].currPos
                - prevOdometries[MotorIndex.BackRight.value].currPos));

        delta.velocity.y = yScale * TrcUtil.average(
            currOdometries[MotorIndex.FrontRight.value].velocity,
            currOdometries[MotorIndex.BackLeft.value].velocity,
            -currOdometries[MotorIndex.FrontLeft.value].velocity,
            -currOdometries[MotorIndex.BackRight.value].velocity);

        if (Math.abs(delta.velocity.y) > stallVelThreshold)
        {
            // reset stall start time to current time if drive base has movement.
            // Note: x movement is taken care of by the superclass TrcSimpleDrive.
            stallStartTime = TrcTimer.getCurrentTime();
        }

        return delta;
    }   //getOdometryDelta

}   //class TrcMecanumDrive
