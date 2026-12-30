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

package trclib.drivebase;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.Kinematics;
import org.wpilib.math.kinematics.Odometry;

import java.util.function.Supplier;

import trclib.pathdrive.TrcPose2d;
import trclib.robotcore.TrcDbgTrace;
import trclib.sensor.TrcGyro;
import trclib.timer.TrcTimer;

/**
 * This class implements the odometry driver that tracks the robot with its drive wheels. It is a wrap of the WPILib
 * Odometry class, which calculates the pose from the wheel positions and the IMU heading. It also works without an IMU,
 * which WPILib doesn't. The drive motors must already be scaled to report their position in inches of wheel travel (see
 * TrcMotor.setPositionSensorScaleAndOffset).
 */
public class TrcWheelOdometry implements TrcDriveBaseOdometry
{
    private static final String moduleName = TrcWheelOdometry.class.getSimpleName();

    /**
     * This class describes the wheels of a drive base: the WPILib kinematics of its type and how to read the wheels.
     * The drive base creates it (see TrcDriveBase.createWheels).
     *
     * @param <P> specifies the WPILib type of the wheel positions.
     * @param <V> specifies the WPILib type of the wheel velocities.
     */
    public static class Wheels<P, V>
    {
        private final Kinematics<P, V, ?> kinematics;
        private final Supplier<P> wheelPositionReader;
        private final Supplier<V> wheelVelocityReader;

        /**
         * Constructor: Creates an instance of the object.
         *
         * @param kinematics specifies the WPILib kinematics with the wheel locations in inches.
         * @param wheelPositionReader specifies the method to read the wheel positions. A wheel position is the total
         *        distance in inches the wheel has rolled (and the steer angle of a swerve module), not where the wheel
         *        is on the field.
         * @param wheelVelocityReader specifies the method to read the wheel velocities in inches per second.
         */
        public Wheels(
            Kinematics<P, V, ?> kinematics, Supplier<P> wheelPositionReader, Supplier<V> wheelVelocityReader)
        {
            this.kinematics = kinematics;
            this.wheelPositionReader = wheelPositionReader;
            this.wheelVelocityReader = wheelVelocityReader;
        }   //Wheels

    }   //class Wheels

    /**
     * This class runs the WPILib odometry with the wheels of the drive base.
     *
     * @param <P> specifies the WPILib type of the wheel positions.
     * @param <V> specifies the WPILib type of the wheel velocities.
     */
    private static class WheelTracker<P, V>
    {
        private final Wheels<P, V> wheels;
        private final Kinematics<P, V, ?> kinematics;
        private final Odometry<P> wpiOdometry;
        private final TrcGyro imu;
        // Only used without an IMU: the heading in radians calculated from the wheels and the wheel positions it was
        // calculated with.
        private double wheelHeading = 0.0;
        private final P headingPositions;

        /**
         * Constructor: Creates an instance of the object.
         *
         * @param wheels specifies the wheels of the drive base.
         * @param imu specifies the IMU to get the heading from, null to calculate it from the wheels.
         */
        WheelTracker(Wheels<P, V> wheels, TrcGyro imu)
        {
            P positions = wheels.wheelPositionReader.get();

            this.wheels = wheels;
            this.kinematics = wheels.kinematics;
            this.imu = imu;
            this.headingPositions = kinematics.copy(positions);
            this.wpiOdometry = new Odometry<>(kinematics, readHeading(positions), positions, new Pose2d());
        }   //WheelTracker

        /**
         * This method reads the heading from the IMU. Without an IMU, it adds the turn calculated from the wheels,
         * because the WPILib odometry always needs a heading.
         *
         * @param positions specifies the current wheel positions.
         * @return current heading.
         */
        private Rotation2d readHeading(P positions)
        {
            if (imu != null) return Rotation2d.fromDegrees(imu.getZHeading().value);

            wheelHeading += kinematics.toTwist2d(headingPositions, positions).dtheta;
            kinematics.copyInto(positions, headingPositions);
            return Rotation2d.fromRadians(wheelHeading);
        }   //readHeading

        /**
         * This method reads the wheels and the IMU and updates the pose.
         *
         * @return updated pose in inches, null if a reading is bad. The next good one has all the movement since the
         *         last good one.
         */
        Pose2d updatePose()
        {
            P positions = wheels.wheelPositionReader.get();
            // One bad reading would ruin the pose for good. The movement between a reading and itself is zero, or not a
            // number if any wheel position in it is bad.
            Twist2d check = kinematics.toTwist2d(positions, positions);

            if (!Double.isFinite(check.dx + check.dy + check.dtheta) ||
                imu != null && !Double.isFinite(imu.getZHeading().value))
            {
                return null;
            }

            return wpiOdometry.update(readHeading(positions), positions);
        }   //updatePose

        /**
         * This method reads the wheels and the IMU and returns the velocity in the frame of the pose.
         *
         * @return velocity in inches per second and degrees per second.
         */
        TrcPose2d readVelocity()
        {
            // The wheels give the velocity in the robot frame, rotate it into the frame of the pose.
            ChassisVelocities velocities = kinematics.toChassisVelocities(wheels.wheelVelocityReader.get())
                .toFieldRelative(wpiOdometry.getPose().getRotation());

            return new TrcPose2d(
                velocities.vx, velocities.vy,
                imu != null? imu.getZRotationRate().value: Math.toDegrees(velocities.omega));
        }   //readVelocity

    }   //class WheelTracker

    // WPILib uses meters, but any unit works for odometry. Everything here is in inches.
    private final TrcDbgTrace tracer;
    private final WheelTracker<?, ?> wheelTracker;
    private Pose2d pose = new Pose2d();
    private TrcPose2d velocity = new TrcPose2d();
    // Time since when the wheel or IMU readings are bad, null if they are good.
    private Double badReadingStartTime = null;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param driveBase specifies the drive base with the wheels.
     * @param imu specifies the IMU to get the heading from. If null, the heading is calculated from the wheels, which
     *        is less accurate because they slip when turning.
     */
    public TrcWheelOdometry(TrcDriveBase driveBase, TrcGyro imu)
    {
        this.tracer = new TrcDbgTrace();
        this.wheelTracker = new WheelTracker<>(driveBase.createWheels(), imu);
    }   //TrcWheelOdometry

    /**
     * This method returns the wheel locations of a 4-wheel drive base in the order of MotorIndex.
     *
     * @param wheelBaseWidth specifies the distance between the left and right wheels in inches.
     * @param wheelBaseLength specifies the distance between the front and back wheels in inches.
     * @return wheel locations in inches from the robot center, X forward and Y left.
     */
    public static Translation2d[] getWheelLocations(double wheelBaseWidth, double wheelBaseLength)
    {
        checkDimension("wheelBaseWidth", wheelBaseWidth);
        checkDimension("wheelBaseLength", wheelBaseLength);
        double x = wheelBaseLength / 2.0;
        double y = wheelBaseWidth / 2.0;

        return new Translation2d[]
        {
            new Translation2d(x, y), new Translation2d(x, -y), new Translation2d(-x, y), new Translation2d(-x, -y)
        };
    }   //getWheelLocations

    /**
     * This method checks a drive base dimension. Without it, a missing one would give a wrong heading or no pose.
     *
     * @param name specifies the name of the dimension.
     * @param value specifies the value in inches.
     */
    static void checkDimension(String name, double value)
    {
        if (value <= 0.0)
        {
            throw new IllegalArgumentException("Wheel odometry needs " + name + " (value=" + value + ").");
        }
    }   //checkDimension

    //
    // Implements TrcDriveBaseOdometry interface.
    //

    /**
     * This method reads the wheels and the IMU and updates the pose and the velocity.
     */
    @Override
    public synchronized void updateCache()
    {
        Pose2d newPose = wheelTracker.updatePose();

        if (newPose != null)
        {
            pose = newPose;
            if (badReadingStartTime != null)
            {
                tracer.traceWarn(
                    moduleName, "Wheel and IMU readings are good again after %.3f sec.",
                    TrcTimer.getCurrentTime() - badReadingStartTime);
                badReadingStartTime = null;
            }
        }
        else if (badReadingStartTime == null)
        {
            // Only report the first one, a failed encoder or IMU would flood the Driver Station.
            badReadingStartTime = TrcTimer.getCurrentTime();
            tracer.traceErr(moduleName, "Bad wheel or IMU reading, keep the pose (%s).", pose);
        }
        velocity = wheelTracker.readVelocity();
        tracer.traceDebug(moduleName, "pose=%s (inches), vel=%s", pose, velocity);
    }   //updateCache

    /**
     * This method returns the pose tracked by the wheels, starting at zero.
     *
     * @return pose in inches and degrees.
     */
    @Override
    public synchronized TrcPose2d getPosition()
    {
        return new TrcPose2d(pose.getX(), pose.getY(), pose.getRotation().getDegrees());
    }   //getPosition

    /**
     * This method returns the robot velocity in the frame of the pose.
     *
     * @return robot velocity in inches per second and degrees per second.
     */
    @Override
    public synchronized TrcPose2d getVelocity()
    {
        return velocity.clone();
    }   //getVelocity

}   //class TrcWheelOdometry
