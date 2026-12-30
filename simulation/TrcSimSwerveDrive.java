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

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;

import trclib.pathdrive.TrcPose2d;

/**
 * This class simulates how a swerve robot moves. Its wheels are simulated mechanisms (TrcSimMechanism) driven by the
 * simulated drive and steer motors. In every simulation step, it moves the robot by how much the wheels have rolled in
 * the direction they are steered. Give it to TrcSimulator.setDriveBase after creating it.
 * <p>
 * The wheels never slip, and the robot doesn't hit anything: there are no field walls, field elements or other robots.
 */
public class TrcSimSwerveDrive
{
    private final TrcSimMechanism[] driveMechanisms;
    private final TrcSimMechanism[] steerMechanisms;
    private final SwerveDriveKinematics kinematics;
    // The states are guarded by TrcSimulator.simLock.
    private final double[] prevDrivePositions;
    private Pose2d pose = new Pose2d();
    // The heading of a Pose2d is limited to one turn.
    private double heading = 0.0;       //in degrees
    private double turnRate = 0.0;      //in degrees per second

    /**
     * Constructor: Creates an instance of the object. The arrays have one entry for each swerve module, in the same
     * order.
     *
     * @param driveMechanisms specifies the wheels, their position is in inches the wheel has rolled (see
     *        TrcSimMechanism.createDriveWheel).
     * @param steerMechanisms specifies the steering of the wheels, their position is in degrees, 0 points forward and
     *        counter-clockwise is positive.
     * @param wheelLocations specifies the wheel locations in inches from the robot center, X forward and Y left.
     */
    public TrcSimSwerveDrive(
        TrcSimMechanism[] driveMechanisms, TrcSimMechanism[] steerMechanisms, Translation2d... wheelLocations)
    {
        if (driveMechanisms.length != wheelLocations.length || steerMechanisms.length != wheelLocations.length)
        {
            throw new IllegalArgumentException(
                "Must have the same number of drive mechanisms, steer mechanisms and wheel locations.");
        }

        this.driveMechanisms = driveMechanisms;
        this.steerMechanisms = steerMechanisms;
        this.kinematics = new SwerveDriveKinematics(wheelLocations);
        prevDrivePositions = new double[driveMechanisms.length];
        for (int i = 0; i < prevDrivePositions.length; i++)
        {
            prevDrivePositions[i] = driveMechanisms[i].getPosition();
        }
    }   //TrcSimSwerveDrive

    /**
     * This method moves the robot by hand, e.g. to its start position.
     *
     * @param pose specifies the robot pose in inches and degrees.
     */
    public void setPose(TrcPose2d pose)
    {
        synchronized (TrcSimulator.simLock)
        {
            TrcSimulator.update();
            this.pose = new Pose2d(pose.x, pose.y, Rotation2d.fromDegrees(pose.angle));
        }
    }   //setPose

    /**
     * This method returns where the robot really is, not where its odometry thinks it is.
     *
     * @return robot pose in inches and degrees.
     */
    public TrcPose2d getPose()
    {
        synchronized (TrcSimulator.simLock)
        {
            TrcSimulator.update();
            return new TrcPose2d(pose.getX(), pose.getY(), pose.getRotation().getDegrees());
        }
    }   //getPose

    /**
     * This method returns how much the robot has turned since it was created. Moving it by hand doesn't change it.
     *
     * @return heading in degrees, counter-clockwise positive, not limited to one turn.
     */
    public double getHeading()
    {
        synchronized (TrcSimulator.simLock)
        {
            TrcSimulator.update();
            return heading;
        }
    }   //getHeading

    /**
     * This method returns how fast the robot turns.
     *
     * @return turn rate in degrees per second, counter-clockwise positive.
     */
    public double getTurnRate()
    {
        synchronized (TrcSimulator.simLock)
        {
            TrcSimulator.update();
            return turnRate;
        }
    }   //getTurnRate

    /**
     * This method moves the robot for one step, after the wheels have moved. The caller must hold TrcSimulator.simLock.
     *
     * @param dt specifies the time of the step in seconds.
     */
    void step(double dt)
    {
        SwerveModulePosition[] wheelMovements = new SwerveModulePosition[driveMechanisms.length];

        for (int i = 0; i < wheelMovements.length; i++)
        {
            double position = driveMechanisms[i].getCurrentPosition();
            wheelMovements[i] = new SwerveModulePosition(
                position - prevDrivePositions[i], Rotation2d.fromDegrees(steerMechanisms[i].getCurrentPosition()));
            prevDrivePositions[i] = position;
        }
        Twist2d movement = kinematics.toTwist2d(wheelMovements);
        double turn = Math.toDegrees(movement.dtheta);
        pose = pose.plus(movement.exp());
        heading += turn;
        turnRate = turn/dt;
    }   //step

}   //class TrcSimSwerveDrive
