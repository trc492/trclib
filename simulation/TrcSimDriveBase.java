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
import org.wpilib.math.geometry.Twist2d;

import trclib.pathdrive.TrcPose2d;

/**
 * This class simulates how a robot moves. Its wheels are simulated mechanisms (TrcSimMechanism) driven by the simulated
 * drive motors. In every simulation step, it moves the robot by how much the wheels have rolled. The subclass for each
 * type of drive base knows how the wheels move the robot. Give it to TrcSimulator.setDriveBase after creating it.
 * <p>
 * The wheels never slip, and the robot doesn't hit anything: there are no field walls, field elements or other robots.
 */
public abstract class TrcSimDriveBase
{
    private static final int GYRO_REPORT_PERIOD = 10;   //in steps of the simulation, as for Phoenix 6

    private final TrcSimMechanism[] driveMechanisms;
    // The states are guarded by TrcSimulator.simLock.
    private final double[] prevDrivePositions;
    // How far each wheel has rolled in the current step in inches.
    private final double[] wheelMovements;
    private Pose2d pose = new Pose2d();
    // The heading of a Pose2d is limited to one turn.
    private double heading = 0.0;       //in degrees
    private double turnRate = 0.0;      //in degrees per second
    // What the gyro last reported. It must be as old as the readings of the wheels, or the odometry drifts in turns.
    private double reportedHeading = 0.0;
    private double reportedTurnRate = 0.0;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param driveMechanisms specifies the wheels, their position is in inches the wheel has rolled (see
     *        TrcSimMechanism.createDriveWheel).
     */
    protected TrcSimDriveBase(TrcSimMechanism[] driveMechanisms)
    {
        this.driveMechanisms = driveMechanisms;
        prevDrivePositions = new double[driveMechanisms.length];
        wheelMovements = new double[driveMechanisms.length];
        for (int i = 0; i < prevDrivePositions.length; i++)
        {
            prevDrivePositions[i] = driveMechanisms[i].getPosition();
        }
    }   //TrcSimDriveBase

    /**
     * This method calculates how the wheels have moved the robot in one step. It is called while
     * TrcSimulator.simLock is held.
     *
     * @param wheelMovements specifies how far each wheel has rolled in inches, in the order of the drive mechanisms.
     * @return robot movement in inches and radians.
     */
    protected abstract Twist2d getRobotMovement(double[] wheelMovements);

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
     * This method returns how much the robot has turned since it was created, as last reported by its gyro. Moving it
     * by hand doesn't change it.
     *
     * @return heading in degrees, counter-clockwise positive, not limited to one turn.
     */
    public double getHeading()
    {
        synchronized (TrcSimulator.simLock)
        {
            TrcSimulator.update();
            return reportedHeading;
        }
    }   //getHeading

    /**
     * This method returns how fast the robot turns, as last reported by its gyro.
     *
     * @return turn rate in degrees per second, counter-clockwise positive.
     */
    public double getTurnRate()
    {
        synchronized (TrcSimulator.simLock)
        {
            TrcSimulator.update();
            return reportedTurnRate;
        }
    }   //getTurnRate

    /**
     * This method moves the robot for one step, after the wheels have moved. The caller must hold TrcSimulator.simLock.
     *
     * @param dt specifies the time of the step in seconds.
     */
    void step(double dt)
    {
        for (int i = 0; i < wheelMovements.length; i++)
        {
            double position = driveMechanisms[i].getCurrentPosition();
            wheelMovements[i] = position - prevDrivePositions[i];
            prevDrivePositions[i] = position;
        }
        Twist2d movement = getRobotMovement(wheelMovements);
        double turn = Math.toDegrees(movement.dtheta);
        pose = pose.plus(movement.exp());
        heading += turn;
        turnRate = turn/dt;
        if (TrcSimMotor.isReportStep(GYRO_REPORT_PERIOD))
        {
            reportedHeading = heading;
            reportedTurnRate = turnRate;
        }
    }   //step

}   //class TrcSimDriveBase
