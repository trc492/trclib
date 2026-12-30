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

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;

/**
 * This class simulates how a swerve robot moves (see TrcSimDriveBase): its wheels roll in the direction they are
 * steered. The steering is also simulated mechanisms (TrcSimMechanism), driven by the simulated steer motors.
 */
public class TrcSimSwerveDrive extends TrcSimDriveBase
{
    private final TrcSimMechanism[] steerMechanisms;
    private final SwerveDriveKinematics kinematics;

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
        super(driveMechanisms);
        if (driveMechanisms.length != wheelLocations.length || steerMechanisms.length != wheelLocations.length)
        {
            throw new IllegalArgumentException(
                "Must have the same number of drive mechanisms, steer mechanisms and wheel locations.");
        }

        this.steerMechanisms = steerMechanisms;
        this.kinematics = new SwerveDriveKinematics(wheelLocations);
    }   //TrcSimSwerveDrive

    /**
     * This method calculates how the wheels have moved the robot in one step.
     *
     * @param wheelMovements specifies how far each wheel has rolled in inches, in the order of the drive mechanisms.
     * @return robot movement in inches and radians.
     */
    @Override
    protected Twist2d getRobotMovement(double[] wheelMovements)
    {
        SwerveModulePosition[] moduleMovements = new SwerveModulePosition[wheelMovements.length];

        for (int i = 0; i < moduleMovements.length; i++)
        {
            moduleMovements[i] = new SwerveModulePosition(
                wheelMovements[i], Rotation2d.fromDegrees(steerMechanisms[i].getCurrentPosition()));
        }

        return kinematics.toTwist2d(moduleMovements);
    }   //getRobotMovement

}   //class TrcSimSwerveDrive
