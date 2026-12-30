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

import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.kinematics.MecanumDriveKinematics;
import org.wpilib.math.kinematics.MecanumDriveWheelPositions;

/**
 * This class simulates how a mecanum robot moves (see TrcSimDriveBase). The rollers of real mecanum wheels slip, mostly
 * when the robot strafes, so a real robot strafes less far than this one.
 */
public class TrcSimMecanumDrive extends TrcSimDriveBase
{
    private final MecanumDriveKinematics kinematics;

    /**
     * Constructor: Creates an instance of the object. Both arrays are in the order front left, front right, back left
     * and back right.
     *
     * @param driveMechanisms specifies the wheels, their position is in inches the wheel has rolled (see
     *        TrcSimMechanism.createDriveWheel).
     * @param wheelLocations specifies the wheel locations in inches from the robot center, X forward and Y left.
     */
    public TrcSimMecanumDrive(TrcSimMechanism[] driveMechanisms, Translation2d... wheelLocations)
    {
        super(driveMechanisms);
        if (driveMechanisms.length != 4 || wheelLocations.length != 4)
        {
            throw new IllegalArgumentException("A mecanum drive base must have 4 wheels.");
        }

        this.kinematics = new MecanumDriveKinematics(
            wheelLocations[0], wheelLocations[1], wheelLocations[2], wheelLocations[3]);
    }   //TrcSimMecanumDrive

    /**
     * This method calculates how the wheels have moved the robot in one step.
     *
     * @param wheelMovements specifies how far each wheel has rolled in inches, in the order of the drive mechanisms.
     * @return robot movement in inches and radians.
     */
    @Override
    protected Twist2d getRobotMovement(double[] wheelMovements)
    {
        return kinematics.toTwist2d(
            new MecanumDriveWheelPositions(
                wheelMovements[0], wheelMovements[1], wheelMovements[2], wheelMovements[3]));
    }   //getRobotMovement

}   //class TrcSimMecanumDrive
