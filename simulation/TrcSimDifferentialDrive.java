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

import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.kinematics.DifferentialDriveKinematics;

/**
 * This class simulates how a differential drive robot moves (see TrcSimDriveBase): the difference between the left and
 * the right wheels turns it. The wheels of a real robot slip sideways when it turns, so a real robot turns less far
 * than this one.
 */
public class TrcSimDifferentialDrive extends TrcSimDriveBase
{
    private final DifferentialDriveKinematics kinematics;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param driveMechanisms specifies the wheels, alternating left and right (e.g. front left, front right, back left
     *        and back right). Their position is in inches the wheel has rolled (see TrcSimMechanism.createDriveWheel).
     * @param wheelBaseWidth specifies the distance between the left and right wheels in inches.
     */
    public TrcSimDifferentialDrive(TrcSimMechanism[] driveMechanisms, double wheelBaseWidth)
    {
        super(driveMechanisms);
        if (driveMechanisms.length == 0 || driveMechanisms.length%2 != 0)
        {
            throw new IllegalArgumentException("Must have the same number of left and right wheels.");
        }

        this.kinematics = new DifferentialDriveKinematics(wheelBaseWidth);
    }   //TrcSimDifferentialDrive

    /**
     * This method calculates how the wheels have moved the robot in one step. The wheels of one side are geared
     * together on a real robot. Here, the robot moves by the average of each side.
     *
     * @param wheelMovements specifies how far each wheel has rolled in inches, in the order of the drive mechanisms.
     * @return robot movement in inches and radians.
     */
    @Override
    protected Twist2d getRobotMovement(double[] wheelMovements)
    {
        double left = 0.0, right = 0.0;

        for (int i = 0; i < wheelMovements.length; i += 2)
        {
            left += wheelMovements[i];
            right += wheelMovements[i + 1];
        }

        int wheelsPerSide = wheelMovements.length/2;
        return kinematics.toTwist2d(left/wheelsPerSide, right/wheelsPerSide);
    }   //getRobotMovement

}   //class TrcSimDifferentialDrive
