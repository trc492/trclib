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

import trclib.sensor.TrcGyro;
import trclib.timer.TrcTimer;

/**
 * This class simulates the gyro of a robot with a simulated drive base (TrcSimSwerveDrive). The heading is
 * counter-clockwise positive and not limited to one turn. It is exact, a real gyro drifts a little. The robot is always
 * level.
 */
public class TrcSimGyro extends TrcGyro
{
    /**
     * Constructor: Creates an instance of the object. The drive base may be created later, the heading is 0 until then.
     *
     * @param instanceName specifies the instance name.
     */
    public TrcSimGyro(String instanceName)
    {
        super(instanceName, 3, GYRO_HAS_X_AXIS | GYRO_HAS_Y_AXIS | GYRO_HAS_Z_AXIS, null);
    }   //TrcSimGyro

    //
    // Implements TrcGyro abstract methods.
    //

    /**
     * This method returns the raw data of the specified type for the x-axis, which is always 0.
     *
     * @param dataType specifies the data type.
     * @return raw data of the specified type for the x-axis.
     */
    @Override
    public SensorData<Double> getRawXData(DataType dataType)
    {
        return new SensorData<>(TrcTimer.getCurrentTime(), 0.0);
    }   //getRawXData

    /**
     * This method returns the raw data of the specified type for the y-axis, which is always 0.
     *
     * @param dataType specifies the data type.
     * @return raw data of the specified type for the y-axis.
     */
    @Override
    public SensorData<Double> getRawYData(DataType dataType)
    {
        return new SensorData<>(TrcTimer.getCurrentTime(), 0.0);
    }   //getRawYData

    /**
     * This method returns the raw data of the specified type for the z-axis.
     *
     * @param dataType specifies the data type.
     * @return heading in degrees or rotation rate in degrees per second.
     */
    @Override
    public SensorData<Double> getRawZData(DataType dataType)
    {
        TrcSimSwerveDrive driveBase = TrcSimulator.getDriveBase();
        double value =
            driveBase == null? 0.0:
            dataType == DataType.HEADING? driveBase.getHeading(): driveBase.getTurnRate();

        return new SensorData<>(TrcTimer.getCurrentTime(), value);
    }   //getRawZData

}   //class TrcSimGyro
