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

import trclib.sensor.TrcEncoder;

/**
 * This class simulates an absolute encoder mounted on a simulated rotary mechanism (e.g. the steer encoder of a swerve
 * module). It counts rotations of the mechanism, and is not limited to one rotation.
 */
public class TrcSimEncoder implements TrcEncoder
{
    private final String instanceName;
    private final TrcSimMechanism mechanism;
    private final double unitsPerRotation;
    private final double mountOffset;
    private double resetOffset = 0.0;
    private boolean inverted = false;
    private double scale = 1.0;
    private double offset = 0.0;
    private double zeroOffset = 0.0;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param instanceName specifies the instance name.
     * @param mechanism specifies the mechanism the encoder is mounted on, its position must be in degrees.
     * @param mountOffset specifies the reading in rotations when the mechanism is at 0 degrees.
     */
    public TrcSimEncoder(String instanceName, TrcSimMechanism mechanism, double mountOffset)
    {
        this(instanceName, mechanism, 360.0, mountOffset);
    }   //TrcSimEncoder

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param instanceName specifies the instance name.
     * @param mechanism specifies the mechanism the encoder is mounted on.
     * @param unitsPerRotation specifies how far the mechanism moves in one turn of the encoder, in the unit of its
     *        position.
     * @param mountOffset specifies the reading in rotations when the mechanism is at position 0.
     */
    public TrcSimEncoder(
        String instanceName, TrcSimMechanism mechanism, double unitsPerRotation, double mountOffset)
    {
        this.instanceName = instanceName;
        this.mechanism = mechanism;
        this.unitsPerRotation = unitsPerRotation;
        this.mountOffset = mountOffset;
    }   //TrcSimEncoder

    /**
     * This method returns the instance name.
     *
     * @return instance name.
     */
    @Override
    public String toString()
    {
        return instanceName;
    }   //toString

    //
    // Implements TrcEncoder interface.
    //

    /**
     * This method resets the encoder position to the given position.
     *
     * @param position specifies the encoder position to be reset to in rotations.
     */
    @Override
    public void reset(double position)
    {
        resetOffset += position - getRawPosition();
    }   //reset

    /**
     * This method reads the raw encoder position.
     *
     * @return raw position of the encoder in rotations.
     */
    @Override
    public double getRawPosition()
    {
        return mechanism.getPosition()/unitsPerRotation + mountOffset + resetOffset;
    }   //getRawPosition

    /**
     * This method returns the encoder position adjusted by scale and offset.
     *
     * @return encoder position adjusted by scale and offset.
     */
    @Override
    public double getScaledPosition()
    {
        return (getRawPosition() - zeroOffset)*scale + offset;
    }   //getScaledPosition

    /**
     * This method reads the raw encoder velocity.
     *
     * @return raw encoder velocity in rotations per second.
     */
    @Override
    public double getRawVelocity()
    {
        return mechanism.getVelocity()/unitsPerRotation;
    }   //getRawVelocity

    /**
     * This method returns the encoder velocity adjusted by scale.
     *
     * @return encoder velocity adjusted by scale.
     */
    @Override
    public double getScaledVelocity()
    {
        return getRawVelocity()*scale;
    }   //getScaledVelocity

    /**
     * This method reverses the direction of the encoder. It is remembered but has no effect: the simulation assumes
     * that it matches the way the encoder is mounted.
     *
     * @param inverted specifies true to reverse the encoder direction, false otherwise.
     */
    @Override
    public void setInverted(boolean inverted)
    {
        this.inverted = inverted;
    }   //setInverted

    /**
     * This method checks if the encoder direction is inverted.
     *
     * @return true if encoder direction is reversed, false otherwise.
     */
    @Override
    public boolean isInverted()
    {
        return inverted;
    }   //isInverted

    /**
     * This method sets the encoder scale and offset.
     *
     * @param scale specifies the scale value.
     * @param offset specifies the offset value.
     * @param zeroOffset specifies the zero offset for absolute encoder.
     */
    @Override
    public void setScaleAndOffset(double scale, double offset, double zeroOffset)
    {
        this.scale = scale;
        this.offset = offset;
        this.zeroOffset = zeroOffset;
    }   //setScaleAndOffset

}   //class TrcSimEncoder
