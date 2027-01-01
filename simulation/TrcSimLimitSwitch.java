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

import trclib.sensor.TrcDigitalInput;

/**
 * This class simulates a limit switch mounted at a hard stop of a simulated mechanism.
 */
public class TrcSimLimitSwitch extends TrcDigitalInput
{
    private final TrcSimMechanism mechanism;
    private final boolean upperLimit;
    private final boolean inverted;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param instanceName specifies the instance name.
     * @param mechanism specifies the mechanism the limit switch is mounted on.
     * @param upperLimit specifies true if the switch is at the upper hard stop, false if at the lower one.
     * @param inverted specifies true if the input reads false when the switch is pressed, as setInverted would be
     *        told.
     */
    public TrcSimLimitSwitch(String instanceName, TrcSimMechanism mechanism, boolean upperLimit, boolean inverted)
    {
        super(instanceName);
        this.mechanism = mechanism;
        this.upperLimit = upperLimit;
        this.inverted = inverted;
    }   //TrcSimLimitSwitch

    //
    // Implements TrcDigitalInput abstract methods.
    //

    /**
     * This method returns the state of the input, as it is wired.
     *
     * @return true if the input is high, false otherwise.
     */
    @Override
    public boolean getInputState()
    {
        return inverted ^ (upperLimit? mechanism.isAtUpperLimit(): mechanism.isAtLowerLimit());
    }   //getInputState

}   //class TrcSimLimitSwitch
