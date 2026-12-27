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

package trclib.robotcore;

import org.wpilib.hardware.bus.CANPort;

/**
 * This class provides the default CAN bus and the conversion of CAN bus names for all CAN devices (e.g. motor
 * controllers, encoders, gyros, power and pneumatic modules). A CAN bus is specified by its name, e.g. "can_s0". The
 * platform sets its default CAN bus when the robot program starts, the robot code can override it.
 */
public class TrcCANBus
{
    private static volatile String defBusName = null;

    /**
     * This method sets the CAN bus used by CAN devices created without a CAN bus name. The vendor libraries have
     * different defaults, so the CAN device classes always tell them the bus. Call it before creating any CAN device:
     * it doesn't change the devices already created.
     *
     * @param busName specifies the name of the default CAN bus. It should be the name of a CAN port (see getCANPort),
     *        because some devices only accept a CAN port.
     */
    public static void setDefaultBusName(String busName)
    {
        if (busName == null)
        {
            throw new IllegalArgumentException("The default CAN bus name cannot be null.");
        }

        defBusName = busName;
    }   //setDefaultBusName

    /**
     * This method returns the name of the default CAN bus.
     *
     * @return default CAN bus name.
     * @throws IllegalStateException if the default CAN bus has not been set.
     */
    public static String getDefaultBusName()
    {
        String busName = defBusName;

        if (busName == null)
        {
            throw new IllegalStateException("The default CAN bus has not been set.");
        }

        return busName;
    }   //getDefaultBusName

    /**
     * This method returns the CAN port of the given CAN bus name.
     *
     * @param canBusName specifies the CAN bus name (e.g. "can_s0"), null for the default (getDefaultBusName).
     * @return CAN port.
     * @throws IllegalArgumentException if there is no such CAN port, e.g. the name of an external CAN bus adapter.
     */
    public static CANPort getCANPort(String canBusName)
    {
        String portName = canBusName != null? canBusName: getDefaultBusName();

        for (CANPort port: CANPort.values())
        {
            if (port.name().equalsIgnoreCase(portName))
            {
                return port;
            }
        }

        throw new IllegalArgumentException("\"" + portName + "\" is not a CAN port (e.g. can_s0).");
    }   //getCANPort

}   //class TrcCANBus
