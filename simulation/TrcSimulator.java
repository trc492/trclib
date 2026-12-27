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

import java.util.ArrayList;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleConsumer;

import trclib.timer.TrcTimer;

/**
 * This class runs the physics of all simulated motors (TrcSimMotor) and the battery that powers them.
 * <p>
 * The simulation has no thread of its own. It advances to the current time in fixed steps of 1 msec, the loop rate of a
 * typical smart motor controller, whenever somebody reads or commands a simulated motor, on any thread. So a reading is
 * always fresh, as with real hardware. The platform also calls update periodically, so that the simulation advances
 * when nobody reads the motors. It uses the TrcTimer time base, so it follows simulated time (e.g. paused or stepped).
 * <p>
 * Nothing here runs unless the robot code creates a simulated motor.
 */
public class TrcSimulator
{
    static final double STEP_TIME = 0.001;                  //in sec
    // Time that is not simulated if the program stopped for longer than this (e.g. at a breakpoint).
    private static final double MAX_CATCH_UP_TIME = 0.1;    //in sec
    // Same battery model as WPILib's BatterySim: a fully charged battery with its internal resistance.
    private static final double BATTERY_VOLTAGE = 12.0;     //in volts
    private static final double BATTERY_RESISTANCE = 0.02;  //in ohms
    // The battery voltage moves this fraction toward its new value in every step. It keeps the simulation stable: the
    // current depends on the voltage and the voltage on the current.
    private static final double BATTERY_FILTER = 0.05;

    // Guards all states of the simulation, including the ones of the motors and mechanisms.
    static final Object simLock = new Object();
    private static final ArrayList<TrcSimMotor> motors = new ArrayList<>();
    private static BooleanSupplier robotEnabled = null;
    private static DoubleConsumer batteryVoltageConsumer = null;
    private static double batteryVoltage = BATTERY_VOLTAGE;
    private static double simTime = 0.0;

    /**
     * Constructor: Creates an instance of the object. It is private because this class only has static methods.
     */
    private TrcSimulator()
    {
    }   //TrcSimulator

    /**
     * This method is called by the platform to connect the simulation to the platform's own simulation.
     *
     * @param robotEnabled specifies the method to call to check if the robot is enabled, null if always enabled. The
     *        motors have no power while the robot is disabled.
     * @param batteryVoltage specifies the method to call with the simulated battery voltage in volts, null if none. It
     *        is called on the thread that advances the simulation and must not access a simulated motor.
     */
    public static void setPlatformHooks(BooleanSupplier robotEnabled, DoubleConsumer batteryVoltage)
    {
        synchronized (simLock)
        {
            TrcSimulator.robotEnabled = robotEnabled;
            batteryVoltageConsumer = batteryVoltage;
        }
    }   //setPlatformHooks

    /**
     * This method removes all simulated motors and the platform hooks, and recharges the battery.
     */
    public static void shutdown()
    {
        synchronized (simLock)
        {
            motors.clear();
            robotEnabled = null;
            batteryVoltageConsumer = null;
            batteryVoltage = BATTERY_VOLTAGE;
        }
    }   //shutdown

    /**
     * This method returns the simulated battery voltage, which drops when the motors draw current.
     *
     * @return battery voltage in volts.
     */
    public static double getBatteryVoltage()
    {
        synchronized (simLock)
        {
            update();
            return batteryVoltage;
        }
    }   //getBatteryVoltage

    /**
     * This method advances the simulation to the current time.
     */
    public static void update()
    {
        synchronized (simLock)
        {
            double currTime = TrcTimer.getCurrentTime();

            if (motors.isEmpty() || currTime < simTime)
            {
                // Nothing to simulate, or the time base has changed.
                simTime = currTime;
            }
            else if (currTime - simTime >= STEP_TIME)
            {
                boolean enabled = robotEnabled == null || robotEnabled.getAsBoolean();

                simTime = Math.max(simTime, currTime - MAX_CATCH_UP_TIME);
                while (currTime - simTime >= STEP_TIME)
                {
                    step(enabled);
                    simTime += STEP_TIME;
                }

                if (batteryVoltageConsumer != null)
                {
                    batteryVoltageConsumer.accept(batteryVoltage);
                }
            }
        }
    }   //update

    /**
     * This method adds a motor to the simulation.
     *
     * @param motor specifies the motor to add.
     */
    static void addMotor(TrcSimMotor motor)
    {
        synchronized (simLock)
        {
            // Catch up first, so the new motor doesn't run for time before it existed.
            update();
            motors.add(motor);
        }
    }   //addMotor

    /**
     * This method runs one step of all motors, then calculates the battery voltage from the current they draw.
     *
     * @param enabled specifies true if the robot is enabled, false if disabled.
     */
    private static void step(boolean enabled)
    {
        double supplyCurrent = 0.0;

        for (int i = 0; i < motors.size(); i++)
        {
            supplyCurrent += motors.get(i).step(batteryVoltage, enabled);
        }

        double loadedVoltage = Math.max(BATTERY_VOLTAGE - Math.max(supplyCurrent, 0.0)*BATTERY_RESISTANCE, 0.0);
        batteryVoltage += (loadedVoltage - batteryVoltage)*BATTERY_FILTER;
    }   //step

}   //class TrcSimulator
