/*
 * Copyright (c) 2020 Titan Robotics Club (http://www.titanrobotics.com)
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

package trclib.command;

import java.util.Locale;

import trclib.drivebase.TrcDriveBase;
import trclib.drivebase.TrcSwerveDrive;
import trclib.driverio.TrcDashboard;
import trclib.motor.TrcMotor;
import trclib.robotcore.TrcCommand;
import trclib.robotcore.TrcEvent;
import trclib.robotcore.TrcStateMachine;
import trclib.timer.TrcTimer;

/**
 * This class implements the drive base motors test. This test will spin each of the drive base motors at the
 * specified drive power for the specified period of time.
 */
public class CmdDriveMotorsTest extends TrcCommand
{
    private enum State
    {
        START,
        DONE
    }   //enum State

    private final TrcDashboard dashboard = TrcDashboard.getInstance();
    private final TrcDriveBase driveBase;
    private final TrcMotor[] motors;
    private final double driveTime;
    private final double drivePower;
    private final TrcEvent event;
    private final TrcTimer timer;
    private final TrcStateMachine<State> sm;
    private int motorIndex;

    /**
     * Constructor: Create an instance of the object.
     *
     * @param instanceName specifies the instance name.
     * @param driveBase specifies the drive base object.
     * @param motors specifies the array of motors on the drive base.
     * @param driveTime specifies the amount of drive time in seconds.
     * @param drivePower specifies the motor power.
     */
    public CmdDriveMotorsTest(
        String instanceName, TrcDriveBase driveBase, TrcMotor[] motors, double driveTime, double drivePower)
    {
        super(instanceName);
        this.driveBase = driveBase;
        this.motors = motors;
        this.driveTime = driveTime;
        this.drivePower = drivePower;
        event = new TrcEvent(instanceName);
        timer = new TrcTimer(instanceName);
        sm = new TrcStateMachine<>(instanceName);
        motorIndex = 0;
    }   //CmdDriveMotorsTest

    //
    // Implements the TrcCommand abstract methods.
    //

    /**
     * This method is called by start to set up the command to run from the beginning.
     */
    @Override
    protected void startCommand()
    {
        motorIndex = 0;
        sm.start(State.START);
    }   //startCommand

    /**
     * This method is called when the command is completed or canceled to stop it.
     *
     * @param completed specifies true if the command completed, false if it was canceled.
     */
    @Override
    protected void stopCommand(boolean completed)
    {
        timer.cancel();
        stopAllWheels();
        sm.stop();
    }   //stopCommand

    /**
     * This method is called periodically on the main robot thread to run the command sequence.
     *
     * @param elapsedTime specifies the elapsed time in seconds since the start of the robot mode.
     * @return true if the command sequence is completed, false otherwise.
     */
    @Override
    protected boolean runCmdTask(double elapsedTime)
    {
        State state = sm.checkReadyAndGetState();

        if (state == null)
        {
            dashboard.displayPrintf(1, "State: disabled or waiting...");
        }
        else
        {
            StringBuilder msg = new StringBuilder("Enc:");

            for (TrcMotor motor : motors)
            {
                msg.append(String.format(Locale.US, " %s=%6.2f", motor, motor.getPosition()));
            }
            dashboard.displayPrintf(1, "Motors Test: state=" + state + ", index=" + motorIndex);
            dashboard.displayPrintf(2, msg.toString());

            tracer.tracePreStateInfo(sm.toString(), state);
            switch (state)
            {
                case START:
                    if (driveBase instanceof TrcSwerveDrive)
                    {
                        // Point all wheels absolute forward.
                        ((TrcSwerveDrive) driveBase).setSteerAngle(0.0, false);
                    }
                    //
                    // Spin a wheel at drivePower for driveTime seconds.
                    //
                    for (int i = 0; i < motors.length; i++)
                    {
                        if (motors[i] != null)
                        {
                            if (i == motorIndex)
                            {
                                motors[i].setPower(drivePower);
                            }
                            else
                            {
                                motors[i].setPower(0.0);
                            }
                        }
                    }
                    motorIndex++;
                    timer.set(driveTime, event);
                    sm.waitForEvents(motorIndex < motors.length ? State.START : State.DONE, event);
                    break;

                case DONE:
                    //
                    // We are done (stopCommand stops all wheels).
                    //
                    sm.stop();
                    break;
            }
        }

        return !sm.isEnabled();
    }   //runCmdTask

    /**
     * This method stops all motors on the drive base.
     */
    private void stopAllWheels()
    {
        for (TrcMotor motor: motors)
        {
            motor.setPower(0.0);
        }
    }   //stopAllWheels

}   //class CmdDriveMotorsTest
