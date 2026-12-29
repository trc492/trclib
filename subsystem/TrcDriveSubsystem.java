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

package trclib.subsystem;

import trclib.controller.TrcPidController;
import trclib.dataprocessor.TrcUtil;
import trclib.dataprocessor.TrcWarpSpace;
import trclib.drivebase.TrcDriveBase;
import trclib.drivebase.TrcDriveBase.DriveOrientation;
import trclib.drivebase.TrcSwerveDrive;
import trclib.robotcore.TrcDbgTrace;

/**
 * This class implements a platform independent drive base subsystem: what the driver can do with the drive base (see
 * ButtonAction and AnalogAction). It works with any type of drive base. The robot code extends it, creates the drive
 * base of its robot and calls setDriveBase in its constructor. Without a drive base, the actions do nothing.
 */
public abstract class TrcDriveSubsystem
    extends TrcSubsystem<TrcDriveSubsystem.ButtonAction, TrcDriveSubsystem.AnalogAction>
{
    /**
     * This enum specifies what a gamepad button can do with the drive base. "Set" actions run while the button is held,
     * the others run once when it is pressed.
     */
    public enum ButtonAction
    {
        // Toggle between field and robot oriented driving (see setDriveOrientation).
        ToggleDriveMode,
        // Make the current robot heading the "forward" of the driver in field oriented driving.
        ResetFieldForward,
        SetSlowDrive,
        // Swerve drive only: turn the wheels into an X until the driver moves a stick.
        XMode,
        // Turn the robot to face away from the driver, toward the driver, to the driver's left or right. It ends when
        // the robot gets there or the driver turns the robot.
        LockHeadingForward,
        LockHeadingBackward,
        LockHeadingLeft,
        LockHeadingRight
    }   //enum ButtonAction

    /**
     * This enum specifies what the sticks and the triggers of a gamepad can do with the drive base. The names tell the
     * order of the inputs. X and Y are the directions of the robot, not of the stick: X is forward, so it usually comes
     * from the Y axis of a stick.
     * <p>
     * A gamepad profile can only use one of them. If a profile is a copy of another one and uses a different action,
     * remove the copied action by registering it without analog controls.
     */
    public enum AnalogAction
    {
        // Inputs: power forward, left and turning counter-clockwise. Left is ignored if the drive base isn't holonomic.
        DriveXYTurn,
        // Inputs: power of the left and the right wheels.
        DriveLeftRightWheels
    }   //enum AnalogAction

    // Dashboard keys: the power scales can be changed on the dashboard. A change takes effect when SetSlowDrive starts
    // or ends.
    public static final String DBKEY_DRIVE_NORMAL_SCALE     = "TeleOp/DriveNormalScale";    //Number
    public static final String DBKEY_DRIVE_SLOW_SCALE       = "TeleOp/DriveSlowScale";      //Number
    public static final String DBKEY_TURN_NORMAL_SCALE      = "TeleOp/TurnNormalScale";     //Number
    public static final String DBKEY_TURN_SLOW_SCALE        = "TeleOp/TurnSlowScale";       //Number
    public static final String DBKEY_SHOW_DRIVE_POWER       = "TeleOp/ShowDrivePower";      //Boolean
    public static final String DBKEY_DRIVE_POWER            = "TeleOp/DrivePower";          //String

    public static final double DEF_DRIVE_NORMAL_SCALE       = 1.0;
    public static final double DEF_DRIVE_SLOW_SCALE         = 0.2;
    public static final double DEF_TURN_NORMAL_SCALE        = 0.75;
    public static final double DEF_TURN_SLOW_SCALE          = 0.2;

    private final TrcDbgTrace driveTracer = new TrcDbgTrace();
    private TrcDriveBase driveBase = null;
    // Same object as driveBase if it is a swerve drive, null if not. Only a swerve drive has X mode.
    private TrcSwerveDrive swerveDrive = null;
    private TrcPidController turnPidCtrl = null;
    private double turnTolerance = 0.0;
    private double turnPowerLimit = 1.0;
    private double driveScale = DEF_DRIVE_NORMAL_SCALE;
    private double turnScale = DEF_TURN_NORMAL_SCALE;
    private boolean xModeEnabled = false;
    // Field heading the robot is turning to, null if none.
    private Double lockedHeading = null;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param instanceName specifies the subsystem name.
     * @param needZeroCal specifies true if the subsystem needs zero calibration, false otherwise.
     */
    public TrcDriveSubsystem(String instanceName, boolean needZeroCal)
    {
        super(instanceName, needZeroCal, ButtonAction.class, AnalogAction.class);
    }   //TrcDriveSubsystem

    /**
     * This method sets the drive base the driver controls.
     *
     * @param driveBase specifies the drive base.
     * @param turnPidCtrl specifies the PID controller for locking the heading, null if the robot can't do it. Its set
     *        point must be absolute.
     * @param turnTolerance specifies the heading tolerance in degrees for locking the heading.
     * @param turnPowerLimit specifies the maximum turn power for locking the heading.
     */
    protected void setDriveBase(
        TrcDriveBase driveBase, TrcPidController turnPidCtrl, double turnTolerance, double turnPowerLimit)
    {
        this.driveBase = driveBase;
        this.swerveDrive = driveBase instanceof TrcSwerveDrive? (TrcSwerveDrive) driveBase: null;
        this.turnPidCtrl = turnPidCtrl;
        this.turnTolerance = turnTolerance;
        this.turnPowerLimit = turnPowerLimit;
        setSlowDrive(false);
    }   //setDriveBase

    /**
     * This method returns the field heading that faces away from the driver, for field oriented driving and locking the
     * heading. It depends on the alliance and the field frame of the robot code.
     *
     * @return field heading in degrees.
     */
    protected abstract double getDriverForwardHeading();

    /**
     * This method is called when the drive orientation was set. Override it to show the orientation to the driver (e.g.
     * with an LED).
     *
     * @param orientation specifies the drive orientation.
     */
    protected void onDriveOrientationSet(DriveOrientation orientation)
    {
    }   //onDriveOrientationSet

    /**
     * This method sets the drive orientation. A drive base that isn't holonomic is always robot oriented. In field
     * oriented driving, "forward" is away from the driver (see getDriverForwardHeading). If the field heading of the
     * robot isn't known (e.g. TeleOp without autonomous before it), "forward" is where the robot is facing now.
     *
     * @param orientation specifies the drive orientation.
     */
    public void setDriveOrientation(DriveOrientation orientation)
    {
        if (driveBase != null)
        {
            boolean fieldHeadingKnown = driveBase.isFieldHeadingKnown();

            if (orientation == DriveOrientation.Field && !driveBase.supportsHolonomicDrive())
            {
                orientation = DriveOrientation.Robot;
            }
            driveBase.setDriveOrientation(orientation, !fieldHeadingKnown);
            if (fieldHeadingKnown)
            {
                driveBase.setFieldForwardHeading(getDriverForwardHeading());
            }
            driveTracer.traceInfo(
                instanceName, ">>>>> DriveOrientation=" + orientation + ", fieldHeadingKnown=" + fieldHeadingKnown);
            onDriveOrientationSet(orientation);
        }
    }   //setDriveOrientation

    /**
     * This method sets the drive speed to slow or normal.
     *
     * @param slow specifies true for slow speed, false for normal speed.
     */
    public void setSlowDrive(boolean slow)
    {
        driveScale = slow?
            dashboard.getNumber(DBKEY_DRIVE_SLOW_SCALE, DEF_DRIVE_SLOW_SCALE):
            dashboard.getNumber(DBKEY_DRIVE_NORMAL_SCALE, DEF_DRIVE_NORMAL_SCALE);
        turnScale = slow?
            dashboard.getNumber(DBKEY_TURN_SLOW_SCALE, DEF_TURN_SLOW_SCALE):
            dashboard.getNumber(DBKEY_TURN_NORMAL_SCALE, DEF_TURN_NORMAL_SCALE);
    }   //setSlowDrive

    /**
     * This method starts turning the robot to a heading as seen by the driver.
     *
     * @param driverHeading specifies the heading in degrees, counter-clockwise positive: 0 faces away from the driver.
     */
    public void lockHeading(double driverHeading)
    {
        lockedHeading = getDriverForwardHeading() + driverHeading;
        driveTracer.traceInfo(instanceName, ">>>>> Lock heading to " + lockedHeading);
    }   //lockHeading

    /**
     * This method drives the robot as the driver commands. The controls of the driver call it on every slow loop.
     *
     * @param forward specifies the forward power (-1.0 to 1.0).
     * @param left specifies the left power (-1.0 to 1.0), ignored if the drive base isn't holonomic.
     * @param turn specifies the counter-clockwise turn power (-1.0 to 1.0).
     */
    private void drive(double forward, double left, double turn)
    {
        if (forward != 0.0 || left != 0.0 || turn != 0.0)
        {
            exitXMode();
        }
        // X mode holds the drive base until the driver moves a stick.
        if (xModeEnabled)
        {
            return;
        }

        if (turn != 0.0)
        {
            // The driver is turning the robot.
            lockedHeading = null;
        }

        // The corners of the stick are more than full power.
        double scale = driveScale/Math.max(1.0, TrcUtil.magnitude(forward, left));
        double xPower = forward*scale;
        double yPower = left*scale;
        double turnPower = lockedHeading != null? getLockedHeadingTurnPower(): turn*turnScale;
        Double gyroAngle = null;

        if (driveBase.supportsHolonomicDrive())
        {
            gyroAngle = driveBase.getDriveGyroAngle();
            driveBase.holonomicDrive(null, xPower, yPower, turnPower, gyroAngle);
        }
        else
        {
            driveBase.arcadeDrive(xPower, turnPower);
        }

        if (dashboard.getBoolean(DBKEY_SHOW_DRIVE_POWER, false))
        {
            dashboard.putString(
                DBKEY_DRIVE_POWER,
                String.format("x=%.2f, y=%.2f, rot=%.2f, gyroAngle=%.2f", xPower, yPower, turnPower, gyroAngle));
        }
    }   //drive

    /**
     * This method calculates the power to turn the robot to the locked heading. The heading is unlocked when the robot
     * gets there.
     *
     * @return turn power, 0.0 if the robot is there or there is no turn PID controller.
     */
    private double getLockedHeadingTurnPower()
    {
        double turnPower = 0.0;
        double currHeading = driveBase.getHeading();
        // The robot heading isn't limited to one turn, go to the closest one.
        double targetHeading = TrcWarpSpace.getOptimizedTarget(lockedHeading, currHeading, 360.0);

        if (turnPidCtrl != null && Math.abs(targetHeading - currHeading) > turnTolerance)
        {
            turnPower = TrcUtil.clipRange(turnPidCtrl.calculate(currHeading, targetHeading), turnPowerLimit);
            driveTracer.traceDebug(
                instanceName, "currHeading=%f, lockedHeading=%f, targetHeading=%f, turnPower=%f",
                currHeading, lockedHeading, targetHeading, turnPower);
        }
        else
        {
            lockedHeading = null;
        }

        return turnPower;
    }   //getLockedHeadingTurnPower

    /**
     * This method ends X mode and gives the drive base back.
     */
    private void exitXMode()
    {
        if (xModeEnabled)
        {
            swerveDrive.setXModeEnabled(instanceName, false);
            xModeEnabled = false;
        }
    }   //exitXMode

    //
    // Implements TrcSubsystem abstract methods.
    //

    /**
     * This method ends X mode and unlocks the heading. If the subclass overrides it to cancel more, it must call this
     * method first.
     */
    @Override
    public void cancel()
    {
        lockedHeading = null;
        exitXMode();
    }   //cancel

    /**
     * This method performs a button action.
     *
     * @param action specifies the button action to perform.
     * @param pressed specifies true to start the action, false to end it.
     */
    @Override
    public void subsystemAction(ButtonAction action, boolean pressed)
    {
        if (driveBase == null)
        {
            return;
        }

        switch (action)
        {
            case ToggleDriveMode:
                boolean toField = driveBase.getDriveOrientation() != DriveOrientation.Field;
                setDriveOrientation(toField? DriveOrientation.Field: DriveOrientation.Robot);
                break;

            case ResetFieldForward:
                driveBase.resetFieldForwardHeading();
                driveTracer.traceInfo(
                    instanceName, ">>>>> Reset field forward heading to " + driveBase.getHeading());
                break;

            case SetSlowDrive:
                setSlowDrive(pressed);
                break;

            case XMode:
                if (swerveDrive != null)
                {
                    // Refused if somebody else owns the drive base.
                    xModeEnabled = swerveDrive.setXModeEnabled(instanceName, true);
                    driveTracer.traceInfo(instanceName, ">>>>> XMode=" + xModeEnabled);
                }
                else
                {
                    driveTracer.traceWarn(instanceName, "Only a swerve drive has X mode.");
                }
                break;

            case LockHeadingForward:
                lockHeading(0.0);
                break;

            case LockHeadingBackward:
                lockHeading(180.0);
                break;

            case LockHeadingLeft:
                lockHeading(90.0);
                break;

            case LockHeadingRight:
                lockHeading(-90.0);
                break;
        }
    }   //subsystemAction

    /**
     * This method performs an analog action.
     *
     * @param action specifies the analog action to perform.
     * @param inputs specifies the values of the analog controls in the order described by the action.
     */
    @Override
    public void subsystemControl(AnalogAction action, double... inputs)
    {
        if (driveBase != null)
        {
            switch (action)
            {
                case DriveXYTurn:
                    drive(inputs[0], inputs[1], inputs[2]);
                    break;

                case DriveLeftRightWheels:
                    drive((inputs[0] + inputs[1])/2.0, 0.0, (inputs[1] - inputs[0])/2.0);
                    break;
            }
        }
    }   //subsystemControl

}   //class TrcDriveSubsystem
