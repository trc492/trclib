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

package trclib.driverio;

import org.wpilib.driverstation.Gamepad;
import org.wpilib.driverstation.GenericHID.RumbleType;

import java.util.LinkedHashMap;

import trclib.dataprocessor.TrcUtil;
import trclib.robotcore.TrcDbgTrace;
import trclib.robotcore.TrcRobot;
import trclib.robotcore.TrcTaskMgr;
import trclib.timer.TrcTimer;

/**
 * This class is a wrap of the WPILib Gamepad, which reads any gamepad connected to the Driver Station. It adds button
 * events, deadband and exponent for the analog controls, a timed rumble, and profiles: a profile (TrcGamepadProfile)
 * connects the buttons and the sticks to the actions of the subsystems. A gamepad can have several profiles, and one
 * of them is selected: e.g. each driver has a profile, and a test in Test mode that uses the buttons differently (such
 * as tuning a subsystem) has its own.
 * <p>
 * How to use profiles:
 * <ol>
 * <li>Create the subsystems first, a profile looks for them when the actions are registered.</li>
 * <li>Create the profiles with createProfile and register the actions with them.</li>
 * <li>Select a profile with selectProfile, any time.</li>
 * <li>Call setControlsEnabled(true) when TeleOp starts and setControlsEnabled(false) when it stops.</li>
 * </ol>
 * All methods must be called on the main robot thread.
 */
public class TrcGamepad
{
    /**
     * This enum specifies different drive modes.
     */
    public enum DriveMode
    {
        Tank,
        Arcade,
        Holonomic
    }   //enum DriveMode

    /**
     * This enum specifies the gamepad buttons. A, B, X and Y are the bottom, right, left and top buttons, whatever is
     * printed on them. A gamepad may not have all of the buttons.
     * <p>
     * The PlayStation names (Cross, Circle, Square, Triangle, Share, Options) are aliases, so the code can use the
     * names printed on either gamepad. The Cross button is A, not X. Java doesn't allow aliases as switch cases.
     */
    public enum ButtonType
    {
        A(Gamepad.Button.FACE_DOWN, "Cross"),
        B(Gamepad.Button.FACE_RIGHT, "Circle"),
        X(Gamepad.Button.FACE_LEFT, "Square"),
        Y(Gamepad.Button.FACE_UP, "Triangle"),
        LeftBumper(Gamepad.Button.LEFT_BUMPER),
        RightBumper(Gamepad.Button.RIGHT_BUMPER),
        DpadUp(Gamepad.Button.DPAD_UP),
        DpadDown(Gamepad.Button.DPAD_DOWN),
        DpadLeft(Gamepad.Button.DPAD_LEFT),
        DpadRight(Gamepad.Button.DPAD_RIGHT),
        // Two D-pad buttons pressed together are reported as one of these instead.
        DpadUpLeft(null),
        DpadDownLeft(null),
        DpadUpRight(null),
        DpadDownRight(null),
        Back(Gamepad.Button.BACK, "Share"),
        Start(Gamepad.Button.START, "Options"),
        Guide(Gamepad.Button.GUIDE),
        LeftStickButton(Gamepad.Button.LEFT_STICK),
        RightStickButton(Gamepad.Button.RIGHT_STICK),
        LeftPaddle1(Gamepad.Button.LEFT_PADDLE_1),
        LeftPaddle2(Gamepad.Button.LEFT_PADDLE_2),
        RightPaddle1(Gamepad.Button.RIGHT_PADDLE_1),
        RightPaddle2(Gamepad.Button.RIGHT_PADDLE_2),
        // A trigger is also a button, pressed when it is pulled at least TRIGGER_BUTTON_THRESHOLD.
        LeftTriggerButton(null),
        RightTriggerButton(null);

        // PlayStation names of the same buttons.
        public static final ButtonType Cross = A;
        public static final ButtonType Circle = B;
        public static final ButtonType Square = X;
        public static final ButtonType Triangle = Y;
        public static final ButtonType Share = Back;
        public static final ButtonType Options = Start;

        private static final ButtonType[] allButtons = values();
        // Bit of the button in getButtons.
        public final int mask = 1 << ordinal();
        // Null if WPILib doesn't have it as a button.
        private final Gamepad.Button button;
        private final String displayName;

        /**
         * Constructor: Creates an instance of the enum type.
         *
         * @param button specifies the WPILib button, null if WPILib doesn't have it as a button.
         */
        ButtonType(Gamepad.Button button)
        {
            this.button = button;
            this.displayName = name();
        }   //ButtonType

        /**
         * Constructor: Creates an instance of the enum type.
         *
         * @param button specifies the WPILib button.
         * @param playStationName specifies the name of the button on a PlayStation gamepad.
         */
        ButtonType(Gamepad.Button button, String playStationName)
        {
            this.button = button;
            this.displayName = name() + "/" + playStationName;
        }   //ButtonType

        /**
         * This method returns the button name, with the PlayStation name if it is different (e.g. "A/Cross").
         *
         * @return button name.
         */
        @Override
        public String toString()
        {
            return displayName;
        }   //toString

    }   //enum ButtonType

    /**
     * This enum specifies the analog controls. Triggers is the right trigger minus the left trigger.
     */
    public enum AnalogType
    {
        LeftStickX,
        LeftStickY,
        RightStickX,
        RightStickY,
        LeftTrigger,
        RightTrigger,
        Triggers
    }   //enum AnalogType

    /**
     * This interface, if provided, will allow this class to do a notification callback when there are button
     * activities.
     */
    public interface ButtonEventHandler
    {
        /**
         * This method is called when button event is detected.
         *
         * @param buttonType specifies the button type that generates the event.
         * @param pressed specifies true if the button is pressed, false otherwise.
         */
        void buttonEvent(ButtonType buttonType, boolean pressed);

    }   //interface ButtonEventHandler

    private static final double DEF_DEADBAND_THRESHOLD = 0.15;
    private static final double TRIGGER_BUTTON_THRESHOLD = 0.5;
    private static final int DEF_EXPONENT = 2;

    public final TrcDbgTrace tracer;
    public final Gamepad gamepad;
    private final String instanceName;
    private final double deadbandThreshold;
    // Each rumble motor has its own timer, so they can run at the same time.
    private final TrcTimer[] rumbleTimers = new TrcTimer[RumbleType.values().length];
    private final LinkedHashMap<String, TrcGamepadProfile> profiles = new LinkedHashMap<>();
    private final TrcTaskMgr.TaskObject gamepadTaskObj;
    private int leftXSign = 1, leftYSign = 1;
    private int rightXSign = 1, rightYSign = 1;
    private int triggerSign = 1;
    private int exponent = DEF_EXPONENT;
    private int prevButtons;
    private ButtonEventHandler buttonEventHandler = null;
    private TrcGamepadProfile currProfile = null;
    private boolean controlsEnabled = false;
    private Integer eventDisplayLine = null;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param instanceName specifies the instance name.
     * @param port specifies the Driver Station port the gamepad is plugged into.
     * @param deadbandThreshold specifies the deadband of the analog controls.
     */
    public TrcGamepad(String instanceName, int port, double deadbandThreshold)
    {
        this.tracer = new TrcDbgTrace();
        this.instanceName = instanceName;
        this.gamepad = new Gamepad(port);
        this.deadbandThreshold = deadbandThreshold;
        // The deadband is applied here. Turn off the WPILib deadbands, which also rescale the axis values.
        gamepad.setLeftXDeadband(0.0);
        gamepad.setLeftYDeadband(0.0);
        gamepad.setRightXDeadband(0.0);
        gamepad.setRightYDeadband(0.0);
        gamepad.setLeftTriggerDeadband(0.0);
        gamepad.setRightTriggerDeadband(0.0);
        for (RumbleType type: RumbleType.values())
        {
            rumbleTimers[type.ordinal()] = new TrcTimer(instanceName + ".rumbleTimer." + type);
        }
        prevButtons = getButtons();
        gamepadTaskObj = TrcTaskMgr.createTask(instanceName + ".gamepadTask", this::gamepadTask);
    }   //TrcGamepad

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param instanceName specifies the instance name.
     * @param port specifies the Driver Station port the gamepad is plugged into.
     */
    public TrcGamepad(String instanceName, int port)
    {
        this(instanceName, port, DEF_DEADBAND_THRESHOLD);
    }   //TrcGamepad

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

    /**
     * This method inverts the left analog stick axes.
     *
     * @param xInverted specifies true if inverting the x-axis, false otherwise.
     * @param yInverted specifies true if inverting the y-axis, false otherwise.
     */
    public void setLeftStickInverted(boolean xInverted, boolean yInverted)
    {
        leftXSign = xInverted? -1: 1;
        leftYSign = yInverted? -1: 1;
    }   //setLeftStickInverted

    /**
     * This method inverts the right analog stick axes.
     *
     * @param xInverted specifies true if inverting the x-axis, false otherwise.
     * @param yInverted specifies true if inverting the y-axis, false otherwise.
     */
    public void setRightStickInverted(boolean xInverted, boolean yInverted)
    {
        rightXSign = xInverted? -1: 1;
        rightYSign = yInverted? -1: 1;
    }   //setRightStickInverted

    /**
     * This method inverts the combined trigger value (right trigger minus left trigger).
     *
     * @param inverted specifies true if inverting the trigger value, false otherwise.
     */
    public void setTriggerInverted(boolean inverted)
    {
        triggerSign = inverted? -1: 1;
    }   //setTriggerInverted

    /**
     * This method sets the exponent the analog controls are raised to, for finer control at low values. A profile sets
     * its own when it starts (TrcGamepadProfile.setExponent).
     *
     * @param exponent specifies the exponent, 1 for linear.
     */
    public void setExponent(int exponent)
    {
        this.exponent = exponent;
    }   //setExponent

    /**
     * This method returns the buttons that are pressed.
     *
     * @return combined masks (ButtonType.mask) of the pressed buttons.
     */
    public int getButtons()
    {
        long availableButtons = gamepad.getButtonsAvailable();
        int buttons = 0;

        for (ButtonType buttonType: ButtonType.allButtons)
        {
            // WPILib reports a warning if a button is read that the gamepad doesn't have.
            if (buttonType.button != null && (availableButtons & (1L << buttonType.button.value)) != 0 &&
                gamepad.getButton(buttonType.button))
            {
                buttons |= buttonType.mask;
            }
        }

        buttons = combineDpadButtons(buttons, ButtonType.DpadUp, ButtonType.DpadLeft, ButtonType.DpadUpLeft);
        buttons = combineDpadButtons(buttons, ButtonType.DpadUp, ButtonType.DpadRight, ButtonType.DpadUpRight);
        buttons = combineDpadButtons(buttons, ButtonType.DpadDown, ButtonType.DpadLeft, ButtonType.DpadDownLeft);
        buttons = combineDpadButtons(buttons, ButtonType.DpadDown, ButtonType.DpadRight, ButtonType.DpadDownRight);

        if (gamepad.getLeftTrigger() >= TRIGGER_BUTTON_THRESHOLD)
        {
            buttons |= ButtonType.LeftTriggerButton.mask;
        }

        if (gamepad.getRightTrigger() >= TRIGGER_BUTTON_THRESHOLD)
        {
            buttons |= ButtonType.RightTriggerButton.mask;
        }

        return buttons;
    }   //getButtons

    /**
     * This method replaces two D-pad buttons that are pressed together with the diagonal one.
     *
     * @param buttons specifies the pressed buttons.
     * @param button1 specifies the first D-pad button.
     * @param button2 specifies the second D-pad button.
     * @param diagonalButton specifies the diagonal button.
     * @return pressed buttons.
     */
    private static int combineDpadButtons(
        int buttons, ButtonType button1, ButtonType button2, ButtonType diagonalButton)
    {
        int bothButtons = button1.mask | button2.mask;

        return (buttons & bothButtons) == bothButtons? (buttons & ~bothButtons) | diagonalButton.mask: buttons;
    }   //combineDpadButtons

    /**
     * This method returns the value of an analog control with the deadband applied. Sticks read right and down positive
     * unless they are inverted.
     *
     * @param analogType specifies the analog control.
     * @param doExp specifies true to raise the value to the exponent (setExponent), false otherwise.
     * @return value in the range of -1.0 to 1.0.
     */
    public double getAnalogValue(AnalogType analogType, boolean doExp)
    {
        double value = switch (analogType)
        {
            case LeftStickX -> leftXSign*gamepad.getLeftX();
            case LeftStickY -> leftYSign*gamepad.getLeftY();
            case RightStickX -> rightXSign*gamepad.getRightX();
            case RightStickY -> rightYSign*gamepad.getRightY();
            case LeftTrigger -> gamepad.getLeftTrigger();
            case RightTrigger -> gamepad.getRightTrigger();
            case Triggers -> triggerSign*(gamepad.getRightTrigger() - gamepad.getLeftTrigger());
        };

        if (Math.abs(value) < deadbandThreshold)
        {
            value = 0.0;
        }
        else if (doExp)
        {
            value = Math.copySign(Math.pow(Math.abs(value), exponent), value);
        }

        return value;
    }   //getAnalogValue

    /**
     * This method reads the sticks and the triggers and returns the drive powers for all three degrees
     * of robot movement.
     *
     * @param driveMode specifies the drive mode which determines the control mappings.
     * @param doExp specifies true if the value should be raised exponentially, false otherwise. If the value is
     *        raised exponentially, it gives you more precise control on the low end values.
     * <p>The controls are used as they read, with no sign changes: the caller sets up the gamepad (axis inversion)
     * so that they read in the robot frame. The sticks read right and down positive, so:
     * setLeftStickInverted(true, true), setRightStickInverted(true, true) and setTriggerInverted(true). Then stick up
     * drives forward, stick left drives left, and the left trigger (or the rotation stick to the left) turns left.</p>
     *
     * @return an array of 3 values for x (forward), y (left) and rotation (counter-clockwise) power in the robot
     *         frame, unscaled (the caller applies any power scaling, e.g. slow drive).
     */
    public double[] getDriveInputs(DriveMode driveMode, boolean doExp)
    {
        double x = 0.0, y = 0.0, rot = 0.0;

        switch (driveMode)
        {
            case Holonomic:
                x = getAnalogValue(AnalogType.LeftStickY, doExp);
                y = getAnalogValue(AnalogType.RightStickX, doExp);
                rot = getAnalogValue(AnalogType.Triggers, doExp);
                if (tracer.isMsgLevelEnabled(TrcDbgTrace.MsgLevel.DEBUG))
                {
                    tracer.traceMsg(instanceName, driveMode + ":x=" + x + ",y=" + y + ",rot=" + rot);
                }
                break;

            case Arcade:
                x = getAnalogValue(AnalogType.LeftStickY, doExp);
                y = getAnalogValue(AnalogType.LeftStickX, doExp);
                rot = getAnalogValue(AnalogType.RightStickX, doExp);
                if (tracer.isMsgLevelEnabled(TrcDbgTrace.MsgLevel.DEBUG))
                {
                    tracer.traceMsg(instanceName, driveMode + ":x=" + x + ",y=" + y + ",rot=" + rot);
                }
                break;

            case Tank:
                double leftPower = getAnalogValue(AnalogType.LeftStickY, doExp);
                double rightPower = getAnalogValue(AnalogType.RightStickY, doExp);
                x = (leftPower + rightPower)/2.0;
                y = 0.0;
                rot = (rightPower - leftPower)/2.0;
                if (tracer.isMsgLevelEnabled(TrcDbgTrace.MsgLevel.DEBUG))
                {
                    tracer.traceMsg(instanceName, driveMode + ":left=" + leftPower + ",right=" + rightPower);
                }
                break;
        }

        double mag = TrcUtil.magnitude(x, y);
        if (mag > 1.0)
        {
            x /= mag;
            y /= mag;
        }

        return new double[] { x, y, rot };
    }   //getDriveInputs

    /**
     * This method sets the rumble output for the HID. It sets one rumble motor. Call it once for each motor to rumble
     * more than one at the same time.
     *
     * @param type specifies which rumble motor to set.
     * @param strength specifies the rumble strength (normalized value 0 to 1).
     * @param duration specifies the rumble duration in seconds.
     */
    public void setRumble(RumbleType type, double strength, double duration)
    {
        gamepad.setRumble(type, strength);
        if (duration > 0.0)
        {
            rumbleTimers[type.ordinal()].set(duration, this::rumbleExpired, type);
        }
    }   //setRumble

    /**
     * This method is called when the rumble timer triggers. It will turn off rumble.
     *
     * @param context specifies the rumble type.
     * @param canceled not used.
     */
    private void rumbleExpired(Object context, boolean canceled)
    {
        RumbleType type = (RumbleType) context;
        gamepad.setRumble(type, 0.0);
    }   //rumbleExpired

    /**
     * This method sets the button event handler. It is called for every button event, whether or not a profile is used.
     *
     * @param buttonEventHandler specifies button event notification handler, null to disable event notification.
     */
    public void setButtonEventHandler(ButtonEventHandler buttonEventHandler)
    {
        this.buttonEventHandler = buttonEventHandler;
        updateTask();
    }   //setButtonEventHandler

    /**
     * This method sets the Dashboard line that shows the last button event while the controls are enabled.
     *
     * @param lineNum specifies the Dashboard line number, null to not show it.
     */
    public void setEventDisplayLine(Integer lineNum)
    {
        this.eventDisplayLine = lineNum;
    }   //setEventDisplayLine

    /**
     * This method creates an empty profile.
     *
     * @param id specifies the profile ID.
     * @return created profile.
     */
    public TrcGamepadProfile createProfile(String id)
    {
        return createProfile(id, null);
    }   //createProfile

    /**
     * This method creates a profile that starts as a copy of another one, so only what is different has to be
     * registered. Later changes of the other profile are not copied.
     *
     * @param id specifies the profile ID.
     * @param profileToCopy specifies the ID of the profile to copy, null to create an empty profile.
     * @return created profile.
     */
    public TrcGamepadProfile createProfile(String id, String profileToCopy)
    {
        if (profiles.containsKey(id))
        {
            throw new IllegalArgumentException(instanceName + " already has the profile " + id + ".");
        }

        TrcGamepadProfile profile =
            new TrcGamepadProfile(this, id, profileToCopy != null? getProfile(profileToCopy): null);
        profiles.put(id, profile);

        return profile;
    }   //createProfile

    /**
     * This method returns a profile.
     *
     * @param id specifies the profile ID.
     * @return profile with the ID.
     */
    public TrcGamepadProfile getProfile(String id)
    {
        TrcGamepadProfile profile = profiles.get(id);

        if (profile == null)
        {
            throw new IllegalArgumentException(
                instanceName + " doesn't have the profile " + id + " (profiles: " + profiles.keySet() + ").");
        }

        return profile;
    }   //getProfile

    /**
     * This method returns the IDs of all profiles in the order they were created, e.g. for a choice menu.
     *
     * @return profile IDs.
     */
    public String[] getProfileIds()
    {
        return profiles.keySet().toArray(new String[0]);
    }   //getProfileIds

    /**
     * This method returns the selected profile.
     *
     * @return selected profile, null if none is selected.
     */
    public TrcGamepadProfile getSelectedProfile()
    {
        return currProfile;
    }   //getSelectedProfile

    /**
     * This method selects a profile. If the controls are enabled, the previous profile is stopped first: actions of
     * buttons that are still held are ended and the analog controls get zeros. Buttons that are held must be released
     * and pressed again for the new profile.
     *
     * @param id specifies the profile ID.
     */
    public void selectProfile(String id)
    {
        TrcGamepadProfile profile = getProfile(id);

        if (profile != currProfile)
        {
            TrcGamepadProfile prevProfile = currProfile;

            currProfile = profile;
            if (controlsEnabled)
            {
                if (prevProfile != null)
                {
                    prevProfile.stop();
                }
                currProfile.start();
            }
        }
    }   //selectProfile

    /**
     * This method enables or disables the controls of the selected profile. Disabling them ends the actions of buttons
     * that are still held and sends zeros to the analog controls. Buttons that are held when enabling must be released
     * and pressed again, except for the AltFunc button.
     *
     * @param enabled specifies true to enable the controls, false to disable.
     */
    public void setControlsEnabled(boolean enabled)
    {
        if (enabled && !controlsEnabled)
        {
            if (currProfile == null)
            {
                throw new IllegalStateException(instanceName + " has no profile selected.");
            }

            controlsEnabled = true;
            // Forget the buttons pressed or released while the controls were disabled.
            prevButtons = getButtons();
            updateTask();
            currProfile.start();
        }
        else if (!enabled && controlsEnabled)
        {
            controlsEnabled = false;
            updateTask();
            currProfile.stop();
        }
    }   //setControlsEnabled

    /**
     * This method checks if the given profile is controlling the robot.
     *
     * @param profile specifies the profile to check.
     * @return true if the profile is selected and the controls are enabled, false otherwise.
     */
    boolean isProfileActive(TrcGamepadProfile profile)
    {
        return controlsEnabled && profile == currProfile;
    }   //isProfileActive

    /**
     * This method starts or stops the task that reads the gamepad: it runs while there is a button event handler or
     * the controls are enabled.
     */
    private void updateTask()
    {
        if (buttonEventHandler != null || controlsEnabled)
        {
            gamepadTaskObj.registerTask(TrcTaskMgr.TaskType.PRE_PERIODIC_TASK);
        }
        else
        {
            gamepadTaskObj.unregisterTask();
        }
    }   //updateTask

    /**
     * This method is called periodically on the main robot thread. It checks the buttons on every loop, so a quick
     * press isn't missed. It sends the analog controls of the selected profile to the subsystems only on the slow
     * loop, because every update commands motors.
     *
     * @param taskType specifies the type of task being run.
     * @param runMode specifies the current robot run mode.
     * @param slowPeriodicLoop specifies true if it is running the slow periodic loop on the main robot thread,
     *        false otherwise.
     */
    private void gamepadTask(TrcTaskMgr.TaskType taskType, TrcRobot.RunMode runMode, boolean slowPeriodicLoop)
    {
        int currButtons = getButtons();
        int changedButtons = prevButtons ^ currButtons;

        prevButtons = currButtons;
        if (runMode != TrcRobot.RunMode.DISABLED_MODE)
        {
            while (changedButtons != 0)
            {
                int buttonMask = Integer.lowestOneBit(changedButtons);

                changedButtons &= ~buttonMask;
                notifyButtonEvent(
                    ButtonType.allButtons[Integer.numberOfTrailingZeros(buttonMask)],
                    (currButtons & buttonMask) != 0);
            }

            if (slowPeriodicLoop && controlsEnabled)
            {
                currProfile.updateAnalogControls();
            }
        }
    }   //gamepadTask

    /**
     * This method is called when a button is pressed or released.
     *
     * @param button specifies the button.
     * @param pressed specifies true if the button is pressed, false if it is released.
     */
    private void notifyButtonEvent(ButtonType button, boolean pressed)
    {
        if (buttonEventHandler != null)
        {
            buttonEventHandler.buttonEvent(button, pressed);
        }

        if (controlsEnabled)
        {
            TrcDashboard dashboard = TrcDashboard.getInstance();

            tracer.traceInfo(instanceName, "##### button=" + button + ", pressed=" + pressed);
            if (eventDisplayLine != null && dashboard != null)
            {
                dashboard.displayPrintf(
                    eventDisplayLine, instanceName + ": " + button + "=" + (pressed? "pressed": "released"));
            }
            currProfile.buttonEvent(button, pressed);
        }
    }   //notifyButtonEvent

}   //class TrcGamepad
