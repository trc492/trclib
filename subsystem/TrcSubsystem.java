/*
 * Copyright (c) 2025 Titan Robotics Club (http://www.titanrobotics.com)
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

import java.util.ArrayList;
import java.util.function.DoubleSupplier;

import trclib.command.CmdMechanismCharacterization;
import trclib.controller.TrcMotorModel;
import trclib.controller.TrcPidController;
import trclib.controller.TrcTrapezoidProfile;
import trclib.dataprocessor.TrcUtil;
import trclib.driverio.TrcDashboard;
import trclib.motor.TrcMotor;
import trclib.robotcore.TrcDataLog;
import trclib.robotcore.TrcDbgTrace;
import trclib.robotcore.TrcEvent;
import trclib.robotcore.TrcRobot;
import trclib.robotcore.TrcTaskMgr;
import trclib.timer.TrcTimer;

/**
 * This class implements a generic platform independent subsystem. It is intended to be extended by a subsystem class
 * that must implement a set of common subsystem abstract methods.
 * <p>
 * Tuning: a subsystem can expose tune items (e.g. one per PID controlled motor), identified by name. Every tune item
 * follows the same process, driven by the static methods of this class:
 * <ol>
 * <li>loadTuneParams(name): the subsystem copies the item's current tune parameters (PID, tolerance, target) to the
 * Dashboard and the item is selected for graphing (getTuneItemName).</li>
 * <li>The tune parameters are edited on the Dashboard.</li>
 * <li>performTuneAction(action, name): the subsystem applies all Dashboard tune parameters to the item
 * (updateParamsFromDashboard), then moves it (tuneSubsystem): to the Dashboard target (GoToTarget) or to the next
 * preset target (NextTargetUp/NextTargetDown, which also writes the new target to the Dashboard). Stop stops the
 * item without applying parameters. If the parameters on the Dashboard are from another item, it only loads the ones of
 * this item.</li>
 * </ol>
 * Characterization: a subsystem can also let the robot measure the gains of a mechanism, with addCharacterization. It
 * adds a tune item with the name of the item it finds the gains for plus ".Characterize". GoToTarget starts it, and THE
 * MECHANISM MOVES BY ITSELF. Any button of a gamepad should stop it (stopCharacterization). When it is done, the item
 * it found the gains for is on the Dashboard with the new gains, so the next GoToTarget tries them.
 * <p>
 * Data log: every subsystem logs its state (powers, currents, positions, targets, ...) into data log entries
 * (TrcDataLog) in updateDataLog. The data log task (startDataLogTask) calls updateDataLog of every subsystem on the IO
 * thread once per IO loop, right after the inputs are refreshed, with a slow loop every slow interval. Each entry
 * caches its last value, so updateStatus displays the logged values on the Dashboard (text and graphs) without
 * reading the hardware again. The robot code starts the task when the data log or the Dashboard subsystem status is
 * on; the values are written to the file only while a data log file is open.
 * </p>
 * <p>
 * Actions: a subsystem declares two enums for what the gamepads can do with it, ButtonAction for buttons and
 * AnalogAction for sticks and triggers, and gives their classes to the constructor. A gamepad profile
 * (TrcGamepadProfile) uses them to find the subsystem of an action, so there can only be one subsystem with the same
 * action enum. A subsystem without actions of a kind uses NoAction.
 * </p>
 *
 * @param <ButtonAction> specifies the enum of the button actions.
 * @param <AnalogAction> specifies the enum of the analog actions.
 */
public abstract class TrcSubsystem<ButtonAction extends Enum<ButtonAction>, AnalogAction extends Enum<AnalogAction>>
{
    private static final String moduleName = TrcSubsystem.class.getSimpleName();
    private static final ArrayList<SubsystemInfo> subsystemList = new ArrayList<>();
    // Dashboard keys of the tune parameters and of the tune graph.
    public static final String DBKEY_TUNE_ITEM_NAME         = "Test/SubsystemName";         //String
    public static final String DBKEY_TUNE_KP                = "Test/SubsystemKp";           //Number
    public static final String DBKEY_TUNE_KI                = "Test/SubsystemKi";           //Number
    public static final String DBKEY_TUNE_KD                = "Test/SubsystemKd";           //Number
    public static final String DBKEY_TUNE_KF                = "Test/SubsystemKf";           //Number
    public static final String DBKEY_TUNE_IZONE             = "Test/SubsystemIZone";        //Number
    public static final String DBKEY_TUNE_KS                = "Test/SubsystemKs";           //Number
    public static final String DBKEY_TUNE_KV                = "Test/SubsystemKv";           //Number
    public static final String DBKEY_TUNE_KA                = "Test/SubsystemKa";           //Number
    public static final String DBKEY_TUNE_TOLERANCE         = "Test/SubsystemTolerance";    //Number
    public static final String DBKEY_TUNE_SOFTWARE_PID      = "Test/SubsystemSoftwarePid";  //Boolean
    public static final String DBKEY_TUNE_TARGET            = "Test/SubsystemTargetParam";  //Number
    // For software PID control only. VoltageGain: the gains are in volts. StaticFrictionRamp: 0 for the default.
    public static final String DBKEY_TUNE_VOLTAGE_GAIN      = "Test/SubsystemVoltageGain";  //Boolean
    public static final String DBKEY_TUNE_KS_RAMP           = "Test/SubsystemStaticFrictionRamp";   //Number
    // Gravity compensation kG, for a subsystem that applies it.
    public static final String DBKEY_TUNE_GRAVITY           = "Test/SubsystemGravity";      //Number
    // Motion profile limits of software PID control, all 0 for no profile. Neg is the negative direction.
    public static final String DBKEY_TUNE_MAX_VEL           = "Test/SubsystemMaxVel";       //Number
    public static final String DBKEY_TUNE_MAX_ACCEL         = "Test/SubsystemMaxAccel";     //Number
    public static final String DBKEY_TUNE_MAX_DECEL         = "Test/SubsystemMaxDecel";     //Number
    public static final String DBKEY_TUNE_NEG_MAX_VEL       = "Test/SubsystemNegMaxVel";    //Number
    public static final String DBKEY_TUNE_NEG_MAX_ACCEL     = "Test/SubsystemNegMaxAccel";  //Number
    public static final String DBKEY_TUNE_NEG_MAX_DECEL     = "Test/SubsystemNegMaxDecel";  //Number
    public static final String DBKEY_TUNE_GRAPH_INPUT       = "Test/SubsystemInput";        //Number
    public static final String DBKEY_TUNE_GRAPH_TARGET      = "Test/SubsystemTarget";       //Number

    private static final String CHARACTERIZE_SUFFIX         = ".Characterize";

    private static final ArrayList<TrcCharacterizationItem> characterizationItems = new ArrayList<>();
    private static String tuneItemName = null;
    // Values of the tune graph, null if the tune item has none.
    private static DoubleSupplier tuneGraphInput = null;
    private static DoubleSupplier tuneGraphTarget = null;
    // Data log task (see startDataLogTask).
    public static final double DEF_DATA_LOG_SLOW_INTERVAL = 0.2;    // in seconds
    // Mode elapsed time logged with the subsystem state, the time the trace log lines show.
    private static final TrcDataLog.DoubleEntry modeTimeEntry = new TrcDataLog.DoubleEntry("modeTime", "s");
    private static TrcTaskMgr.TaskObject dataLogTaskObj = null;
    private static volatile double dataLogSlowInterval = DEF_DATA_LOG_SLOW_INTERVAL;
    private static double nextSlowDataLogTime = 0.0;
    protected final String instanceName;
    protected final TrcDashboard dashboard = TrcDashboard.getInstance();
    private final Class<ButtonAction> buttonActionClass;
    private final Class<AnalogAction> analogActionClass;

    private static class SubsystemInfo
    {
        final TrcSubsystem<?, ?> subsystem;
        boolean needZeroCal;

        SubsystemInfo(TrcSubsystem<?, ?> subsystem, boolean needZeroCal)
        {
            this.subsystem = subsystem;
            this.needZeroCal = needZeroCal;
        }   //SubsystemInfo

    }   //class SubsystemInfo

    /**
     * This enum is used by subsystems that have no button actions or no analog actions.
     */
    public enum NoAction
    {
    }   //enum NoAction

    /**
     * This enum specifies the tune actions that move a tune item (see performTuneAction).
     */
    public enum TuneAction
    {
        GoToTarget,
        NextTargetUp,
        NextTargetDown,
        Stop
    }   //enum TuneAction

    //
    // Abstract methods to be implemented by subsystem classes.
    //

    /**
     * This method cancels any pending operations.
     */
    public abstract void cancel();

    /**
     * This method starts zero calibrate of the subsystem.
     *
     * @param owner specifies the owner ID to check if the caller has ownership of the motor.
     * @param completionEvent specifies the event to signal when the zero calibration is done,
     *        can be null if not provided.
     */
    public abstract void zeroCalibrate(String owner, TrcEvent completionEvent);

    /**
     * This method resets the subsystem state. Typically, this is used to retract the subsystem for turtle mode.
     */
    public abstract void resetState();

    /**
     * This method performs a button action.
     *
     * @param action specifies the button action to perform.
     * @param pressed specifies true to start the action, false to end it. An action that is only run once when the
     *        button is pressed (TrcGamepadProfile.registerButtonAction) is only called with true.
     */
    public abstract void subsystemAction(ButtonAction action, boolean pressed);

    /**
     * This method performs an analog action. A gamepad profile calls it on every slow loop, and with zeros when it
     * stops controlling the robot or when AltFunc gives the analog controls to another action.
     *
     * @param action specifies the analog action to perform.
     * @param inputs specifies the values of the analog controls (-1.0 to 1.0) in the order described by the action. The
     *        array is reused, don't keep it.
     */
    public abstract void subsystemControl(AnalogAction action, double... inputs);

    /**
     * This method is called to move the tune item if the subsystem owns it, after its tune parameters were applied
     * from the Dashboard (except for Stop): GoToTarget moves it to the Dashboard target; NextTargetUp/NextTargetDown
     * move it to the next preset target and write that target to the Dashboard; Stop stops it. Do nothing if the
     * subsystem doesn't own the tune item.
     *
     * @param action specifies the tune action to perform.
     * @param tuneItemName specifies the name of the tune item.
     */
    public abstract void tuneSubsystem(TuneAction action, String tuneItemName);

    /**
     * This method is called to publish the NetworkTable entries for the subsystem to the Dashboard at Subsystem
     * construction time.
     */
    public abstract void publishToDashboard();

    /**
     * This method update the dashboard with the subsystem status.
     *
     * @param lineNum specifies the starting line number to print the subsystem status.
     * @param slowLoop specifies true if this is a slow loop, false otherwise.
     * @return updated line number for the next subsystem to print.
     */
    public abstract int updateStatus(int lineNum, boolean slowLoop);

    /**
     * This method appends the subsystem state (e.g. powers, positions, targets) to its data log entries
     * (TrcDataLog.DoubleEntry etc., created once as fields). It is called by the data log task on the IO thread, right
     * after the inputs are refreshed, so values the platform caches (motor positions and velocities, bulk-cached
     * sensors) cost no hardware access: append them on every call. Append values that cost a hardware read (e.g. motor
     * current on FTC, which is not in the bulk cache) only when slowLoop is true. updateStatus can then display the
     * entries' last values instead of reading the hardware again.
     *
     * @param slowLoop specifies true if this is a slow loop (every slow interval), false otherwise.
     */
    public abstract void updateDataLog(boolean slowLoop);

    /**
     * This method is called to copy the current tune parameters (e.g. PID, tolerance, target) of the tune item to the
     * Dashboard if the subsystem owns it. Do nothing if the subsystem doesn't own the tune item.
     *
     * @param tuneItemName specifies the name of the tune item.
     */
    public abstract void updateParamsToDashboard(String tuneItemName);

    /**
     * This method is called to apply the Dashboard tune parameters to the tune item if the subsystem owns it. It only
     * applies parameters, it doesn't move the item (see tuneSubsystem). Do nothing if the subsystem doesn't own the
     * tune item.
     *
     * @param tuneItemName specifies the name of the tune item.
     */
    public abstract void updateParamsFromDashboard(String tuneItemName);

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param instanceName specifies the hardware name.
     * @param needZeroCal specifies true if the subsystem needs zero calibration, false otherwise.
     * @param buttonActionClass specifies the class of the button action enum, NoAction.class if there is none.
     * @param analogActionClass specifies the class of the analog action enum, NoAction.class if there is none.
     */
    public TrcSubsystem(
        String instanceName, boolean needZeroCal, Class<ButtonAction> buttonActionClass,
        Class<AnalogAction> analogActionClass)
    {
        for (SubsystemInfo subsystemInfo: subsystemList)
        {
            TrcSubsystem<?, ?> subsystem = subsystemInfo.subsystem;

            if (buttonActionClass != (Class<?>) NoAction.class &&
                    subsystem.buttonActionClass == (Class<?>) buttonActionClass ||
                analogActionClass != (Class<?>) NoAction.class &&
                    subsystem.analogActionClass == (Class<?>) analogActionClass)
            {
                throw new IllegalStateException(
                    instanceName + " uses the same action enum as " + subsystem.instanceName + ".");
            }
        }

        this.instanceName = instanceName;
        this.buttonActionClass = buttonActionClass;
        this.analogActionClass = analogActionClass;
        subsystemList.add(new SubsystemInfo(this, needZeroCal));
    }   //TrcSubsystem

    /**
     * This method returns the subsystem name.
     *
     * @return subsystem name.
     */
    @Override
    public String toString()
    {
        return instanceName;
    }   //toString

    /**
     * This method returns the number of subsystems registered.
     *
     * @return number of subsystems.
     */
    public static int getNumSubsystems()
    {
        return subsystemList.size();
    }   //getNumSubsystems

    /**
     * This method clears the subsystem list.
     */
    public static void clearSubsystemList()
    {
        // The data log task calls the subsystems in the list, so it stops with them.
        stopDataLogTask();
        stopCharacterization();
        characterizationItems.clear();
        subsystemList.clear();
        tuneItemName = null;
        tuneGraphInput = null;
        tuneGraphTarget = null;
    }   //clearSubsystemList

    /**
     * This method returns the subsystem matches the given name.
     *
     * @param name specifies the subsystem name to look for.
     * @return subsystem matching the given name.
     */
    public static TrcSubsystem<?, ?> getSubsystem(String name)
    {
        for (SubsystemInfo subsystemInfo: subsystemList)
        {
            if (subsystemInfo.subsystem.instanceName.equalsIgnoreCase(name))
            {
                return subsystemInfo.subsystem;
            }
        }

        return null;
    }   //getSubsystem

    /**
     * This method returns the subsystem that has the given button action.
     *
     * @param action specifies the button action.
     * @return subsystem of the action, null if the robot doesn't have it.
     */
    public static TrcSubsystem<?, ?> getSubsystemOfButtonAction(Enum<?> action)
    {
        return getSubsystemOfAction(action, true);
    }   //getSubsystemOfButtonAction

    /**
     * This method returns the subsystem that has the given analog action.
     *
     * @param action specifies the analog action.
     * @return subsystem of the action, null if the robot doesn't have it.
     */
    public static TrcSubsystem<?, ?> getSubsystemOfAnalogAction(Enum<?> action)
    {
        return getSubsystemOfAction(action, false);
    }   //getSubsystemOfAnalogAction

    /**
     * This method returns the subsystem that has the given action.
     *
     * @param action specifies the action.
     * @param isButtonAction specifies true if it must be a button action, false if it must be an analog action.
     * @return subsystem of the action, null if the robot doesn't have it.
     */
    private static TrcSubsystem<?, ?> getSubsystemOfAction(Enum<?> action, boolean isButtonAction)
    {
        Class<?> actionClass = action.getDeclaringClass();

        for (SubsystemInfo subsystemInfo: subsystemList)
        {
            TrcSubsystem<?, ?> subsystem = subsystemInfo.subsystem;

            if (actionClass == (isButtonAction? subsystem.buttonActionClass: subsystem.analogActionClass))
            {
                return subsystem;
            }
            else if (actionClass == (isButtonAction? subsystem.analogActionClass: subsystem.buttonActionClass))
            {
                throw new IllegalArgumentException(
                    subsystem.instanceName + "." + action + " is not " +
                    (isButtonAction? "a button": "an analog") + " action.");
            }
        }

        return null;
    }   //getSubsystemOfAction

    /**
     * This method performs a button action of this subsystem. It is for callers that don't know the type of the action.
     *
     * @param action specifies the button action to perform.
     * @param pressed specifies true to start the action, false to end it.
     */
    public final void performButtonAction(Enum<?> action, boolean pressed)
    {
        subsystemAction(buttonActionClass.cast(action), pressed);
    }   //performButtonAction

    /**
     * This method performs an analog action of this subsystem. It is for callers that don't know the type of the
     * action. While a mechanism of this subsystem is being characterized, it is ignored: a stick must not fight with
     * the measurement.
     *
     * @param action specifies the analog action to perform.
     * @param inputs specifies the values of the analog controls in the order described by the action.
     */
    public final void performAnalogAction(Enum<?> action, double... inputs)
    {
        TrcCharacterizationItem activeItem = getActiveCharacterization();

        if (activeItem == null || activeItem.subsystem != this)
        {
            subsystemControl(analogActionClass.cast(action), inputs);
        }
    }   //performAnalogAction

    /**
     * This method enumerates all subsystems and calls their cancel method.
     */
    public static void cancelAll()
    {
        for (SubsystemInfo subsystemInfo: subsystemList)
        {
            subsystemInfo.subsystem.cancel();
        }
    }   //cancelAll

    /**
     * This method enumerates all subsystems and calls their zeroCalibrate method.
     *
     * @param owner specifies the owner ID to check if the caller has ownership of the motor.
     * @param completionEvent specifies the event to signal when the zero calibration is done,
     *        can be null if not provided.
     */
     public static void zeroCalibrateAll(String owner, TrcEvent completionEvent)
    {
        ArrayList<TrcEvent> zeroCalEvents = new ArrayList<>();

        for (SubsystemInfo subsystemInfo: subsystemList)
        {
            if (subsystemInfo.needZeroCal)
            {
                TrcEvent event = null;

                if (completionEvent != null)
                {
                    event = new TrcEvent(subsystemInfo.subsystem.instanceName + ".zeroCal");
                    zeroCalEvents.add(event);
                }

                TrcDbgTrace.globalTraceInfo(
                    moduleName,
                    "ZeroCalibrate(Subsystem=%s, owner=%s, event=%s)",
                    subsystemInfo.subsystem.instanceName, owner, event);
                subsystemInfo.subsystem.zeroCalibrate(owner, event);
            }
        }

        if (completionEvent != null)
        {
            if (zeroCalEvents.isEmpty())
            {
                // Nobody needs zero calibration, just signal completion.
                completionEvent.signal();
            }
            else
            {
                TrcEvent[] events = new TrcEvent[zeroCalEvents.size()];

                events = zeroCalEvents.toArray(events);
                completionEvent.signalOnEvents(true, false, events);
            }
        }
    }   //zeroCalibrateAll

    /**
     * This method enumerates all subsystems and calls their resetState method.
     */
    public static void resetStateAll()
    {
        for (SubsystemInfo subsystemInfo: subsystemList)
        {
            subsystemInfo.subsystem.resetState();
        }
    }   //resetStateAll

    /**
     * This method enumerates all subsystems and calls their updateStatus method.
     *
     * @param lineNum specifies the starting line number to print the subsystem status.
     * @param slowLoop specifies true if this is a slow loop, false otherwise.
     * @return updated line number for the next subsystem to print.
     */
    public static int updateStatusAll(int lineNum, boolean slowLoop)
    {
        for (SubsystemInfo subsystemInfo: subsystemList)
        {
            lineNum = subsystemInfo.subsystem.updateStatus(lineNum, slowLoop);
        }

        return lineNum;
    }   //updateStatusAll

    /**
     * This method enumerates all subsystems and calls their updateDataLog method.
     *
     * @param slowLoop specifies true if this is a slow loop, false otherwise.
     */
    public static void updateDataLogAll(boolean slowLoop)
    {
        for (SubsystemInfo subsystemInfo: subsystemList)
        {
            subsystemInfo.subsystem.updateDataLog(slowLoop);
        }
    }   //updateDataLogAll

    /**
     * This method starts the data log task: once per IO loop, on the IO thread right after the inputs are refreshed,
     * it logs the mode time and calls updateDataLog of every subsystem, with slowLoop true every slowInterval. It
     * runs at the IO loop rate because faster would only log repeated values: inputs change when they are refreshed
     * (e.g. the FTC bulk cache, the FRC CAN status frames). Start it when the data log or the Dashboard subsystem
     * status is on (updateStatus displays the logged values).
     *
     * @param slowInterval specifies the interval of the slow loops in seconds.
     */
    public static void startDataLogTask(double slowInterval)
    {
        dataLogSlowInterval = slowInterval;
        // The first run of the task is a slow loop.
        nextSlowDataLogTime = TrcTimer.getCurrentTime();
        if (dataLogTaskObj == null)
        {
            dataLogTaskObj = TrcTaskMgr.createTask(moduleName + ".dataLogTask", TrcSubsystem::dataLogTask);
        }
        dataLogTaskObj.registerTask(TrcTaskMgr.TaskType.INPUT_TASK);
    }   //startDataLogTask

    /**
     * This method starts the data log task with a slow loop every DEF_DATA_LOG_SLOW_INTERVAL (the Dashboard update
     * rate).
     */
    public static void startDataLogTask()
    {
        startDataLogTask(DEF_DATA_LOG_SLOW_INTERVAL);
    }   //startDataLogTask

    /**
     * This method stops the data log task.
     */
    public static void stopDataLogTask()
    {
        if (dataLogTaskObj != null)
        {
            dataLogTaskObj.unregisterTask();
            dataLogTaskObj = null;
        }
    }   //stopDataLogTask

    /**
     * This method is called once per IO loop while the data log task is on: it logs the mode time and calls
     * updateDataLog of every subsystem, with slowLoop true when the slow interval has passed.
     *
     * @param taskType specifies the type of task being run.
     * @param runMode specifies the competition mode that is running.
     * @param slowPeriodicLoop specifies true if it is running the slow periodic loop on the main robot thread,
     *        false otherwise.
     */
    private static void dataLogTask(TrcTaskMgr.TaskType taskType, TrcRobot.RunMode runMode, boolean slowPeriodicLoop)
    {
        double currTime = TrcTimer.getCurrentTime();
        boolean slowLoop = currTime >= nextSlowDataLogTime;

        if (slowLoop)
        {
            nextSlowDataLogTime = currTime + dataLogSlowInterval;
        }
        modeTimeEntry.append(TrcTimer.getModeElapsedTime(currTime), currTime);
        updateDataLogAll(slowLoop);
    }   //dataLogTask

    /**
     * This method enumerates all subsystems and calls their publishToDashboard method. Typically, you put code
     * to publish NetworkTable entries to the Dashboard in FRC.
     */
    public static void publishToDashboardAll()
    {
        for (SubsystemInfo subsystemInfo: subsystemList)
        {
            subsystemInfo.subsystem.publishToDashboard();
        }
    }   //publishToDashboardAll

    /**
     * This method returns the name of the tune item selected by loadTuneParams or performTuneAction. Subsystems use
     * it to graph the tune item on the Dashboard.
     *
     * @return tune item name, null if none selected.
     */
    public static String getTuneItemName()
    {
        return tuneItemName;
    }   //getTuneItemName

    /**
     * This method copies the current tune parameters of the tune item to the Dashboard and selects it for graphing.
     *
     * @param tuneItemName specifies the name of the tune item.
     */
    public static void loadTuneParams(String tuneItemName)
    {
        if (tuneItemName != null && !tuneItemName.isEmpty())
        {
            TrcSubsystem.tuneItemName = tuneItemName;
            tuneGraphInput = null;
            tuneGraphTarget = null;

            TrcCharacterizationItem characterizationItem = getCharacterizationItem(tuneItemName);
            if (characterizationItem != null)
            {
                characterizationItem.load();
            }

            for (SubsystemInfo subsystemInfo: subsystemList)
            {
                subsystemInfo.subsystem.updateParamsToDashboard(tuneItemName);
            }
        }
    }   //loadTuneParams

    /**
     * This method performs a tune action on the tune item. Except for Stop, it first applies all Dashboard tune
     * parameters to the item, so edited parameters always take effect with any move. If the parameters on the Dashboard
     * are the ones of another item (the name was changed without loading), it loads the ones of this item instead and
     * doesn't move it. Otherwise it would get the gains of the other item.
     *
     * @param action specifies the tune action to perform.
     * @param tuneItemName specifies the name of the tune item.
     */
    public static void performTuneAction(TuneAction action, String tuneItemName)
    {
        if (tuneItemName != null && !tuneItemName.isEmpty())
        {
            if (action != TuneAction.Stop && !tuneItemName.equalsIgnoreCase(TrcSubsystem.tuneItemName))
            {
                TrcDbgTrace.globalTraceWarn(
                    moduleName, "Loaded the tune parameters of " + tuneItemName + ". Check them, then do it again.");
                loadTuneParams(tuneItemName);
                return;
            }

            TrcCharacterizationItem characterizationItem = getCharacterizationItem(tuneItemName);
            if (characterizationItem != null)
            {
                if (action == TuneAction.GoToTarget)
                {
                    characterizationItem.start();
                }
                else if (action == TuneAction.Stop)
                {
                    characterizationItem.stop();
                }
                return;
            }

            for (SubsystemInfo subsystemInfo: subsystemList)
            {
                if (action != TuneAction.Stop)
                {
                    subsystemInfo.subsystem.updateParamsFromDashboard(tuneItemName);
                }
                subsystemInfo.subsystem.tuneSubsystem(action, tuneItemName);
            }
        }
    }   //performTuneAction

    /**
     * This method adds a tune item that measures the gains of a mechanism (see the class description). The subsystem
     * calls it once for each mechanism, in its constructor.
     *
     * @param tuneItemName specifies the name of the tune item of the motor, it gets the measured gains.
     * @param motor specifies the motor of the mechanism (the one its followers follow, if any).
     * @param params specifies the characterization parameters: what the mechanism is and how far it may travel.
     */
    protected void addCharacterization(
        String tuneItemName, TrcMotor motor, CmdMechanismCharacterization.Params params)
    {
        characterizationItems.add(
            new TrcCharacterizationItem(this, tuneItemName + CHARACTERIZE_SUFFIX, tuneItemName, motor, params));
    }   //addCharacterization

    /**
     * This method returns the characterization with the given tune item name.
     *
     * @param tuneItemName specifies the name of the tune item.
     * @return characterization item, null if the tune item isn't a characterization.
     */
    private static TrcCharacterizationItem getCharacterizationItem(String tuneItemName)
    {
        for (TrcCharacterizationItem item: characterizationItems)
        {
            if (item.tuneItemName.equalsIgnoreCase(tuneItemName))
            {
                return item;
            }
        }

        return null;
    }   //getCharacterizationItem

    /**
     * This method returns the characterization that is running.
     *
     * @return characterization item, null if none is running.
     */
    private static TrcCharacterizationItem getActiveCharacterization()
    {
        // No iterator: the gamepad controls call this on every loop.
        for (int i = 0; i < characterizationItems.size(); i++)
        {
            if (characterizationItems.get(i).isActive())
            {
                return characterizationItems.get(i);
            }
        }

        return null;
    }   //getActiveCharacterization

    /**
     * This method stops the mechanism that is being characterized. The gamepad buttons call it while tuning, so any of
     * them stops the mechanism.
     *
     * @return true if a characterization was running, false otherwise.
     */
    public static boolean stopCharacterization()
    {
        TrcCharacterizationItem activeItem = getActiveCharacterization();

        if (activeItem != null)
        {
            activeItem.stop();
        }

        return activeItem != null;
    }   //stopCharacterization

    /**
     * This method shows on the Dashboard what to do, the progress or the result if the selected tune item is a
     * characterization of a mechanism. Call it on every slow loop while tuning.
     *
     * @param lineNum specifies the first Dashboard line to use.
     * @return next available Dashboard line.
     */
    public static int displayCharacterizationStatus(int lineNum)
    {
        TrcCharacterizationItem item = getCharacterizationItem(tuneItemName);

        return item != null? item.displayStatus(lineNum): lineNum;
    }   //displayCharacterizationStatus

    /**
     * This method updates the graph of the selected tune item on the Dashboard. Call it on every loop while tuning.
     */
    public static void updateTuneGraph()
    {
        if (tuneGraphInput != null && tuneGraphTarget != null)
        {
            TrcDashboard dashboard = TrcDashboard.getInstance();
            dashboard.putNumber(DBKEY_TUNE_GRAPH_INPUT, tuneGraphInput.getAsDouble());
            dashboard.putNumber(DBKEY_TUNE_GRAPH_TARGET, tuneGraphTarget.getAsDouble());
        }
    }   //updateTuneGraph

    /**
     * This method puts the tune parameters on the Dashboard so they can be edited. Values that are already there stay.
     */
    public static void publishTuneParams()
    {
        String[] numberKeys =
        {
            DBKEY_TUNE_KP, DBKEY_TUNE_KI, DBKEY_TUNE_KD, DBKEY_TUNE_KF, DBKEY_TUNE_IZONE, DBKEY_TUNE_KS, DBKEY_TUNE_KV,
            DBKEY_TUNE_KA, DBKEY_TUNE_TOLERANCE, DBKEY_TUNE_TARGET, DBKEY_TUNE_KS_RAMP, DBKEY_TUNE_GRAVITY,
            DBKEY_TUNE_MAX_VEL, DBKEY_TUNE_MAX_ACCEL, DBKEY_TUNE_MAX_DECEL, DBKEY_TUNE_NEG_MAX_VEL,
            DBKEY_TUNE_NEG_MAX_ACCEL, DBKEY_TUNE_NEG_MAX_DECEL
        };
        TrcDashboard dashboard = TrcDashboard.getInstance();

        for (String key: numberKeys)
        {
            dashboard.putNumber(key, dashboard.getNumber(key, 0.0));
        }
        dashboard.putBoolean(DBKEY_TUNE_SOFTWARE_PID, dashboard.getBoolean(DBKEY_TUNE_SOFTWARE_PID, false));
        dashboard.putBoolean(DBKEY_TUNE_VOLTAGE_GAIN, dashboard.getBoolean(DBKEY_TUNE_VOLTAGE_GAIN, false));
    }   //publishTuneParams

    /**
     * This method shows the gains of a tune item on the Dashboard.
     *
     * @param pidCoeffs specifies the PID coefficients.
     * @param ffCoeffs specifies the FeedForward coefficients, null if there is none.
     * @param voltageGainEnabled specifies true if the gains are in volts (software PID control only).
     */
    static void putTuneGains(
        TrcPidController.PidCoefficients pidCoeffs, TrcPidController.FFCoefficients ffCoeffs,
        boolean voltageGainEnabled)
    {
        TrcDashboard dashboard = TrcDashboard.getInstance();

        dashboard.putNumber(DBKEY_TUNE_KP, pidCoeffs.kP);
        dashboard.putNumber(DBKEY_TUNE_KI, pidCoeffs.kI);
        dashboard.putNumber(DBKEY_TUNE_KD, pidCoeffs.kD);
        dashboard.putNumber(DBKEY_TUNE_KF, pidCoeffs.kF);
        dashboard.putNumber(DBKEY_TUNE_IZONE, pidCoeffs.iZone);
        dashboard.putNumber(DBKEY_TUNE_KS, ffCoeffs != null? ffCoeffs.kS: 0.0);
        dashboard.putNumber(DBKEY_TUNE_KV, ffCoeffs != null? ffCoeffs.kV: 0.0);
        dashboard.putNumber(DBKEY_TUNE_KA, ffCoeffs != null? ffCoeffs.kA: 0.0);
        dashboard.putBoolean(DBKEY_TUNE_VOLTAGE_GAIN, voltageGainEnabled);
    }   //putTuneGains

    /**
     * This method shows the motion profile of a tune item on the Dashboard. A subsystem whose motor has one calls it in
     * updateParamsToDashboard after putTuneParams, which clears it.
     *
     * @param limits specifies the motion profile limits, null for no profile.
     */
    protected static void putTuneProfile(TrcMotorModel.ProfileLimits limits)
    {
        TrcDashboard dashboard = TrcDashboard.getInstance();

        dashboard.putNumber(DBKEY_TUNE_MAX_VEL, limits != null? limits.maxVelocity: 0.0);
        dashboard.putNumber(DBKEY_TUNE_MAX_ACCEL, limits != null? limits.maxAcceleration: 0.0);
        dashboard.putNumber(DBKEY_TUNE_MAX_DECEL, limits != null? limits.maxDeceleration: 0.0);
        dashboard.putNumber(DBKEY_TUNE_NEG_MAX_VEL, limits != null? limits.negMaxVelocity: 0.0);
        dashboard.putNumber(DBKEY_TUNE_NEG_MAX_ACCEL, limits != null? limits.negMaxAcceleration: 0.0);
        dashboard.putNumber(DBKEY_TUNE_NEG_MAX_DECEL, limits != null? limits.negMaxDeceleration: 0.0);
    }   //putTuneProfile

    /**
     * This method applies the motion profile on the Dashboard to a motor with position control: none if MaxVel is 0. It
     * only works with software PID control. The subsystem calls it in updateParamsFromDashboard after it set the PID
     * parameters of the motor.
     *
     * @param motor specifies the motor.
     */
    protected void applyTuneProfile(TrcMotor motor)
    {
        double maxVelocity = dashboard.getNumber(DBKEY_TUNE_MAX_VEL, 0.0);
        TrcTrapezoidProfile profile = null;

        if (maxVelocity > 0.0 && !motor.getPositionPidParameters().useSoftwarePid)
        {
            TrcDbgTrace.globalTraceWarn(
                moduleName, motor + ": the motion profile is ignored, it needs software PID control.");
        }
        else if (maxVelocity > 0.0)
        {
            try
            {
                profile = new TrcTrapezoidProfile(
                    maxVelocity, dashboard.getNumber(DBKEY_TUNE_MAX_ACCEL, 0.0),
                    dashboard.getNumber(DBKEY_TUNE_MAX_DECEL, 0.0))
                    .setNegativeDirectionLimits(
                        dashboard.getNumber(DBKEY_TUNE_NEG_MAX_VEL, 0.0),
                        dashboard.getNumber(DBKEY_TUNE_NEG_MAX_ACCEL, 0.0),
                        dashboard.getNumber(DBKEY_TUNE_NEG_MAX_DECEL, 0.0));
            }
            catch (IllegalArgumentException e)
            {
                TrcDbgTrace.globalTraceWarn(moduleName, motor + ": no motion profile, " + e.getMessage());
            }
        }

        if (profile != null)
        {
            motor.enableMotionProfile(profile);
        }
        else
        {
            motor.disableMotionProfile();
        }
    }   //applyTuneProfile

    /**
     * This method returns the gravity compensation on the Dashboard. A subsystem that applies one calls it in
     * updateParamsFromDashboard, and shows the current one in updateParamsToDashboard after putTuneParams, which
     * clears it.
     *
     * @return gravity compensation kG, in volts or motor power like the gains.
     */
    protected double getTuneGravity()
    {
        return dashboard.getNumber(DBKEY_TUNE_GRAVITY, 0.0);
    }   //getTuneGravity

    /**
     * This method shows the parameters of a tune item on the Dashboard. The subsystem calls it in
     * updateParamsToDashboard. It clears the gravity compensation and the motion profile.
     *
     * @param pidParams specifies the PID, FeedForward and PID control parameters.
     * @param target specifies the tune target in the unit of the tune item.
     * @param graphInput specifies the method to get the value to graph, null if there is no graph.
     * @param graphTarget specifies the method to get the target to graph, null if there is no graph.
     */
    protected void putTuneParams(
        TrcMotor.PidParams pidParams, double target, DoubleSupplier graphInput, DoubleSupplier graphTarget)
    {
        putTuneGains(pidParams.pidCoeffs, pidParams.ffCoeffs, pidParams.voltageGainEnabled);
        dashboard.putNumber(DBKEY_TUNE_TOLERANCE, pidParams.pidTolerance);
        dashboard.putBoolean(DBKEY_TUNE_SOFTWARE_PID, pidParams.useSoftwarePid);
        dashboard.putNumber(DBKEY_TUNE_TARGET, target);
        dashboard.putNumber(
            DBKEY_TUNE_KS_RAMP, pidParams.staticFrictionRamp != null? pidParams.staticFrictionRamp: 0.0);
        dashboard.putNumber(DBKEY_TUNE_GRAVITY, 0.0);
        putTuneProfile(null);
        tuneGraphInput = graphInput;
        tuneGraphTarget = graphTarget;
    }   //putTuneParams

    /**
     * This method returns the tune parameters on the Dashboard. The subsystem calls it in updateParamsFromDashboard.
     *
     * @return PID, FeedForward and PID control parameters.
     */
    protected TrcMotor.PidParams getTuneParams()
    {
        double staticFrictionRamp = dashboard.getNumber(DBKEY_TUNE_KS_RAMP, 0.0);
        TrcMotor.PidParams pidParams = new TrcMotor.PidParams()
            .setPidCoefficients(
                dashboard.getNumber(DBKEY_TUNE_KP, 0.0), dashboard.getNumber(DBKEY_TUNE_KI, 0.0),
                dashboard.getNumber(DBKEY_TUNE_KD, 0.0), dashboard.getNumber(DBKEY_TUNE_KF, 0.0),
                dashboard.getNumber(DBKEY_TUNE_IZONE, 0.0))
            .setFFCoefficients(
                dashboard.getNumber(DBKEY_TUNE_KS, 0.0), dashboard.getNumber(DBKEY_TUNE_KV, 0.0),
                dashboard.getNumber(DBKEY_TUNE_KA, 0.0))
            .setVoltageGainEnabled(dashboard.getBoolean(DBKEY_TUNE_VOLTAGE_GAIN, false))
            .setPidControlParams(
                dashboard.getNumber(DBKEY_TUNE_TOLERANCE, 0.0), dashboard.getBoolean(DBKEY_TUNE_SOFTWARE_PID, false));

        if (staticFrictionRamp > 0.0)
        {
            pidParams.setStaticFrictionRamp(staticFrictionRamp);
        }

        return pidParams;
    }   //getTuneParams

    /**
     * This method returns the tune target on the Dashboard. The subsystem calls it in tuneSubsystem.
     *
     * @return tune target in the unit of the tune item.
     */
    protected double getTuneTarget()
    {
        return dashboard.getNumber(DBKEY_TUNE_TARGET, 0.0);
    }   //getTuneTarget

    /**
     * This method moves a motor with position control as the tune action asks for: to the tune target, to its next
     * preset position (which becomes the tune target) or stops it.
     *
     * @param action specifies the tune action to perform.
     * @param motor specifies the motor to move.
     * @param minPos specifies the lowest position the motor may go to.
     * @param maxPos specifies the highest position the motor may go to.
     * @param powerLimit specifies the power limit.
     */
    protected void tunePositionMotor(
        TuneAction action, TrcMotor motor, double minPos, double maxPos, double powerLimit)
    {
        switch (action)
        {
            case GoToTarget:
                motor.setPosition(TrcUtil.clipRange(getTuneTarget(), minPos, maxPos), true, powerLimit);
                break;

            case NextTargetUp:
            case NextTargetDown:
                Double preset =
                    action == TuneAction.NextTargetUp?
                        motor.presetPositionUp(null, powerLimit): motor.presetPositionDown(null, powerLimit);
                if (preset != null)
                {
                    dashboard.putNumber(DBKEY_TUNE_TARGET, preset);
                }
                break;

            case Stop:
                motor.cancel();
                break;
        }
    }   //tunePositionMotor

}   //class TrcSubsystem
