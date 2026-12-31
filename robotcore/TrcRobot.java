/*
 * Copyright (c) 2015 Titan Robotics Club (http://www.titanrobotics.com)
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

import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.RobotState;
import org.wpilib.framework.OpModeRobot;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StructPublisher;
import org.wpilib.opmode.OpMode;
import org.wpilib.simulation.SystemcoreSim;
import org.wpilib.system.DataLogManager;
import org.wpilib.system.RobotController;

import java.io.File;
import java.io.IOException;
import java.io.InputStream;
import java.util.Date;
import java.util.Locale;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

import trclib.drivebase.TrcDriveBase;
import trclib.drivebase.TrcSwerveDrive;
import trclib.driverio.TrcDashboard;
import trclib.motor.TrcMotor;
import trclib.pathdrive.TrcPose2d;
import trclib.simulation.TrcSimDriveBase;
import trclib.simulation.TrcSimulator;
import trclib.subsystem.TrcSubsystem;
import trclib.timer.TrcTimer;

/**
 * This class implements a cooperative multitasking robot on top of the WPILib opmode framework (OpModeRobot), and the
 * robot housekeeping that is the same every season. The platform's robot class extends it, and the season's robot class
 * extends that one.
 * <p>
 * <b>Main loop.</b> WPILib owns the main loop, which runs at a fixed period. This class runs the TRC framework inside
 * it: the tasks registered with TrcTaskMgr, the event callbacks and the robot mode objects (see setupRobotModes). Each
 * robot mode object is published to the Driver Station as an opmode. Order of a loop: PRE_PERIODIC tasks, event
 * callbacks, robotModePeriodic, the robot mode's periodic, POST_PERIODIC tasks. On a mode change, before the loop: STOP
 * tasks, stopMode, robotStopMode of the previous mode, then robotStartMode, startMode, START tasks of the new mode.
 * <p>
 * <b>Housekeeping.</b> The trace and data logs of each robot mode, the odometry start/stop, keeping the robot pose from
 * Autonomous for TeleOp, canceling and zero calibrating all subsystems, stopping the robot when communication is lost,
 * and converting field poses to the robot's alliance.
 * <p>
 * <b>Alliance conversion.</b> Season code writes field positions once, in inches, for one alliance (RED by default, see
 * Params.setPoseAlliance), and converts them for the other one. It works in the field frame selected in TrcField: the
 * WPILib frame (origin at the field center) or one with another origin (setOrigin), as long as its X axis is along the
 * field length. A mirrored field is mirrored across the line between the alliances (same Y, left and right headings
 * swapped); a symmetrical field is rotated 180 degrees about the field center. A relative pose is a robot-relative
 * displacement (e.g. a waypoint of an incremental path): it is the same on a symmetrical field, and mirrored sideways
 * (Y and the heading change flipped) on a mirrored field.
 * <p>
 * The season's robot class creates and initializes the robot in its constructor: it selects the field and the team
 * folder, creates the drive base, controllers, indicators, vision and subsystems, then calls setupRobotModes. The
 * constructor runs on the main robot thread, the thread that also runs the loop. The season's robot class overrides
 * onStartMode, onStopMode and robotModePeriodic for its own work.
 */
public abstract class TrcRobot extends OpModeRobot
{
    private static final String moduleName = TrcRobot.class.getSimpleName();
    private static final boolean debugLoopTimeEnabled = false;
    public static final double DEF_LOOP_PERIOD = 0.01;      //in sec (100 Hz)
    /**
     * The default CAN bus of CAN devices created without a CAN bus name. Robot code can override it: call
     * TrcCANBus.setDefaultBusName at the beginning of its constructor, before creating any CAN device.
     */
    public static final String DEF_CANBUS_NAME = "can_s0";
    private static final double SLOW_LOOP_INTERVAL = 0.05;  //in sec (20 Hz)
    private static final String SIM_POSE_TOPIC = "/TrcSimulation/RobotPose";
    private static final String LOG_FOLDER_NAME = "/tracelogs";

    public enum RunMode
    {
        /**
         * The robot is only in this mode very briefly during initialization.
         */
        INVALID_MODE,

        /**
         * In FRC, the robot is in this mode before competition starts and between mode transitions from Autonomous
         * to TeleOp, for example. (i.e. DISABLED_MODE to AUTO_MODE to DISABLED_MODE to TELEOP_MODE to DISABLED_MODE).
         * This mode does not exist in FTC.
         */
        DISABLED_MODE,

        /**
         * The robot is in this mode during the autonomous period.
         */
        AUTO_MODE,

        /**
         * The robot is in this mode during the operator control period.
         */
        TELEOP_MODE,

        /**
         * The robot is in this mode when Test Mode is selected on the DriverStation.
         */
        TEST_MODE

    }   //enum RunMode

    /**
     * This interface is normally implemented by the main robot code. The methods in this interface is called by
     * the Cooperative Multitasking Scheduler.
     */
    public interface RobotMode
    {
        /**
         * This method is called on the main robot thread when the competition mode is about to start. In FTC, this
         * is called when the "Play" button on the Driver Station is pressed. Typically, you put code that will
         * prepare the robot for start of competition here such as resetting the encoders/sensors and enabling some
         * sensors to start sampling.
         *
         * @param prevMode specifies the previous RunMode it is coming from.
         * @param nextMode specifies the next RunMode it is going into.
         */
        void startMode(RunMode prevMode, RunMode nextMode);

        /**
         * This method is called on the main robot thread when competition mode is about to end. Typically, you put
         * code that will do clean up here such as disabling the sampling of some sensors.
         *
         * @param prevMode specifies the previous RunMode it is coming from.
         * @param nextMode specifies the next RunMode it is going into.
         */
        void stopMode(RunMode prevMode, RunMode nextMode);

        /**
         * This method is called on the main robot thread periodically at PERIODIC_INTERVAL. Typically, you put the
         * competition code here that processes sensor/gamepad inputs and controls the movement of the robot. Code
         * that doesn't require high frequency processing should observe the slowPeriodicLoop parameter and only
         * runs when it is true (e.g. TeleOp control and robot status updates).
         *
         * @param elapsedTime specifies the elapsed time since the mode started.
         * @param slowPeriodicLoop specifies true if it is running the slow periodic loop on the main robot thread,
         *        false otherwise.
         */
        void periodic(double elapsedTime, boolean slowPeriodicLoop);

    }   //interface RobotMode

    /**
     * This class contains the parameters of the robot housekeeping. The caller creates it and sets the options with the
     * chained set methods.
     */
    public static class Params
    {
        private double loopPeriod = DEF_LOOP_PERIOD;
        private boolean mirroredField = false;
        private Alliance poseAlliance = Alliance.RED;
        private boolean traceLogEnabled = false;
        private boolean dataLogEnabled = false;
        private BooleanSupplier zeroCalSupplier = null;
        private boolean odometryInDisabled = false;

        /**
         * This method returns the string form of the object.
         *
         * @return string form of the object.
         */
        @Override
        public String toString()
        {
            return "(loopPeriod=" + loopPeriod +
                   ",mirroredField=" + mirroredField +
                   ",poseAlliance=" + poseAlliance +
                   ",traceLogEnabled=" + traceLogEnabled +
                   ",dataLogEnabled=" + dataLogEnabled +
                   ",hasZeroCal=" + (zeroCalSupplier != null) +
                   ",odometryInDisabled=" + odometryInDisabled + ")";
        }   //toString

        /**
         * This method sets the main loop period.
         *
         * @param loopPeriod specifies the main loop period in seconds, must be greater than 0.
         * @return this object for chaining.
         */
        public Params setLoopPeriod(double loopPeriod)
        {
            this.loopPeriod = loopPeriod;
            return this;
        }   //setLoopPeriod

        /**
         * This method sets how the two halves of the field match.
         *
         * @param mirroredField specifies true if the field is mirrored between the alliances, false if it is
         *        symmetrical (rotated 180 degrees about the field center).
         * @return this object for chaining.
         */
        public Params setMirroredField(boolean mirroredField)
        {
            this.mirroredField = mirroredField;
            return this;
        }   //setMirroredField

        /**
         * This method sets the alliance the season's field poses are written for. The poses are converted for the other
         * alliance. The default is RED, because the WPILib field frame is the view of a red driver: heading 0 is
         * straight ahead, X increases away from the driver and Y increases to the left.
         *
         * @param poseAlliance specifies the alliance the poses are written for.
         * @return this object for chaining.
         */
        public Params setPoseAlliance(Alliance poseAlliance)
        {
            this.poseAlliance = poseAlliance;
            return this;
        }   //setPoseAlliance

        /**
         * This method enables the trace log and the data log. Each robot mode gets its own files.
         *
         * @param traceLogEnabled specifies true to write trace logs.
         * @param dataLogEnabled specifies true to write data logs of the subsystem data.
         * @return this object for chaining.
         */
        public Params setLogsEnabled(boolean traceLogEnabled, boolean dataLogEnabled)
        {
            this.traceLogEnabled = traceLogEnabled && TrcSimulator.isLogsEnabled();
            this.dataLogEnabled = dataLogEnabled && TrcSimulator.isLogsEnabled();
            return this;
        }   //setLogsEnabled

        /**
         * This method enables zero calibrating all subsystems when a mode other than Autonomous starts, if they have
         * not been zero calibrated since the program started. Autonomous calls zeroCalibrate itself.
         *
         * @param zeroCalSupplier specifies the method to check if zero calibration is allowed (e.g. a dashboard
         *        switch).
         * @return this object for chaining.
         */
        public Params setZeroCalOnStart(BooleanSupplier zeroCalSupplier)
        {
            this.zeroCalSupplier = zeroCalSupplier;
            return this;
        }   //setZeroCalOnStart

        /**
         * This method sets whether the odometry also runs in Disabled. If it does, it runs all the time and keeps the
         * robot pose from one robot mode to the next. The robot can then be localized by vision while it is placed
         * before a match (see TrcVisionLocalizer), and Autonomous starts with that pose. If it doesn't, every robot
         * mode starts with a robot pose of 0, except that TeleOp continues with the one from the end of Autonomous.
         *
         * @param odometryInDisabled specifies true to run the odometry in Disabled too, false to only run it while the
         *        robot is enabled.
         * @return this object for chaining.
         */
        public Params setOdometryInDisabled(boolean odometryInDisabled)
        {
            this.odometryInDisabled = odometryInDisabled;
            return this;
        }   //setOdometryInDisabled

    }   //class Params

    /**
     * This class is the WPILib opmode that runs a robot mode object. WPILib creates a new one each time the opmode is
     * selected, but the robot mode object is created once and lives as long as the robot program.
     */
    private class ModeOpMode implements OpMode
    {
        private final RunMode runMode;
        private final RobotMode robotMode;

        /**
         * Constructor: Creates an instance of the object.
         *
         * @param runMode specifies the run mode of the opmode.
         * @param robotMode specifies the robot mode object to run.
         */
        private ModeOpMode(RunMode runMode, RobotMode robotMode)
        {
            this.runMode = runMode;
            this.robotMode = robotMode;
        }   //ModeOpMode

        /**
         * This method is called once when the robot is enabled with this opmode selected. There is no end method: the
         * mode is stopped by the change to the next mode, which happens in the same loop.
         */
        @Override
        public void start()
        {
            try
            {
                changeMode(runMode);
            }
            catch (Exception e)
            {
                handleException(e);
                throw e;
            }
        }   //start

        /**
         * This method is called periodically while the opmode is running, after enabledPeriodic.
         */
        @Override
        public void periodic()
        {
            try
            {
                runModePeriodic(robotMode);
            }
            catch (Exception e)
            {
                handleException(e);
                throw e;
            }
        }   //periodic

    }   //class ModeOpMode

    private static RunMode currRunMode = RunMode.INVALID_MODE;
    private static volatile BooleanSupplier stopRequestedSupplier = null;
    private static volatile Runnable sensorCacheRefresher = null;
    private static volatile DoubleSupplier batteryVoltageSupplier = null;

    public final TrcDbgTrace globalTracer;
    private final String robotName;
    private final Params params;
    private final TrcBuildInfo buildInfo;
    private static String teamFolderPath = null;
    private TrcDriveBase driveBase = null;
    // Robot pose at the end of Autonomous, restored by the following TeleOp.
    private TrcPose2d endOfAutoRobotPose = null;
    // Odometry that also runs in Disabled is started once, by the first robot mode.
    private boolean odometryStarted = false;
    // Name for the log files of the current mode, null if no mode has started yet.
    private String modeLogName = null;
    private boolean zeroCalibrated = false;
    private boolean commLossXModeActive = false;

    private static TrcRobot instance;
    private final Thread robotThread;
    private final long robotInitStartNanoTime;
    private TrcWatchdogMgr.Watchdog robotThreadWatchdog;
    private boolean robotInitCompleted = false;

    private final TrcLoopProfiler robotMainLoopProfiler = new TrcLoopProfiler(moduleName);
    private static long loopCounter = 0;
    private static long slowLoopCounter = 0;
    private double nextSlowLoopTime = 0.0;
    // Publishes the pose of the simulated robot in meters, null until there is one.
    private StructPublisher<Pose2d> simPosePublisher = null;
    private double modeElapsedTime = 0.0;
    private boolean slowPeriodicLoop = false;
    private boolean loopBegun = false;
    private RunMode currMode = RunMode.INVALID_MODE;

    private RobotMode teleOpMode = null;
    private RobotMode autoMode = null;
    private RobotMode testMode = null;
    private RobotMode disabledMode = null;
    private boolean robotModesSet = false;
    private TrcEvent commStatusEvent = null;
    private TrcEvent.Callback commStatusEventCallback = null;
    private boolean prevCommStatus = false;

    /**
     * Constructor: Creates an instance of the object. WPILib runs the loop at a fixed period that cannot be changed
     * afterwards. Call getPeriod to get it.
     *
     * @param robotName specifies the robot name.
     * @param params specifies the robot parameters.
     */
    protected TrcRobot(String robotName, Params params)
    {
        super(validateLoopPeriod(params.loopPeriod));

        if (instance != null)
        {
            throw new IllegalStateException(moduleName + " has already been instantiated.");
        }
        // All trclib times (TrcTimer, trace and data logs, timestamps) run on the WPILib monotonic clock, which is in
        // nanoseconds. Set it before any timer is set: changing it moves all times.
        TrcTimer.setPlatformTimeSource(RobotController::getMonotonicTime);
        this.robotInitStartNanoTime = TrcTimer.getNanoTime();
        TrcRobot.setBatteryVoltageSupplier(RobotController::getBatteryVoltage);
        TrcCANBus.setDefaultBusName(DEF_CANBUS_NAME);
        if (isSimulation())
        {
            // Simulated motors only run while the robot is enabled, and the battery voltage drops with their current.
            TrcSimulator.setPlatformHooks(RobotState::isEnabled, SystemcoreSim::setVInVoltage);
            TrcSimulator.setHardwareSimulated(true);
            TrcTimer.setSimulatedTime();
        }
        this.globalTracer = TrcDbgTrace.getGlobalTracer();
        DataLogManager.start();
        this.params = params;
        this.buildInfo = TrcBuildInfo.getBuildInfo();
        this.robotName = robotName;
        instance = this;
        printBanner();

        this.robotThread = Thread.currentThread();
        this.robotThreadWatchdog = TrcWatchdogMgr.registerWatchdog(robotThread.getName() + ".watchdog");
        TrcEvent.registerEventCallback();
        // The robot code normally closes the logs at a mode change. This closes a log still open when the program
        // exits normally (e.g. closing the simulator), so its last buffered data is written.
        Runtime.getRuntime().addShutdownHook(new Thread(this::closeLogs, moduleName + ".shutdown"));
    }   //TrcRobot

    /**
     * This method checks the loop period before it is passed to WPILib.
     *
     * @param loopPeriod specifies the main loop period in seconds.
     * @return the same loop period.
     * @throws IllegalArgumentException if the loop period is not greater than 0.
     */
    private static double validateLoopPeriod(double loopPeriod)
    {
        if (!(loopPeriod > 0.0))
        {
            throw new IllegalArgumentException(
                moduleName + ": loopPeriod must be greater than 0 (" + loopPeriod + "), WPILib cannot run a free " +
                "running loop.");
        }

        return loopPeriod;
    }   //validateLoopPeriod

    /**
     * This method returns the saved instance. This is a static method. So other class can get to this class instance
     * by calling getInstance(). This is very useful for other classes that need to access the public fields and
     * methods.
     *
     * @return save instance of this class.
     */
    public static TrcRobot getInstance()
    {
        return instance;
    }   //getInstance

    /**
     * This method returns the robot name.
     *
     * @return robot name.
     */
    @Override
    public String toString()
    {
        return robotName;
    }   //toString

    /**
     * This method delays the specified time and crash the program with a given message.
     *
     * @param delay specifies delay in seconds.
     * @param msg specifies the RuntimeException message.
     */
    public static void delayCrash(double delay, String msg)
    {
        TrcTimer timer = new TrcTimer("DelayCrash");
        timer.set(
            delay,
            (ctxt, canceled) ->
            {
                DataLogManager.getLog().flush();
                throw new RuntimeException(msg);
            }, null);
    }   //delayCrash

    /**
     * This method returns the loop counter. This is very useful for code to determine if it is called
     * multiple times in the same loop. For example, it can be used to optimize sensor access so that if
     * the sensor is accessed in the same loop, there is no reason to create a new bus transaction to get "fresh"
     * data from the sensor.
     *
     * @return loop counter value.
     */
    public static long getLoopCounter()
    {
        return loopCounter;
    }   //getLoopCounter

    /**
     * This method returns the slow loop counter. This is very useful for code to determine if it is called
     * multiple times in the same slow loop. For example, it can be used to optimize sensor access so that if
     * the sensor is accessed in the same loop, there is no reason to create a new bus transaction to get "fresh"
     * data from the sensor.
     *
     * @return slow loop counter value.
     */
    public static long getSlowLoopCounter()
    {
        return slowLoopCounter;
    }   //getSlowLoopCounter

    /**
     * This method returns the current run mode.
     *
     * @return current run mode.
     */
    public RunMode getCurrentRunMode()
    {
        return currMode;
    }   //getCurrentRunMode

    /**
     * This method is called by the subclass once, in its constructor, to set up various robot mode objects. It
     * publishes the TeleOp, Autonomous and Test mode objects to the Driver Station as the opmodes "TeleOp", "Auto" and
     * "Test". Test is a Utility opmode in WPILib. The Disabled mode object runs whenever no opmode is running.
     *
     * @param teleOpMode specifies the TeleOp mode object, null if none.
     * @param autoMode specifies the Autonomous mode object, null if none.
     * @param testMode specifies the Test mode object, null if none.
     * @param disabledMode specifies the Disabled mode object, null if none.
     */
    public void setupRobotModes(RobotMode teleOpMode, RobotMode autoMode, RobotMode testMode, RobotMode disabledMode)
    {
        if (robotModesSet)
        {
            throw new IllegalStateException("Robot modes have already been set up.");
        }

        this.teleOpMode = teleOpMode;
        this.autoMode = autoMode;
        this.testMode = testMode;
        this.disabledMode = disabledMode;
        robotModesSet = true;

        addModeOpMode(org.wpilib.hardware.hal.RobotMode.TELEOPERATED, "TeleOp", RunMode.TELEOP_MODE, teleOpMode);
        addModeOpMode(org.wpilib.hardware.hal.RobotMode.AUTONOMOUS, "Auto", RunMode.AUTO_MODE, autoMode);
        addModeOpMode(org.wpilib.hardware.hal.RobotMode.UTILITY, "Test", RunMode.TEST_MODE, testMode);
        publishOpModes();
    }   //setupRobotModes

    /**
     * This method adds the opmode that runs the specified robot mode object. It does nothing if there is none.
     *
     * @param wpilibMode specifies the WPILib robot mode the opmode is selected in.
     * @param name specifies the opmode name on the Driver Station.
     * @param runMode specifies the run mode of the opmode.
     * @param robotMode specifies the robot mode object to run, null if none.
     */
    private void addModeOpMode(
        org.wpilib.hardware.hal.RobotMode wpilibMode, String name, RunMode runMode, RobotMode robotMode)
    {
        if (robotMode != null)
        {
            addOpMode(wpilibMode, name, () -> new ModeOpMode(runMode, robotMode));
        }
    }   //addModeOpMode

    /**
     * This method returns the TeleOp robot mode object.
     *
     * @return TeleOp robot mode object or null if not yet set.
     */
    public RobotMode getTeleOpMode()
    {
        return teleOpMode;
    }   //getTeleOpMode

    /**
     * This method returns the Autonomous robot mode object.
     *
     * @return Autonomous robot mode object or null if not yet set.
     */
    public RobotMode getAutoMode()
    {
        return autoMode;
    }   //getAutoMode

    /**
     * This method returns the Test robot mode object.
     *
     * @return Test robot mode object or null if not yet set.
     */
    public RobotMode getTestMode()
    {
        return testMode;
    }   //getTestMode

    /**
     * This method returns the Disabled robot mode object.
     *
     * @return Disabled robot mode object or null if not yet set.
     */
    public RobotMode getDisabledMode()
    {
        return disabledMode;
    }   //getDisabledMode

    /**
     * This method sends a heart beat to the main robot thread watchdog. This is important if during robot init time
     * that the user code decided to synchronously busy wait for something, it must periodically call this method to
     * prevent the watchdog from complaining.
     */
    public void sendWatchdogHeartBeat()
    {
        if (Thread.currentThread() == robotThread)
        {
            if (robotThreadWatchdog != null)
            {
                TrcEvent.performEventCallback();
                robotThreadWatchdog.sendHeartBeat();
            }
            else
            {
                globalTracer.traceWarn(moduleName, "Robot thread watchdog has not been created yet.");
                TrcDbgTrace.printThreadStack();
            }
        }
        else
        {
            globalTracer.traceWarn(moduleName, "Caller must be on the main robot thread to call this.");
            TrcDbgTrace.printThreadStack();
        }
    }   //sendWatchdogHeartBeat

    /**
     * This method returns the Comm Status.
     *
     * @return true if comm is still active, false if we lost comm.
     */
    public boolean getCommStatus()
    {
        // If there is a brownout, isSysActive also returns false but it doesn't mean we lost comm.
        // We lost comm only if both isSysActive and isBrownedOut are false.
        return RobotController.isSysActive() || RobotController.isBrownedOut();
    }   //getCommStatus

    /**
     * This method enables/disables Comm Status monitoring. This is very useful for detecting comm lost or comm
     * reconnect.
     *
     * @param callback specifies the callback handler to enable Comm Status monitoring, null to disable.
     */
    public void setCommStatusMonitorEnabled(TrcEvent.Callback callback)
    {
        if (callback != null)
        {
            commStatusEvent = new TrcEvent("CommStatus");
            prevCommStatus = getCommStatus();
        }
        else
        {
            commStatusEvent = null;
        }
        this.commStatusEventCallback = callback;
    }   //setCommStatusMonitorEnabled

    /**
     * This method returns the commStatusEvent object if Comm Status Monitor is enabled.
     *
     * @return commStatusEvent object, null if Comm Status Monitor is not enabled.
     */
    public TrcEvent getCommStatusEvent()
    {
        return commStatusEvent;
    }   //getCommStatusEvent

    //
    // Overrides OpModeRobot methods. They are final because the TRC framework runs in them: the season code goes in
    // onStartMode, onStopMode, robotModePeriodic and the robot mode objects.
    //

    /**
     * This method is called by WPILib when the robot becomes disabled, including once when the program starts.
     */
    @Override
    public final void disabledStart()
    {
        try
        {
            // Already in Disabled mode if the robot was enabled without a running opmode.
            if (currMode != RunMode.DISABLED_MODE)
            {
                changeMode(RunMode.DISABLED_MODE);
            }
        }
        catch (Exception e)
        {
            handleException(e);
            throw e;
        }
    }   //disabledStart

    /**
     * This method is called by WPILib periodically while the robot is disabled.
     */
    @Override
    public final void disabledPeriodic()
    {
        try
        {
            beginLoop();
            runModePeriodic(disabledMode);
        }
        catch (Exception e)
        {
            handleException(e);
            throw e;
        }
    }   //disabledPeriodic

    /**
     * This method is called by WPILib periodically while an opmode is running, before the periodic method of the
     * opmode.
     */
    @Override
    public final void enabledPeriodic()
    {
        try
        {
            beginLoop();
        }
        catch (Exception e)
        {
            handleException(e);
            throw e;
        }
    }   //enabledPeriodic

    /**
     * This method is called by WPILib at the end of every loop.
     */
    @Override
    public final void robotPeriodic()
    {
        try
        {
            if (!loopBegun)
            {
                // Neither disabledPeriodic nor enabledPeriodic was called: the robot is enabled but no opmode is
                // running (none selected, or an unknown one). WPILib doesn't call disabledStart in this case, so stop
                // the previous mode here, or it would keep the robot moving.
                if (currMode != RunMode.DISABLED_MODE)
                {
                    globalTracer.traceWarn(moduleName, "Robot is enabled without an opmode, running Disabled mode.");
                    changeMode(RunMode.DISABLED_MODE);
                }
                beginLoop();
                runModePeriodic(disabledMode);
            }
            endLoop();
        }
        catch (Exception e)
        {
            handleException(e);
            throw e;
        }
    }   //robotPeriodic

    /**
     * This method is called by WPILib at the end of every loop when the program runs in simulation. It advances the
     * simulated motors and publishes where the simulated robot really is, for a field view (e.g. in AdvantageScope).
     * Override it to simulate more (e.g. sensors), and call super.simulationPeriodic first.
     */
    @Override
    public void simulationPeriodic()
    {
        TrcSimDriveBase simDriveBase = TrcSimulator.getDriveBase();

        TrcSimulator.update();
        if (simDriveBase != null)
        {
            if (simPosePublisher == null)
            {
                simPosePublisher = NetworkTableInstance.getDefault()
                    .getStructTopic(SIM_POSE_TOPIC, Pose2d.struct).publish();
            }
            simPosePublisher.set(simDriveBase.getPose().toPose2d());
        }
    }   //simulationPeriodic

    /**
     * This method is called to shut down the TRC framework and release the WPILib resources. WPILib doesn't call it
     * when the robot program ends because the process exits. It must be called on the thread that created the object.
     */
    @Override
    public void close()
    {
        TrcEvent.unregisterEventCallback();
        if (robotThreadWatchdog != null)
        {
            robotThreadWatchdog.unregister();
            robotThreadWatchdog = null;
        }
        TrcPeriodicThread.setRobotInitialized(false);
        TrcMotor.clearOdometryMotorsList(true);
        TrcTaskMgr.shutdown();
        TrcSimulator.shutdown();
        closeLogs();
        instance = null;
        super.close();
    }   //close

    /**
     * This method returns the robot mode object of the specified run mode.
     *
     * @param runMode specifies the run mode.
     * @return robot mode object, null if none.
     */
    private RobotMode getRobotModeObject(RunMode runMode)
    {
        return switch (runMode)
        {
            case DISABLED_MODE -> disabledMode;
            case AUTO_MODE -> autoMode;
            case TELEOP_MODE -> teleOpMode;
            case TEST_MODE -> testMode;
            default -> null;
        };
    }   //getRobotModeObject

    /**
     * This method stops the current mode and starts the specified mode. It also restarts the mode if it is the same as
     * the current mode. The first mode change marks the end of the robot initialization.
     *
     * @param newMode specifies the mode to start.
     */
    private void changeMode(RunMode newMode)
    {
        final RunMode prevMode = currMode;
        long startNanoTime;
        RobotMode robotMode;

        if (!robotInitCompleted)
        {
            // The subclass constructor has finished, tell all periodic threads to start running.
            robotMainLoopProfiler.recordProfilePointElapsedTime("RobotInit", robotInitStartNanoTime, false);
            TrcPeriodicThread.setRobotInitialized(true);
            robotInitCompleted = true;
        }

        currMode = newMode;
        globalTracer.traceInfo(moduleName, "*** Transitioning from " + prevMode + " to " + currMode + " ***");

        if (prevMode != RunMode.INVALID_MODE)
        {
            //
            // Execute all stop tasks for previous mode.
            //
            globalTracer.traceDebug(moduleName, "Running %s.stopTask.", prevMode);
            startNanoTime = TrcTimer.getNanoTime();
            TrcTaskMgr.executeTaskType(TrcTaskMgr.TaskType.STOP_TASK, prevMode, false);
            robotMainLoopProfiler.recordProfilePointElapsedTime("StopTask", startNanoTime, true);
            //
            // Stop previous mode.
            //
            globalTracer.traceDebug(moduleName, "Running %s.stopMode.", prevMode);
            startNanoTime = TrcTimer.getNanoTime();
            robotMode = getRobotModeObject(prevMode);
            if (robotMode != null)
            {
                robotMode.stopMode(prevMode, currMode);
            }
            robotMainLoopProfiler.recordProfilePointElapsedTime("StopMode", startNanoTime, true);
            //
            // Run robotStopMode for the previous mode.
            //
            globalTracer.traceDebug(moduleName, "Running %s.robotStopMode.", prevMode);
            startNanoTime = TrcTimer.getNanoTime();
            robotStopMode(prevMode, currMode);
            robotMainLoopProfiler.recordProfilePointElapsedTime("RobotStopMode", startNanoTime, true);

            if (debugLoopTimeEnabled)
            {
                TrcTaskMgr.printAllRegisteredTasks();
            }
        }

        TrcRobot.setRunMode(currMode);
        TrcTimer.recordModeStartTime();
        if (currMode != RunMode.DISABLED_MODE)
        {
            // Mark the mode start (e.g. the match start in Autonomous) for the trace log and data log names. The logs
            // are usually opened earlier, in Disabled mode.
            TrcDbgTrace.markModeStart();
            TrcDataLog.markModeStart();
        }
        //
        // Run robotStartMode for the current mode.
        //
        globalTracer.traceDebug(moduleName, "Running %s.robotStartMode.", currMode);
        startNanoTime = TrcTimer.getNanoTime();
        robotStartMode(currMode, prevMode);
        robotMainLoopProfiler.recordProfilePointElapsedTime("RobotStartMode", startNanoTime, true);
        //
        // Start current mode.
        //
        globalTracer.traceDebug(moduleName, "Running %s.startMode.", currMode);
        startNanoTime = TrcTimer.getNanoTime();
        robotMode = getRobotModeObject(currMode);
        if (robotMode != null)
        {
            robotMode.startMode(prevMode, currMode);
        }
        robotMainLoopProfiler.recordProfilePointElapsedTime("StartMode", startNanoTime, true);
        //
        // Execute all start tasks for current mode.
        //
        globalTracer.traceDebug(moduleName, "Running %s.startTask.", currMode);
        startNanoTime = TrcTimer.getNanoTime();
        TrcTaskMgr.executeTaskType(TrcTaskMgr.TaskType.START_TASK, currMode, false);
        robotMainLoopProfiler.recordProfilePointElapsedTime("StartTask", startNanoTime, true);
        //
        // Reset all performance counters for the mode. The first loop of the mode is a slow loop.
        //
        loopCounter = 0;
        slowLoopCounter = 0;
        nextSlowLoopTime = 0.0;
    }   //changeMode

    /**
     * This method runs the part of the loop before the periodic method of the robot mode: loop timing, Comm Status
     * Monitor, PRE_PERIODIC tasks, event callbacks and robotModePeriodic.
     */
    private void beginLoop()
    {
        loopBegun = true;
        TrcTaskMgr.beginMainLoop(getPeriod());
        robotMainLoopProfiler.recordLoopStartTime();
        modeElapsedTime = TrcTimer.getModeElapsedTime();
        double currTime = robotMainLoopProfiler.getLoopStartTime();
        slowPeriodicLoop = currTime >= nextSlowLoopTime;

        loopCounter++;
        if (slowPeriodicLoop)
        {
            // Schedule from the previous due time, so the average rate is right even if the slow loop interval is not
            // a multiple of the loop period. Start over from the current time if it is late by an interval or more.
            nextSlowLoopTime += SLOW_LOOP_INTERVAL;
            if (nextSlowLoopTime <= currTime)
            {
                nextSlowLoopTime = currTime + SLOW_LOOP_INTERVAL;
            }
            slowLoopCounter++;
        }
        // Comm Status Monitor is enabled.
        if (commStatusEventCallback != null)
        {
            boolean commStatus = getCommStatus();

            if (prevCommStatus ^ commStatus)
            {
                globalTracer.traceInfo(
                    moduleName,
                    "***** CommStatus: Comm is " + (commStatus? "connected": "disconnected") + ". *****");
                commStatusEvent.setCallback(commStatusEventCallback, commStatus);
                commStatusEvent.signal();
                prevCommStatus = commStatus;
            }
        }
        //
        // PrePeriodic.
        //
        globalTracer.traceDebug(moduleName, "Running prePeriodicTask.");
        long startNanoTime = TrcTimer.getNanoTime();
        TrcTaskMgr.executeTaskType(TrcTaskMgr.TaskType.PRE_PERIODIC_TASK, currMode, slowPeriodicLoop);
        robotMainLoopProfiler.recordProfilePointElapsedTime("PrePeriodicTask", startNanoTime, true);
        //
        // Perform event callback here because pre-periodic tasks have finished processing sensor inputs and
        // may have signaled events. We will do all the callbacks before running periodic code.
        //
        TrcEvent.performEventCallback();

        startNanoTime = TrcTimer.getNanoTime();
        robotModePeriodic(currMode, slowPeriodicLoop);
        robotMainLoopProfiler.recordProfilePointElapsedTime("RobotModePeriodic", startNanoTime, true);
    }   //beginLoop

    /**
     * This method runs the periodic method of the specified robot mode object.
     *
     * @param robotMode specifies the robot mode object, null if none.
     */
    private void runModePeriodic(RobotMode robotMode)
    {
        globalTracer.traceDebug(moduleName, "Running periodic.");
        long startNanoTime = TrcTimer.getNanoTime();
        if (robotMode != null)
        {
            robotMode.periodic(modeElapsedTime, slowPeriodicLoop);
        }
        robotMainLoopProfiler.recordProfilePointElapsedTime("Periodic", startNanoTime, true);
    }   //runModePeriodic

    /**
     * This method runs the part of the loop after the periodic method of the robot mode: POST_PERIODIC tasks, the
     * dashboard running time and the watchdog heart beat. WPILib also checks for loop overruns, but it cannot tell
     * which task is slow.
     */
    private void endLoop()
    {
        loopBegun = false;
        //
        // PostPeriodic.
        //
        globalTracer.traceDebug(moduleName, "Running postPeriodicTask.");
        long startNanoTime = TrcTimer.getNanoTime();
        TrcTaskMgr.executeTaskType(TrcTaskMgr.TaskType.POST_PERIODIC_TASK, currMode, slowPeriodicLoop);
        robotMainLoopProfiler.recordProfilePointElapsedTime("PostPeriodicTask", startNanoTime, true);

        startNanoTime = TrcTimer.getNanoTime();
        if (slowPeriodicLoop)
        {
            //
            // Only update dashboard running time at periodic rate.
            //
            TrcDashboard dashboard = TrcDashboard.getInstance();
            if (dashboard != null)
            {
                dashboard.displayPrintf(
                    0, "[%3d:%06.3f] %s", (int)(modeElapsedTime/60), modeElapsedTime%60, currMode);
            }
        }
        robotMainLoopProfiler.recordProfilePointElapsedTime("UpdateTask", startNanoTime, true);

        TrcTaskMgr.endMainLoop();
        robotThreadWatchdog.sendHeartBeat();
    }   //endLoop

    /**
     * This method is called when the loop throws an exception, before it is thrown on to WPILib, which ends the robot
     * program. It records the exception in the trace log and closes the logs.
     *
     * @param e specifies the exception.
     */
    private void handleException(Exception e)
    {
        globalTracer.traceFatal(moduleName, "Caught unexpected exception:\n" + e);
        TrcDbgTrace.printExceptionStack(e);
        closeLogs();
    }   //handleException

    /**
     * This method closes the trace log and the data log if they are still open, so their last buffered data is written.
     */
    private void closeLogs()
    {
        if (TrcDbgTrace.isTraceLogOpened())
        {
            globalTracer.traceWarn(moduleName, "Trace log still open at exit, closing it.");
            TrcDbgTrace.closeTraceLog(null);
        }

        if (TrcDataLog.isOpen())
        {
            globalTracer.traceWarn(moduleName, "Data log still open at exit, closing it.");
            TrcDataLog.close(null);
        }
    }   //closeLogs

    /**
     * This method prints the robot name and the build info to the trace log.
     */
    private void printBanner()
    {
        StringBuilder banner = new StringBuilder(
            "\n****************************************\n" +
            "*** Host Name:\t" + getHostName() + "\n" +
            "*** Robot Name:\t" + robotName + "\n");

        if (buildInfo != null)
        {
            banner.append(
                "*** Build Host:\t" + buildInfo.buildHost + "\n" +
                "*** Build User:\t" + buildInfo.buildUser + "\n" +
                "*** Build Time:\t" + buildInfo.buildTimestamp + "\n" +
                "*** Build Branch:\t" + buildInfo.buildBranch);
        }
        banner.append("\n****************************************\n");
        globalTracer.traceInfo(moduleName, banner.toString());
    }   //printBanner

    /**
     * This method prints the performance metrics of all loops and taska.
     *
     * @param tracer specifies the tracer to be used for printing the performance metrics.
     */
    public void printPerformanceMetrics(TrcDbgTrace tracer)
    {
        robotMainLoopProfiler.printPerformanceMetrics(tracer);
        TrcTaskMgr.printTaskPerformanceMetrics();
    }   //printPerformanceMetrics

    /**
     * This method returns the host name of the robot controller.
     *
     * @return host name.
     */
    private String getHostName()
    {
        String hostName = null;

        try
        {
            byte[] buff = new byte[256];
            Process proc = Runtime.getRuntime().exec(new String[] {"hostname"});
            InputStream inStream = proc.getInputStream();
            int length = inStream.read(buff, 0, buff.length);
            if (length > 0)
            {
                hostName = new String(buff, 0, length).trim();
            }
        }
        catch(IOException e)
        {
            e.printStackTrace();
        }

        return hostName;
    }   //getHostName

    //
    // Robot housekeeping.
    //

    /**
     * This method sets the drive base for the housekeeping. Call it when the drive base is created.
     *
     * @param driveBase specifies the drive base, null if there is none.
     */
    protected void setDriveBase(TrcDriveBase driveBase)
    {
        this.driveBase = driveBase;
    }   //setDriveBase

    /**
     * This method selects the folder of the team's files (e.g. logs, calibration data) and creates it if it does not
     * exist. Call it at the beginning of the season's robot constructor.
     *
     * @param volumePath specifies the volume to use if it is there and can be written (e.g. a USB drive).
     * @param defVolumePath specifies the volume to use otherwise.
     * @param folderName specifies the name of the team folder on the volume, starting with a slash.
     */
    protected void setTeamFolder(String volumePath, String defVolumePath, String folderName)
    {
        File volume = new File(volumePath);
        String path = (volume.isDirectory() && volume.canWrite()? volumePath: defVolumePath) + folderName;
        File folder = new File(path);

        if (!folder.isDirectory() && !folder.mkdirs())
        {
            globalTracer.traceErr(moduleName, "Failed to create the team folder " + path + ".");
        }
        teamFolderPath = path;
    }   //setTeamFolder

    /**
     * This method returns the folder of the team's files.
     *
     * @return team folder path.
     * @throws IllegalStateException if setTeamFolder has not been called.
     */
    public static String getTeamFolderPath()
    {
        if (teamFolderPath == null)
        {
            throw new IllegalStateException(moduleName + ": setTeamFolder must be called first.");
        }

        return teamFolderPath;
    }   //getTeamFolderPath

    /**
     * This method is called when a robot mode is about to start. Entering Disabled mode, it closes the logs of the
     * previous mode and opens new ones, so that opening a file doesn't delay the start of a match. For the other modes,
     * it turns on the logs and odometry, restores the robot pose from Autonomous for TeleOp and zero calibrates the
     * subsystems if they have not been. It then calls onStartMode for the season's start work.
     *
     * @param runMode specifies the robot mode that is about to start.
     * @param prevMode specifies the previous robot mode.
     */
    public void robotStartMode(RunMode runMode, RunMode prevMode)
    {
        // The logs of a mode are named with the match info at its start. It may be gone or be the one of the next match
        // when they are closed.
        String prevLogName = modeLogName;
        modeLogName = getModeLogName(runMode);

        if (params.odometryInDisabled && driveBase != null && !odometryStarted)
        {
            driveBase.setOdometryEnabled(true);
            odometryStarted = true;
        }

        if (runMode == RunMode.DISABLED_MODE)
        {
            startNewLogs(prevLogName);
        }
        else
        {
            if (params.traceLogEnabled)
            {
                TrcDbgTrace.setTraceLogEnabled(true);
            }

            if (params.dataLogEnabled)
            {
                TrcSubsystem.startDataLogTask();
            }

            if (driveBase != null)
            {
                setCommLossXModeEnabled(false);
                if (!params.odometryInDisabled)
                {
                    startOdometry(runMode);
                }
            }

            // Autonomous zero calibrates after it has set the robot start position.
            if (runMode != RunMode.AUTO_MODE && !zeroCalibrated && params.zeroCalSupplier != null &&
                params.zeroCalSupplier.getAsBoolean())
            {
                zeroCalibrate(null, null);
            }
        }
        onStartMode(runMode, prevMode);
        globalTracer.traceInfo(moduleName, new Date() + ": ***** " + runMode + " *****");
        globalTracer.traceInfo(
            moduleName, "MatchInfo: fms=%s, event=\"%s\", type=%s, number=%d, replay=%d, alliance=%s, station=%s, " +
            "gameData=\"%s\"",
            RobotState.isFMSAttached(), MatchState.getEventName(), MatchState.getMatchType(),
            MatchState.getMatchNumber(), MatchState.getReplayNumber(), MatchState.getAlliance().orElse(null),
            MatchState.getLocation().orElse(0), MatchState.getGameData().orElse(""));
        globalTracer.traceInfo(moduleName, "<BuildInfo " + buildInfo + " />");
    }   //robotStartMode

    /**
     * This method is called by robotStartMode for the season's start work (e.g. enable gyro assist, reset LEDs). The
     * default does nothing.
     *
     * @param runMode specifies the robot mode that is about to start.
     * @param prevMode specifies the previous robot mode.
     */
    protected void onStartMode(RunMode runMode, RunMode prevMode)
    {
    }   //onStartMode

    /**
     * This method is called right after a robot mode has stopped. It cancels all operations, saves the robot pose at
     * the end of Autonomous, turns off odometry, calls onStopMode for the season's stop work, prints the performance
     * metrics and turns off the trace log.
     *
     * @param runMode specifies the robot mode that has stopped.
     * @param nextMode specifies the next robot mode.
     */
    public void robotStopMode(RunMode runMode, RunMode nextMode)
    {
        // Stop logging the subsystem state before the subsystems are stopped.
        TrcSubsystem.stopDataLogTask();
        cancelAll();

        if (runMode != RunMode.DISABLED_MODE && driveBase != null && !params.odometryInDisabled)
        {
            if (runMode == RunMode.AUTO_MODE)
            {
                endOfAutoRobotPose = driveBase.getFieldPosition();
                globalTracer.traceInfo(moduleName, "Saved robot pose=" + endOfAutoRobotPose);
            }
            driveBase.setOdometryEnabled(false);
        }
        onStopMode(runMode, nextMode);

        if (runMode != RunMode.DISABLED_MODE)
        {
            printPerformanceMetrics(globalTracer);
        }

        if (params.traceLogEnabled)
        {
            TrcDbgTrace.setTraceLogEnabled(false);
        }
    }   //robotStopMode

    /**
     * This method is called by robotStopMode for the season's stop work (e.g. turn LEDs off). The default does nothing.
     *
     * @param runMode specifies the robot mode that has stopped.
     * @param nextMode specifies the next robot mode.
     */
    protected void onStopMode(RunMode runMode, RunMode nextMode)
    {
    }   //onStopMode

    /**
     * This method returns the log file name for a robot mode: {@code <event>_<matchType><nnn>_<mode>}. The match info
     * comes from the FMS or, without one, from what is entered on the driver station. What is not known is left out.
     * The trace log and data log add the date-time stamp in front.
     *
     * @param runMode specifies the robot mode.
     * @return log file name.
     */
    private String getModeLogName(RunMode runMode)
    {
        String event = MatchState.getEventName();
        MatchType matchType = MatchState.getMatchType();
        String logName = runMode.name();

        if (matchType != MatchType.NONE)
        {
            logName = String.format(Locale.US, "%s%03d_%s", matchType, MatchState.getMatchNumber(), logName);
        }

        if (event != null && !event.isBlank())
        {
            // The event name may be typed in by hand, replace what is not allowed in a file name.
            logName = event.trim().replaceAll("[\\\\/:*?\"<>|\\s]+", "_") + "_" + logName;
        }

        return logName;
    }   //getModeLogName

    /**
     * This method closes the trace log and the data log of the previous mode, naming them after the match and the mode,
     * and opens new ones for the next mode. The new trace log is off until the next mode starts, so Disabled mode is
     * not logged.
     *
     * @param logName specifies the log file name of the previous mode, null if there is none.
     */
    private void startNewLogs(String logName)
    {
        if (params.traceLogEnabled)
        {
            if (TrcDbgTrace.isTraceLogOpened())
            {
                TrcDbgTrace.closeTraceLog(logName);
            }
            TrcDbgTrace.openTraceLog(getTeamFolderPath() + LOG_FOLDER_NAME, null);
        }

        if (params.dataLogEnabled)
        {
            if (TrcDataLog.isOpen())
            {
                TrcDataLog.close(logName);
            }
            TrcDataLog.open(getTeamFolderPath() + LOG_FOLDER_NAME, null);
        }
    }   //startNewLogs

    /**
     * This method starts the odometry for a robot mode, if it doesn't run in Disabled.
     *
     * @param runMode specifies the robot mode that is about to start.
     */
    private void startOdometry(RunMode runMode)
    {
        driveBase.setOdometryEnabled(true);
        if (runMode == RunMode.TELEOP_MODE && endOfAutoRobotPose != null)
        {
            driveBase.setFieldPosition(endOfAutoRobotPose);
            globalTracer.traceInfo(moduleName, "Restored robot pose=" + endOfAutoRobotPose);
            // Consume it so it's no longer valid for the next run.
            endOfAutoRobotPose = null;
        }
    }   //startOdometry

    /**
     * This method cancels all pending operations and releases the ownership of all subsystems.
     */
    public void cancelAll()
    {
        globalTracer.traceInfo(moduleName, "Cancel all operations.");
        // Commands and auto tasks first: they are using the drive base and the subsystems.
        TrcCommand.cancelAll();
        TrcAutoTask.cancelAllTasks();
        cancelDriveBase();
        TrcSubsystem.cancelAll();
    }   //cancelAll

    /**
     * This method is called by cancelAll to cancel the drive base. Override it if there is more to cancel (e.g. PID
     * drive and Pure Pursuit drive).
     */
    protected void cancelDriveBase()
    {
        if (driveBase != null) driveBase.stop();
    }   //cancelDriveBase

    /**
     * This method zero calibrates all subsystems.
     *
     * @param owner specifies the owner ID to check if the caller has ownership of the motor.
     * @param completionEvent specifies the event to signal when the zero calibration is done, can be null if not
     *        provided.
     */
    public void zeroCalibrate(String owner, TrcEvent completionEvent)
    {
        globalTracer.traceInfo(moduleName, "Zero calibrate all subsystems.");
        TrcSubsystem.zeroCalibrateAll(owner, completionEvent);
        zeroCalibrated = true;
    }   //zeroCalibrate

    /**
     * This method retracts all appendages for robot high speed traveling.
     */
    public void turtle()
    {
        globalTracer.traceInfo(moduleName, "Turtle mode.");
        TrcSubsystem.resetStateAll();
    }   //turtle

    /**
     * This method enables stopping the robot when communication with the Driver Station is lost: it cancels all
     * operations and turns the wheels of a swerve drive base into an X, so that another robot cannot easily push it
     * while it is dead on the field (e.g. into a protected zone for penalties). The wheels only have to reach the X:
     * the motors are turned off shortly after communication is lost.
     */
    protected void enableCommLossStop()
    {
        setCommStatusMonitorEnabled(this::commStatusCallback);
    }   //enableCommLossStop

    /**
     * This method is called when communication with the Driver Station is lost or regained.
     *
     * @param context specifies true for comm connected, false for comm disconnected.
     * @param canceled specifies true if the callback is canceled.
     */
    private void commStatusCallback(Object context, boolean canceled)
    {
        if (!canceled)
        {
            if ((Boolean) context)
            {
                setCommLossXModeEnabled(false);
            }
            else
            {
                // Cancel first, so nothing else is commanding the drive base.
                cancelAll();
                setCommLossXModeEnabled(true);
            }
        }
    }   //commStatusCallback

    /**
     * This method puts a swerve drive base in X mode, or gives it back. In X mode, it owns the drive base so nothing
     * else (e.g. TeleOp driving) can steer the wheels away from the X. It does nothing if the drive base is not swerve.
     *
     * @param enabled specifies true to enter X mode, false to leave it.
     */
    private void setCommLossXModeEnabled(boolean enabled)
    {
        if (driveBase instanceof TrcSwerveDrive && enabled != commLossXModeActive)
        {
            final String owner = moduleName + ".commLoss";

            if (enabled)
            {
                // Take the drive base even if an owner didn't release it when it was canceled.
                driveBase.cancelExclusiveAccess();
                driveBase.acquireExclusiveAccess(owner);
                ((TrcSwerveDrive) driveBase).setXMode(owner);
            }
            else
            {
                driveBase.releaseExclusiveAccess(owner);
            }
            commLossXModeActive = enabled;
            globalTracer.traceInfo(moduleName, "***** Comm loss X-Mode=" + enabled + ". *****");
        }
    }   //setCommLossXModeEnabled

    /**
     * This method relocalizes the robot by resetting its field pose to a known field position (e.g. an alliance-wall
     * corner). The robot must already be physically at that position.
     *
     * @param alliance specifies the alliance to convert the pose to.
     * @param pose specifies the known robot pose, written for the alliance set in Params.setPoseAlliance.
     */
    public void relocalizeToPose(Alliance alliance, TrcPose2d pose)
    {
        if (driveBase != null)
        {
            TrcPose2d robotPose = adjustPoseByAlliance(alliance, pose);
            driveBase.setFieldPosition(robotPose);
            globalTracer.traceInfo(moduleName, "Relocalize: alliance=" + alliance + ", pose=" + robotPose);
        }
    }   //relocalizeToPose

    /**
     * This method is called periodically in all run modes, before the periodic method of the robot mode object.
     * Override it for periodic work that is common to all run modes. The default does nothing.
     *
     * @param runMode specifies the current run mode.
     * @param slowPeriodicLoop specifies true if it is running the slow periodic loop on the main robot thread,
     *        false otherwise.
     */
    public void robotModePeriodic(RunMode runMode, boolean slowPeriodicLoop)
    {
    }   //robotModePeriodic

    /**
     * This method converts the given pose to the specified alliance.
     *
     * @param alliance specifies the alliance to convert to.
     * @param relativePose specifies true if the pose is relative (a robot-relative displacement from another pose),
     *        false if it is an absolute field pose.
     * @param pose specifies the pose in inches and degrees.
     * @return pose converted to the specified alliance in inches and degrees.
     */
    public TrcPose2d adjustPoseByAlliance(Alliance alliance, boolean relativePose, TrcPose2d pose)
    {
        TrcPose2d newPose = pose.clone();

        if (alliance != null && alliance != params.poseAlliance)
        {
            if (relativePose)
            {
                if (params.mirroredField)
                {
                    // Robot-relative displacement on a mirrored field: left becomes right.
                    newPose.y = -newPose.y;
                    newPose.angle = -newPose.angle;
                }
            }
            else
            {
                // The field center in the selected field frame, (0, 0) in the WPILib frame.
                TrcPose2d center = TrcPose2d.fromPose2d(
                    new Pose2d(0.0, 0.0, Rotation2d.ZERO).relativeTo(TrcField.getField().getOrigin().toPose2d()));

                newPose.x = 2.0*center.x - newPose.x;
                if (params.mirroredField)
                {
                    // Flip X about the center, same Y. Heading left becomes right and right becomes left.
                    newPose.angle = 180.0 - newPose.angle;
                }
                else
                {
                    // Flip X and Y about the center. Heading flips 180-degree.
                    newPose.y = 2.0*center.y - newPose.y;
                    newPose.angle = (newPose.angle + 180.0) % 360.0;
                }
            }
        }

        return newPose;
    }   //adjustPoseByAlliance

    /**
     * This method converts the given absolute field pose to the specified alliance.
     *
     * @param alliance specifies the alliance to convert to.
     * @param pose specifies the pose in inches and degrees.
     * @return pose converted to the specified alliance in inches and degrees.
     */
    public TrcPose2d adjustPoseByAlliance(Alliance alliance, TrcPose2d pose)
    {
        return adjustPoseByAlliance(alliance, false, pose);
    }   //adjustPoseByAlliance

    /**
     * This method converts the given absolute field pose to the specified alliance.
     *
     * @param alliance specifies the alliance to convert to.
     * @param x specifies x position in inches.
     * @param y specifies y position in inches.
     * @param heading specifies heading in degrees.
     * @return pose converted to the specified alliance in inches and degrees.
     */
    public TrcPose2d adjustPoseByAlliance(Alliance alliance, double x, double y, double heading)
    {
        return adjustPoseByAlliance(alliance, false, new TrcPose2d(x, y, heading));
    }   //adjustPoseByAlliance

    /**
     * This method converts the given poses (e.g. a path) to the specified alliance.
     *
     * @param alliance specifies the alliance to convert to.
     * @param relativePose specifies true if the poses are relative (displacements), false if they are absolute
     *        field poses.
     * @param poses specifies the poses in inches and degrees.
     * @return poses converted to the specified alliance in inches and degrees.
     */
    public TrcPose2d[] adjustPathByAlliance(Alliance alliance, boolean relativePose, TrcPose2d... poses)
    {
        TrcPose2d[] newPoses = new TrcPose2d[poses.length];

        for (int i = 0; i < poses.length; i++)
        {
            newPoses[i] = adjustPoseByAlliance(alliance, relativePose, poses[i]);
        }

        return newPoses;
    }   //adjustPathByAlliance

    /**
     * This method converts the given absolute field poses (e.g. a path) to the specified alliance.
     *
     * @param alliance specifies the alliance to convert to.
     * @param poses specifies the poses in inches and degrees.
     * @return poses converted to the specified alliance in inches and degrees.
     */
    public TrcPose2d[] adjustPathByAlliance(Alliance alliance, TrcPose2d... poses)
    {
        return adjustPathByAlliance(alliance, false, poses);
    }   //adjustPathByAlliance

    /**
     * This method adjusts the given pose by the given x and y offsets in the pose's own frame (e.g. to approach a
     * target from a distance).
     *
     * @param pose specifies the pose that needs adjustment.
     * @param xOffset specifies the x offset in inches.
     * @param yOffset specifies the y offset in inches.
     * @return adjusted pose.
     */
    public TrcPose2d adjustPoseByOffset(TrcPose2d pose, double xOffset, double yOffset)
    {
        return pose.addRelativePose(new TrcPose2d(xOffset, yOffset, 0.0));
    }   //adjustPoseByOffset

    //
    // Platform hooks.
    //

    /**
     * This method is used by the robot scheduler to set the current run mode.
     *
     * @param runMode specifies the current robot RunMode.
     */
    public static void setRunMode(RunMode runMode)
    {
        currRunMode = runMode;
    }   //setRunMode

    /**
     * This method returns the current robot RunMode.
     * @return robot RunMode.
     */
    public static RunMode getRunMode()
    {
        return currRunMode;
    }   //getRunMode

    /**
     * This method is called by the platform (e.g. FtcOpMode) to register the hooks that blocking waits in the library
     * use during init: checking if the robot program is being stopped, and refreshing cached sensor readings (e.g.
     * FTC bulk reads). Platforms that don't need them don't register them.
     *
     * @param stopRequested specifies the method to check if the robot program is being stopped, null if none.
     * @param refreshSensorCache specifies the method to refresh cached sensor readings, null if none.
     */
    public static void setPlatformHooks(BooleanSupplier stopRequested, Runnable refreshSensorCache)
    {
        stopRequestedSupplier = stopRequested;
        sensorCacheRefresher = refreshSensorCache;
    }   //setPlatformHooks

    /**
     * This method checks if the robot program is being stopped, for blocking waits to give up early.
     *
     * @return true if the robot program is being stopped, false otherwise or if the platform has no such hook.
     */
    public static boolean isStopRequested()
    {
        BooleanSupplier supplier = stopRequestedSupplier;
        return supplier != null && supplier.getAsBoolean();
    }   //isStopRequested

    /**
     * This method refreshes cached sensor readings, for blocking waits that read sensors in a loop. It does nothing
     * if the platform has no such hook.
     */
    public static void refreshSensorCache()
    {
        Runnable refresher = sensorCacheRefresher;
        if (refresher != null)
        {
            refresher.run();
        }
    }   //refreshSensorCache

    /**
     * This method is called by the platform (e.g. FtcOpMode) to register how to read the battery voltage. It is meant
     * for occasional reads (e.g. at the start and end of a data recording), not per loop: the read may not be cached.
     *
     * @param batteryVoltage specifies the method to read the battery voltage in volts, null if none.
     */
    public static void setBatteryVoltageSupplier(DoubleSupplier batteryVoltage)
    {
        batteryVoltageSupplier = batteryVoltage;
    }   //setBatteryVoltageSupplier

    /**
     * This method reads the battery voltage. Don't call it per loop, the read may not be cached.
     *
     * @return battery voltage in volts, null if the platform has no battery voltage hook.
     */
    public static Double getBatteryVoltage()
    {
        DoubleSupplier supplier = batteryVoltageSupplier;
        return supplier != null? supplier.getAsDouble(): null;
    }   //getBatteryVoltage

}   //class TrcRobot
