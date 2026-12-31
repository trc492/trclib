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

import trclib.command.CmdDriveCharacterization;
import trclib.controller.TrcPidController;
import trclib.dataprocessor.TrcUtil;
import trclib.dataprocessor.TrcWarpSpace;
import trclib.drivebase.TrcDriveBase;
import trclib.drivebase.TrcDriveBase.DriveOrientation;
import trclib.drivebase.TrcDriveBase.MotorIndex;
import trclib.drivebase.TrcMecanumDrive;
import trclib.drivebase.TrcSwerveDrive;
import trclib.drivebase.TrcSwerveModule;
import trclib.drivebase.TrcSwerveSteerCalibration;
import trclib.drivebase.TrcSwerveSteerTuner;
import trclib.drivebase.TrcTestArea;
import trclib.motor.TrcMotor;
import trclib.pathdrive.TrcPidDrive;
import trclib.pathdrive.TrcPose2d;
import trclib.pathdrive.TrcPurePursuitDrive;
import trclib.robotcore.TrcDataLog;
import trclib.robotcore.TrcDbgTrace;
import trclib.robotcore.TrcEvent;
import trclib.robotcore.TrcField;
import trclib.sensor.TrcEncoder;
import trclib.sensor.TrcGyro;

/**
 * This class implements a platform independent drive base subsystem: what the driver can do with the drive base (see
 * ButtonAction and AnalogAction). It works with any type of drive base. The robot code extends it, creates the drive
 * base of its robot and calls setDriveBase in its constructor. Without a drive base, the actions do nothing.
 * <p>
 * Tune items (see TrcSubsystem), the instance name plus a suffix, e.g. "DriveBase.X". THE ROBOT MOVES with all of them
 * except SteerZero, so it must have room. While it does, the sticks do nothing.
 * <ul>
 *   <li>".X", ".Y" and ".Turn" tune the PID controllers of the Pure Pursuit drive. Locking the heading uses the same
 *       turn controller. Loading the parameters makes the current robot pose the origin. GoToTarget and NextTargetUp
 *       drive to the tune target, NextTargetDown drives back to the origin. The target is the distance from the origin
 *       in inches forward (X) or left (Y), or the angle in degrees counter-clockwise (Turn). X and Y share one
 *       tolerance.</li>
 *   <li>".Characterize" measures the gains of the drive velocity control and the max wheel velocity (see
 *       CmdDriveCharacterization). It needs drive motors that report inches. The robot starts with its back against one
 *       end of the test area, centered, facing down its length (see TrcTestArea and the test area Dashboard keys).
 *       GoToTarget runs it. The results are in the trace log and on the Dashboard, they aren't applied.</li>
 *   <li>".SteerZero" (swerve drive only) calibrates the steer zeros. Loading it stops the steer motors, so the wheels
 *       can be pointed straight forward by hand. GoToTarget then reads the steer encoders, and saves and applies the
 *       zeros.</li>
 *   <li>".SteerManualTunePid" (swerve drive only) tunes the PID controllers of all steer motors while the wheels are
 *       loaded (see TrcSwerveSteerTuner). It starts where Characterize does. GoToTarget makes the robot roll back and
 *       forth in the test area while its wheels keep steering. GoToTarget while it runs applies changed parameters. The
 *       graph shows the wheel that is furthest from its target.</li>
 * </ul>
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
        LockHeadingRight,
        // Turn GyroAssist on or off. It keeps the robot from turning by itself in robot oriented driving.
        ToggleGyroAssist,
        // Swerve drive only: point all wheels straight forward.
        ResetSwerveSteering,
        // Set the robot pose to the field corner the robot is pushed square into (see enableCornerRelocalization).
        RelocalizeToCorner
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

    // Dashboard keys of the status. Pose, velocity and gyro are always shown, the others only if turned on by the
    // DEBUG and SHOW keys.
    public static final String DBKEY_DEBUG_DRIVEBASE        = "Preferences/DebugDriveBase"; //Boolean
    public static final String DBKEY_DEBUG_PIDDRIVE         = "Preferences/DebugPidDrive";  //Boolean
    public static final String DBKEY_SHOW_DRIVE_GRAPH       = "Preferences/ShowDriveGraph"; //Boolean
    public static final String DBKEY_ROBOT_POSE             = "DriveBase/RobotPose";        //String
    public static final String DBKEY_GYRO_YAW               = "DriveBase/GyroYaw";          //Number
    public static final String DBKEY_ROBOT_VEL              = "DriveBase/RobotVel";         //String
    public static final String DBKEY_DRIVE_ENC              = "DriveBase/DriveEnc";         //String
    public static final String DBKEY_STEER_FRONT            = "DriveBase/SteerFront";       //String
    public static final String DBKEY_STEER_BACK             = "DriveBase/SteerBack";        //String
    public static final String DBKEY_XPID_INFO              = "DriveBase/XPidInfo";         //String
    public static final String DBKEY_YPID_INFO              = "DriveBase/YPidInfo";         //String
    public static final String DBKEY_TURNPID_INFO           = "DriveBase/TurnPidInfo";      //String
    // Dashboard keys of the test area for the tune items: the clear floor, its length is the longer side.
    public static final String DBKEY_TEST_AREA_LENGTH       = "Test/AreaLength";            //Number, in inches
    public static final String DBKEY_TEST_AREA_WIDTH        = "Test/AreaWidth";             //Number, in inches
    // Voltage of a battery at rest that the team would replace, for the max wheel velocity.
    public static final String DBKEY_MIN_BATTERY_VOLTAGE    = "Test/MinBatteryVoltage";     //Number, in volts
    private static final String GRAPH_KEY_PREFIX            = "DriveGraph/";
    private static final String TUNE_X_SUFFIX               = ".X";
    private static final String TUNE_Y_SUFFIX               = ".Y";
    private static final String TUNE_TURN_SUFFIX            = ".Turn";
    private static final String TUNE_CHARACTERIZE_SUFFIX    = ".Characterize";
    private static final String TUNE_STEER_ZERO_SUFFIX      = ".SteerZero";
    private static final String TUNE_STEER_PID_SUFFIX       = ".SteerManualTunePid";
    private static final double DEF_TUNE_DRIVE_TARGET       = 24.0;     //in inches
    private static final double DEF_TUNE_TURN_TARGET        = 90.0;     //in degrees

    // Corner relocalization: it refuses if the odometry is closer to a center line of the field than the margin, or if
    // the robot isn't square to the walls within the tolerance.
    private static final double CORNER_CENTER_MARGIN        = 24.0;     //in inches
    private static final double CORNER_HEADING_TOLERANCE    = 30.0;     //in degrees
    private static final double STEER_ZERO_SAMPLE_TIME      = 1.0;      //in seconds
    public static final double DEF_MIN_BATTERY_VOLTAGE      = 12.0;     //in volts

    public static final double DEF_DRIVE_NORMAL_SCALE       = 1.0;
    public static final double DEF_DRIVE_SLOW_SCALE         = 0.2;
    public static final double DEF_TURN_NORMAL_SCALE        = 0.75;
    public static final double DEF_TURN_SLOW_SCALE          = 0.2;

    private final TrcDbgTrace driveTracer = new TrcDbgTrace();
    private TrcDriveBase driveBase = null;
    // Same object as driveBase if it is a swerve drive, null if not. Only a swerve drive has X mode.
    private TrcSwerveDrive swerveDrive = null;
    private TrcDriveBase.BaseParams baseParams = null;
    private TrcPurePursuitDrive purePursuitDrive = null;
    private TrcPidDrive pidDrive = null;
    private TrcGyro imu = null;
    private TrcEncoder[] steerEncoders = null;
    // Turn PID controller of purePursuitDrive, null if there is none.
    private TrcPidController turnPidCtrl = null;
    private double driveScale = DEF_DRIVE_NORMAL_SCALE;
    private double turnScale = DEF_TURN_NORMAL_SCALE;
    private boolean xModeEnabled = false;
    // Null if corner relocalization isn't enabled.
    private TrcPose2d fieldCenter = null;
    private boolean useOpponentCorners = false;
    // Field heading the robot is turning to, null if none.
    private Double lockedHeading = null;
    // Tuning. A tune move owns the drive base, so the sticks can't disturb it.
    private final String tuneOwner = instanceName + ".tune";
    private double drivePidTolerance = 0.0;
    private double turnPidTolerance = 0.0;
    private TrcPose2d tuneOrigin = null;
    // Where the robot is driving to: the tune target or 0 (the origin).
    private double tuneGoal = 0.0;
    // Signaled when the tune move is done, null if there is none.
    private TrcEvent tuneEvent = null;
    private CmdDriveCharacterization characterization = null;
    // True if there is a status or a result to show.
    private boolean characterizationStarted = false;
    // Null if the drive base can't do it.
    private TrcSwerveSteerCalibration steerCalibration = null;
    private TrcSwerveSteerTuner steerTuner = null;
    // True while the wheels are being pointed forward by hand.
    private boolean steerZeroAligning = false;
    // Data log entries (see updateDataLog).
    // Robot field pose: AdvantageScope shows it on its field views and replays the robot's movement on the game field.
    private final TrcDataLog.Pose2dEntry poseEntry = new TrcDataLog.Pose2dEntry(instanceName + "/pose");
    // Drive target while PID drive or Pure Pursuit drive is active, and the path point Pure Pursuit is following:
    // AdvantageScope shows them as ghost robots next to the robot pose.
    private final TrcDataLog.Pose2dEntry targetPoseEntry = new TrcDataLog.Pose2dEntry(instanceName + "/targetPose");
    private final TrcDataLog.Pose2dEntry followingPointEntry =
        new TrcDataLog.Pose2dEntry(instanceName + "/followingPoint");
    // Motor values: one value per motor, in MotorIndex order.
    private final TrcDataLog.DoubleArrayEntry driveEncEntry =
        new TrcDataLog.DoubleArrayEntry(instanceName + "/driveEnc", null);
    private final TrcDataLog.DoubleArrayEntry drivePowerEntry =
        new TrcDataLog.DoubleArrayEntry(instanceName + "/drivePower", null);
    private final TrcDataLog.DoubleArrayEntry driveVelEntry =
        new TrcDataLog.DoubleArrayEntry(instanceName + "/driveVel", null);
    private final TrcDataLog.DoubleArrayEntry driveTargetVelEntry =
        new TrcDataLog.DoubleArrayEntry(instanceName + "/driveTargetVel", null);
    private final TrcDataLog.DoubleArrayEntry driveCurrentEntry =
        new TrcDataLog.DoubleArrayEntry(instanceName + "/driveCurrent", "A");
    private final TrcDataLog.DoubleArrayEntry steerAngleEntry =
        new TrcDataLog.DoubleArrayEntry(instanceName + "/steerAngle", "deg");
    private final TrcDataLog.DoubleArrayEntry steerTargetEntry =
        new TrcDataLog.DoubleArrayEntry(instanceName + "/steerTarget", "deg");
    private TrcMotor[] driveMotors = null;
    // Null if the drive base isn't swerve or it steers with servos.
    private TrcMotor[] steerMotors = null;
    // Values of one motor group, reused by updateDataLog so it allocates nothing on the IO thread (each entry copies
    // them).
    private double[] driveValues = null;
    private double[] steerValues = null;
    // Dashboard keys of the graphs of each motor, created once so updateStatus allocates nothing for them.
    private String[] driveVelKeys = null;
    private String[] driveTargetVelKeys = null;
    private String[] steerAngleKeys = null;
    private String[] steerTargetKeys = null;
    // The PID info shows the drive that was active last: true for PID drive, false for Pure Pursuit drive.
    private boolean showPidDrive = false;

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
     * This method sets the drive base the driver controls. Call it once, in the constructor of the subclass.
     *
     * @param driveBase specifies the drive base.
     * @param baseParams specifies the drive base parameters.
     * @param purePursuitDrive specifies the Pure Pursuit drive, null if none. Without it, the robot can't lock its
     *        heading.
     * @param pidDrive specifies the PID drive, null if none.
     * @param imu specifies the gyro for the status, null if none.
     * @param steerEncoders specifies the absolute steer encoders of a swerve drive for the status, in MotorIndex order,
     *        null if none.
     * @param steerCalibration specifies the steer zero calibration of a swerve drive, null if none.
     */
    protected void setDriveBase(
        TrcDriveBase driveBase, TrcDriveBase.BaseParams baseParams, TrcPurePursuitDrive purePursuitDrive,
        TrcPidDrive pidDrive, TrcGyro imu, TrcEncoder[] steerEncoders, TrcSwerveSteerCalibration steerCalibration)
    {
        this.driveBase = driveBase;
        this.swerveDrive = driveBase instanceof TrcSwerveDrive? (TrcSwerveDrive) driveBase: null;
        this.baseParams = baseParams;
        this.purePursuitDrive = purePursuitDrive;
        this.pidDrive = pidDrive;
        this.imu = imu;
        this.steerEncoders = steerEncoders;
        this.steerCalibration = steerCalibration;
        characterization = new CmdDriveCharacterization(instanceName + ".characterization", driveBase);
        turnPidCtrl = purePursuitDrive != null? purePursuitDrive.getTurnPidCtrl(): null;
        showPidDrive = purePursuitDrive == null;
        drivePidTolerance = baseParams.drivePidTolerance;
        turnPidTolerance = baseParams.turnPidTolerance;

        driveMotors = driveBase.getMotors();
        driveValues = new double[driveMotors.length];
        driveVelKeys = createGraphKeys(driveMotors, "/Velocity");
        driveTargetVelKeys = createGraphKeys(driveMotors, "/TargetVelocity");
        if (swerveDrive != null && swerveDrive.getSwerveModules()[0].steerMotor != null)
        {
            TrcSwerveModule[] modules = swerveDrive.getSwerveModules();

            steerMotors = new TrcMotor[modules.length];
            for (int i = 0; i < modules.length; i++)
            {
                steerMotors[i] = modules[i].steerMotor;
            }
            steerValues = new double[steerMotors.length];
            steerAngleKeys = createGraphKeys(steerMotors, "/Angle");
            steerTargetKeys = createGraphKeys(steerMotors, "/TargetAngle");
            steerTuner = new TrcSwerveSteerTuner(instanceName + ".steerTuner", driveBase, steerMotors);
        }

        setSlowDrive(false);
    }   //setDriveBase

    /**
     * This method creates the dashboard keys of a graph, one for each motor.
     *
     * @param motors specifies the motors.
     * @param suffix specifies the end of the keys.
     * @return dashboard keys.
     */
    private String[] createGraphKeys(TrcMotor[] motors, String suffix)
    {
        String[] keys = new String[motors.length];

        for (int i = 0; i < keys.length; i++)
        {
            keys[i] = GRAPH_KEY_PREFIX + motors[i].getName() + suffix;
        }

        return keys;
    }   //createGraphKeys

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
     * This method enables the RelocalizeToCorner action. Only use it if the field has nothing in the corners that keeps
     * the robot from touching both walls. The field size is the one of TrcField, and the robot size the one of the
     * drive base parameters, which must include the bumpers.
     *
     * @param fieldCenter specifies the position of the center of the field in the field frame the robot code uses.
     * @param useOpponentCorners specifies true to also use the corners at the wall of the opponent, false for the ones
     *        at our own wall only.
     */
    protected void enableCornerRelocalization(TrcPose2d fieldCenter, boolean useOpponentCorners)
    {
        this.fieldCenter = fieldCenter;
        this.useOpponentCorners = useOpponentCorners;
    }   //enableCornerRelocalization

    /**
     * This method is called when RelocalizeToCorner was refused, so the robot pose is unchanged. Override it to tell
     * the driver (e.g. by rumbling the gamepad).
     */
    protected void onRelocalizeToCornerRefused()
    {
    }   //onRelocalizeToCornerRefused

    /**
     * This method sets the robot pose to the field corner the robot is pushed square into. The corner is the one the
     * odometry pose is closest to, and the heading is the odometry heading rounded to a multiple of 90 degrees, so the
     * robot may face any direction. It refuses if it isn't enabled or if the odometry can't tell the corner.
     *
     * @return true if the robot pose was set, false if refused.
     */
    private boolean relocalizeToCorner()
    {
        if (fieldCenter == null)
        {
            driveTracer.traceWarn(instanceName, "Corner relocalization isn't enabled.");
            return false;
        }

        TrcPose2d robotPose = driveBase.getFieldPosition();
        double x = robotPose.x - fieldCenter.x;
        double y = robotPose.y - fieldCenter.y;
        double heading = Math.round(robotPose.angle/90.0)*90.0;
        // Our wall is behind the driver, the alliance walls are at the ends of the X axis.
        double ownWallSign = -Math.signum(Math.cos(Math.toRadians(getDriverForwardHeading())));
        boolean refused =
            Math.abs(x) < CORNER_CENTER_MARGIN || Math.abs(y) < CORNER_CENTER_MARGIN ||
            !useOpponentCorners && Math.signum(x) != ownWallSign ||
            Math.abs(robotPose.angle - heading) > CORNER_HEADING_TOLERANCE;

        if (refused)
        {
            driveTracer.traceWarn(
                instanceName, "Corner relocalization refused, odometry can't tell the corner: " + robotPose);
        }
        else
        {
            // Facing 0 or 180 degrees, the length of the robot is along X. Facing +-90, its width is.
            boolean sideways = Math.round(heading/90.0)%2 != 0;
            double robotSizeX = sideways? baseParams.robotWidth: baseParams.robotLength;
            double robotSizeY = sideways? baseParams.robotLength: baseParams.robotWidth;
            TrcPose2d cornerPose = new TrcPose2d(
                fieldCenter.x + Math.signum(x)*(TrcField.getFieldLength() - robotSizeX)/2.0,
                fieldCenter.y + Math.signum(y)*(TrcField.getFieldWidth() - robotSizeY)/2.0,
                heading);

            driveBase.setFieldPosition(cornerPose);
            driveTracer.traceInfo(
                instanceName, ">>>>> Corner relocalization: robotPose=" + robotPose + ", cornerPose=" + cornerPose);
        }

        return !refused;
    }   //relocalizeToCorner

    /**
     * This method turns GyroAssist on or off.
     */
    private void toggleGyroAssist()
    {
        // Without Pure Pursuit drive, the PID drive has the turn controller.
        TrcPidController pidCtrl =
            turnPidCtrl != null? turnPidCtrl: pidDrive != null? pidDrive.getTurnPidCtrl(): null;

        if (pidCtrl != null)
        {
            driveBase.setGyroAssistEnabled(driveBase.isGyroAssistEnabled()? null: pidCtrl);
            driveTracer.traceInfo(instanceName, ">>>>> GyroAssist=" + driveBase.isGyroAssistEnabled());
        }
        else
        {
            driveTracer.traceWarn(instanceName, "GyroAssist needs a turn PID controller.");
        }
    }   //toggleGyroAssist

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
        if (isTuneItemUsingDriveBase())
        {
            return;
        }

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

        if (turnPidCtrl != null && Math.abs(targetHeading - currHeading) > baseParams.turnPidTolerance)
        {
            turnPower = TrcUtil.clipRange(
                turnPidCtrl.calculate(currHeading, targetHeading), baseParams.turnPowerLimit);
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
     * This method ends X mode, unlocks the heading and stops tuning. If the subclass overrides it to cancel more,
     * it must call this method first.
     */
    @Override
    public void cancel()
    {
        lockedHeading = null;
        exitXMode();
        stopTuning();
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

            case ToggleGyroAssist:
                toggleGyroAssist();
                break;

            case ResetSwerveSteering:
                if (swerveDrive != null)
                {
                    exitXMode();
                    swerveDrive.setSteerAngle(0.0, false);
                    driveTracer.traceInfo(instanceName, ">>>>> Pointed the wheels forward.");
                }
                else
                {
                    driveTracer.traceWarn(instanceName, "Only a swerve drive has steering.");
                }
                break;

            case RelocalizeToCorner:
                if (!relocalizeToCorner())
                {
                    onRelocalizeToCornerRefused();
                }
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

    /**
     * This method appends the state of the drive base to its data log entries. If the subclass overrides it to log
     * more, it must call this method too.
     *
     * @param slowLoop specifies true if this is a slow loop, false otherwise.
     */
    @Override
    public void updateDataLog(boolean slowLoop)
    {
        if (driveBase == null)
        {
            return;
        }

        poseEntry.append(driveBase.getFieldPosition());
        if (purePursuitDrive != null && purePursuitDrive.isActive())
        {
            TrcPose2d targetPose = purePursuitDrive.getTargetFieldPosition();
            TrcPose2d followingPoint = purePursuitDrive.getFollowingPointFieldPosition();

            if (targetPose != null)
            {
                targetPoseEntry.append(targetPose);
            }

            if (followingPoint != null)
            {
                followingPointEntry.append(followingPoint);
            }
        }
        else if (pidDrive != null && pidDrive.isActive())
        {
            TrcPose2d targetPose = pidDrive.getAbsoluteTargetPose();

            if (targetPose != null)
            {
                targetPoseEntry.append(targetPose);
            }
        }

        for (int i = 0; i < driveMotors.length; i++)
        {
            driveValues[i] = driveMotors[i].getPosition();
        }
        driveEncEntry.append(driveValues);

        for (int i = 0; i < driveMotors.length; i++)
        {
            driveValues[i] = driveMotors[i].getPower();
        }
        drivePowerEntry.append(driveValues);

        if (driveBase.isDriveVelocityControlEnabled())
        {
            for (int i = 0; i < driveMotors.length; i++)
            {
                driveValues[i] = driveMotors[i].getVelocity();
            }
            driveVelEntry.append(driveValues);

            for (int i = 0; i < driveMotors.length; i++)
            {
                driveValues[i] = driveMotors[i].getPidTarget();
            }
            driveTargetVelEntry.append(driveValues);
        }

        if (slowLoop)
        {
            for (int i = 0; i < driveMotors.length; i++)
            {
                driveValues[i] = driveMotors[i].getCurrent();
            }
            driveCurrentEntry.append(driveValues);
        }

        if (steerMotors != null)
        {
            for (int i = 0; i < steerMotors.length; i++)
            {
                steerValues[i] = steerMotors[i].getPosition();
            }
            steerAngleEntry.append(steerValues);

            for (int i = 0; i < steerMotors.length; i++)
            {
                steerValues[i] = steerMotors[i].getPidTarget();
            }
            steerTargetEntry.append(steerValues);
        }
    }   //updateDataLog

    /**
     * This method updates the dashboard with the status of the drive base. It reads the sensors instead of showing the
     * logged values, because the data log doesn't run while the robot is disabled. If the subclass overrides it to show
     * more, it must call this method too.
     *
     * @param lineNum specifies the starting line number to print the subsystem status.
     * @param slowLoop specifies true if this is a slow loop, false otherwise.
     * @return updated line number for the next subsystem to print.
     */
    @Override
    public int updateStatus(int lineNum, boolean slowLoop)
    {
        if (driveBase != null)
        {
            if (slowLoop)
            {
                dashboard.putString(DBKEY_ROBOT_POSE, driveBase.getFieldPosition().toString());
                dashboard.putString(DBKEY_ROBOT_VEL, driveBase.getRobotVelocity().toString());
                if (imu != null)
                {
                    dashboard.putNumber(DBKEY_GYRO_YAW, imu.getZHeading().value);
                }

                if (dashboard.getBoolean(DBKEY_DEBUG_DRIVEBASE, false))
                {
                    showEncoders();
                }

                if (dashboard.getBoolean(DBKEY_DEBUG_PIDDRIVE, false))
                {
                    showPidInfo();
                }
            }

            // Graphs need fast updates.
            if (dashboard.getBoolean(DBKEY_SHOW_DRIVE_GRAPH, false))
            {
                showGraphs();
            }
        }

        return lineNum;
    }   //updateStatus

    /**
     * This method shows the drive and steer encoders on the dashboard.
     */
    private void showEncoders()
    {
        double sum = 0.0;
        StringBuilder sb = new StringBuilder();

        for (int i = 0; i < driveMotors.length; i++)
        {
            double pos = driveMotors[i].getPosition();
            sum += pos;
            sb.append(String.format("%s=%.0f, ", MotorIndex.values()[i], pos));
        }
        sb.append(String.format("avg=%.0f", sum/driveMotors.length));
        dashboard.putString(DBKEY_DRIVE_ENC, sb.toString());

        if (steerMotors != null)
        {
            dashboard.putString(
                DBKEY_STEER_FRONT, getSteerInfo(MotorIndex.FrontLeft) + ", " + getSteerInfo(MotorIndex.FrontRight));
            dashboard.putString(
                DBKEY_STEER_BACK, getSteerInfo(MotorIndex.BackLeft) + ", " + getSteerInfo(MotorIndex.BackRight));
        }
    }   //showEncoders

    /**
     * This method returns the steer readings of a swerve module for display.
     *
     * @param motorIndex specifies the swerve module.
     * @return steer angle in degrees, position of the steer motor encoder and of the absolute encoder in their raw
     *         units.
     */
    private String getSteerInfo(MotorIndex motorIndex)
    {
        int index = motorIndex.value;
        String info = String.format(
            "%s: angle=%.1f, motorEnc=%.3f",
            motorIndex, swerveDrive.getSwerveModules()[index].getSteerAngle(), steerMotors[index].getMotorPosition());

        if (steerEncoders != null)
        {
            info += String.format(", absEnc=%.3f", steerEncoders[index].getRawPosition());
        }

        return info;
    }   //getSteerInfo

    /**
     * This method shows the state of the PID controllers of the drive that was active last on the dashboard.
     */
    private void showPidInfo()
    {
        if (purePursuitDrive != null && purePursuitDrive.isActive())
        {
            showPidDrive = false;
        }
        else if (pidDrive != null && pidDrive.isActive())
        {
            showPidDrive = true;
        }

        if (!showPidDrive)
        {
            showPidInfo(DBKEY_XPID_INFO, purePursuitDrive.getXPosPidCtrl());
            showPidInfo(DBKEY_YPID_INFO, purePursuitDrive.getYPosPidCtrl());
            showPidInfo(DBKEY_TURNPID_INFO, purePursuitDrive.getTurnPidCtrl());
        }
        else if (pidDrive != null)
        {
            showPidInfo(DBKEY_XPID_INFO, pidDrive.getXPidCtrl());
            showPidInfo(DBKEY_YPID_INFO, pidDrive.getYPidCtrl());
            showPidInfo(DBKEY_TURNPID_INFO, pidDrive.getTurnPidCtrl());
        }
    }   //showPidInfo

    /**
     * This method shows the state of a PID controller on the dashboard.
     *
     * @param key specifies the dashboard key.
     * @param pidCtrl specifies the PID controller, null if the drive doesn't have it.
     */
    private void showPidInfo(String key, TrcPidController pidCtrl)
    {
        if (pidCtrl != null)
        {
            dashboard.putString(
                key,
                String.format(
                    "%s: Input=%.3f, Target=%.3f, Error=%.3f, Output=%.3f",
                    pidCtrl, pidCtrl.getCurrentInput(), pidCtrl.getPositionSetpoint(), pidCtrl.getError(),
                    pidCtrl.getOutput()));
        }
    }   //showPidInfo

    /**
     * This method puts the values of the motor graphs on the dashboard: wheel velocity and its target if the drive base
     * uses velocity control, steer angle and its target if it is a swerve drive.
     */
    private void showGraphs()
    {
        if (driveBase.isDriveVelocityControlEnabled())
        {
            for (int i = 0; i < driveMotors.length; i++)
            {
                dashboard.putNumber(driveVelKeys[i], driveMotors[i].getVelocity());
                dashboard.putNumber(driveTargetVelKeys[i], driveMotors[i].getPidTarget());
            }
        }

        if (steerMotors != null)
        {
            for (int i = 0; i < steerMotors.length; i++)
            {
                double angle = steerMotors[i].getPosition();
                double error = steerMotors[i].getPidTarget() - angle;

                // The steer angle isn't limited to one turn. Keep the difference to the target visible.
                angle %= 360.0;
                dashboard.putNumber(steerAngleKeys[i], angle);
                dashboard.putNumber(steerTargetKeys[i], angle + error);
            }
        }
    }   //showGraphs

    /**
     * This method performs a tune action. The class description says what it does for each tune item.
     *
     * @param action specifies the tune action to perform.
     * @param tuneItemName specifies the name of the tune item.
     */
    @Override
    public void tuneSubsystem(TuneAction action, String tuneItemName)
    {
        if (!ownsTuneItem(tuneItemName))
        {
            return;
        }

        if (action == TuneAction.Stop)
        {
            stopTuning();
            driveTracer.traceInfo(instanceName, ">>>>> Tune %s: stopped.", tuneItemName);
        }
        else if (getTunePidCtrl(tuneItemName) != null)
        {
            startTuneMove(tuneItemName, action == TuneAction.NextTargetDown? 0.0: getTuneTarget());
        }
        else if (action == TuneAction.GoToTarget)
        {
            if (isTuneItem(tuneItemName, TUNE_CHARACTERIZE_SUFFIX))
            {
                startCharacterization();
            }
            else if (isTuneItem(tuneItemName, TUNE_STEER_ZERO_SUFFIX))
            {
                startSteerZeroSampling();
            }
            else
            {
                startSteerTuner();
            }
        }
    }   //tuneSubsystem

    /**
     * This method shows the parameters of a tune item on the Dashboard and prepares it: the current robot pose becomes
     * the origin of the tune moves, or the steer motors are stopped for the steer zero calibration. Loading any tune
     * item, also one of another subsystem, stops the robot if it is still driving for the last one.
     *
     * @param tuneItemName specifies the name of the tune item.
     */
    @Override
    public void updateParamsToDashboard(String tuneItemName)
    {
        TrcPidController pidCtrl = getTunePidCtrl(tuneItemName);

        stopTuning();
        if (pidCtrl != null)
        {
            boolean isTurn = isTuneItem(tuneItemName, TUNE_TURN_SUFFIX);

            tuneOrigin = driveBase.getFieldPosition();
            tuneGoal = 0.0;
            putTuneParams(
                new TrcMotor.PidParams()
                    .setPidCoefficients(pidCtrl.getPidCoefficients())
                    .setPidControlParams(isTurn? turnPidTolerance: drivePidTolerance, true),
                isTurn? DEF_TUNE_TURN_TARGET: DEF_TUNE_DRIVE_TARGET, () -> getTunePosition(tuneItemName),
                () -> tuneGoal);
            driveTracer.traceInfo(instanceName, ">>>>> Tune %s: origin=%s", tuneItemName, tuneOrigin);
        }
        else if (steerTuner != null && isTuneItem(tuneItemName, TUNE_STEER_PID_SUFFIX))
        {
            putTuneParams(
                steerMotors[0].getPositionPidParameters(), 0.0,
                () -> steerTuner.getWorstTarget() + steerTuner.getWorstError(), steerTuner::getWorstTarget);
        }
        else if (steerCalibration != null && steerMotors != null && isTuneItem(tuneItemName, TUNE_STEER_ZERO_SUFFIX))
        {
            startSteerZeroAligning();
        }
    }   //updateParamsToDashboard

    /**
     * This method applies the tune parameters on the Dashboard to a tune item. It doesn't move the robot. The Pure
     * Pursuit PID controllers have no FeedForward, so its coefficients are ignored. Characterize and SteerZero have no
     * tune parameters.
     *
     * @param tuneItemName specifies the name of the tune item.
     */
    @Override
    public void updateParamsFromDashboard(String tuneItemName)
    {
        TrcMotor.PidParams pidParams;

        if (getTunePidCtrl(tuneItemName) != null)
        {
            pidParams = getTuneParams();
            if (isTuneItem(tuneItemName, TUNE_X_SUFFIX))
            {
                purePursuitDrive.setXPositionPidCoefficients(pidParams.pidCoeffs);
            }
            else if (isTuneItem(tuneItemName, TUNE_Y_SUFFIX))
            {
                purePursuitDrive.setYPositionPidCoefficients(pidParams.pidCoeffs);
            }
            else
            {
                purePursuitDrive.setTurnPidCoefficients(pidParams.pidCoeffs);
            }

            if (isTuneItem(tuneItemName, TUNE_TURN_SUFFIX))
            {
                turnPidTolerance = pidParams.pidTolerance;
                purePursuitDrive.setTurnTolerance(turnPidTolerance);
            }
            else
            {
                drivePidTolerance = pidParams.pidTolerance;
                purePursuitDrive.setPositionTolerance(drivePidTolerance);
            }
        }
        else if (steerTuner != null && isTuneItem(tuneItemName, TUNE_STEER_PID_SUFFIX))
        {
            TrcMotor.PidParams currParams = steerMotors[0].getPositionPidParameters();

            pidParams = getTuneParams();
            // The Dashboard doesn't have these.
            pidParams.setVoltageGainEnabled(currParams.voltageGainEnabled);
            pidParams.staticFrictionRamp = currParams.staticFrictionRamp;
            for (TrcMotor motor: steerMotors)
            {
                motor.setPositionPidParameters(pidParams, null);
            }
        }
        else
        {
            return;
        }

        driveTracer.traceInfo(instanceName, "Tune %s: %s", tuneItemName, pidParams);
    }   //updateParamsFromDashboard

    /**
     * This method shows what to do next, the progress or the results of the selected tune item on the Dashboard, if it
     * is Characterize, SteerZero or SteerManualTunePid. Call it on every slow loop while tuning.
     *
     * @param lineNum specifies the first Dashboard line to use.
     * @return next available Dashboard line.
     */
    public int displayTuneStatus(int lineNum)
    {
        String tuneItemName = getTuneItemName();

        if (tuneItemName == null || !ownsTuneItem(tuneItemName))
        {
            return lineNum;
        }

        if (isTuneItem(tuneItemName, TUNE_CHARACTERIZE_SUFFIX))
        {
            if (characterizationStarted)
            {
                lineNum = characterization.displayStatus(lineNum);
            }
            else
            {
                lineNum = displayTestArea(lineNum, getCharacterizationArea());
            }
        }
        else if (isTuneItem(tuneItemName, TUNE_STEER_ZERO_SUFFIX))
        {
            if (steerCalibration.isActive())
            {
                lineNum = steerCalibration.displayProgress(lineNum);
            }
            else
            {
                dashboard.displayPrintf(
                    lineNum++, "SteerZero: %s",
                    steerZeroAligning?
                        "point all wheels straight forward by hand, then GoToTarget.":
                        "done or stopped, load it to do it again.");
            }
        }
        else if (isTuneItem(tuneItemName, TUNE_STEER_PID_SUFFIX))
        {
            if (steerTuner.isActive())
            {
                lineNum = steerTuner.displayStatus(lineNum);
            }
            else
            {
                lineNum = displayTestArea(lineNum, getTestArea(false, false));
            }
        }

        return lineNum;
    }   //displayTuneStatus

    /**
     * This method shows on the Dashboard where to put the robot in the test area and how far it will drive, or why the
     * test area can't be used.
     *
     * @param lineNum specifies the Dashboard line to use.
     * @param testArea specifies the test area layout.
     * @return next available Dashboard line.
     */
    private int displayTestArea(int lineNum, TrcTestArea testArea)
    {
        dashboard.displayPrintf(
            lineNum++, "Tune: %s",
            testArea.error != null?
                testArea.error + ".":
                String.format(
                    "robot's back against the area end, centered. It drives %.0f in forward.",
                    testArea.startOffset + testArea.runDistance));

        return lineNum;
    }   //displayTestArea

    /**
     * This method returns the layout of the test area on the Dashboard.
     *
     * @param turnsInPlace specifies true if the test turns the robot in place at the start position.
     * @param strafes specifies true if the test also strafes.
     * @return test area layout.
     */
    private TrcTestArea getTestArea(boolean turnsInPlace, boolean strafes)
    {
        return new TrcTestArea(
            dashboard.getNumber(DBKEY_TEST_AREA_LENGTH, 0.0), dashboard.getNumber(DBKEY_TEST_AREA_WIDTH, 0.0),
            baseParams.robotLength, baseParams.robotWidth, turnsInPlace, strafes);
    }   //getTestArea

    /**
     * This method returns the test area layout for the characterization.
     *
     * @return test area layout.
     */
    private TrcTestArea getCharacterizationArea()
    {
        // The characterization strafes with mecanum wheels only.
        return getTestArea(true, driveBase instanceof TrcMecanumDrive);
    }   //getCharacterizationArea

    /**
     * This method starts the drive characterization. It runs by itself until it is done or stopped.
     */
    private void startCharacterization()
    {
        TrcTestArea testArea = getCharacterizationArea();

        if (!characterization.isActive() && isReadyForTestArea(testArea))
        {
            characterization.setParams(
                new CmdDriveCharacterization.Params(testArea.runDistance)
                    .setStartOffset(testArea.startOffset)
                    .setMinBatteryVoltage(
                        dashboard.getNumber(DBKEY_MIN_BATTERY_VOLTAGE, DEF_MIN_BATTERY_VOLTAGE)));
            characterization.start();
            characterizationStarted = true;
        }
    }   //startCharacterization

    /**
     * This method starts the steer PID tuning run. It runs by itself until it is stopped or the robot leaves the test
     * area.
     */
    private void startSteerTuner()
    {
        TrcTestArea testArea = getTestArea(false, false);

        if (!steerTuner.isActive() && isReadyForTestArea(testArea))
        {
            steerTuner.start(testArea);
        }
    }   //startSteerTuner

    /**
     * This method checks if the robot can start driving in the test area. If it can, X mode and heading lock are ended.
     *
     * @param testArea specifies the test area layout.
     * @return true if the robot can start, false if the test area is too small or somebody else owns the drive base.
     */
    private boolean isReadyForTestArea(TrcTestArea testArea)
    {
        boolean ready = false;

        lockedHeading = null;
        exitXMode();
        if (testArea.error != null)
        {
            driveTracer.traceWarn(instanceName, "Tuning not started: %s.", testArea.error);
        }
        else if (!driveBase.validateOwnership(null))
        {
            driveTracer.traceWarn(instanceName, "Tuning not started: somebody else is using the drive base.");
        }
        else
        {
            ready = true;
        }

        return ready;
    }   //isReadyForTestArea

    /**
     * This method stops the drive base and the steer motors, so the wheels can be pointed straight forward by hand for
     * the steer zero calibration.
     */
    private void startSteerZeroAligning()
    {
        lockedHeading = null;
        exitXMode();
        driveBase.stop();
        for (TrcMotor motor: steerMotors)
        {
            motor.cancel();
        }
        steerZeroAligning = true;
        driveTracer.traceInfo(instanceName, ">>>>> SteerZero: point all wheels straight forward by hand.");
    }   //startSteerZeroAligning

    /**
     * This method starts reading the steer encoders for the steer zero calibration. It saves and applies the zeros when
     * it is done. The wheels must have been released for pointing them forward, otherwise it doesn't start.
     */
    private void startSteerZeroSampling()
    {
        if (steerZeroAligning)
        {
            steerZeroAligning = false;
            // The sticks do nothing until it is done.
            steerCalibration.start(STEER_ZERO_SAMPLE_TIME);
        }
        else
        {
            driveTracer.traceWarn(instanceName, "SteerZero not started: load it and point the wheels forward first.");
        }
    }   //startSteerZeroSampling

    /**
     * This method checks if a tune item other than the tune moves is using the drive base. The sticks must not disturb
     * it. A tune move owns the drive base, so it doesn't need this.
     *
     * @return true if a tune item is using the drive base, false otherwise.
     */
    private boolean isTuneItemUsingDriveBase()
    {
        return characterization.isActive() || steerZeroAligning ||
               steerTuner != null && steerTuner.isActive() ||
               steerCalibration != null && steerCalibration.isActive();
    }   //isTuneItemUsingDriveBase

    /**
     * This method stops the robot if it is driving by itself for a tune item. The driver's buttons call it while
     * tuning, so any of them stops the robot.
     *
     * @return true if the robot was driving for a tune item, false otherwise.
     */
    public boolean stopTuneDriving()
    {
        boolean driving =
            driveBase != null &&
            (tuneEvent != null || characterization.isActive() || steerTuner != null && steerTuner.isActive());

        if (driving)
        {
            driveTracer.traceInfo(instanceName, ">>>>> The driver stopped tuning.");
            stopTuning();
        }

        return driving;
    }   //stopTuneDriving

    /**
     * This method stops whatever a tune item is doing. A steer zero calibration that isn't done changes nothing.
     */
    private void stopTuning()
    {
        if (driveBase != null)
        {
            stopTuneMove();
            characterization.cancel();
            if (steerTuner != null)
            {
                steerTuner.stop();
            }

            if (steerCalibration != null && steerCalibration.isActive())
            {
                steerCalibration.cancel();
                driveTracer.traceInfo(instanceName, "SteerZero canceled, nothing changed.");
            }
            steerZeroAligning = false;
        }
    }   //stopTuning

    /**
     * This method checks if a tune item is one of this subsystem and the drive base has what it needs.
     *
     * @param tuneItemName specifies the name of the tune item.
     * @return true if it is, false otherwise.
     */
    private boolean ownsTuneItem(String tuneItemName)
    {
        return driveBase != null &&
               (getTunePidCtrl(tuneItemName) != null || isTuneItem(tuneItemName, TUNE_CHARACTERIZE_SUFFIX) ||
                steerCalibration != null && steerMotors != null && isTuneItem(tuneItemName, TUNE_STEER_ZERO_SUFFIX) ||
                steerTuner != null && isTuneItem(tuneItemName, TUNE_STEER_PID_SUFFIX));
    }   //ownsTuneItem

    /**
     * This method checks if a tune item is the one with the given suffix.
     *
     * @param tuneItemName specifies the name of the tune item.
     * @param suffix specifies the suffix.
     * @return true if it is, false otherwise.
     */
    private boolean isTuneItem(String tuneItemName, String suffix)
    {
        return tuneItemName.equalsIgnoreCase(instanceName + suffix);
    }   //isTuneItem

    /**
     * This method returns the PID controller of a tune item.
     *
     * @param tuneItemName specifies the name of the tune item.
     * @return PID controller, null if the tune item isn't one of this subsystem or the drive base doesn't have it.
     */
    private TrcPidController getTunePidCtrl(String tuneItemName)
    {
        return purePursuitDrive == null? null:
               isTuneItem(tuneItemName, TUNE_X_SUFFIX)? purePursuitDrive.getXPosPidCtrl():
               isTuneItem(tuneItemName, TUNE_Y_SUFFIX)? purePursuitDrive.getYPosPidCtrl():
               isTuneItem(tuneItemName, TUNE_TURN_SUFFIX)? purePursuitDrive.getTurnPidCtrl(): null;
    }   //getTunePidCtrl

    /**
     * This method returns how far the robot is from the tune origin, for the tune graph.
     *
     * @param tuneItemName specifies the name of the tune item.
     * @return position along the tuned axis in inches, or angle in degrees.
     */
    private double getTunePosition(String tuneItemName)
    {
        TrcPose2d pose = driveBase.getFieldPosition().relativeTo(tuneOrigin);

        return isTuneItem(tuneItemName, TUNE_X_SUFFIX)? pose.x:
               isTuneItem(tuneItemName, TUNE_Y_SUFFIX)? pose.y: pose.angle;
    }   //getTunePosition

    /**
     * This method starts driving the robot to tune one of the Pure Pursuit PID controllers. It drives along the tuned
     * axis only.
     *
     * @param tuneItemName specifies the name of the tune item.
     * @param goal specifies the position to go to from the tune origin, in inches or degrees.
     */
    private void startTuneMove(String tuneItemName, double goal)
    {
        stopTuneMove();
        // They would fight with the tune move.
        lockedHeading = null;
        exitXMode();
        if (!driveBase.acquireExclusiveAccess(tuneOwner))
        {
            driveTracer.traceWarn(instanceName, "Tune %s: somebody else is using the drive base.", tuneItemName);
            return;
        }

        tuneGoal = goal;
        TrcPose2d targetPose = tuneOrigin.addRelativePose(
            new TrcPose2d(
                isTuneItem(tuneItemName, TUNE_X_SUFFIX)? goal: 0.0,
                isTuneItem(tuneItemName, TUNE_Y_SUFFIX)? goal: 0.0,
                isTuneItem(tuneItemName, TUNE_TURN_SUFFIX)? goal: 0.0));
        tuneEvent = new TrcEvent(tuneOwner);
        tuneEvent.setCallback(this::tuneMoveDone, tuneEvent);
        purePursuitDrive.start(
            new TrcPurePursuitDrive.PathParams()
                .setOwner(tuneOwner)
                .setCompletionEvent(tuneEvent)
                .setMotionProfile(
                    baseParams.profiledMaxDriveVelocity, baseParams.profiledMaxDriveAcceleration,
                    baseParams.profiledMaxDriveDeceleration)
                .setPath(false, targetPose));
        driveTracer.traceInfo(
            instanceName, ">>>>> Tune %s: goal=%.1f, targetPose=%s", tuneItemName, tuneGoal, targetPose);
    }   //startTuneMove

    /**
     * This method stops a tune move and gives the drive base back to the driver. It does nothing if there is none.
     */
    private void stopTuneMove()
    {
        if (tuneEvent != null)
        {
            tuneEvent = null;
            purePursuitDrive.cancel(tuneOwner);
            driveBase.releaseExclusiveAccess(tuneOwner);
        }
    }   //stopTuneMove

    /**
     * This method is called when a tune move is done. It gives the drive base back to the driver.
     *
     * @param context specifies the event of the tune move.
     * @param canceled specifies true if the tune move was canceled, false otherwise.
     */
    private void tuneMoveDone(Object context, boolean canceled)
    {
        // Not the current move any more if it was stopped or replaced.
        if (context == tuneEvent)
        {
            tuneEvent = null;
            driveBase.releaseExclusiveAccess(tuneOwner);
            driveTracer.traceInfo(
                instanceName, ">>>>> Tune move %s: robotPose=%s", canceled? "canceled": "done",
                driveBase.getFieldPosition());
        }
    }   //tuneMoveDone

}   //class TrcDriveSubsystem
