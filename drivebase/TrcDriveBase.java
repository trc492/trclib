/*
 * Copyright (c) 2018 Titan Robotics Club (http://www.titanrobotics.com)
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

package trclib.drivebase;

import org.wpilib.drive.DifferentialDrive;
import org.wpilib.math.estimator.PoseEstimator;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.kinematics.ChassisAccelerations;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.Kinematics;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.util.UnitConversions;

import java.util.Arrays;
import java.util.Stack;
import java.util.function.DoubleSupplier;

import trclib.controller.TrcPidController;
import trclib.dataprocessor.TrcUtil;
import trclib.motor.TrcMotor;
import trclib.motor.TrcMotor.PidParams;
import trclib.pathdrive.TrcPose2d;
import trclib.robotcore.TrcDbgTrace;
import trclib.robotcore.TrcEvent;
import trclib.robotcore.TrcExclusiveSubsystem;
import trclib.robotcore.TrcRobot;
import trclib.robotcore.TrcTaskMgr;
import trclib.timer.TrcTimer;

/**
 * This class implements a platform independent drive base. It is intended to be extended by subclasses that
 * implements different drive base configurations (e.g. TrcDifferentialDrive, TrcMecanumDrive and
 * TrcSwerveDrive).
 * The subclasses must provide the tankDrive method and optionally overriding holonomicDrive method if it support it.
 * If the subclass does support holonomic drive, it should override the supportsHolonomicDrive method.
 * <p>
 * The drive base keeps track of the robot's field position with an odometry driver (see setDriveBaseOdometry), which
 * tells it how the robot moved, and the WPILib pose estimator, which blends in robot poses from vision.
 * <p>
 * Coordinates follow the WPILib convention: robot X forward, Y left, rotation counter-clockwise positive; field
 * origin at the field center, X toward the blue alliance wall, Y left of a red driver facing blue, heading 0 along X
 * and counter-clockwise positive. Positions are in inches and angles in degrees.
 */
public abstract class TrcDriveBase implements TrcExclusiveSubsystem
{
    private final String moduleName = getClass().getSimpleName();

    public enum MotorIndex
    {
        FrontLeft(0),
        FrontRight(1),
        BackLeft(2),
        BackRight(3),
        CenterLeft(4),
        CenterRight(5);

        public final int value;

        MotorIndex(int value)
        {
            this.value = value;
        }
    }   //enum MotorIndex

    /**
     * This class contains the drive wheel velocity control parameters. The gains are normally characterized in volts
     * (voltage gain enabled). The wheel velocity at full power is a parameter of the drive base (see
     * BaseParams.setMaxWheelVelocity).
     */
    public static class DriveVelocityParams
    {
        public static final double DEF_ENCODER_FAULT_TIMEOUT = 0.25;            //in seconds
        public static final double DEF_ENCODER_FAULT_POWER = 0.95;
        public static final double DEF_ENCODER_FAULT_VELOCITY_RATIO = 0.02;
        public static final double DEF_ENCODER_FAULT_MOVING_RATIO = 0.25;

        public TrcPidController.PidCoefficients pidCoeffs = new TrcPidController.PidCoefficients(0.0, 0.0, 0.0);
        public TrcPidController.FFCoefficients ffCoeffs = null;
        public boolean voltageGainEnabled = true;
        public boolean softwarePidEnabled = true;
        public double encoderFaultTimeout = DEF_ENCODER_FAULT_TIMEOUT;
        public double encoderFaultPower = DEF_ENCODER_FAULT_POWER;
        // Null for the default: the ratios above of the max wheel velocity.
        public Double encoderFaultVelocity = null;
        public Double encoderFaultMovingVelocity = null;

        /**
         * This method returns the parameter values in string form.
         *
         * @return parameter values in string form.
         */
        @Override
        public String toString()
        {
            return "pidCoeffs=" + pidCoeffs +
                   ",ffCoeffs=" + ffCoeffs +
                   ",voltageGain=" + voltageGainEnabled +
                   ",softwarePid=" + softwarePidEnabled +
                   ",encFault=(" + encoderFaultTimeout + "s," + encoderFaultPower + "," + encoderFaultVelocity +
                   "," + encoderFaultMovingVelocity + ")";
        }   //toString

        /**
         * This method sets the wheel velocity PID coefficients (normally kP only).
         *
         * @param pidCoeffs specifies the PID coefficients.
         * @return this object for chaining.
         */
        public DriveVelocityParams setPidCoefficients(TrcPidController.PidCoefficients pidCoeffs)
        {
            this.pidCoeffs = pidCoeffs;
            return this;
        }   //setPidCoefficients

        /**
         * This method sets the wheel velocity feedforward coefficients (kS, kV, kA).
         *
         * @param ffCoeffs specifies the feedforward coefficients.
         * @return this object for chaining.
         */
        public DriveVelocityParams setFFCoefficients(TrcPidController.FFCoefficients ffCoeffs)
        {
            this.ffCoeffs = ffCoeffs;
            return this;
        }   //setFFCoefficients

        /**
         * This method sets whether the gains are in volts (characterized gains) or in power (hand-tuned gains).
         *
         * @param enabled specifies true if the gains are in volts, false if they are in power.
         * @return this object for chaining.
         */
        public DriveVelocityParams setVoltageGainEnabled(boolean enabled)
        {
            this.voltageGainEnabled = enabled;
            return this;
        }   //setVoltageGainEnabled

        /**
         * This method sets whether the wheel velocity PID runs in software or in the motor controller.
         *
         * @param enabled specifies true to use software PID control, false to use motor native PID control.
         * @return this object for chaining.
         */
        public DriveVelocityParams setSoftwarePidEnabled(boolean enabled)
        {
            this.softwarePidEnabled = enabled;
            return this;
        }   //setSoftwarePidEnabled

        /**
         * This method sets the encoder fault detection thresholds. A wheel encoder is considered dead when the
         * wheel's power stays at or above faultPower while its velocity stays below faultVelocity and another wheel
         * moves at movingVelocity or faster, for faultTimeout. Then the drive base falls back to power control.
         *
         * @param faultTimeout specifies the time in seconds the condition must last.
         * @param faultPower specifies the minimum wheel power magnitude.
         * @param faultVelocity specifies the velocity magnitude below which the wheel is considered not moving.
         * @param movingVelocity specifies the velocity magnitude at which another wheel is considered moving.
         * @return this object for chaining.
         */
        public DriveVelocityParams setEncoderFaultDetection(
            double faultTimeout, double faultPower, double faultVelocity, double movingVelocity)
        {
            this.encoderFaultTimeout = faultTimeout;
            this.encoderFaultPower = faultPower;
            this.encoderFaultVelocity = faultVelocity;
            this.encoderFaultMovingVelocity = movingVelocity;
            return this;
        }   //setEncoderFaultDetection
    }   //class DriveVelocityParams

    /**
     * This class contains tunable parameters of the DriveBase.
     */
    public static class BaseParams
    {
        // Robot Dimensions.
        public double robotWidth = 0.0, robotLength = 0.0;
        public double wheelBaseWidth = 0.0, wheelBaseLength = 0.0;

        public double maxWheelVelocity = 0.0;
        public DriveVelocityParams driveVelocityParams = null;

        public double drivePidTolerance = 0.0;
        public double turnPidTolerance = 0.0;
        public TrcPidController.PidCoefficients xDrivePidCoeffs = null;
        public double xDrivePowerLimit = 1.0;
        public TrcPidController.PidCoefficients yDrivePidCoeffs = null;
        public double yDrivePowerLimit = 1.0;
        public TrcPidController.PidCoefficients turnPidCoeffs = null;
        public double turnPowerLimit = 1.0;
        public TrcPidController.PidCoefficients pathVelPidCoeffs = null;
//        public boolean enableSquid = false;

        public Double profiledMaxDriveVelocity = null;
        public Double profiledMaxDriveAcceleration = null;
        public Double profiledMaxDriveDeceleration = null;

        /**
         * This method sets robot dimension info.
         *
         * @param robotWidth specifies robot width in inches.
         * @param robotLength specifies robot length in inches.
         * @param wheelBaseWidth specifies wheelbase width in inches.
         * @param wheelBaseLength specifies wheelbase length in inches.
         * @return this object for chaining.
         */
        public BaseParams setRobotDimensions(
            double robotWidth, double robotLength, double wheelBaseWidth, double wheelBaseLength)
        {
            this.robotWidth = robotWidth;
            this.robotLength = robotLength;
            this.wheelBaseWidth = wheelBaseWidth;
            this.wheelBaseLength = wheelBaseLength;
            return this;
        }   //setRobotDimensions

        /**
         * This method sets the velocity of a drive wheel at full power. Swerve drive and drive wheel velocity control
         * need it. It should be a velocity that the weakest battery the team drives with can still reach under load, so
         * that full power never saturates the wheels (CmdDriveCharacterization measures it).
         *
         * @param maxWheelVelocity specifies the wheel velocity at wheel power 1.0 in inches per second.
         * @return this object for chaining.
         */
        public BaseParams setMaxWheelVelocity(double maxWheelVelocity)
        {
            this.maxWheelVelocity = maxWheelVelocity;
            return this;
        }   //setMaxWheelVelocity

        /**
         * This method sets the drive wheel velocity control parameters. With them, the drive base commands each wheel
         * a velocity (wheel power times the max wheel velocity) instead of a power.
         *
         * @param params specifies the drive wheel velocity control parameters.
         * @return this object for chaining.
         */
        public BaseParams setDriveVelocityControl(DriveVelocityParams params)
        {
            this.driveVelocityParams = params;
            return this;
        }   //setDriveVelocityControl

        /**
         * This method sets drive and turn tolerances of the drive base.
         *
         * @param driveTolerance specifies the drive tolerance in scaled unit.
         * @param turnTolerance specifies the turn tolerance in scaled unit.
         * @return this object for chaining.
         */
        public BaseParams setPidTolerances(double driveTolerance, double turnTolerance)
        {
            this.drivePidTolerance = driveTolerance;
            this.turnPidTolerance = turnTolerance;
            return this;
        }   //setPidTolerances

        /**
         * This method sets the parameters for drive base PID control in the X (forward) direction. Every drive base
         * needs it.
         *
         * @param pidCoeffs specifies the PID Coefficients.
         * @param powerLimit specifies the PID power limit.
         * @return this object for chaining.
         */
        public BaseParams setXPidParams(TrcPidController.PidCoefficients pidCoeffs, double powerLimit)
        {
            this.xDrivePidCoeffs = pidCoeffs;
            this.xDrivePowerLimit = powerLimit;
            return this;
        }   //setXPidParams

        /**
         * This method sets the parameters for drive base PID control in the Y (left) direction. Only holonomic drive
         * bases need it.
         *
         * @param pidCoeffs specifies the PID Coefficients.
         * @param powerLimit specifies the PID power limit.
         * @return this object for chaining.
         */
        public BaseParams setYPidParams(TrcPidController.PidCoefficients pidCoeffs, double powerLimit)
        {
            this.yDrivePidCoeffs = pidCoeffs;
            this.yDrivePowerLimit = powerLimit;
            return this;
        }   //setYPidParams

        /**
         * This method sets the parameters for drive base PID control for turning.
         *
         * @param pidCoeffs specifies the PID Coefficients.
         * @param powerLimit specifies the PID power limit.
         * @return this object for chaining.
         */
        public BaseParams setTurnPidParams(TrcPidController.PidCoefficients pidCoeffs, double powerLimit)
        {
            this.turnPidCoeffs = pidCoeffs;
            this.turnPowerLimit = powerLimit;
            return this;
        }   //setTurnPidParams

        /**
         * This method sets the PID coefficients of the robot path velocity control used by PurePursuit drive (not
         * the drive wheel velocity control).
         *
         * @param pidCoeffs specifies the PID Coefficients.
         * @return this object for chaining.
         */
        public BaseParams setPathVelocityPidParams(TrcPidController.PidCoefficients pidCoeffs)
        {
            this.pathVelPidCoeffs = pidCoeffs;
            return this;
        }   //setPathVelocityPidParams

        /**
         * This method sets the motion profile parameters of the drive base. This is used in PurePursuit drive
         * for motion profile drive.
         *
         * @param maxVelocity specifies the drive base maximum profiled velocity.
         * @param maxAcceleration specifies the drive base maximum profiled acceleration.
         * @param maxDeceleration specifies the drive base maximum profiled deceleration.
         * @return this object for chaining.
         */
        public BaseParams setMotionProfileParams(double maxVelocity, double maxAcceleration, double maxDeceleration)
        {
            this.profiledMaxDriveVelocity = maxVelocity;
            this.profiledMaxDriveAcceleration = maxAcceleration;
            this.profiledMaxDriveDeceleration = maxDeceleration;
            return this;
        }   //setMotionProfileParams
    }   //class BaseParams

    // Standard deviations of the odometry for the pose estimator, larger for less trust. The trust in vision is given
    // with each vision pose.
    private static final double ODOMETRY_POS_STD_DEV = 2.0;             //in inches
    private static final double ODOMETRY_HEADING_STD_DEV = 2.0;         //in degrees

    /**
     * This enum specifies all the drive orientation modes:
     * - ROBOT: Robot centric driving mode.
     * - FIELD: Field centric driving mode.
     * - INVERTED: Inverted driving mode (i.e. robot front becomes robot rear and vice versa).
     */
    public enum DriveOrientation
    {
        Robot, Field, Inverted;

        public static DriveOrientation nextDriveOrientation(DriveOrientation driveOrientation)
        {
            DriveOrientation nextDriveOrientation;

            switch (driveOrientation)
            {
                case Robot:
                    nextDriveOrientation = Field;
                    break;

                case Field:
                    nextDriveOrientation = Inverted;
                    break;

                case Inverted:
                default:
                    nextDriveOrientation = Robot;
                    break;
            }

            return nextDriveOrientation;
        }   //nextDriveOrientation

    }   //enum DriveOrientation

    /**
     * This class implements the drive base odometry. It consists of the position as well as velocity info in all
     * three degrees of movement (x, y, angle).
     */
    public static class Odometry
    {
        public double timestamp;
        public TrcPose2d position;
        public TrcPose2d velocity;
        public TrcPose2d acceleration;

        /**
         * Constructor: Create an instance of the object.
         */
        public Odometry()
        {
            position = new TrcPose2d();
            velocity = new TrcPose2d();
            acceleration = new TrcPose2d();
        }   //Odometry

        /**
         * Constructor: Create an instance of the object.
         *
         * @param position specifies the initial position.
         * @param velocity specifies the initial velocity.
         * @param acceleration specifies the initial acceleration.
         */
        public Odometry(TrcPose2d position, TrcPose2d velocity, TrcPose2d acceleration)
        {
            this.position = position;
            this.velocity = velocity;
            this.acceleration = acceleration;
        }   //Odometry

        /**
         * This method returns the string representation of the object.
         *
         * @return string representation of the object.
         */
        @Override
        public String toString()
        {
            return "(pos=" + position + ",vel=" + velocity + ",accel=" + acceleration + ")";
        }   //toString

        /**
         * This method creates and returns a copy of this odometry.
         *
         * @return a copy of this odometry.
         */
        @Override
        public Odometry clone()
        {
            return new Odometry(position.clone(), velocity.clone(), acceleration.clone());
        }   //clone

        /**
         * This method sets the position info of the odometry to the given pose.
         *
         * @param pose specifies the pose to set the position info to.
         */
        void setPositionAs(TrcPose2d pose)
        {
            this.position.setAs(pose);
        }   //setPositionAs

        /**
         * This method sets the velocity info of the odometry to the given pose.
         *
         * @param pose specifies the pose to set the velocity info to.
         */
        void setVelocityAs(TrcPose2d pose)
        {
            this.velocity.setAs(pose);
        }   //setVelocityAs

        /**
         * This method sets the acceleration info of the odometry to the given pose.
         *
         * @param pose specifies the pose to set the acceleration info to.
         */
        void setAccelerationAs(TrcPose2d pose)
        {
            this.acceleration.setAs(pose);
        }   //setAccelerationAs

    }   //class Odometry

    /**
     * This class holds the pose of the odometry driver. The WPILib pose estimator needs an object it can copy into.
     */
    private static class DevicePose
    {
        Pose2d pose;

        /**
         * Constructor: Creates an instance of the object.
         *
         * @param pose specifies the pose of the odometry driver.
         */
        DevicePose(Pose2d pose)
        {
            this.pose = pose;
        }   //DevicePose

    }   //class DevicePose

    /**
     * This class lets the WPILib pose estimator, which is made for wheel positions, use the pose of an odometry
     * driver instead: the robot moved by the difference of two poses.
     */
    private static class DevicePoseKinematics implements Kinematics<DevicePose, Void, Void>
    {
        /**
         * This method returns the robot movement between two poses of the odometry driver.
         *
         * @param start specifies the pose at the start.
         * @param end specifies the pose at the end.
         * @return robot movement in the robot frame.
         */
        @Override
        public Twist2d toTwist2d(DevicePose start, DevicePose end)
        {
            return end.pose.minus(start.pose).log();
        }   //toTwist2d

        /**
         * This method returns a copy of the given pose.
         *
         * @param pose specifies the pose to be copied.
         * @return copy of the pose.
         */
        @Override
        public DevicePose copy(DevicePose pose)
        {
            return new DevicePose(pose.pose);
        }   //copy

        /**
         * This method copies a pose into another one.
         *
         * @param pose specifies the pose to be copied.
         * @param output specifies the pose to be overwritten.
         */
        @Override
        public void copyInto(DevicePose pose, DevicePose output)
        {
            output.pose = pose.pose;
        }   //copyInto

        /**
         * This method returns a pose between two poses.
         *
         * @param start specifies the pose at the start.
         * @param end specifies the pose at the end.
         * @param t specifies how far between them, 0.0 to 1.0.
         * @return interpolated pose.
         */
        @Override
        public DevicePose interpolate(DevicePose start, DevicePose end, double t)
        {
            return new DevicePose(start.pose.interpolate(end.pose, t));
        }   //interpolate

        //
        // The pose estimator doesn't use the following methods, there are no wheels here.
        //

        @Override
        public ChassisVelocities toChassisVelocities(Void wheelVelocities)
        {
            throw new UnsupportedOperationException("No wheels.");
        }   //toChassisVelocities

        @Override
        public Void toWheelVelocities(ChassisVelocities chassisVelocities)
        {
            throw new UnsupportedOperationException("No wheels.");
        }   //toWheelVelocities

        @Override
        public ChassisAccelerations toChassisAccelerations(Void wheelAccelerations)
        {
            throw new UnsupportedOperationException("No wheels.");
        }   //toChassisAccelerations

        @Override
        public Void toWheelAccelerations(ChassisAccelerations chassisAccelerations)
        {
            throw new UnsupportedOperationException("No wheels.");
        }   //toWheelAccelerations

    }   //class DevicePoseKinematics

    /**
     * This method implements tank drive where leftPower controls the left motors and right power controls the right
     * motors.
     *
     * @param owner      specifies the ID string of the caller for checking ownership, can be null if caller is not
     *                   ownership aware.
     * @param leftPower  specifies left power value.
     * @param rightPower specifies right power value.
     * @param inverted   specifies true to invert control (i.e. robot front becomes robot back).
     * @param driveTime  specifies the amount of time in seconds after which the drive base will stop.
     * @param event      specifies the event to signal when driveTime has expired, can be null if not provided.
     */
    public abstract void tankDrive(
        String owner, double leftPower, double rightPower, boolean inverted, double driveTime, TrcEvent event);

    /**
     * This method creates the object that reads the wheels of this type of drive base for the wheel odometry (see
     * TrcWheelOdometry).
     *
     * @return created object with the WPILib kinematics of the drive base in inches.
     */
    protected abstract TrcWheelOdometry.Wheels<?, ?> createWheels();

    public final TrcDbgTrace tracer;
    protected final TrcMotor[] motors;
    protected final Odometry odometry;
    private final TrcTimer driveTimer;
    private TrcEvent driveTimerEvent = null;
    private final TrcTaskMgr.TaskObject odometryTaskObj;
    private final Stack<Odometry> referenceOdometryStack = new Stack<>();
    private DriveOrientation driveOrientation = DriveOrientation.Robot;
    private double fieldForwardHeading;
    // Field oriented driving uses the heading of the odometry without vision corrections, so what is "forward" for the
    // driver doesn't change when vision corrects the field position (guarded by odometry).
    private double odometryHeading = 0.0;
    private double fieldForwardOdometryHeading = 0.0;

    private String driveOwner = null;
    protected double stallStartTime = 0.0;
    protected double stallVelThreshold = 0.0;
    // Odometry driver, null if the drive base has none.
    private TrcDriveBaseOdometry driveBaseOdometry = null;
    // Pose of the odometry driver at the last update.
    private final DevicePose devicePose = new DevicePose(new Pose2d());
    // Keeps the field position (guarded by odometry). Only its heading wraps at 180 degrees, see updateFieldPosition.
    private final PoseEstimator<DevicePose> poseEstimator;
    // True if the next odometry update starts at the pose of the odometry driver without moving the field position.
    private boolean odometryStarting = true;
    // Time of the first odometry update after the field position was set, corrected or reset. Until then, the time it
    // was set.
    private double poseSetTime = 0.0;
    private boolean poseJustSet = false;
    // False after the odometry was reset: the heading then starts at 0 whichever way the robot faces.
    private boolean fieldHeadingKnown = false;
    // Time since when the readings of the odometry driver are bad, null if they are good.
    private Double badOdometryStartTime = null;
    // Drive wheel velocity control.
    private final Object velocityControlLock = new Object();
    // Wheel velocity at wheel power 1.0 in inches per second, 0.0 if not set.
    private volatile double maxWheelVelocity = 0.0;
    private DriveVelocityParams velocityParams = null;
    private boolean velocityControlEnabled = false;
    private Double[] encoderFaultStartTimes = null;

    // GyroAssist driving.
    private TrcPidController gyroAssistPidCtrl = null;
    private Double gyroAssistHeading = null;
    private boolean robotTurning = false;

    private TrcPidController xTippingPidCtrl = null;
    private TrcPidController yTippingPidCtrl = null;
    private double xTippingTolerance = 0.0;
    private double yTippingTolerance = 0.0;
    private boolean antiTippingEnabled = false;
    private Odometry referenceOdometry = null;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param motors specifies the array of motors in the drive base.
     */
    public TrcDriveBase(TrcMotor... motors)
    {
        this.tracer = new TrcDbgTrace();
        this.motors = motors;

        odometry = new Odometry();
        double posStdDev = UnitConversions.inchesToMeters(ODOMETRY_POS_STD_DEV);
        poseEstimator = new PoseEstimator<>(
            new org.wpilib.math.kinematics.Odometry<>(
                new DevicePoseKinematics(), devicePose.pose.getRotation(), devicePose, new Pose2d()),
            VecBuilder.fill(posStdDev, posStdDev, Math.toRadians(ODOMETRY_HEADING_STD_DEV)),
            // Every vision pose comes with its own (see fuseVisionPose).
            VecBuilder.fill(posStdDev, posStdDev, Math.toRadians(ODOMETRY_HEADING_STD_DEV)));
        driveTimer = new TrcTimer(moduleName + ".driveTimer");

        odometryTaskObj = TrcTaskMgr.createTask(moduleName + ".odometryTask", this::odometryTask);
        TrcTaskMgr.TaskObject stopTaskObj = TrcTaskMgr.createTask(moduleName + ".stopTask", this::stopTask);
        stopTaskObj.registerTask(TrcTaskMgr.TaskType.STOP_TASK);

        fieldForwardHeading = getHeading();
    }   //TrcDriveBase

    /**
     * This method returns an array of motors on the drive base.
     *
     * @return motor array.
     */
    public TrcMotor[] getMotors()
    {
        return motors;
    }   //getMotors

    /**
     * This method is called by the subclass to set a drive time timer.
     *
     * @param owner specifies the owner's ID string to be used to stop the drivebase, can be null if drivebase is not
     *              owned.
     * @param driveTime specifies the drive time in seconds after which the drive base is stopped.
     * @param event      specifies the event to signal when driveTime has expired, can be null if not provided.
     */
    protected void setDriveTime(String owner, double driveTime, TrcEvent event)
    {
        if (driveTime > 0.0)
        {
            driveTimer.cancel();
            driveOwner = owner;
            driveTimerEvent = event;
            if (event != null)
            {
                event.clear();
            }
            driveTimer.set(driveTime, this::driveTimerHandler);
        }
    }   //setDriveTime

    /**
     * This method is called when the drivebase drive timer has expired. It will stop the drivebase.
     *
     * @param context specifies the timer object (not used).
     * @param canceled specifies true if timer is canceled.
     */
    private void driveTimerHandler(Object context, boolean canceled)
    {
        stop(driveOwner);
        if (driveTimerEvent != null)
        {
            if (canceled)
            {
                driveTimerEvent.cancel();
            }
            else
            {
                driveTimerEvent.signal();
            }
            driveTimerEvent = null;
        }
        driveOwner = null;
    }   //driveTimerHandler

    /**
     * This method sets the field forward heading to the specified heading. This is only applicable if the robot is in
     * FIELD mode.
     *
     * @param heading specifies the field heading in degrees that is "forward" for the driver.
     */
    public void setFieldForwardHeading(double heading)
    {
        if (driveOrientation == DriveOrientation.Field)
        {
            synchronized (odometry)
            {
                fieldForwardHeading = heading;
                fieldForwardOdometryHeading = odometryHeading - (odometry.position.angle - fieldForwardHeading);
            }
        }
    }   //setFieldForwardHeading

    /**
     * This method resets the field forward heading to the robot's current heading. This is only applicable if the
     * robot is in FIELD mode.
     */
    public void resetFieldForwardHeading()
    {
        setFieldForwardHeading(getHeading());
    }   //resetFieldForwardHeading

    /**
     * This method sets the drive orientation mode. For FIELD mode, set the field position of the robot first: changing
     * it later doesn't change what is "forward" for the driver.
     *
     * @param orientation specifies the drive orientation (FIELD, ROBOT, INVERTED).
     * @param resetHeading specifies true to reset robot heading, false otherwise (only applicable for FIELD mode).
     */
    public void setDriveOrientation(DriveOrientation orientation, boolean resetHeading)
    {
        // Don't allow setting FIELD mode if drive base doesn't support holonomic drive.
        if (orientation != DriveOrientation.Field || supportsHolonomicDrive())
        {
            driveOrientation = orientation;
            // If switching to FIELD oriented driving, reset robot heading so that the current robot heading is
            // "forward".
            setFieldForwardHeading(resetHeading? getHeading(): fieldForwardHeading);
        }
        else
        {
            throw new UnsupportedOperationException("Drive base does not support holonomic drive.");
        }
    }   //setDriveOrientation

    /**
     * This method returns the current drive orientation mode.
     */
    public DriveOrientation getDriveOrientation()
    {
        return driveOrientation;
    }   //getDriveOrientation

    /**
     * This method returns the robot heading relative to the driver's "forward" according to the drive orientation mode,
     * for the gyroAngle parameter of holonomicDrive.
     *
     * @return robot heading relative to the driver's "forward" in degrees, null if Robot Oriented.
     */
    public Double getDriveGyroAngle()
    {
        Double angle;

        switch (driveOrientation)
        {
            case Field:
                synchronized (odometry)
                {
                    angle = odometryHeading - fieldForwardOdometryHeading;
                }
                break;

            case Inverted:
                angle = 180.0;
                break;

            case Robot:
            default:
                angle = null;
                break;
        }

        return angle;
    }   //getDriveGyroAngle

    /**
     * This method sets the odometry driver, which tells the drive base how the robot moves. The field position doesn't
     * change.
     *
     * @param driveBaseOdometry specifies the odometry driver (e.g. TrcWheelOdometry), null if none.
     */
    public void setDriveBaseOdometry(TrcDriveBaseOdometry driveBaseOdometry)
    {
        synchronized (odometry)
        {
            this.driveBaseOdometry = driveBaseOdometry;
            odometryStarting = true;
        }
    }   //setDriveBaseOdometry

    /**
     * This method enables/disables the odometry task that keeps track of the robot position and orientation. Enabling
     * it resets the field position to zero. The robot's movement while it was disabled is not known.
     *
     * @param enabled specifies true to enable, false to disable.
     */
    public void setOdometryEnabled(boolean enabled)
    {
        tracer.traceDebug(moduleName, "enabled=" + enabled);
        if (enabled)
        {
            if (driveBaseOdometry == null)
            {
                tracer.traceWarn(moduleName, "There is no odometry driver, the robot position will not be updated.");
            }
            synchronized (odometry)
            {
                resetOdometry();
                odometryStarting = true;
                badOdometryStartTime = null;
            }
            odometryTaskObj.registerTask(TrcTaskMgr.TaskType.INPUT_TASK);
        }
        else
        {
            odometryTaskObj.unregisterTask();
        }
    }   //setOdometryEnabled

    /**
     * This method returns the robot position in reference to the field origin. By default, the field origin is the
     * robot's starting position.
     *
     * @return a copy of the robot position relative to the field origin.
     */
    public TrcPose2d getFieldPosition()
    {
        synchronized (odometry)
        {
            return odometry.position.clone();
        }
    }   //getFieldPosition

    /**
     * This method returns the robot velocity in the field frame.
     *
     * @return a copy of the robot velocity along the field X and Y axes and the turn rate.
     */
    public TrcPose2d getFieldVelocity()
    {
        synchronized (odometry)
        {
            return odometry.velocity.clone();
        }
    }   //getFieldVelocity

    /**
     * This method returns the robot velocity in the robot frame.
     *
     * @return robot velocity forward (X) and left (Y) and the turn rate.
     */
    public TrcPose2d getRobotVelocity()
    {
        synchronized (odometry)
        {
            return odometry.velocity.rotate(-odometry.position.angle);
        }
    }   //getRobotVelocity

    /**
     * This method returns the robot acceleration in the field frame.
     *
     * @return a copy of the robot acceleration.
     */
    public TrcPose2d getFieldAcceleration()
    {
        synchronized (odometry)
        {
            return odometry.acceleration.clone();
        }
    }   //getFieldAcceleration

    /**
     * This method sets the robot's absolute field position to the given pose. This can be used to set the robot's
     * starting position relative to the field origin.
     *
     * @param pose specifies the absolute position of the robot relative to the field origin.
     * @param positionOnly specifies true for setting position only but not heading, false to also set heading.
     */
    public void setFieldPosition(TrcPose2d pose, boolean positionOnly)
    {
        synchronized (odometry)
        {
            if (positionOnly)
            {
                // Setting position only, so keep the current robot heading. Don't change the caller's pose.
                pose = new TrcPose2d(pose.x, pose.y, getHeading());
            }
            boolean headingKnown = !positionOnly || fieldHeadingKnown;
            resetOdometry();
            odometry.setPositionAs(pose);
            poseEstimator.resetPose(pose.toPose2d());
            fieldHeadingKnown = headingKnown;
        }
    }   //setFieldPosition

    /**
     * This method sets the robot's absolute field position to the given pose. This can be used to set the robot's
     * starting position relative to the field origin.
     *
     * @param pose specifies the absolute position of the robot relative to the field origin.
     */
    public void setFieldPosition(TrcPose2d pose)
    {
        setFieldPosition(pose, false);
    }   //setFieldPosition

    /**
     * This method corrects the robot's absolute field position, for example with a pose from vision while the robot is
     * driving. Unlike setFieldPosition, it doesn't reset the odometry: the velocity and the reference odometry of a
     * running path are kept.
     *
     * @param pose specifies the absolute position of the robot relative to the field origin.
     * @param positionOnly specifies true to correct the position only but not heading, false to also correct heading.
     */
    public void correctFieldPosition(TrcPose2d pose, boolean positionOnly)
    {
        synchronized (odometry)
        {
            // The odometry heading is continuous: correct it by the difference to keep its full turns.
            double headingError = positionOnly? 0.0: TrcUtil.normalizeAngle(pose.angle - odometry.position.angle);

            odometry.position.x = pose.x;
            odometry.position.y = pose.y;
            odometry.position.angle += headingError;
            poseEstimator.resetPose(odometry.position.toPose2d());
            startPoseSetTime();
            if (!positionOnly)
            {
                fieldHeadingKnown = true;
            }
        }
    }   //correctFieldPosition

    /**
     * This method checks if the heading of the drive base is the robot's heading on the field, because the field
     * position was set (e.g. by autonomous) or corrected since the odometry was last reset. If not, the heading is
     * relative to where the robot was facing at the reset.
     *
     * @return true if the field heading is known, false otherwise.
     */
    public boolean isFieldHeadingKnown()
    {
        synchronized (odometry)
        {
            return fieldHeadingKnown;
        }
    }   //isFieldHeadingKnown

    /**
     * This method starts the time since when the robot's movement is known. It must be called when the field position
     * is set, corrected or reset, because the poses before that can't be compared with the ones after it.
     */
    private void startPoseSetTime()
    {
        poseSetTime = TrcTimer.getCurrentTime();
        poseJustSet = true;
    }   //startPoseSetTime

    /**
     * This method checks if a pose measured at a past time can be compared with the current pose: the field position
     * must not have been set or corrected since then. For example, a camera frame taken before the pose was corrected
     * can't be used to correct it again, because the robot's movement since the frame is not known.
     *
     * @param timestamp specifies the time in seconds (TrcTimer.getCurrentTime).
     * @return true if the field position was not set since that time, false otherwise.
     */
    public boolean isFieldPositionKnownAt(double timestamp)
    {
        synchronized (odometry)
        {
            return timestamp >= poseSetTime;
        }
    }   //isFieldPositionKnownAt

    /**
     * This method returns the robot's absolute field position at a past time. If it is older than what the pose
     * estimator remembers (1.5 seconds), the oldest one is returned.
     *
     * @param timestamp specifies the time in seconds (TrcTimer.getCurrentTime).
     * @return robot pose at that time, the current pose if there was no odometry update since the pose was set.
     */
    public TrcPose2d getFieldPositionAt(double timestamp)
    {
        synchronized (odometry)
        {
            return poseEstimator.sampleAt(timestamp).map(TrcPose2d::fromPose2d).orElseGet(odometry.position::clone);
        }
    }   //getFieldPositionAt

    /**
     * This method advances a robot pose measured at a past time (e.g. from a camera frame) to the current time by
     * adding the robot's movement since then.
     *
     * @param pose specifies the measured robot field pose.
     * @param timestamp specifies the time it was measured in seconds (TrcTimer.getCurrentTime).
     * @return robot field pose at the current time according to the measurement.
     */
    public TrcPose2d advanceToCurrentTime(TrcPose2d pose, double timestamp)
    {
        synchronized (odometry)
        {
            TrcPose2d movement = odometry.position.relativeTo(getFieldPositionAt(timestamp));
            // The past pose may not have the full turns of the odometry heading.
            movement.angle = TrcUtil.normalizeAngle(movement.angle);

            return pose.addRelativePose(movement);
        }
    }   //advanceToCurrentTime

    /**
     * This method blends a robot pose measured by vision into the field position, so an error is removed gradually over
     * several measurements. It should not be called with a time for which isFieldPositionKnownAt is false.
     *
     * @param pose specifies the robot field pose at frame time in inches and degrees.
     * @param timestamp specifies the time the frame was captured in seconds (TrcTimer.getCurrentTime).
     * @param posStdDev specifies the standard deviation of the position in inches (larger for less trust).
     * @param headingStdDev specifies the standard deviation of the heading in degrees, infinity to ignore it.
     */
    public void fuseVisionPose(TrcPose2d pose, double timestamp, double posStdDev, double headingStdDev)
    {
        double posStdDevMeters = UnitConversions.inchesToMeters(posStdDev);

        synchronized (odometry)
        {
            poseEstimator.addVisionMeasurement(
                pose.toPose2d(), timestamp,
                VecBuilder.fill(posStdDevMeters, posStdDevMeters, Math.toRadians(headingStdDev)));
            updateFieldPosition();
        }
    }   //fuseVisionPose

    /**
     * This method updates the field position from the pose estimator. The caller must have the odometry lock. The
     * heading of the pose estimator wraps at 180 degrees, the one of the field position doesn't because turn PID
     * control needs a continuous heading.
     */
    private void updateFieldPosition()
    {
        Pose2d pose = poseEstimator.getEstimatedPosition();

        odometry.position.x = UnitConversions.metersToInches(pose.getX());
        odometry.position.y = UnitConversions.metersToInches(pose.getY());
        odometry.position.angle += TrcUtil.normalizeAngle(pose.getRotation().getDegrees() - odometry.position.angle);
    }   //updateFieldPosition

    /**
     * This method returns the robot position relative to <code>pose</code>.
     *
     * @param posPose specifies the position to be referenced to.
     * @param transformAngle specifies true to also transform angle, false to leave it alone.
     * @return position transformed into the new reference pose.
     */
    public TrcPose2d getPositionRelativeTo(TrcPose2d posPose, boolean transformAngle)
    {
        synchronized (odometry)
        {
            return odometry.position.relativeTo(posPose, transformAngle);
        }
    }   //getPositionRelativeTo

    /**
     * This method returns the robot position relative to <code>pose</code>.
     *
     * @param posPose specifies the position to be referenced to.
     * @return position transformed into the new reference pose.
     */
    public TrcPose2d getPositionRelativeTo(TrcPose2d posPose)
    {
        return getPositionRelativeTo(posPose, true);
    }   //getPositionRelativeTo

    /**
     * This method returns the robot velocity relative to <code>pose</code>.
     *
     * @param velPose specifies the velocity to be referenced to.
     * @param refAngle specifies the reference angle to be relative to.
     * @return velocity transformed into the new reference pose.
     */
    public TrcPose2d getVelocityRelativeTo(TrcPose2d velPose, double refAngle)
    {
        synchronized (odometry)
        {
            //
            // relativeTo will transform the odometry velocity vector to be relative to the angle of pose but the
            // angle of velPose is really the angular velocity not an angle, so we must duplicate velPose to a new
            // pose and change the angle member to be the refAngle and let the caller provide that angle.
            //
            TrcPose2d pose = velPose.clone();
            pose.angle = refAngle;
            return odometry.velocity.relativeTo(pose, false);
        }
    }   //getVelocityRelativeTo

    /**
     * This method returns the robot position relative to the reference position, or the robot field position if
     * there is no reference odometry set.
     *
     * @return robot position relative to the reference position, or robot field position if no reference odometry
     *         set.
     */
    public TrcPose2d getRelativePosition()
    {
        synchronized (odometry)
        {
            return referenceOdometry == null ?
                    getFieldPosition() : getPositionRelativeTo(referenceOdometry.position, true);
        }
    }   //getRelativePosition

    /**
     * This method returns the robot velocity relative to the reference velocity, or the robot field velocity if
     * there is no reference odometry set.
     *
     * @return robot velocity relative to the reference velocity, or robot field velocity if no reference odometry
     *         set.
     */
    public TrcPose2d getRelativeVelocity()
    {
        synchronized (odometry)
        {
            return referenceOdometry == null ?
                    getFieldVelocity() :
                    getVelocityRelativeTo(referenceOdometry.velocity, referenceOdometry.position.angle);
        }
    }   //getRelativeVelocity

    /**
     * This method returns the reference odometry if there is any.
     *
     * @return the reference odometry.
     */
    public Odometry getReferenceOdometry()
    {
        synchronized (odometry)
        {
            return referenceOdometry;
        }
    }   //getReferenceOdometry

    /**
     * This method sets the current robot position and velocity as the reference odometry. All relative positions
     * and velocities will be relative to this reference odometry.
     */
    public void setReferenceOdometry()
    {
        synchronized (odometry)
        {
            referenceOdometry = odometry.clone();
        }
    }   //setReferenceOdometry

    /**
     * This method clears the reference odometry. All relative positions and velocities will instead be absolute
     * positions and velocities.
     */
    public void clearReferenceOdometry()
    {
        synchronized (odometry)
        {
            referenceOdometry = null;
        }
    }   //clearReferenceOdometry

    /**
     * This method pushes the existing reference odometry onto the stack if there is one and set the given robot's
     * absolute odometry as the new reference odometry.
     */
    public void pushReferenceOdometry()
    {
        synchronized (odometry)
        {
            if (referenceOdometry != null)
            {
                referenceOdometryStack.push(referenceOdometry);
            }

            setReferenceOdometry();
        }
    }   //pushReferenceOdometry

    /**
     * This method returns the current reference odometry. If the reference stack is not empty, it pops an odometry
     * from the stack as the new reference odometry, otherwise the reference odometry is cleared.
     *
     * @return current reference odometry.
     */
    public Odometry popReferenceOdometry()
    {
        synchronized (odometry)
        {
            Odometry oldReferenceOdometry = referenceOdometry;

            if (!referenceOdometryStack.empty())
            {
                referenceOdometry = referenceOdometryStack.pop();
            }
            else
            {
                referenceOdometry = null;
            }

            return oldReferenceOdometry;
        }
    }   //popReferenceOdometry

    /**
     * This method returns the X position in scaled unit.
     *
     * @return X position.
     */
    public double getXPosition()
    {
        return getRelativePosition().x;
    }   //getXPosition

    /**
     * This method returns the Y position in scaled unit.
     *
     * @return Y position.
     */
    public double getYPosition()
    {
        return getRelativePosition().y;
    }   //getYPosition

    /**
     * This method returns the field heading of the drive base in degrees. It is continuous, it doesn't wrap around.
     *
     * @return drive base heading.
     */
    public double getHeading()
    {
        synchronized (odometry)
        {
            return odometry.position.angle;
        }
    }   //getHeading

    /**
     * This method returns the drive base velocity in the X direction.
     *
     * @return X velocity.
     */
    public double getXVelocity()
    {
        return getRelativeVelocity().x;
    }   //getXVelocity

    /**
     * This method returns the drive base velocity in the Y direction.
     *
     * @return Y velocity.
     */
    public double getYVelocity()
    {
        return getRelativeVelocity().y;
    }   //getYVelocity

    /**
     * This method returns the drive base turn rate.
     *
     * @return turn rate.
     */
    public double getTurnRate()
    {
        synchronized (odometry)
        {
            return odometry.velocity.angle;
        }
    }   //getTurnRate

    /**
     * This method resets the field position (including the heading) and the velocity to zero and clears the reference
     * odometry.
     */
    public void resetOdometry()
    {
        tracer.traceDebug(moduleName, "Reset odometry.");
        synchronized (odometry)
        {
            clearReferenceOdometry();
            odometry.setPositionAs(new TrcPose2d());
            odometry.setVelocityAs(new TrcPose2d());
            odometry.setAccelerationAs(new TrcPose2d());
            poseEstimator.resetPose(new Pose2d());
            startPoseSetTime();
            fieldHeadingKnown = false;
        }
    }   //resetOdometry

    /**
     * This method enables/disables GyroAssist driving. When enabled, it maintains the robot heading to the current
     * heading whenever the robot stops turning.
     *
     * @param turnPidCtrl specifies the turn PID controller to use for PID controlling robot heading.
     */
    public void setGyroAssistEnabled(TrcPidController turnPidCtrl)
    {
        this.gyroAssistPidCtrl = turnPidCtrl;
        this.gyroAssistHeading = null;
        this.robotTurning = false;
    }   //setGyroAssistEnabled

    /**
     * This method checks if Gyro Assist is enabled.
     *
     * @return true if Gyro Assist is enabled, false otherwise.
     */
    public boolean isGyroAssistEnabled()
    {
        return gyroAssistPidCtrl != null;
    }   //isGyroAssistEnabled

    /**
     * This method calculates and returns the gyro assist power to be added to turnPower to compensate heading drift.
     *
     * @param turnPower specifies the turn power.
     * @return gyro assist power.
     */
    protected double getGyroAssistPower(double turnPower)
    {
        double gyroAssistPower = 0.0;

        if (gyroAssistPidCtrl != null)
        {
            if (turnPower != 0.0)
            {
                // Robot is turning, do not need to apply GyroAssist power.
                robotTurning = true;
            }
            else
            {
                // The robot is going straight.
                if (robotTurning || gyroAssistHeading == null)
                {
                    // Robot just stopped turning or this is the first call, use the current robot heading as the
                    // heading the robot should turn to.
                    // Set the current robot heading as the PID target to maintain this heading.
                    gyroAssistHeading = getHeading();
                    gyroAssistPidCtrl.setTarget(gyroAssistHeading);
                    robotTurning = false;
                    tracer.traceInfo(moduleName, "Maintain robot heading at " + gyroAssistHeading);
                }
                // Robot is going straight, use turnPid controller to calculate GyroAssist power.
                gyroAssistPower = gyroAssistPidCtrl.calculate();
            }
        }

        return gyroAssistPower;
    }   //getGyroAssistPower

    /**
     * This method enables anti-tipping drive.
     *
     * @param xTippingPidCoeffs specifies the anti-tipping PID controller coefficients for the X (forward) direction.
     * @param xTolerance specifies the X tipping tolerance.
     * @param xPidInput specifies the X PidInput provider (tipping forward/backward, e.g. the gyro pitch).
     * @param yTippingPidCoeffs specifies the anti-tipping PID controller coefficients for the Y (left) direction, null
     *        for non-holonomic drive base.
     * @param yTolerance specifies the Y tipping tolerance.
     * @param yPidInput specifies the Y PidInput provider (tipping sideways, e.g. the gyro roll).
     */
    public void enableAntiTipping(
        TrcPidController.PidCoefficients xTippingPidCoeffs, double xTolerance, DoubleSupplier xPidInput,
        TrcPidController.PidCoefficients yTippingPidCoeffs, double yTolerance, DoubleSupplier yPidInput)
    {
        if (xTippingPidCoeffs == null || xPidInput == null)
        {
            throw new IllegalArgumentException("xTippingPidParams and xPidInput must not be null.");
        }

        if (yTippingPidCoeffs != null)
        {
            if (yPidInput == null)
            {
                throw new IllegalArgumentException("yPidInput must not be null.");
            }

            yTippingPidCtrl = new TrcPidController("yAntiTippingPidCtrl", yTippingPidCoeffs, yPidInput);
            yTippingPidCtrl.setAbsoluteSetPoint(true);
            yTippingPidCtrl.setTarget(yPidInput.getAsDouble());
            yTippingTolerance = yTolerance;
        }

        xTippingPidCtrl = new TrcPidController("xAntiTippingPidCtrl", xTippingPidCoeffs, xPidInput);
        xTippingPidCtrl.setAbsoluteSetPoint(true);
        xTippingPidCtrl.setTarget(xPidInput.getAsDouble());
        xTippingTolerance = xTolerance;

        antiTippingEnabled = true;
    }   //enableAntiTipping

    /**
     * This method enables anti-tipping drive.
     *
     * @param xTippingPidCoeffs specifies the anti-tipping PID controller coefficients for the X (forward) direction.
     * @param xTolerance specifies the X tipping tolerance.
     * @param xPidInput specifies the X PidInput provider (tipping forward/backward, e.g. the gyro pitch).
     */
    public void enableAntiTipping(
        TrcPidController.PidCoefficients xTippingPidCoeffs, double xTolerance, DoubleSupplier xPidInput)
    {
        enableAntiTipping(xTippingPidCoeffs, xTolerance, xPidInput, null, 0.0, null);
    }   //enableAntiTipping

    /**
     * This method disables anti-tipping drive.
     */
    public void disableAntiTipping()
    {
        xTippingPidCtrl = null;
        yTippingPidCtrl = null;
        antiTippingEnabled = false;
    }   //disableAntiTipping

    /**
     * This method checks if anti-tipping drive is enabled.
     *
     * @return true if anti-tipping drive is enabled, false otherwise.
     */
    public boolean isAntiTippingEnabled()
    {
        return antiTippingEnabled;
    }   //isAntiTippingEnabled

    /**
     * This method calculates and returns the anti-tipping power.
     *
     * @param xTippingControl specifies true for the X (forward) anti-tipping power, false for the Y (left) one.
     * @return calculated anti-tipping power.
     */
    public double getAntiTippingPower(boolean xTippingControl)
    {
        double power;
        TrcPidController tippingPidCtrl = xTippingControl? xTippingPidCtrl: yTippingPidCtrl;
        double tolerance = xTippingControl? xTippingTolerance: yTippingTolerance;

        if (tippingPidCtrl == null)
        {
            // No Y anti-tipping configured (non-holonomic drive base).
            return 0.0;
        }

        power = tippingPidCtrl.calculate();
        if (Math.abs(tippingPidCtrl.getError()) <= tolerance)
        {
            power = 0.0;
        }

        return power;
    }   //getAntiTippingPower

    /**
     * This method checks if it supports holonomic drive. Subclasses that support holonomic drive should override
     * this method.
     *
     * @return true if this drive base supports holonomic drive, false otherwise.
     */
    public boolean supportsHolonomicDrive()
    {
        return false;
    }   //supportsHolonomicDrive

    /**
     * This method returns the number of motors in the drive train.
     *
     * @return number of motors.
     */
    public int getNumMotors()
    {
        return motors.length;
    }   //getNumMotors

    /**
     * This method sets the velocity of a drive wheel at full power (see BaseParams.setMaxWheelVelocity).
     *
     * @param maxWheelVelocity specifies the wheel velocity at wheel power 1.0 in inches per second.
     */
    public void setMaxWheelVelocity(double maxWheelVelocity)
    {
        if (!(maxWheelVelocity > 0.0))
        {
            throw new IllegalArgumentException("Max wheel velocity must be positive (" + maxWheelVelocity + ").");
        }

        this.maxWheelVelocity = maxWheelVelocity;
    }   //setMaxWheelVelocity

    /**
     * This method returns the velocity of a drive wheel at full power.
     *
     * @return wheel velocity at wheel power 1.0 in inches per second, 0.0 if not set.
     */
    public double getMaxWheelVelocity()
    {
        return maxWheelVelocity;
    }   //getMaxWheelVelocity

    /**
     * This method sets up drive wheel velocity control: every drive motor gets the velocity PID parameters, and
     * velocity control is enabled. From then on, the drive methods command each wheel a velocity of wheel power times
     * the max wheel velocity instead of a power. The max wheel velocity must already be set (see setMaxWheelVelocity)
     * and the drive motors must already be scaled to inches (see TrcMotor.setPositionSensorScaleAndOffset).
     *
     * @param params specifies the drive wheel velocity control parameters.
     */
    public void setDriveVelocityControl(DriveVelocityParams params)
    {
        if (maxWheelVelocity == 0.0)
        {
            throw new IllegalStateException("Drive velocity control needs the max wheel velocity.");
        }

        for (TrcMotor motor: motors)
        {
            motor.setVelocityPidParameters(
                new PidParams().setPidCoefficients(params.pidCoeffs)
                               .setFFCoefficients(params.ffCoeffs)
                               .setVoltageGainEnabled(params.voltageGainEnabled)
                               .setPidControlParams(params.softwarePidEnabled),
                null);
        }

        synchronized (velocityControlLock)
        {
            velocityParams = params;
            encoderFaultStartTimes = new Double[motors.length];
            velocityControlEnabled = true;
        }
        tracer.traceInfo(moduleName, "Drive velocity control: maxWheelVel=" + maxWheelVelocity + "," + params);
    }   //setDriveVelocityControl

    /**
     * This method returns the drive wheel velocity control parameters.
     *
     * @return drive wheel velocity control parameters, null if not set up.
     */
    public DriveVelocityParams getDriveVelocityParams()
    {
        synchronized (velocityControlLock)
        {
            return velocityParams;
        }
    }   //getDriveVelocityParams

    /**
     * This method enables or disables drive wheel velocity control. When disabled, the drive methods command wheel
     * power. Velocity control must have been set up with setDriveVelocityControl before it can be enabled.
     *
     * @param enabled specifies true to enable velocity control, false to drive by power.
     */
    public void setDriveVelocityControlEnabled(boolean enabled)
    {
        synchronized (velocityControlLock)
        {
            if (enabled && velocityParams == null)
            {
                throw new IllegalStateException("Drive velocity control is not set up.");
            }

            velocityControlEnabled = enabled;
            if (encoderFaultStartTimes != null)
            {
                Arrays.fill(encoderFaultStartTimes, null);
            }
        }
    }   //setDriveVelocityControlEnabled

    /**
     * This method checks if drive wheel velocity control is enabled.
     *
     * @return true if velocity control is enabled, false if the drive base drives by power.
     */
    public boolean isDriveVelocityControlEnabled()
    {
        synchronized (velocityControlLock)
        {
            return velocityControlEnabled;
        }
    }   //isDriveVelocityControlEnabled

    /**
     * This method sets the power of a drive wheel. With velocity control enabled, a non-zero wheel power is turned
     * into a wheel velocity (wheel power times the max wheel velocity); zero wheel power always sets power 0 so the
     * motor stops in its brake or float mode instead of holding zero velocity. If the wheel's encoder is found dead,
     * the drive base falls back to power control.
     *
     * @param motor specifies the drive motor.
     * @param wheelPower specifies the wheel power (range -1.0 to 1.0).
     */
    protected void setWheelPower(TrcMotor motor, double wheelPower)
    {
        Double wheelVelocity = null;

        synchronized (velocityControlLock)
        {
            if (velocityControlEnabled && wheelPower != 0.0 && !checkEncoderFault(motor))
            {
                wheelVelocity = wheelPower*maxWheelVelocity;
            }
        }

        if (wheelVelocity != null)
        {
            motor.setVelocity(wheelVelocity);
        }
        else
        {
            motor.setPower(wheelPower);
        }
    }   //setWheelPower

    /**
     * This method checks the given drive motor for a dead encoder: the wheel's power stays saturated while its
     * velocity stays near zero and another wheel is moving (so the robot is not just pushing against something).
     * On a fault, it disables velocity control. Must be called with velocityControlLock held.
     *
     * @param motor specifies the drive motor to check.
     * @return true if an encoder fault was detected (velocity control is now disabled), false otherwise.
     */
    private boolean checkEncoderFault(TrcMotor motor)
    {
        boolean fault = false;
        int index = -1;
        double otherWheelMaxVel = 0.0;

        for (int i = 0; i < motors.length; i++)
        {
            if (motors[i] == motor)
            {
                index = i;
            }
            else
            {
                otherWheelMaxVel = Math.max(otherWheelMaxVel, Math.abs(motors[i].getVelocity()));
            }
        }

        if (index != -1)
        {
            double currTime = TrcTimer.getCurrentTime();
            double power = motor.getPower();
            double velocity = motor.getVelocity();
            double faultVelocity =
                velocityParams.encoderFaultVelocity != null?
                    velocityParams.encoderFaultVelocity:
                    maxWheelVelocity*DriveVelocityParams.DEF_ENCODER_FAULT_VELOCITY_RATIO;
            double movingVelocity =
                velocityParams.encoderFaultMovingVelocity != null?
                    velocityParams.encoderFaultMovingVelocity:
                    maxWheelVelocity*DriveVelocityParams.DEF_ENCODER_FAULT_MOVING_RATIO;

            if (Math.abs(power) >= velocityParams.encoderFaultPower &&
                Math.abs(velocity) < faultVelocity &&
                otherWheelMaxVel >= movingVelocity)
            {
                if (encoderFaultStartTimes[index] == null)
                {
                    encoderFaultStartTimes[index] = currTime;
                }
                else if (currTime - encoderFaultStartTimes[index] >= velocityParams.encoderFaultTimeout)
                {
                    tracer.traceErr(
                        moduleName,
                        "%s: encoder not reporting (power=%.2f, velocity=%.1f, other wheels up to %.1f for %.2f s), " +
                        "falling back to power control.",
                        motor, power, velocity, otherWheelMaxVel, currTime - encoderFaultStartTimes[index]);
                    velocityControlEnabled = false;
                    Arrays.fill(encoderFaultStartTimes, null);
                    fault = true;
                }
            }
            else
            {
                encoderFaultStartTimes[index] = null;
            }
        }

        return fault;
    }   //checkEncoderFault

    /**
     * This method inverts direction of a given motor in the drive train.
     *
     * @param index    specifies the index in the motors array.
     * @param inverted specifies true if inverting motor direction.
     */
    protected void setInvertedMotor(int index, boolean inverted)
    {
        motors[index].setMotorInverted(inverted);
    }   //setInvertedMotor

    /**
     * This method is called by the subclass to set the stall detection velocity threshold value.
     *
     * @param stallVelThreshold specifies the stall detection velocity threshold value.
     */
    protected void setStallVelocityThreshold(double stallVelThreshold)
    {
        this.stallVelThreshold = Math.abs(stallVelThreshold);
    }   //setStallVelocityThreshold

    /**
     * This method determines if the drive base is stalled. A drive base is in stalled state when there is power
     * applied to the wheels and odometry has no movement for the given period of time.
     *
     * @param stallTime specifies the stall time in seconds.
     * @return true if the drive base is in stalled state, false otherwise.
     */
    public boolean isStalled(double stallTime)
    {
        // stallStartTime is set to current time whenever there is wheel movement.
        // stallStartTime is reset to zero whenever the drive base is stopped (i.e. power set to zero).
        return stallStartTime != 0.0 && TrcTimer.getCurrentTime() > stallStartTime + stallTime;
    }   //isStalled

    /**
     * This method enables/disables brake mode of the drive base.
     *
     * @param enabled specifies true to enable brake mode, false to disable it.
     */
    public void setBrakeMode(boolean enabled)
    {
        for (TrcMotor motor : motors)
        {
            motor.setBrakeModeEnabled(enabled);
        }
    }   //setBrakeMode

    /**
     * This method stops the drive base.
     *
     * @param owner specifies the ID string of the caller for checking ownership, can be null if caller is not
     *              ownership aware.
     */
    public void stop(String owner)
    {
        tracer.traceDebug(moduleName, "owner=" + owner);
        if (validateOwnership(owner))
        {
            if (driveOwner != null)
            {
                driveTimer.cancel();
                if (driveTimerEvent != null)
                {
                    driveTimerEvent.cancel();
                    driveTimerEvent = null;
                }
                driveOwner = null;
            }

            for (TrcMotor motor : motors)
            {
                motor.setPower(0.0);
            }
        }
    }   //stop

    /**
     * This method stops the drive base.
     */
    public void stop()
    {
        stop(null);
    }   //stop

    /**
     * This method implements tank drive where leftPower controls the left motors and right power controls the right
     * motors.
     *
     * @param owner      specifies the ID string of the caller for checking ownership, can be null if caller is not
     *                   ownership aware.
     * @param leftPower  specifies left power value.
     * @param rightPower specifies right power value.
     * @param driveTime  specifies the amount of time in seconds after which the drive base will stop.
     * @param event      specifies the event to signal when driveTime has expired, can be null if not provided.
     */
    public void tankDrive(String owner, double leftPower, double rightPower, double driveTime, TrcEvent event)
    {
        tankDrive(owner, leftPower, rightPower, false, driveTime, event);
    }   //tankDrive

    /**
     * This method implements tank drive where leftPower controls the left motors and right power controls the right
     * motors.
     *
     * @param owner      specifies the ID string of the caller for checking ownership, can be null if caller is not
     *                   ownership aware.
     * @param leftPower  specifies left power value.
     * @param rightPower specifies right power value.
     */
    public void tankDrive(String owner, double leftPower, double rightPower)
    {
        tankDrive(owner, leftPower, rightPower, false, 0.0, null);
    }   //tankDrive

    /**
     * This method implements tank drive where leftPower controls the left motors and right power controls the right
     * motors.
     *
     * @param leftPower  specifies left power value.
     * @param rightPower specifies right power value.
     * @param driveTime  specifies the amount of time in seconds after which the drive base will stop.
     * @param event      specifies the event to signal when driveTime has expired, can be null if not provided.
     */
    public void tankDrive(double leftPower, double rightPower, double driveTime, TrcEvent event)
    {
        tankDrive(null, leftPower, rightPower, false, driveTime, event);
    }   //tankDrive

    /**
     * This method implements tank drive where leftPower controls the left motors and right power controls the right
     * motors.
     *
     * @param leftPower  specifies left power value.
     * @param rightPower specifies right power value.
     */
    public void tankDrive(double leftPower, double rightPower)
    {
        tankDrive(null, leftPower, rightPower, false, 0.0, null);
    }   //tankDrive

    /**
     * This method implements tank drive where leftPower controls the left motors and right power controls the right
     * motors.
     *
     * @param leftPower  specifies left power value.
     * @param rightPower specifies right power value.
     * @param inverted   specifies true to invert control (i.e. robot front becomes robot back).
     */
    public void tankDrive(double leftPower, double rightPower, boolean inverted)
    {
        tankDrive(null, leftPower, rightPower, inverted, 0.0, null);
    }   //tankDrive

    /**
     * This method drives the motors at "magnitude" and "curve". Both magnitude and curve are -1.0 to +1.0 values,
     * where 0.0 represents stopped and not turning. curve greater than 0 will turn left and curve less than 0 will
     * turn right (counter-clockwise positive, as WPILib). The turn radius for a given curve is the same
     * at any speed, forward and backward (WPILib DifferentialDrive.curvatureDriveIK).
     *
     * @param owner     specifies the ID string of the caller for checking ownership, can be null if caller is not
     *                  ownership aware.
     * @param magnitude specifies the speed of the robot, forward or backwards, +1 to -1.
     * @param curve     specifies how sharp the turn is, greater than 0 for left, less than 0 for right.
     * @param inverted  specifies true to invert control (i.e. robot front becomes robot back).
     * @param driveTime specifies the amount of time in seconds after which the drive base will stop.
     * @param event     specifies the event to signal when driveTime has expired, can be null if not provided.
     */
    public void curveDrive(
        String owner, double magnitude, double curve, boolean inverted, double driveTime, TrcEvent event)
    {
        tracer.traceDebug(
            moduleName,
            "owner=" + owner +
            ",mag=" + magnitude +
            ",curve=" + curve +
            ",inverted=" + inverted +
            ",driveTime=" + driveTime +
            ",event=" + event);
        if (validateOwnership(owner))
        {
            DifferentialDrive.WheelVelocities wheelPowers =
                DifferentialDrive.curvatureDriveIK(magnitude, curve, false);
            tankDrive(owner, wheelPowers.left, wheelPowers.right, inverted, driveTime, event);
        }
    }   //curveDrive

    /**
     * This method drives the motors at "magnitude" and "curve". Both magnitude and curve are -1.0 to +1.0 values,
     * where 0.0 represents stopped and not turning. curve greater than 0 will turn left and curve less than 0 will
     * turn right (counter-clockwise positive, as WPILib). The turn radius for a given curve is the same
     * at any speed, forward and backward (WPILib DifferentialDrive.curvatureDriveIK).
     *
     * @param owner     specifies the ID string of the caller for checking ownership, can be null if caller is not
     *                  ownership aware.
     * @param magnitude specifies the speed of the robot, forward or backwards, +1 to -1.
     * @param curve     specifies how sharp the turn is, greater than 0 for left, less than 0 for right.
     * @param inverted  specifies true to invert control (i.e. robot front becomes robot back).
     */
    public void curveDrive(String owner, double magnitude, double curve, boolean inverted)
    {
        curveDrive(owner, magnitude, curve, inverted, 0.0, null);
    }   //curveDrive

    /**
     * This method drives the motors at "magnitude" and "curve". Both magnitude and curve are -1.0 to +1.0 values,
     * where 0.0 represents stopped and not turning. curve greater than 0 will turn left and curve less than 0 will
     * turn right (counter-clockwise positive, as WPILib). The turn radius for a given curve is the same
     * at any speed, forward and backward (WPILib DifferentialDrive.curvatureDriveIK).
     *
     * @param magnitude specifies the speed of the robot, forward or backwards, +1 to -1.
     * @param curve     specifies how sharp the turn is, greater than 0 for left, less than 0 for right.
     * @param inverted  specifies true to invert control (i.e. robot front becomes robot back).
     * @param driveTime specifies the amount of time in seconds after which the drive base will stop.
     * @param event     specifies the event to signal when driveTime has expired, can be null if not provided.
     */
    public void curveDrive(double magnitude, double curve, boolean inverted, double driveTime, TrcEvent event)
    {
        curveDrive(null, magnitude, curve, inverted, driveTime, event);
    }   //curveDrive

    /**
     * This method drives the motors with the given magnitude and curve values.
     *
     * @param magnitude specifies the magnitude value.
     * @param curve     specifies the curve value.
     * @param driveTime specifies the amount of time in seconds after which the drive base will stop.
     * @param event     specifies the event to signal when driveTime has expired, can be null if not provided.
     */
    public void curveDrive(double magnitude, double curve, double driveTime, TrcEvent event)
    {
        curveDrive(null, magnitude, curve, false, driveTime, event);
    }   //curveDrive

    /**
     * This method drives the motors with the given magnitude and curve values.
     *
     * @param magnitude specifies the magnitude value.
     * @param curve     specifies the curve value.
     */
    public void curveDrive(double magnitude, double curve)
    {
        curveDrive(null, magnitude, curve, false, 0.0, null);
    }   //curveDrive

    /**
     * This method drives with the outputs of the forward and turn PID controllers. Unlike arcadeDrive, it applies them
     * as they are, and only scales them down if a side would exceed full power.
     *
     * @param owner      specifies the ID string of the caller for checking ownership, can be null if caller is not
     *                   ownership aware.
     * @param drivePower specifies the drive power value.
     * @param turnPower  specifies the turn power value (counter-clockwise positive).
     */
    public void arcadeDrivePid(String owner, double drivePower, double turnPower)
    {
        drivePower = TrcUtil.clipRange(drivePower);
        turnPower = TrcUtil.clipRange(turnPower);

        double leftPower = drivePower - turnPower;
        double rightPower = drivePower + turnPower;
        double maxMag = Math.max(Math.abs(leftPower), Math.abs(rightPower));
        if (maxMag > 1.0)
        {
            leftPower /= maxMag;
            rightPower /= maxMag;
        }

        tankDrive(owner, leftPower, rightPower);
    }   //arcadeDrivePid

    /**
     * This method implements arcade drive where drivePower controls how fast the robot goes along the x-axis
     * (forward) and turnPower controls how fast it will turn. It is for a driver: driving and turning together is
     * slowed down for better control (WPILib DifferentialDrive.arcadeDriveIK). For PID control, use arcadeDrivePid.
     *
     * @param owner      specifies the ID string of the caller for checking ownership, can be null if caller is not
     *                   ownership aware.
     * @param drivePower specifies the drive power value.
     * @param turnPower  specifies the turn power value (counter-clockwise positive).
     * @param inverted   specifies true to invert control (i.e. robot front becomes robot back).
     * @param driveTime  specifies the amount of time in seconds after which the drive base will stop.
     * @param event      specifies the event to signal when driveTime has expired, can be null if not provided.
     */
    public void arcadeDrive(
        String owner, double drivePower, double turnPower, boolean inverted, double driveTime, TrcEvent event)
    {
        tracer.traceDebug(
            moduleName,
            "owner=" + owner +
            ",drivePower=" + drivePower +
            ",turnPower=" + turnPower +
            ",inverted=" + inverted +
            ",driveTime=" + driveTime +
            ",event=" + event);
        if (validateOwnership(owner))
        {
            DifferentialDrive.WheelVelocities wheelPowers =
                DifferentialDrive.arcadeDriveIK(drivePower, turnPower, false);
            tankDrive(owner, wheelPowers.left, wheelPowers.right, inverted, driveTime, event);
        }
    }   //arcadeDrive

    /**
     * This method implements arcade drive where drivePower controls how fast the robot goes along the x-axis
     * (forward) and turnPower controls how fast it will turn.
     *
     * @param owner      specifies the ID string of the caller for checking ownership, can be null if caller is not
     *                   ownership aware.
     * @param drivePower specifies the drive power value.
     * @param turnPower  specifies the turn power value (counter-clockwise positive).
     * @param inverted   specifies true to invert control (i.e. robot front becomes robot back).
     */
    public void arcadeDrive(String owner, double drivePower, double turnPower, boolean inverted)
    {
        arcadeDrive(owner, drivePower, turnPower, inverted, 0.0, null);
    }   //arcadeDrive

    /**
     * This method implements arcade drive where drivePower controls how fast the robot goes along the x-axis
     * (forward) and turnPower controls how fast it will turn.
     *
     * @param drivePower specifies the drive power value.
     * @param turnPower  specifies the turn power value (counter-clockwise positive).
     * @param inverted   specifies true to invert control (i.e. robot front becomes robot back).
     * @param driveTime  specifies the amount of time in seconds after which the drive base will stop.
     * @param event      specifies the event to signal when driveTime has expired, can be null if not provided.
     */
    public void arcadeDrive(double drivePower, double turnPower, boolean inverted, double driveTime, TrcEvent event)
    {
        arcadeDrive(null, drivePower, turnPower, inverted, driveTime, event);
    }   //arcadeDrive

    /**
     * This method implements arcade drive where drivePower controls how fast the robot goes along the x-axis
     * (forward) and turnPower controls how fast it will turn.
     *
     * @param drivePower specifies the drive power value.
     * @param turnPower  specifies the turn power value (counter-clockwise positive).
     * @param driveTime  specifies the amount of time in seconds after which the drive base will stop.
     * @param event      specifies the event to signal when driveTime has expired, can be null if not provided.
     */
    public void arcadeDrive(double drivePower, double turnPower, double driveTime, TrcEvent event)
    {
        arcadeDrive(null, drivePower, turnPower, false, driveTime, event);
    }   //arcadeDrive

    /**
     * This method implements arcade drive where drivePower controls how fast the robot goes along the x-axis
     * (forward) and turnPower controls how fast it will turn.
     *
     * @param drivePower specifies the drive power value.
     * @param turnPower  specifies the turn power value (counter-clockwise positive).
     */
    public void arcadeDrive(double drivePower, double turnPower)
    {
        arcadeDrive(null, drivePower, turnPower, false, 0.0, null);
    }   //arcadeDrive

    /**
     * This method implements holonomic drive where x controls how fast the robot will go in the x direction, and y
     * controls how fast the robot will go in the y direction. Rotation controls how fast the robot rotates and
     * gyroAngle specifies the heading the robot should maintain. Subclasses that supports holonomic drive should
     * override this method.
     *
     * @param owner     specifies the ID string of the caller for checking ownership, can be null if caller is not
     *                  ownership aware.
     * @param xPower    specifies the x power (forward positive).
     * @param yPower    specifies the y power (left positive).
     * @param turnPower specifies the rotating power (counter-clockwise positive).
     * @param gyroAngle specifies the gyro angle to maintain for field relative drive. DO NOT use this with inverted,
     *                  Set to null if not field relative driving.
     * @param driveTime specifies the amount of time in seconds after which the drive base will stop.
     * @param event     specifies the event to signal when driveTime has expired, can be null if not provided.
     */
    public void holonomicDrive(
        String owner, double xPower, double yPower, double turnPower, Double gyroAngle, double driveTime,
        TrcEvent event)
    {
        throw new UnsupportedOperationException("Holonomic drive is not supported by this drive base!");
    }   //holonomicDrive

    /**
     * This method implements holonomic drive where x controls how fast the robot will go in the x direction, and y
     * controls how fast the robot will go in the y direction. Rotation controls how fast the robot rotates and
     * gyroAngle specifies the heading the robot should maintain. Subclasses that supports holonomic drive should
     * override this method.
     *
     * @param owner     specifies the ID string of the caller for checking ownership, can be null if caller is not
     *                  ownership aware.
     * @param xPower    specifies the x power (forward positive).
     * @param yPower    specifies the y power (left positive).
     * @param turnPower specifies the rotating power (counter-clockwise positive).
     * @param gyroAngle specifies the gyro angle to maintain for field relative drive. DO NOT use this with inverted,
     *                  Set to null if not field relative driving.
     */
    public void holonomicDrive(String owner, double xPower, double yPower, double turnPower, Double gyroAngle)
    {
        holonomicDrive(owner, xPower, yPower, turnPower, gyroAngle, 0.0, null);
    }   //holonomicDrive

    /**
     * This method implements holonomic drive where x controls how fast the robot will go in the x direction, and y
     * controls how fast the robot will go in the y direction. Rotation controls how fast the robot rotates and
     * gyroAngle specifies the heading the robot should maintain.
     *
     * @param owner     specifies the ID string of the caller for checking ownership, can be null if caller is not
     *                  ownership aware.
     * @param xPower    specifies the x power (forward positive).
     * @param yPower    specifies the y power (left positive).
     * @param turnPower specifies the rotating power (counter-clockwise positive).
     * @param driveTime specifies the amount of time in seconds after which the drive base will stop.
     * @param event     specifies the event to signal when driveTime has expired, can be null if not provided.
     */
    public void holonomicDrive(
        String owner, double xPower, double yPower, double turnPower, double driveTime, TrcEvent event)
    {
        holonomicDrive(owner, xPower, yPower, turnPower, null, driveTime, event);
    }   //holonomicDrive

    /**
     * This method implements holonomic drive where x controls how fast the robot will go in the x direction, and y
     * controls how fast the robot will go in the y direction. Rotation controls how fast the robot rotates and
     * gyroAngle specifies the heading the robot should maintain.
     *
     * @param owner    specifies the ID string of the caller for checking ownership, can be null if caller is not
     *                 ownership aware.
     * @param xPower    specifies the x power (forward positive).
     * @param yPower    specifies the y power (left positive).
     * @param turnPower specifies the rotating power (counter-clockwise positive).
     */
    public void holonomicDrive(String owner, double xPower, double yPower, double turnPower)
    {
        holonomicDrive(owner, xPower, yPower, turnPower, null, 0.0, null);
    }   //holonomicDrive

    /**
     * This method implements holonomic drive where x controls how fast the robot will go in the x direction, and y
     * controls how fast the robot will go in the y direction. Rotation controls how fast the robot rotates and
     * gyroAngle specifies the heading the robot should maintain.
     *
     * @param xPower    specifies the x power (forward positive).
     * @param yPower    specifies the y power (left positive).
     * @param turnPower specifies the rotating power (counter-clockwise positive).
     * @param driveTime specifies the amount of time in seconds after which the drive base will stop.
     * @param event     specifies the event to signal when driveTime has expired, can be null if not provided.
     */
    public void holonomicDrive(
        double xPower, double yPower, double turnPower, double driveTime, TrcEvent event)
    {
        holonomicDrive(null, xPower, yPower, turnPower, null, driveTime, event);
    }   //holonomicDrive

    /**
     * This method implements holonomic drive where x controls how fast the robot will go in the x direction, and y
     * controls how fast the robot will go in the y direction. Rotation controls how fast the robot rotates and
     * gyroAngle specifies the heading the robot should maintain.
     *
     * @param xPower    specifies the x power (forward positive).
     * @param yPower    specifies the y power (left positive).
     * @param turnPower specifies the rotating power (counter-clockwise positive).
     */
    public void holonomicDrive(double xPower, double yPower, double turnPower)
    {
        holonomicDrive(null, xPower, yPower, turnPower, null, 0.0, null);
    }   //holonomicDrive

    /**
     * This method implements holonomic drive where x controls how fast the robot will go in the x direction, and y
     * controls how fast the robot will go in the y direction. Rotation controls how fast the robot rotates and
     * gyroAngle specifies the heading the robot should maintain.
     *
     * @param xPower    specifies the x power (forward positive).
     * @param yPower    specifies the y power (left positive).
     * @param turnPower specifies the rotating power (counter-clockwise positive).
     * @param gyroAngle specifies the gyro angle to maintain for field relative drive. DO NOT use this with inverted,
     *                  Set to null if not field relative driving.
     * @param driveTime specifies the amount of time in seconds after which the drive base will stop.
     * @param event     specifies the event to signal when driveTime has expired, can be null if not provided.
     */
    public void holonomicDrive(
        double xPower, double yPower, double turnPower, Double gyroAngle, double driveTime, TrcEvent event)
    {
        holonomicDrive(null, xPower, yPower, turnPower, gyroAngle, driveTime, event);
    }   //holonomicDrive

    /**
     * This method implements holonomic drive where magnitude controls how fast the robot will go in the given
     * direction and how fast it will rotate.
     *
     * @param owner     specifies the ID string of the caller for checking ownership, can be null if caller is not
     *                  ownership aware.
     * @param magnitude specifies the magnitude combining x and y axes.
     * @param direction specifies the direction in degrees.
     * @param rotation  specifies the rotation power (counter-clockwise positive).
     * @param gyroAngle specifies the gyro angle to maintain for field relative drive. DO NOT use this with inverted,
     *                  Set to null if not field relative driving.
     * @param driveTime specifies the amount of time in seconds after which the drive base will stop.
     * @param event     specifies the event to signal when driveTime has expired, can be null if not provided.
     */
    public void holonomicDrive_Polar(
        String owner, double magnitude, double direction, double rotation, Double gyroAngle, double driveTime,
        TrcEvent event)
    {
        double dirInRads = Math.toRadians(direction);
        holonomicDrive(
            owner, magnitude * Math.cos(dirInRads), magnitude * Math.sin(dirInRads), rotation, gyroAngle, driveTime,
            event);
    }   //holonomicDrive_Polar

    /**
     * This method implements holonomic drive where magnitude controls how fast the robot will go in the given
     * direction and how fast it will rotate.
     *
     * @param owner     specifies the ID string of the caller for checking ownership, can be null if caller is not
     *                  ownership aware.
     * @param magnitude specifies the magnitude combining x and y axes.
     * @param direction specifies the direction in degrees. 0 is forward. Positive is counter-clockwise.
     * @param rotation  specifies the rotation power (counter-clockwise positive).
     * @param driveTime specifies the amount of time in seconds after which the drive base will stop.
     * @param event     specifies the event to signal when driveTime has expired, can be null if not provided.
     */
    public void holonomicDrive_Polar(
        String owner, double magnitude, double direction, double rotation, double driveTime, TrcEvent event)
    {
        holonomicDrive_Polar(owner, magnitude, direction, rotation, null, driveTime, event);
    }   //holonomicDrive_Polar

    /**
     * This method implements holonomic drive where magnitude controls how fast the robot will go in the given
     * direction and how fast it will rotate.
     *
     * @param magnitude specifies the magnitude combining x and y axes.
     * @param direction specifies the direction in degrees. 0 is forward. Positive is counter-clockwise.
     * @param rotation  specifies the rotation power (counter-clockwise positive).
     * @param gyroAngle specifies the current gyro heading. Use this to drive by the field reference frame.
     * @param driveTime specifies the amount of time in seconds after which the drive base will stop.
     * @param event     specifies the event to signal when driveTime has expired, can be null if not provided.
     */
    public void holonomicDrive_Polar(
        double magnitude, double direction, double rotation, double gyroAngle, double driveTime, TrcEvent event)
    {
        holonomicDrive_Polar(null, magnitude, direction, rotation, gyroAngle, driveTime, event);
    }   //holonomicDrive_Polar

    /**
     * This method implements holonomic drive where magnitude controls how fast the robot will go in the given
     * direction and how fast it will rotate.
     *
     * @param magnitude specifies the magnitude combining x and y axes.
     * @param direction specifies the direction in degrees.
     * @param rotation  specifies the rotation power (counter-clockwise positive).
     * @param driveTime specifies the amount of time in seconds after which the drive base will stop.
     * @param event     specifies the event to signal when driveTime has expired, can be null if not provided.
     */
    public void holonomicDrive_Polar(
        double magnitude, double direction, double rotation, double driveTime, TrcEvent event)
    {
        holonomicDrive_Polar(null, magnitude, direction, rotation, null, driveTime, event);
    }   //holonomicDrive_Polar

    /**
     * This method implements holonomic drive where magnitude controls how fast the robot will go in the given
     * direction and how fast it will rotate.
     *
     * @param magnitude specifies the magnitude combining x and y axes.
     * @param direction specifies the direction in degrees. 0 is forward. Positive is counter-clockwise.
     * @param rotation  specifies the rotation power (counter-clockwise positive).
     * @param gyroAngle specifies the current gyro heading. Use this to drive by the field reference frame.
     */
    public void holonomicDrive_Polar(double magnitude, double direction, double rotation, double gyroAngle)
    {
        holonomicDrive_Polar(null, magnitude, direction, rotation, gyroAngle, 0.0, null);
    }   //holonomicDrive_Polar

    /**
     * This method implements holonomic drive where magnitude controls how fast the robot will go in the given
     * direction and how fast it will rotate.
     *
     * @param magnitude specifies the magnitude combining x and y axes.
     * @param direction specifies the direction in degrees. 0 is forward. Positive is counter-clockwise.
     * @param rotation  specifies the rotation power (counter-clockwise positive).
     */
    public void holonomicDrive_Polar(double magnitude, double direction, double rotation)
    {
        holonomicDrive_Polar(null, magnitude, direction, rotation, null, 0.0, null);
    }   //holonomicDrive_Polar

    /**
     * This method is called periodically to update the drive base odometry (position and velocity of both x, y and
     * angle).
     *
     * @param taskType specifies the type of task being run.
     * @param runMode  specifies the competition mode that is about to end (e.g. Autonomous, TeleOp, Test).
     * @param slowPeriodicLoop specifies true if it is running the slow periodic loop on the main robot thread,
     *        false otherwise.
     */
    private void odometryTask(TrcTaskMgr.TaskType taskType, TrcRobot.RunMode runMode, boolean slowPeriodicLoop)
    {
        synchronized (odometry)
        {
            if (driveBaseOdometry == null) return;

            double currTime = TrcTimer.getCurrentTime();
            driveBaseOdometry.updateCache();
            TrcPose2d currPose = driveBaseOdometry.getPosition();
            TrcPose2d currVel = driveBaseOdometry.getVelocity();

            if (!Double.isFinite(currPose.x + currPose.y + currPose.angle) ||
                !Double.isFinite(currVel.x + currVel.y + currVel.angle))
            {
                // One bad reading would ruin the pose estimator for good. Only report the first one, a failed device
                // would flood the Driver Station.
                if (badOdometryStartTime == null)
                {
                    badOdometryStartTime = currTime;
                    tracer.traceErr(
                        moduleName, "Bad odometry reading, keep the position (pose=%s, vel=%s).", currPose, currVel);
                }
                return;
            }

            if (badOdometryStartTime != null)
            {
                tracer.traceWarn(
                    moduleName, "Odometry readings are good again after %.3f sec.", currTime - badOdometryStartTime);
                badOdometryStartTime = null;
            }

            double prevDeviceHeading = devicePose.pose.getRotation().getDegrees();
            devicePose.pose = currPose.toPose2d();
            if (!odometryStarting)
            {
                odometryHeading += TrcUtil.normalizeAngle(currPose.angle - prevDeviceHeading);
            }
            else
            {
                // Start from here: the pose of the driver has nothing to do with the field position.
                poseEstimator.resetPosition(
                    devicePose.pose.getRotation(), devicePose, odometry.position.toPose2d());
                odometryStarting = false;
            }
            poseEstimator.updateWithTime(currTime, devicePose.pose.getRotation(), devicePose);
            updateFieldPosition();
            if (poseJustSet)
            {
                // The robot's movement before this is not known.
                poseSetTime = currTime;
                poseJustSet = false;
            }

            // The velocity is in the frame of the driver's pose, rotate it into the field frame.
            currVel = currVel.rotate(odometry.position.angle - currPose.angle);
            double deltaTime = currTime - odometry.timestamp;
            if (deltaTime > 0.0)
            {
                odometry.acceleration.x = (currVel.x - odometry.velocity.x) / deltaTime;
                odometry.acceleration.y = (currVel.y - odometry.velocity.y) / deltaTime;
                odometry.acceleration.angle = (currVel.angle - odometry.velocity.angle) / deltaTime;
            }
            odometry.setVelocityAs(currVel);
            odometry.timestamp = currTime;

            if (TrcUtil.magnitude(currVel.x, currVel.y) > stallVelThreshold)
            {
                // reset stall start time to current time if drive base has movement.
                stallStartTime = currTime;
            }
        }
    }   //odometryTask

    /**
     * This method is called when the competition mode is about to end to stop the drive base.
     *
     * @param taskType specifies the type of task being run.
     * @param runMode  specifies the competition mode that is about to end (e.g. Autonomous, TeleOp, Test).
     * @param slowPeriodicLoop specifies true if it is running the slow periodic loop on the main robot thread,
     *        false otherwise.
     */
    private void stopTask(TrcTaskMgr.TaskType taskType, TrcRobot.RunMode runMode, boolean slowPeriodicLoop)
    {
        stop();
    }   //stopTask

}   //class TrcDriveBase
