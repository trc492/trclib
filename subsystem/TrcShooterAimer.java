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
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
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

import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

import trclib.dataprocessor.TrcLookupTable;
import trclib.dataprocessor.TrcUtil;
import trclib.drivebase.TrcDriveBase;
import trclib.pathdrive.TrcPose2D;
import trclib.robotcore.TrcDbgTrace;
import trclib.timer.TrcTimer;

/**
 * This class implements a ready-made AimInfoSource for TrcShooter target tracking. Every tracking loop, it gets the
 * target pose relative to the shooter (turret center) either by vision from a camera mounted on the turret or by
 * odometry from the robot and target field poses, looks up the flywheel velocity, tilt angle and time of flight by
 * target distance in a shooting table, optionally compensates for robot motion (shooting on the move), and computes
 * the pan angle to the target avoiding a crossover of the turret hard stops. All the season specific values
 * (geometry, shooting table, which target, vision lookup, on/off switches) are supplied by the caller through Params.
 * It also provides the turret camera geometry used for vision localization (getRobotToCamPose and
 * adjustRobotFieldPosition).
 */
public class TrcShooterAimer implements TrcShooter.AimInfoSource
{
    // Vision latency beyond this is clipped when estimating the turret angle at frame time.
    private static final double MAX_VISION_LATENCY = 0.3;  // in seconds
    // Default motion compensation parameters, see TrcShooter.compensateRobotMotion.
    public static final double DEF_DRAG_COEFF = 0.0;
    public static final double DEF_TOF_ERROR_THRESHOLD = 0.0001;    // in seconds
    public static final int DEF_MAX_ITERATIONS = 15;
    // Default turret still window for isTurretStill.
    public static final double DEF_TURRET_STILL_TOLERANCE = 0.2;    // in degrees
    public static final double DEF_TURRET_STILL_TIME = 0.25;        // in seconds

    /**
     * This class contains a vision detection of the target by the camera on the turret.
     */
    public static class VisionSample
    {
        public final TrcPose2D camToTargetPose;
        public final double ageSec;

        /**
         * Constructor: Creates an instance of the object.
         *
         * @param camToTargetPose specifies the target pose relative to the camera.
         * @param ageSec specifies the age of the frame in seconds (time since capture) when the sample is made. It
         *        is computed by the vision source on its own clock (e.g. FtcVisionAprilTag.TargetInfo.getFrameAge),
         *        so the vision and robot clocks don't need to match.
         */
        public VisionSample(TrcPose2D camToTargetPose, double ageSec)
        {
            this.camToTargetPose = camToTargetPose;
            this.ageSec = ageSec;
        }   //VisionSample

        /**
         * This method returns the string form of the object.
         *
         * @return string form of the object.
         */
        @Override
        public String toString()
        {
            return "(camToTarget=" + camToTargetPose + ", age=" + ageSec + ")";
        }   //toString
    }   //class VisionSample

    /**
     * This class contains the aimer parameters. Everything optional is off unless set.
     */
    public static class Params
    {
        private TrcPose2D shooterPoseOnRobot = new TrcPose2D(0.0, 0.0, 0.0);
        private TrcPose2D camPoseOnTurret = null;
        private Supplier<TrcPose2D> robotFieldPoseSupplier = null;
        private Supplier<TrcPose2D> targetFieldPoseSupplier = null;
        private Supplier<VisionSample> visionSampleSupplier = null;
        private BooleanSupplier useVisionSupplier = null;
        private TrcLookupTable shootTable = null;
        private int flywheelColumn = 0, tiltColumn = 1, tofColumn = 2;
        private Supplier<TrcLookupTable.Interpolation> interpolationSupplier = null;
        private BooleanSupplier sotmEnabledSupplier = null;
        private TrcDriveBase driveBase = null;
        private double dragCoeff = DEF_DRAG_COEFF;
        private double tofErrorThreshold = DEF_TOF_ERROR_THRESHOLD;
        private int maxIterations = DEF_MAX_ITERATIONS;
        private double exitDelay = 0.0;
        private BooleanSupplier panAngleValidSupplier = null;
        private double turretStillTolerance = DEF_TURRET_STILL_TOLERANCE;
        private double turretStillTime = DEF_TURRET_STILL_TIME;

        /**
         * This method returns the string form of the params.
         *
         * @return string form of the params.
         */
        @Override
        public String toString()
        {
            return "{shooterPoseOnRobot=" + shooterPoseOnRobot +
                   ",camPoseOnTurret=" + camPoseOnTurret +
                   ",odometry=" + (robotFieldPoseSupplier != null) +
                   ",vision=" + (visionSampleSupplier != null) +
                   ",columns=" + flywheelColumn + "/" + tiltColumn + "/" + tofColumn +
                   ",sotm=" + (driveBase != null) +
                   ",dragCoeff=" + dragCoeff +
                   ",tofErrorThreshold=" + tofErrorThreshold +
                   ",maxIterations=" + maxIterations +
                   ",exitDelay=" + exitDelay +
                   ",turretStill=" + turretStillTolerance + "/" + turretStillTime + "}";
        }   //toString

        /**
         * This method sets the shooter (turret center) pose on the robot.
         *
         * @param shooterPoseOnRobot specifies the shooter pose relative to the robot center in inches.
         * @return this object for chaining.
         */
        public Params setShooterPoseOnRobot(TrcPose2D shooterPoseOnRobot)
        {
            this.shooterPoseOnRobot = shooterPoseOnRobot;
            return this;
        }   //setShooterPoseOnRobot

        /**
         * This method sets the camera pose on the turret. It is required for vision aiming and for vision
         * localization with a turret camera.
         *
         * @param camPoseOnTurret specifies the camera pose relative to the turret center in inches, at turret angle 0.
         * @return this object for chaining.
         */
        public Params setCameraPoseOnTurret(TrcPose2D camPoseOnTurret)
        {
            this.camPoseOnTurret = camPoseOnTurret;
            return this;
        }   //setCameraPoseOnTurret

        /**
         * This method sets the odometry target sources for aiming by odometry.
         *
         * @param robotFieldPoseSupplier specifies the method to get the robot field pose.
         * @param targetFieldPoseSupplier specifies the method to get the target field pose, which returns null if
         *        there is no target to aim at.
         * @return this object for chaining.
         */
        public Params setOdometryTarget(
            Supplier<TrcPose2D> robotFieldPoseSupplier, Supplier<TrcPose2D> targetFieldPoseSupplier)
        {
            this.robotFieldPoseSupplier = robotFieldPoseSupplier;
            this.targetFieldPoseSupplier = targetFieldPoseSupplier;
            return this;
        }   //setOdometryTarget

        /**
         * This method sets the vision target source for aiming by vision. When vision is selected but has no
         * detection, the aimer falls back to odometry if it is set.
         *
         * @param visionSampleSupplier specifies the method to get the target detection, which returns null if the
         *        target is not detected.
         * @param useVisionSupplier specifies the method to check if aiming by vision is selected, null if vision is
         *        always selected.
         * @return this object for chaining.
         */
        public Params setVisionTarget(Supplier<VisionSample> visionSampleSupplier, BooleanSupplier useVisionSupplier)
        {
            this.visionSampleSupplier = visionSampleSupplier;
            this.useVisionSupplier = useVisionSupplier;
            return this;
        }   //setVisionTarget

        /**
         * This method sets the shooting table that maps target distance to flywheel velocity, tilt angle and time
         * of flight, with the outputs in columns 0, 1 and 2 respectively.
         *
         * @param shootTable specifies the shooting table keyed by target distance in inches.
         * @param interpolationSupplier specifies the method to get the table interpolation method, null for linear
         *        interpolation.
         * @return this object for chaining.
         */
        public Params setShootTable(
            TrcLookupTable shootTable, Supplier<TrcLookupTable.Interpolation> interpolationSupplier)
        {
            return setShootTable(shootTable, 0, 1, 2, interpolationSupplier);
        }   //setShootTable

        /**
         * This method sets the shooting table that maps target distance to flywheel velocity, tilt angle and time
         * of flight, with the outputs in columns 0, 1 and 2 respectively, using linear interpolation.
         *
         * @param shootTable specifies the shooting table keyed by target distance in inches.
         * @return this object for chaining.
         */
        public Params setShootTable(TrcLookupTable shootTable)
        {
            return setShootTable(shootTable, 0, 1, 2, null);
        }   //setShootTable

        /**
         * This method sets the shooting table that maps target distance to flywheel velocity, tilt angle and time
         * of flight.
         *
         * @param shootTable specifies the shooting table keyed by target distance in inches.
         * @param flywheelColumn specifies the output column of the flywheel velocity in RPM.
         * @param tiltColumn specifies the output column of the tilt angle in degrees.
         * @param tofColumn specifies the output column of the time of flight in seconds.
         * @param interpolationSupplier specifies the method to get the table interpolation method, null for linear
         *        interpolation.
         * @return this object for chaining.
         */
        public Params setShootTable(
            TrcLookupTable shootTable, int flywheelColumn, int tiltColumn, int tofColumn,
            Supplier<TrcLookupTable.Interpolation> interpolationSupplier)
        {
            this.shootTable = shootTable;
            this.flywheelColumn = flywheelColumn;
            this.tiltColumn = tiltColumn;
            this.tofColumn = tofColumn;
            this.interpolationSupplier = interpolationSupplier;
            return this;
        }   //setShootTable

        /**
         * This method enables robot motion compensation (shooting on the move). See
         * TrcShooter.compensateRobotMotion for the parameters.
         *
         * @param sotmEnabledSupplier specifies the method to check if motion compensation is on, null if it is
         *        always on.
         * @param driveBase specifies the drive base for getting the robot velocity, must not be null.
         * @param dragCoeff specifies the drag coefficient.
         * @param tofErrorThreshold specifies the time of flight error threshold in seconds to stop iterating.
         * @param maxIterations specifies the maximum number of iterations.
         * @param exitDelay specifies the delay in seconds from aiming to the ball leaving the shooter.
         * @return this object for chaining.
         * @throws IllegalArgumentException if driveBase is null.
         */
        public Params setSotm(
            BooleanSupplier sotmEnabledSupplier, TrcDriveBase driveBase, double dragCoeff, double tofErrorThreshold,
            int maxIterations, double exitDelay)
        {
            if (driveBase == null)
            {
                throw new IllegalArgumentException("Motion compensation requires a drive base.");
            }

            this.sotmEnabledSupplier = sotmEnabledSupplier;
            this.driveBase = driveBase;
            this.dragCoeff = dragCoeff;
            this.tofErrorThreshold = tofErrorThreshold;
            this.maxIterations = maxIterations;
            this.exitDelay = exitDelay;
            return this;
        }   //setSotm

        /**
         * This method enables robot motion compensation (shooting on the move) with the default drag coefficient,
         * time of flight error threshold and maximum iterations (DEF_DRAG_COEFF, DEF_TOF_ERROR_THRESHOLD and
         * DEF_MAX_ITERATIONS).
         *
         * @param sotmEnabledSupplier specifies the method to check if motion compensation is on, null if it is
         *        always on.
         * @param driveBase specifies the drive base for getting the robot velocity, must not be null.
         * @param exitDelay specifies the delay in seconds from aiming to the ball leaving the shooter.
         * @return this object for chaining.
         * @throws IllegalArgumentException if driveBase is null.
         */
        public Params setSotm(BooleanSupplier sotmEnabledSupplier, TrcDriveBase driveBase, double exitDelay)
        {
            return setSotm(
                sotmEnabledSupplier, driveBase, DEF_DRAG_COEFF, DEF_TOF_ERROR_THRESHOLD, DEF_MAX_ITERATIONS,
                exitDelay);
        }   //setSotm

        /**
         * This method sets the method to check if the pan angle is valid (e.g. the turret has a valid zero). No pan
         * angle is aimed while it is not; the flywheel and tilt still track.
         *
         * @param panAngleValidSupplier specifies the method to check if the pan angle is valid.
         * @return this object for chaining.
         */
        public Params setPanAngleValid(BooleanSupplier panAngleValidSupplier)
        {
            this.panAngleValidSupplier = panAngleValidSupplier;
            return this;
        }   //setPanAngleValid

        /**
         * This method sets the turret still window for isTurretStill. The default is DEF_TURRET_STILL_TOLERANCE and
         * DEF_TURRET_STILL_TIME.
         *
         * @param tolerance specifies the pan angle tolerance in degrees within which the turret counts as still.
         * @param time specifies the time in seconds the turret must stay within the tolerance.
         * @return this object for chaining.
         */
        public Params setTurretStillWindow(double tolerance, double time)
        {
            this.turretStillTolerance = tolerance;
            this.turretStillTime = time;
            return this;
        }   //setTurretStillWindow

    }   //class Params

    public final TrcDbgTrace tracer;
    private final String instanceName;
    private final TrcShooter shooter;
    private final Params params;
    private Double stillPanAngle = null;
    private double stillStartTime = 0.0;
    private double lastStillCheckTime = 0.0;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param instanceName specifies the instance name.
     * @param shooter specifies the shooter to aim, for its pan angle and motion compensation.
     * @param params specifies the aimer parameters.
     */
    public TrcShooterAimer(String instanceName, TrcShooter shooter, Params params)
    {
        if (params.shootTable == null)
        {
            throw new IllegalArgumentException(instanceName + ": Shooting table must be set.");
        }

        if (params.robotFieldPoseSupplier == null && params.visionSampleSupplier == null)
        {
            throw new IllegalArgumentException(instanceName + ": Odometry or vision target must be set.");
        }

        this.tracer = new TrcDbgTrace();
        this.instanceName = instanceName;
        this.shooter = shooter;
        this.params = params;
    }   //TrcShooterAimer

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

    //
    // Implements TrcShooter.AimInfoSource interface.
    //

    /**
     * This method is called by the TrcShooter target tracking task every loop to get AimInfo for tracking the
     * target.
     *
     * @return AimInfo to aim at the target, null if there is no target this loop.
     */
    @Override
    public TrcShooter.AimInfo getAimInfo()
    {
        TrcShooter.AimInfo aimInfo = null;

        TrcPose2D targetPose = getShooterToTargetPose(
            params.visionSampleSupplier != null &&
            (params.useVisionSupplier == null || params.useVisionSupplier.getAsBoolean()));
        if (targetPose != null && !isPositionValid(targetPose))
        {
            // A NaN in the pose (e.g. a bad odometry read) makes the shoot table lookup return null. Skip aiming for
            // this loop instead of crashing; the trackers keep their last targets.
            tracer.traceWarn(
                instanceName, "Invalid target pose, skip aiming this loop (targetPose=%s, robotPose=%s).",
                targetPose, params.robotFieldPoseSupplier != null? params.robotFieldPoseSupplier.get(): null);
            targetPose = null;
        }

        if (targetPose != null)
        {
            TrcLookupTable.Entry shootParams = lookupShootParams(targetPose);
            // Do robot motion compensation if enabled (aka SOTM).
            if (params.driveBase != null &&
                (params.sotmEnabledSupplier == null || params.sotmEnabledSupplier.getAsBoolean()))
            {
                TrcShooter.TargetInfo targetInfo = shooter.compensateRobotMotion(
                    params.driveBase, params.shooterPoseOnRobot.x, params.shooterPoseOnRobot.y,
                    this::getTargetInfo,
                    new TrcShooter.TargetInfo(
                        targetPose,
                        new TrcShooter.AimInfo(
                            shootParams.outputs[params.flywheelColumn], null,
                            null,   //compensateRobotMotion does not need panAngle
                            shootParams.outputs[params.tiltColumn]),
                        shootParams.outputs[params.tofColumn]),
                    params.dragCoeff, params.tofErrorThreshold, params.maxIterations, params.exitDelay);
                if (isPositionValid(targetInfo.targetPose))
                {
                    targetPose = targetInfo.targetPose;
                    shootParams = lookupShootParams(targetPose);
                }
                else
                {
                    // E.g. a NaN robot velocity or turn rate. Aim without motion compensation for this loop.
                    tracer.traceWarn(
                        instanceName, "Invalid SOTM target pose, aim without SOTM this loop (targetPose=%s).",
                        targetInfo.targetPose);
                }
            }

            // The pan limits come from the shooter's pan params.
            double panAngle = shooter.adjustPanAngleToAvoidCrossover(
                Math.toDegrees(Math.atan2(targetPose.x, targetPose.y)));
            boolean panAngleValid = params.panAngleValidSupplier == null || params.panAngleValidSupplier.getAsBoolean();
            // No pan angle without a valid pan angle, the flywheel and tilt still track.
            aimInfo = new TrcShooter.AimInfo(
                shootParams.outputs[params.flywheelColumn], null, panAngleValid? panAngle: null,
                shootParams.outputs[params.tiltColumn]);
            tracer.traceDebug(
                instanceName, "aimInfo=%s, distance=%f, bearing=%f",
                aimInfo, Math.hypot(targetPose.x, targetPose.y), panAngle);
        }

        return aimInfo;
    }   //getAimInfo

    /**
     * This method returns the target pose relative to the shooter (turret center), in the robot-oriented frame (not
     * rotated by the turret), by vision or by odometry. When vision is selected but has no detection, it falls back
     * to odometry.
     *
     * @param useVision specifies true to use vision, false to use odometry.
     * @return target pose relative to the shooter, null if there is no target.
     */
    public TrcPose2D getShooterToTargetPose(boolean useVision)
    {
        TrcPose2D targetPose = null;

        if (useVision && params.visionSampleSupplier != null && params.camPoseOnTurret != null &&
            shooter.getPanMotor() != null)
        {
            VisionSample visionSample = params.visionSampleSupplier.get();

            if (visionSample != null && visionSample.camToTargetPose != null)
            {
                // The camera is on the turret, so the detected pose is in the turret's rotated frame. Rotate it by
                // the turret angle and shift it to the turret center, so it is in the same robot-oriented frame as
                // the odometry path. The frame was captured earlier: estimate the turret angle at capture time from
                // its velocity.
                double latency = TrcUtil.clipRange(visionSample.ageSec, 0.0, MAX_VISION_LATENCY);
                double panAtFrame = shooter.getPanAngle() - shooter.getPanVelocity()*latency;
                TrcPose2D turretHeading = new TrcPose2D(0.0, 0.0, panAtFrame);
                targetPose = turretHeading.addRelativePose(params.camPoseOnTurret)
                    .addRelativePose(visionSample.camToTargetPose);
                tracer.traceDebug(
                    instanceName, "Vision: latency=%.3f, camToTarget=%s, panAngle=%.1f, targetPose=%s",
                    latency, visionSample.camToTargetPose, turretHeading.angle, targetPose);
            }
        }

        if (targetPose == null && params.robotFieldPoseSupplier != null && params.targetFieldPoseSupplier != null)
        {
            TrcPose2D targetFieldPose = params.targetFieldPoseSupplier.get();

            if (targetFieldPose != null)
            {
                TrcPose2D robotFieldPose = params.robotFieldPoseSupplier.get();
                TrcPose2D shooterFieldPose = robotFieldPose.addRelativePose(params.shooterPoseOnRobot);
                targetPose = targetFieldPose.relativeTo(shooterFieldPose);
                tracer.traceDebug(
                    instanceName, "Odometry: robotPose=%s, shooterPose=%s, targetFieldPose=%s, targetPose=%s",
                    robotFieldPose, shooterFieldPose, targetFieldPose, targetPose);
            }
        }

        return targetPose;
    }   //getShooterToTargetPose

    /**
     * This method checks if the camera is mounted on the turret, i.e. the camera pose on the turret is set
     * (Params.setCameraPoseOnTurret). A robot can have a turret with the camera mounted elsewhere.
     *
     * @return true if the camera is on the turret, false otherwise.
     */
    public boolean isCameraOnTurret()
    {
        return params.camPoseOnTurret != null;
    }   //isCameraOnTurret

    /**
     * This method checks if the turret is still: the pan angle is valid and has stayed within the still tolerance
     * for the still time (see Params.setTurretStillWindow). A time window works at any loop rate and doesn't pass a
     * moving turret when two loops read the same cached encoder value. Call it every loop while it matters; a gap
     * longer than the still time restarts the window. A shooter without a pan motor is always still.
     * <p>
     * It matters for vision localization only when the camera is mounted on the turret (isCameraOnTurret): vision
     * localization needs the camera still, which then means the turret still, because the camera pose is computed
     * from the current turret angle, not the angle at frame time, so a moving turret adds heading error. Use it as
     * the TrcVisionLocalizer camera still check (TrcVisionLocalizer.Params.setCameraStillCheck) in that case only.
     * A camera that is not on the turret doesn't move with it and doesn't need this check.
     *
     * @return true if the turret is still, false otherwise.
     */
    public boolean isTurretStill()
    {
        Double panAngle = shooter.getPanAngle();
        double currTime = TrcTimer.getCurrentTime();
        boolean still;

        if (panAngle == null)
        {
            // No pan motor, nothing moves.
            still = true;
        }
        else if (params.panAngleValidSupplier != null && !params.panAngleValidSupplier.getAsBoolean())
        {
            stillPanAngle = null;
            still = false;
        }
        else
        {
            if (stillPanAngle == null || currTime - lastStillCheckTime > params.turretStillTime ||
                Math.abs(panAngle - stillPanAngle) > params.turretStillTolerance)
            {
                // Turret moved, first check or not checked for a while: restart the still window here.
                stillPanAngle = panAngle;
                stillStartTime = currTime;
            }
            still = currTime - stillStartTime >= params.turretStillTime;
        }
        lastStillCheckTime = currTime;

        return still;
    }   //isTurretStill

    /**
     * This method computes the camera pose on the robot given the turret angle. It is for a camera mounted on the
     * turret (see isCameraOnTurret); without the camera pose on the turret, it returns the turret center pose.
     *
     * @param turretAngle specifies the turret angle in degrees.
     * @return camera pose relative to the robot center.
     */
    public TrcPose2D getRobotToCamPose(double turretAngle)
    {
        TrcPose2D turretPoseOnRobot =
            new TrcPose2D(params.shooterPoseOnRobot.x, params.shooterPoseOnRobot.y, turretAngle);
        return params.camPoseOnTurret != null?
            turretPoseOnRobot.addRelativePose(params.camPoseOnTurret): turretPoseOnRobot;
    }   //getRobotToCamPose

    /**
     * This method returns the robot field pose from the camera field pose given by vision, using the current turret
     * angle. It is for a camera mounted on the turret (see isCameraOnTurret); a camera fixed on the robot doesn't
     * need it.
     *
     * @param camFieldPose specifies the camera field pose from vision.
     * @return robot field pose, null if camFieldPose is null.
     */
    public TrcPose2D adjustRobotFieldPosition(TrcPose2D camFieldPose)
    {
        TrcPose2D robotFieldPose = null;

        if (camFieldPose != null)
        {
            Double panAngle = shooter.getPanAngle();
            // No pan motor means the camera faces forward.
            double turretAngle = panAngle != null? panAngle: 0.0;
            TrcPose2D camPoseOnRobot = getRobotToCamPose(turretAngle);

            robotFieldPose = camFieldPose.addRelativePose(camPoseOnRobot.inverse());
            tracer.traceDebug(
                instanceName, "turretAngle=%f, camFieldPose=%s, camPoseOnRobot=%s, robotFieldPose=%s",
                turretAngle, camFieldPose, camPoseOnRobot, robotFieldPose);
        }

        return robotFieldPose;
    }   //adjustRobotFieldPosition

    /**
     * This method looks up the shooting table by the target distance.
     *
     * @param targetPose specifies the target pose relative to the shooter, must have valid X and Y.
     * @return shooting table entry.
     */
    private TrcLookupTable.Entry lookupShootParams(TrcPose2D targetPose)
    {
        return params.shootTable.get(
            Math.hypot(targetPose.x, targetPose.y),
            params.interpolationSupplier != null?
                params.interpolationSupplier.get(): TrcLookupTable.Interpolation.LinearInterpolation);
    }   //lookupShootParams

    /**
     * This method is called by compensateRobotMotion to get the TargetInfo of a given target pose.
     *
     * @param targetPose specifies the target pose relative to the shooter.
     * @return target info for the target pose.
     */
    private TrcShooter.TargetInfo getTargetInfo(TrcPose2D targetPose)
    {
        TrcLookupTable.Entry shootParams = isPositionValid(targetPose)? lookupShootParams(targetPose): null;

        tracer.traceDebug(instanceName, "targetPose=" + targetPose + ", shootParams=" + shootParams);
        // An invalid pose has no table entry. Return NaN values instead of crashing: compensateRobotMotion then
        // returns a NaN target pose, which getAimInfo rejects.
        return new TrcShooter.TargetInfo(
            targetPose,
            new TrcShooter.AimInfo(
                shootParams != null? shootParams.outputs[params.flywheelColumn]: Double.NaN,
                null,
                Math.toDegrees(Math.atan2(targetPose.x, targetPose.y)),
                shootParams != null? shootParams.outputs[params.tiltColumn]: Double.NaN),
            shootParams != null? shootParams.outputs[params.tofColumn]: Double.NaN);
    }   //getTargetInfo

    /**
     * This method checks if the X and Y of a pose are valid numbers (not NaN or infinite).
     *
     * @param pose specifies the pose to check.
     * @return true if X and Y are valid numbers, false otherwise.
     */
    private static boolean isPositionValid(TrcPose2D pose)
    {
        return !Double.isNaN(pose.x) && !Double.isInfinite(pose.x) && !Double.isNaN(pose.y) &&
               !Double.isInfinite(pose.y);
    }   //isPositionValid

}   //class TrcShooterAimer
