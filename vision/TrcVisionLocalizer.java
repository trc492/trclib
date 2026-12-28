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

package trclib.vision;

import java.util.function.BooleanSupplier;
import java.util.function.Consumer;
import java.util.function.Function;
import java.util.function.IntSupplier;
import java.util.function.Supplier;

import trclib.dataprocessor.TrcUtil;
import trclib.drivebase.TrcDriveBase;
import trclib.pathdrive.TrcPose2d;
import trclib.robotcore.TrcDbgTrace;
import trclib.robotcore.TrcRobot;
import trclib.robotcore.TrcTaskMgr;
import trclib.timer.TrcTimer;

/**
 * This class implements robot localization by vision, also while the robot is moving. It decides when a robot pose from
 * vision can be trusted. The drive base applies it: it keeps the history of the robot poses, so a vision pose, which
 * is where the robot was when the camera frame was taken, is advanced by the robot's movement since then.
 * <p>
 * Localization modes:
 * <ul>
 * <li>OneShot sets the robot pose to the vision pose once and turns itself off. Use it at the waypoints of a path where
 *     accuracy matters: the pose may jump, so it should not happen anywhere else on the path.
 * <li>Continuous sets the robot pose to every vision pose until disabled. Use it before a match while people may still
 *     carry the robot or adjust its placement, with the stability check on, and call
 *     stopContinuousLocalization when the match starts. The last accepted pose is then the final placement.
 * <li>Fused blends every vision pose of every vision source with the odometry (the drive base's pose estimator) until
 *     disabled. An error is removed gradually. Use it while the robot is driving, e.g. in TeleOp. It is not for a robot
 *     that is carried, because odometry doesn't see that movement.
 * </ul>
 * Optionally, it arms OneShot relocalization when an odometry fault is reported, for example a heading drift detected
 * by an odometry health check.
 * <p>
 * Vision poses are only trusted while the camera is still relative to the robot, unless the vision source already uses
 * the camera's position at frame time. A camera fixed on the drive base moves only with the robot, which odometry and
 * the stability check cover. A camera on a mechanism that moves relative to the robot (e.g. turret, arm) needs a robot
 * pose converter and a camera still check from the caller (setRobotPoseConverter, setCameraStillCheck), since only the
 * caller knows where the camera is mounted. These can be set at any time, typically by the subsystem carrying the
 * camera.
 * <p>
 * All the season specific parts (which vision, which targets, how to convert a camera pose to a robot pose, where
 * the camera is mounted) are supplied by the caller through Params.
 */
public class TrcVisionLocalizer
{
    // Trust in a vision pose if the vision source doesn't provide it, larger for less trust. Only used by Fused.
    public static final double DEF_POS_STD_DEV = 10.0;              // in inches
    public static final double DEF_HEADING_STD_DEV = 10.0;          // in degrees
    // A vision pose with a frame age outside of 0 to this is not used. It is as long as the drive base's pose history.
    private static final double MAX_FRAME_AGE = 1.5;                // in seconds
    // Vision is reported as lost if it has no pose for this long.
    private static final double VISION_LOST_TIME = 0.25;            // in seconds
    // While OneShot is armed but not localized, trace why at this interval.
    private static final double PENDING_TRACE_INTERVAL = 1.0;   // in seconds
    // Default stability check window, see Params.setStabilityTolerances.
    public static final double DEF_STABLE_POS_TOLERANCE = 1.0;      // in inches
    public static final double DEF_STABLE_ANGLE_TOLERANCE = 2.0;    // in degrees
    public static final double DEF_STABLE_TIME = 0.5;               // in seconds

    /**
     * This enum specifies the localization modes.
     */
    public enum LocalizationMode
    {
        Disabled,
        OneShot,
        Continuous,
        Fused
    }   //enum LocalizationMode

    /**
     * This class contains a pose from vision.
     */
    public static class VisionPose
    {
        public final String id;
        public final TrcPose2d pose;
        public final double ageSec;
        public final double posStdDev;
        public final double headingStdDev;

        /**
         * Constructor: Creates an instance of the object.
         *
         * @param id specifies the name of what vision localized on (e.g. AprilTag ID), for logging.
         * @param pose specifies the field pose from vision at frame time, the robot pose or the camera pose (see
         *        TrcVisionLocalizer.setRobotPoseConverter).
         * @param ageSec specifies the age of the frame in seconds (time since capture) when the pose is made. It
         *        is computed by the vision source on its own clock (e.g. FtcVisionAprilTag.TargetInfo.getFrameAge),
         *        so the vision and robot clocks don't need to match.
         * @param posStdDev specifies the standard deviation of the position in inches (larger for less trust).
         * @param headingStdDev specifies the standard deviation of the heading in degrees (larger for less trust).
         */
        public VisionPose(String id, TrcPose2d pose, double ageSec, double posStdDev, double headingStdDev)
        {
            this.id = id;
            this.pose = pose;
            this.ageSec = ageSec;
            this.posStdDev = posStdDev;
            this.headingStdDev = headingStdDev;
        }   //VisionPose

        /**
         * Constructor: Creates an instance of the object with the default trust.
         *
         * @param id specifies the name of what vision localized on (e.g. AprilTag ID), for logging.
         * @param pose specifies the field pose from vision at frame time, the robot pose or the camera pose.
         * @param ageSec specifies the age of the frame in seconds (time since capture) when the pose is made.
         */
        public VisionPose(String id, TrcPose2d pose, double ageSec)
        {
            this(id, pose, ageSec, DEF_POS_STD_DEV, DEF_HEADING_STD_DEV);
        }   //VisionPose

        /**
         * This method returns the string form of the object.
         *
         * @return string form of the object.
         */
        @Override
        public String toString()
        {
            return "(id=" + id + ", pose=" + pose + ", age=" + ageSec +
                   ", stdDev=" + posStdDev + "/" + headingStdDev + ")";
        }   //toString
    }   //class VisionPose

    /**
     * This class contains the localizer parameters. Everything optional is off unless set.
     */
    public static class Params
    {
        private Supplier<VisionPose>[] visionPoseSuppliers = null;
        private Consumer<Boolean> visionStatusCallback = null;
        private IntSupplier faultCountSupplier = null;
        private BooleanSupplier pathActiveSupplier = null;
        private Supplier<String> pendingInfoSupplier = null;
        private double stablePosTolerance = DEF_STABLE_POS_TOLERANCE;
        private double stableAngleTolerance = DEF_STABLE_ANGLE_TOLERANCE;
        private double stableTime = DEF_STABLE_TIME;

        /**
         * This method returns the string form of the params.
         *
         * @return string form of the params.
         */
        @Override
        public String toString()
        {
            return "{numVisionSources=" + (visionPoseSuppliers != null? visionPoseSuppliers.length: 0) +
                   ",faultRelocalize=" + (faultCountSupplier != null) +
                   ",stability=" + stablePosTolerance + "/" + stableAngleTolerance + "/" + stableTime + "}";
        }   //toString

        /**
         * This method sets the vision pose sources (required), e.g. one for each camera. Every source is read every
         * loop while localization is enabled. Fused uses all the poses, the other modes use the most trusted one.
         *
         * @param visionPoseSuppliers specifies one or more methods to get a vision pose, which return null if vision
         *        has no pose this loop.
         * @return this object for chaining.
         */
        @SafeVarargs
        public final Params setVisionPoseSource(Supplier<VisionPose>... visionPoseSuppliers)
        {
            this.visionPoseSuppliers = visionPoseSuppliers;
            return this;
        }   //setVisionPoseSource

        /**
         * This method sets the method to call when vision starts or stops seeing robot poses (e.g. to turn an LED on
         * or off). It is only called while localization is enabled, and once more when it is disabled.
         *
         * @param visionStatusCallback specifies the method to call with true if vision has robot poses, false if it
         *        has none.
         * @return this object for chaining.
         */
        public Params setVisionStatusCallback(Consumer<Boolean> visionStatusCallback)
        {
            this.visionStatusCallback = visionStatusCallback;
            return this;
        }   //setVisionStatusCallback

        /**
         * This method enables relocalization on odometry faults. When the fault count goes up and no localization
         * is armed, OneShot localization (position and heading) is armed. It waits for a vision pose as usual and
         * also while a path is active, so the pose doesn't jump under a running path.
         *
         * @param faultCountSupplier specifies the method to get the odometry fault count.
         * @param pathActiveSupplier specifies the method to check if a path is active, null if not checked.
         * @return this object for chaining.
         */
        public Params setFaultRelocalization(IntSupplier faultCountSupplier, BooleanSupplier pathActiveSupplier)
        {
            this.faultCountSupplier = faultCountSupplier;
            this.pathActiveSupplier = pathActiveSupplier;
            return this;
        }   //setFaultRelocalization

        /**
         * This method sets how still the robot must be for the stability check (see setLocalizationMode). If not
         * called, the default values are used (DEF_STABLE_POS_TOLERANCE, DEF_STABLE_ANGLE_TOLERANCE and
         * DEF_STABLE_TIME).
         *
         * @param posTolerance specifies the position tolerance in inches.
         * @param angleTolerance specifies the heading tolerance in degrees.
         * @param time specifies the time in seconds the poses must stay within the tolerances.
         * @return this object for chaining.
         */
        public Params setStabilityTolerances(double posTolerance, double angleTolerance, double time)
        {
            this.stablePosTolerance = posTolerance;
            this.stableAngleTolerance = angleTolerance;
            this.stableTime = time;
            return this;
        }   //setStabilityTolerances

        /**
         * This method sets the method to get extra info for the trace line logged while OneShot is waiting for a
         * vision pose (e.g. turret angle).
         *
         * @param pendingInfoSupplier specifies the method to get the extra info.
         * @return this object for chaining.
         */
        public Params setPendingTraceInfo(Supplier<String> pendingInfoSupplier)
        {
            this.pendingInfoSupplier = pendingInfoSupplier;
            return this;
        }   //setPendingTraceInfo

    }   //class Params

    public final TrcDbgTrace tracer;
    private final String instanceName;
    private final TrcDriveBase driveBase;
    private final Params params;
    private final TrcTaskMgr.TaskObject localizationTaskObj;
    private volatile LocalizationMode localizationMode = LocalizationMode.Disabled;
    private boolean localizePositionOnly = false;
    private boolean stabilityCheckEnabled = false;
    private boolean faultRelocalize = false;
    private int faultCount = 0;
    private volatile Function<TrcPose2d, TrcPose2d> robotPoseConverter = null;
    private volatile BooleanSupplier cameraStillSupplier = null;
    private double nextPendingTraceTime = 0.0;
    private boolean taskRan = false;
    private boolean localizedSinceSet = false;
    private TrcPose2d stableAnchorPose = null;
    private double stableAnchorTime = 0.0;
    private double lastCandidateTime = 0.0;
    private boolean visionSeen = false;
    private double lastVisionTime = 0.0;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param instanceName specifies the instance name.
     * @param driveBase specifies the drive base to localize.
     * @param params specifies the localizer parameters.
     */
    public TrcVisionLocalizer(String instanceName, TrcDriveBase driveBase, Params params)
    {
        if (driveBase == null)
        {
            throw new IllegalArgumentException(instanceName + ": Drive base must be set.");
        }

        if (params.visionPoseSuppliers == null || params.visionPoseSuppliers.length == 0)
        {
            throw new IllegalArgumentException(instanceName + ": Vision pose source must be set.");
        }

        this.tracer = new TrcDbgTrace();
        this.instanceName = instanceName;
        this.driveBase = driveBase;
        this.params = params;
        this.localizationTaskObj = TrcTaskMgr.createTask(instanceName + ".localization", this::localizationTask);
        if (params.faultCountSupplier != null)
        {
            TrcTaskMgr.createTask(instanceName + ".faultWatch", this::faultWatchTask)
                .registerTask(TrcTaskMgr.TaskType.PRE_PERIODIC_TASK);
        }
    }   //TrcVisionLocalizer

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
     * This method sets the localization mode.
     *
     * @param localizationMode specifies the localization mode.
     * @param positionOnly specifies true to localize the robot position only (not heading), false otherwise.
     * @param stabilityCheck specifies true to only use a vision pose after the poses it gives, advanced by the
     *        odometry travel since their frames, have stayed within the stability tolerances for the stability time
     *        (Params.setStabilityTolerances). Turn it on before a match: it rejects vision poses while the robot is
     *        moved by hand (carried or adjusted during setup, when odometry doesn't see the motion) and outliers that
     *        don't agree with the poses around them. Turn it off while the robot is driving (e.g. at a path waypoint),
     *        or it may never localize. Fused doesn't use it.
     */
    public void setLocalizationMode(LocalizationMode localizationMode, boolean positionOnly, boolean stabilityCheck)
    {
        tracer.traceInfo(
            instanceName, "Set localization mode to %s (positionOnly=%s, stabilityCheck=%s).",
            localizationMode, positionOnly, stabilityCheck);
        this.localizationMode = localizationMode;
        this.localizePositionOnly = positionOnly;
        this.stabilityCheckEnabled = stabilityCheck;
        // Any caller other than faultWatchTask (which sets it after this call) is not a fault relocalization.
        faultRelocalize = false;
        localizedSinceSet = false;
        // Don't compare against poses from an earlier localization.
        stableAnchorPose = null;
        if (localizationMode == LocalizationMode.Disabled)
        {
            localizationTaskObj.unregisterTask();
            updateVisionStatus(false);
        }
        else
        {
            localizationTaskObj.registerTask(TrcTaskMgr.TaskType.PRE_PERIODIC_TASK);
        }
    }   //setLocalizationMode

    /**
     * This method returns the localization mode.
     *
     * @return localization mode.
     */
    public LocalizationMode getLocalizationMode()
    {
        return localizationMode;
    }   //getLocalizationMode

    /**
     * This method sets the method to convert the vision pose to the robot field pose, for example when vision
     * returns the field pose of a camera on a turret. Without it, the vision pose is the robot field pose. It can be
     * set at any time, e.g. by the subsystem carrying the camera when it is created after this localizer.
     *
     * @param robotPoseConverter specifies the method to convert the vision pose to the robot field pose, which
     *        returns null if it can't, null to use the vision pose as is.
     */
    public void setRobotPoseConverter(Function<TrcPose2d, TrcPose2d> robotPoseConverter)
    {
        this.robotPoseConverter = robotPoseConverter;
    }   //setRobotPoseConverter

    /**
     * This method sets the method to check if the camera is still relative to the robot. Set it when the camera is
     * mounted on a mechanism that moves relative to the robot (e.g. turret, arm, elevator): it must return true only
     * while that mechanism is still and its position is valid, because the camera pose on the robot is computed from
     * the mechanism's current position, not its position at frame time. Vision poses are only used while it returns
     * true. It is called every localization loop, so a check that tracks a time window sees every loop. A camera
     * fixed on the drive base doesn't need it: robot motion is covered by odometry and the stability check
     * (see setLocalizationMode). It can be set at any time, e.g. by the subsystem carrying the camera when it is
     * created after this localizer.
     *
     * @param cameraStillSupplier specifies the method to check if the camera is still relative to the robot, null
     *        if the camera is fixed on the robot.
     */
    public void setCameraStillCheck(BooleanSupplier cameraStillSupplier)
    {
        this.cameraStillSupplier = cameraStillSupplier;
    }   //setCameraStillCheck

    /**
     * This method checks if the robot has been localized since the localization mode was last set.
     *
     * @return true if localized since the mode was set, false otherwise.
     */
    public boolean isLocalized()
    {
        return localizedSinceSet;
    }   //isLocalized

    /**
     * This method ends Continuous localization, typically when the match starts. If it has localized since it was
     * set, localization is disabled, keeping the last accepted pose. If it hasn't (e.g. vision never had a stable
     * pose during setup), it switches to OneShot so the first good fix still localizes the robot. It does nothing in
     * other modes.
     */
    public void stopContinuousLocalization()
    {
        if (localizationMode == LocalizationMode.Continuous)
        {
            boolean localized = localizedSinceSet;

            // The robot is not carried any more and may start driving, so no stability check.
            setLocalizationMode(
                localized? LocalizationMode.Disabled: LocalizationMode.OneShot, localizePositionOnly, false);
            tracer.traceInfo(
                instanceName, "Stop Continuous localization: localized=%s, robotPose=%s.",
                localized, driveBase.getFieldPosition());
        }
    }   //stopContinuousLocalization

    /**
     * This method runs one localization step. Localization normally runs as a pre-periodic task, but some platforms
     * don't run periodic tasks in every robot mode (e.g. before the match starts), so OneShot localization armed
     * then would wait until periodic tasks run. Call this method every loop of such a mode to localize then. It is
     * safe to call it in a mode where periodic tasks do run: if the localization task ran since the last call, it
     * does nothing, so localization doesn't run twice in a loop. It also does nothing if localization is disabled.
     */
    public void periodicLocalize()
    {
        if (taskRan)
        {
            // The localization task is running in this mode, it already localized this loop.
            taskRan = false;
        }
        else if (localizationMode != LocalizationMode.Disabled)
        {
            runLocalization();
        }
    }   //periodicLocalize

    /**
     * This method reads all vision sources and localizes the robot if vision has a usable pose.
     *
     * @param mode specifies the localization mode. A path may change it while this is running.
     * @return true if the robot was localized, false otherwise.
     */
    private boolean localizeRobot(LocalizationMode mode)
    {
        double currTime = TrcTimer.getCurrentTime();
        // Check every loop so a camera still check that tracks a time window sees every loop.
        BooleanSupplier stillSupplier = cameraStillSupplier;
        boolean cameraStill = stillSupplier == null || stillSupplier.getAsBoolean();
        VisionPose bestPose = null;
        boolean fused = false;

        for (Supplier<VisionPose> supplier: params.visionPoseSuppliers)
        {
            VisionPose visionPose = getRobotVisionPose(supplier);

            if (visionPose != null)
            {
                lastVisionTime = currTime;
                if (mode == LocalizationMode.Fused && cameraStill)
                {
                    driveBase.fuseVisionPose(
                        visionPose.pose, currTime - visionPose.ageSec, visionPose.posStdDev,
                        localizePositionOnly? Double.POSITIVE_INFINITY: visionPose.headingStdDev);
                    fused = true;
                }

                if (bestPose == null || visionPose.posStdDev < bestPose.posStdDev)
                {
                    bestPose = visionPose;
                }
            }
        }
        updateVisionStatus(lastVisionTime != 0.0 && currTime - lastVisionTime < VISION_LOST_TIME);

        if (mode == LocalizationMode.Fused)
        {
            localizedSinceSet |= fused;
            return fused;
        }

        return setRobotPose(mode, bestPose, cameraStill, currTime);
    }   //localizeRobot

    /**
     * This method gets the robot pose from a vision source.
     *
     * @param supplier specifies the method to get the vision pose.
     * @return vision pose with the robot field pose at frame time, null if none or it can't be used.
     */
    private VisionPose getRobotVisionPose(Supplier<VisionPose> supplier)
    {
        VisionPose visionPose = supplier.get();

        if (visionPose != null && !(visionPose.ageSec >= 0.0 && visionPose.ageSec <= MAX_FRAME_AGE))
        {
            tracer.traceWarn(instanceName, "Bad vision frame age, skip localization (%s).", visionPose);
            visionPose = null;
        }

        if (visionPose != null && !driveBase.isFieldPositionKnownAt(TrcTimer.getCurrentTime() - visionPose.ageSec))
        {
            // The frame is older than the last time the robot pose was set, wait for the next one.
            tracer.traceDebug(instanceName, "Vision frame too old, skip localization (%s).", visionPose);
            visionPose = null;
        }

        Function<TrcPose2d, TrcPose2d> converter = robotPoseConverter;
        if (visionPose != null && converter != null)
        {
            // Convert it before it is advanced by the robot's movement: the movement is in the robot frame, so it must
            // be applied to the robot pose, not a camera pose.
            TrcPose2d robotPose = converter.apply(visionPose.pose);
            visionPose = robotPose != null?
                new VisionPose(
                    visionPose.id, robotPose, visionPose.ageSec, visionPose.posStdDev, visionPose.headingStdDev): null;
        }

        return visionPose;
    }   //getRobotVisionPose

    /**
     * This method sets the robot pose to the given vision pose if it can be trusted (OneShot and Continuous).
     *
     * @param mode specifies the localization mode.
     * @param visionPose specifies the vision pose with the robot field pose at frame time, null if none.
     * @param cameraStill specifies true if the camera is still relative to the robot.
     * @param currTime specifies the current time in seconds.
     * @return true if the robot was localized, false otherwise.
     */
    private boolean setRobotPose(
        LocalizationMode mode, VisionPose visionPose, boolean cameraStill, double currTime)
    {
        boolean localized = false;
        boolean stable = true;

        if (visionPose != null && !cameraStill)
        {
            tracer.traceDebug(instanceName, "Camera not still, skip localization (visionPose=%s).", visionPose);
        }
        else if (visionPose != null && faultRelocalize && params.pathActiveSupplier != null &&
                 params.pathActiveSupplier.getAsBoolean())
        {
            // Relocalizing for an odometry fault: don't make the pose jump under a running path, wait until it's done.
            tracer.traceDebug(instanceName, "Path active, defer fault relocalization.");
        }
        else if (visionPose != null)
        {
            TrcPose2d prevPose = driveBase.getFieldPosition();
            TrcPose2d localizedPose =
                driveBase.advanceToCurrentTime(visionPose.pose, currTime - visionPose.ageSec);

            stable = !stabilityCheckEnabled || isPoseStable(localizedPose, currTime);
            if (stable)
            {
                driveBase.correctFieldPosition(localizedPose, localizePositionOnly);
                localizedSinceSet = true;
                localized = true;
                if (mode == LocalizationMode.OneShot)
                {
                    tracer.traceInfo(
                        instanceName, "VisionLocalize: currTime=%.3f, localize %s->%s, visionPose=%s",
                        currTime, prevPose, localizedPose, visionPose);
                }
            }
            else
            {
                tracer.traceDebug(
                    instanceName, "Vision pose not stable yet, skip localization (%s).", localizedPose);
            }
        }

        if (!localized && mode == LocalizationMode.OneShot && currTime >= nextPendingTraceTime)
        {
            nextPendingTraceTime = currTime + PENDING_TRACE_INTERVAL;
            tracer.traceInfo(
                instanceName, "OneShot pending: vision=%s, cameraStill=%s, stable=%s%s",
                visionPose != null? visionPose.id: "none", cameraStill, stable,
                params.pendingInfoSupplier != null? ", " + params.pendingInfoSupplier.get(): "");
        }

        return localized;
    }   //setRobotPose

    /**
     * This method calls the vision status callback, if any, when vision starts or stops seeing robot poses.
     *
     * @param seen specifies true if vision has robot poses, false if it has none.
     */
    private void updateVisionStatus(boolean seen)
    {
        if (seen != visionSeen)
        {
            visionSeen = seen;
            if (params.visionStatusCallback != null) params.visionStatusCallback.accept(seen);
        }
    }   //updateVisionStatus

    /**
     * This method checks if the candidate localized pose has stayed within the stability tolerances for the
     * stability time. It must be called with every candidate pose. A gap longer than the stability time (no vision
     * pose) restarts the window.
     *
     * @param pose specifies the candidate localized pose.
     * @param currTime specifies the current time in seconds.
     * @return true if the pose is stable, false otherwise.
     */
    private boolean isPoseStable(TrcPose2d pose, double currTime)
    {
        if (stableAnchorPose == null || currTime - lastCandidateTime > params.stableTime ||
            Math.hypot(pose.x - stableAnchorPose.x, pose.y - stableAnchorPose.y) > params.stablePosTolerance ||
            Math.abs(TrcUtil.normalizeAngle(pose.angle - stableAnchorPose.angle)) > params.stableAngleTolerance)
        {
            // Moved, first candidate or no candidate for a while: restart the window here.
            stableAnchorPose = pose;
            stableAnchorTime = currTime;
        }
        lastCandidateTime = currTime;

        return currTime - stableAnchorTime >= params.stableTime;
    }   //isPoseStable

    /**
     * This method localizes the robot and turns off OneShot localization once it succeeds.
     */
    private void runLocalization()
    {
        LocalizationMode mode = localizationMode;

        if (localizeRobot(mode) && mode == LocalizationMode.OneShot)
        {
            // We are doing one-shot localization. It's done, turn it off.
            setLocalizationMode(LocalizationMode.Disabled, false, false);
        }
    }   //runLocalization

    /**
     * This method is called every robot loop to run localization while it is enabled.
     *
     * @param taskType specifies the type of task being run.
     * @param runMode specifies the competition mode that is running.
     * @param slowPeriodicLoop specifies true if it is running the slow periodic loop on the main robot thread,
     *        false otherwise.
     */
    private void localizationTask(TrcTaskMgr.TaskType taskType, TrcRobot.RunMode runMode, boolean slowPeriodicLoop)
    {
        // If localizationTask is called, it is enabled.
        taskRan = true;
        runLocalization();
    }   //localizationTask

    /**
     * This method is called every robot loop to watch the odometry fault count. When it goes up and no localization
     * is armed, it arms a OneShot relocalization (position and heading).
     *
     * @param taskType specifies the type of task being run.
     * @param runMode specifies the competition mode that is running.
     * @param slowPeriodicLoop specifies true if it is running the slow periodic loop on the main robot thread,
     *        false otherwise.
     */
    private void faultWatchTask(TrcTaskMgr.TaskType taskType, TrcRobot.RunMode runMode, boolean slowPeriodicLoop)
    {
        int count = params.faultCountSupplier.getAsInt();

        if (count != faultCount)
        {
            faultCount = count;
            // Don't override a localization that is already armed (driver OneShot or Continuous).
            if (localizationMode == LocalizationMode.Disabled)
            {
                tracer.traceInfo(
                    instanceName, "Odometry fault (count=%d): arming OneShot relocalization.", count);
                setLocalizationMode(LocalizationMode.OneShot, false, false);
                faultRelocalize = true;
            }
        }
    }   //faultWatchTask

}   //class TrcVisionLocalizer
