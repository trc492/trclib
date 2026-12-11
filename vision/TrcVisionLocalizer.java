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
import java.util.function.Function;
import java.util.function.IntSupplier;
import java.util.function.Supplier;

import trclib.dataprocessor.TrcUtil;
import trclib.drivebase.TrcDriveBase;
import trclib.pathdrive.TrcPose2D;
import trclib.robotcore.TrcDbgTrace;
import trclib.robotcore.TrcRobot;
import trclib.robotcore.TrcTaskMgr;
import trclib.timer.TrcTimer;

/**
 * This class implements robot localization by vision, also while the robot is moving. Every robot loop while
 * localization is enabled, it records the odometry pose with a timestamp. When vision returns a pose, it finds the
 * odometry pose at the vision frame time and advances the vision pose by the odometry travel since then, so the
 * processing latency doesn't put the robot behind. It then sets the drive base field position.
 * <p>
 * Localization modes: OneShot localizes once and turns itself off; Continuous localizes on every vision pose until
 * disabled. Optionally, it arms OneShot relocalization when an odometry fault is reported, for example a heading
 * drift detected by an odometry health check.
 * <p>
 * Before a match, the robot may be powered and localizing while people still carry it or adjust its placement. For
 * that, use Continuous localization with the stability check (Params.setStabilityCheck), which only accepts vision
 * poses that stay consistent with odometry, and call stopContinuousLocalization when the match starts. The last
 * accepted pose is then the final placement.
 * <p>
 * Vision poses are only trusted while the camera is still relative to the robot. A camera fixed on the drive base
 * moves only with the robot, which odometry and the stability check cover. A camera on a mechanism that moves
 * relative to the robot (e.g. turret, arm) needs a robot pose converter and a camera still check from the caller
 * (setRobotPoseConverter, setCameraStillCheck), since only the caller knows where the camera is mounted. These can
 * be set at any time, typically by the subsystem carrying the camera.
 * <p>
 * All the season specific parts (which vision, which targets, how to convert a camera pose to a robot pose, where
 * the camera is mounted) are supplied by the caller through Params.
 */
public class TrcVisionLocalizer
{
    public static final int DEF_BUFFER_SIZE = 100;
    // Below these robot velocities, the vision pose is used as is without latency correction.
    private static final double STILL_VELOCITY = 0.01;          // in inches per second
    private static final double STILL_TURN_RATE = 1.0;          // in degrees per second
    // While OneShot is armed but not localized, trace why at this interval.
    private static final double PENDING_TRACE_INTERVAL = 1.0;   // in seconds
    // Default stability check window, see Params.setStabilityCheck.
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
        Continuous
    }   //enum LocalizationMode

    /**
     * This class contains a pose from vision.
     */
    public static class VisionPose
    {
        public final String id;
        public final TrcPose2D pose;
        public final double ageSec;

        /**
         * Constructor: Creates an instance of the object.
         *
         * @param id specifies the name of what vision localized on (e.g. AprilTag ID), for logging.
         * @param pose specifies the field pose from vision at frame time, the robot pose or the camera pose (see
         *        TrcVisionLocalizer.setRobotPoseConverter).
         * @param ageSec specifies the age of the frame in seconds (time since capture) when the pose is made. It
         *        is computed by the vision source on its own clock (e.g. FtcVisionAprilTag.TargetInfo.getFrameAge),
         *        so the vision and robot clocks don't need to match.
         */
        public VisionPose(String id, TrcPose2D pose, double ageSec)
        {
            this.id = id;
            this.pose = pose;
            this.ageSec = ageSec;
        }   //VisionPose

        /**
         * This method returns the string form of the object.
         *
         * @return string form of the object.
         */
        @Override
        public String toString()
        {
            return "(id=" + id + ", pose=" + pose + ", age=" + ageSec + ")";
        }   //toString
    }   //class VisionPose

    /**
     * This class contains the localizer parameters. Everything optional is off unless set.
     */
    public static class Params
    {
        private Supplier<VisionPose> visionPoseSupplier = null;
        private IntSupplier faultCountSupplier = null;
        private BooleanSupplier pathActiveSupplier = null;
        private Supplier<String> pendingInfoSupplier = null;
        private int bufferSize = DEF_BUFFER_SIZE;
        private boolean stabilityCheckEnabled = false;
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
            return "{faultRelocalize=" + (faultCountSupplier != null) +
                   ",stabilityCheck=" + (stabilityCheckEnabled?
                       stablePosTolerance + "/" + stableAngleTolerance + "/" + stableTime: "off") +
                   ",bufferSize=" + bufferSize + "}";
        }   //toString

        /**
         * This method sets the vision pose source (required).
         *
         * @param visionPoseSupplier specifies the method to get the vision pose, which returns null if vision has
         *        no pose this loop.
         * @return this object for chaining.
         */
        public Params setVisionPoseSource(Supplier<VisionPose> visionPoseSupplier)
        {
            this.visionPoseSupplier = visionPoseSupplier;
            return this;
        }   //setVisionPoseSource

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
         * This method enables the stability check: a vision pose is only used after the poses it gives, advanced by
         * the odometry travel since their frames, have stayed within the tolerances for the stability time. It
         * rejects vision poses while the robot is moved by hand (e.g. carried or adjusted during setup, when odometry
         * doesn't see the motion) and outliers that don't agree with the poses around them. It doesn't use
         * odometry alone, so it works while the robot is lifted. A camera that moves on the robot (e.g. on a turret)
         * also needs a camera still check (setCameraStillCheck) for the motion of its mount.
         *
         * @param posTolerance specifies the position tolerance in inches.
         * @param angleTolerance specifies the heading tolerance in degrees.
         * @param time specifies the time in seconds the poses must stay within the tolerances.
         * @return this object for chaining.
         */
        public Params setStabilityCheck(double posTolerance, double angleTolerance, double time)
        {
            this.stabilityCheckEnabled = true;
            this.stablePosTolerance = posTolerance;
            this.stableAngleTolerance = angleTolerance;
            this.stableTime = time;
            return this;
        }   //setStabilityCheck

        /**
         * This method enables the stability check with the default tolerances and time (DEF_STABLE_POS_TOLERANCE,
         * DEF_STABLE_ANGLE_TOLERANCE and DEF_STABLE_TIME). See setStabilityCheck(double, double, double).
         *
         * @return this object for chaining.
         */
        public Params setStabilityCheck()
        {
            return setStabilityCheck(DEF_STABLE_POS_TOLERANCE, DEF_STABLE_ANGLE_TOLERANCE, DEF_STABLE_TIME);
        }   //setStabilityCheck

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

        /**
         * This method sets the size of the odometry pose history.
         *
         * @param bufferSize specifies the number of odometry poses to keep. It should cover the worst case vision
         *        latency at the robot loop rate.
         * @return this object for chaining.
         */
        public Params setBufferSize(int bufferSize)
        {
            this.bufferSize = bufferSize;
            return this;
        }   //setBufferSize

    }   //class Params

    /**
     * This class contains a timestamped odometry pose.
     */
    private static class TimedPose
    {
        final double timestamp;
        final TrcPose2D pose;

        /**
         * Constructor: Creates an instance of the object.
         *
         * @param timestamp specifies the timestamp in seconds.
         * @param pose specifies the robot pose.
         */
        TimedPose(double timestamp, TrcPose2D pose)
        {
            this.timestamp = timestamp;
            this.pose = pose;
        }   //TimedPose
    }   //class TimedPose

    public final TrcDbgTrace tracer;
    private final String instanceName;
    private final TrcDriveBase driveBase;
    private final Params params;
    private final TimedPose[] timedPoses;
    private final TrcTaskMgr.TaskObject localizationTaskObj;
    private int index = 0;
    private LocalizationMode localizationMode = LocalizationMode.Disabled;
    private boolean localizePositionOnly = false;
    private boolean faultRelocalize = false;
    private int faultCount = 0;
    private volatile Function<TrcPose2D, TrcPose2D> robotPoseConverter = null;
    private volatile BooleanSupplier cameraStillSupplier = null;
    private double nextPendingTraceTime = 0.0;
    private boolean taskRan = false;
    private boolean localizedSinceSet = false;
    private TrcPose2D stableAnchorPose = null;
    private double stableAnchorTime = 0.0;
    private double lastCandidateTime = 0.0;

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

        if (params.visionPoseSupplier == null)
        {
            throw new IllegalArgumentException(instanceName + ": Vision pose source must be set.");
        }

        this.tracer = new TrcDbgTrace();
        this.instanceName = instanceName;
        this.driveBase = driveBase;
        this.params = params;
        this.timedPoses = new TimedPose[params.bufferSize];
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
     */
    public void setLocalizationMode(LocalizationMode localizationMode, boolean positionOnly)
    {
        tracer.traceInfo(
            instanceName, "Set localization mode to %s (positionOnly=%s).", localizationMode, positionOnly);
        this.localizationMode = localizationMode;
        this.localizePositionOnly = positionOnly;
        // Any caller other than faultWatchTask (which sets it after this call) is not a fault relocalization.
        faultRelocalize = false;
        localizedSinceSet = false;
        // Don't compare against poses from an earlier localization.
        stableAnchorPose = null;
        if (localizationMode == LocalizationMode.Disabled)
        {
            localizationTaskObj.unregisterTask();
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
    public void setRobotPoseConverter(Function<TrcPose2D, TrcPose2D> robotPoseConverter)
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
     * (Params.setStabilityCheck). It can be set at any time, e.g. by the subsystem carrying the camera when it is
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

            setLocalizationMode(localized? LocalizationMode.Disabled: LocalizationMode.OneShot, localizePositionOnly);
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
     * This method adds the current timestamp and robot pose to the pose history.
     *
     * @param timestamp specifies the current timestamp in seconds, in the same time base as the vision timestamps
     *        given to getLocalizedPose.
     * @param pose specifies the current robot pose.
     */
    public void addTimedPose(double timestamp, TrcPose2D pose)
    {
        synchronized (timedPoses)
        {
            timedPoses[index] = new TimedPose(timestamp, pose);
            index = (index + 1)%timedPoses.length;
        }
    }   //addTimedPose

    /**
     * This method calculates the localized pose accounting for robot movement with the given vision timestamp
     * and vision determined robot pose.
     *
     * @param visionTimestamp specifies the vision timestamp in seconds.
     * @param visionPose specifies the vision determined robot pose at the time of the processed vision frame.
     * @param robotPose specifies the current robot pose.
     * @return localized robot pose.
     */
    public TrcPose2D getLocalizedPose(double visionTimestamp, TrcPose2D visionPose, TrcPose2D robotPose)
    {
        TrcPose2D localizedPose = visionPose;

        synchronized (timedPoses)
        {
            double minTimeDelta = Double.MAX_VALUE;
            TimedPose minTimeDeltaPose = null;
            // Find the robot pose with a timestamp closest to the vision timestamp.
            for (int offset = 1; offset < timedPoses.length; offset++)
            {
                // Searching backward from the current index.
                int i = index - offset;
                if (i < 0) i += timedPoses.length;
                if (i == index || timedPoses[i] == null)
                {
                    break;
                }

                double timeDelta = Math.abs(visionTimestamp - timedPoses[i].timestamp);
                if (timeDelta <= minTimeDelta)
                {
                    minTimeDelta = timeDelta;
                    minTimeDeltaPose = timedPoses[i];
                }
                else if (visionTimestamp > timedPoses[i].timestamp)
                {
                    // Safe to stop after crossing visionTimestamp because |delta t| is now guaranteed to increase.
                    break;
                }
            }
            // Determine the relative position from the time of the vision frame to current robot pose.
            // Adjust the vision localized pose with the same amount of travel.
            if (minTimeDeltaPose != null)
            {
                TrcPose2D deltaPose = robotPose.relativeTo(minTimeDeltaPose.pose);
                localizedPose = visionPose.addRelativePose(deltaPose);
            }
        }

        return localizedPose;
    }   //getLocalizedPose

    /**
     * This method localizes the robot once if vision has a usable pose.
     *
     * @return true if the robot was localized, false otherwise.
     */
    private boolean localizeRobot()
    {
        TrcPose2D robotPose = driveBase.getFieldPosition();
        double currTimestampSec = TrcTimer.getNanoTime()/1_000_000_000.0;
        addTimedPose(currTimestampSec, robotPose);
        // Check every loop so a camera still check that tracks a time window sees every loop.
        BooleanSupplier stillSupplier = cameraStillSupplier;
        boolean cameraStill = stillSupplier == null || stillSupplier.getAsBoolean();
        VisionPose visionPose = params.visionPoseSupplier.get();
        String visionStatus = visionPose != null? visionPose.id: "none";

        if (visionPose != null && !cameraStill)
        {
            tracer.traceDebug(instanceName, "Camera not still, skip localization (visionPose=%s).", visionPose);
            visionPose = null;
        }

        if (visionPose != null && faultRelocalize && params.pathActiveSupplier != null &&
            params.pathActiveSupplier.getAsBoolean())
        {
            // Relocalizing for an odometry fault: don't make the pose jump under a running path, wait until it's done.
            tracer.traceDebug(instanceName, "Path active, defer fault relocalization.");
            visionPose = null;
        }

        TrcPose2D visionRobotPose = null;
        boolean stable = true;
        if (visionPose != null)
        {
            // Convert to the robot field pose at frame time first, then advance it by the odometry travel since the
            // frame. The travel is in the robot frame, so it must be applied to the robot pose, not a camera pose.
            Function<TrcPose2D, TrcPose2D> converter = robotPoseConverter;
            visionRobotPose = converter != null? converter.apply(visionPose.pose): visionPose.pose;
        }

        if (visionRobotPose != null)
        {
            TrcPose2D robotVel = driveBase.getRobotVelocity();
            TrcPose2D localizedPose =
                Math.hypot(robotVel.x, robotVel.y) > STILL_VELOCITY || Math.abs(robotVel.angle) > STILL_TURN_RATE?
                    getLocalizedPose(currTimestampSec - visionPose.ageSec, visionRobotPose, robotPose):
                    visionRobotPose;

            stable = !params.stabilityCheckEnabled || isPoseStable(localizedPose, currTimestampSec);
            if (stable)
            {
                driveBase.setFieldPosition(localizedPose, localizePositionOnly);
                localizedSinceSet = true;
                if (localizationMode == LocalizationMode.OneShot)
                {
                    tracer.traceInfo(
                        instanceName, "VisionLocalize: currTime=%.3f, localize %s->%s->%s, visionPose=%s",
                        currTimestampSec, robotPose, visionRobotPose, localizedPose, visionPose);
                }
                return true;
            }
            tracer.traceDebug(instanceName, "Vision pose not stable yet, skip localization (%s).", localizedPose);
        }

        if (localizationMode == LocalizationMode.OneShot)
        {
            double currTime = TrcTimer.getCurrentTime();

            if (currTime >= nextPendingTraceTime)
            {
                nextPendingTraceTime = currTime + PENDING_TRACE_INTERVAL;
                tracer.traceInfo(
                    instanceName, "OneShot pending: vision=%s, cameraStill=%s, stable=%s%s",
                    visionStatus, cameraStill, stable,
                    params.pendingInfoSupplier != null? ", " + params.pendingInfoSupplier.get(): "");
            }
        }

        return false;
    }   //localizeRobot

    /**
     * This method checks if the candidate localized pose has stayed within the stability tolerances for the
     * stability time. It must be called with every candidate pose. A gap longer than the stability time (no vision
     * pose) restarts the window.
     *
     * @param pose specifies the candidate localized pose.
     * @param currTime specifies the current time in seconds.
     * @return true if the pose is stable, false otherwise.
     */
    private boolean isPoseStable(TrcPose2D pose, double currTime)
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
        if (localizeRobot() && localizationMode == LocalizationMode.OneShot)
        {
            // We are doing one-shot localization. It's done, turn it off.
            setLocalizationMode(LocalizationMode.Disabled, false);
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
                setLocalizationMode(LocalizationMode.OneShot, false);
                faultRelocalize = true;
            }
        }
    }   //faultWatchTask

}   //class TrcVisionLocalizer
