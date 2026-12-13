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

import java.util.concurrent.atomic.AtomicInteger;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleConsumer;
import java.util.function.DoubleSupplier;

import trclib.controller.TrcPidController;
import trclib.dataprocessor.TrcDebouncer;
import trclib.motor.TrcMotor;
import trclib.motor.TrcServo;
import trclib.robotcore.TrcDbgTrace;
import trclib.robotcore.TrcEvent;
import trclib.robotcore.TrcRobot;
import trclib.robotcore.TrcStateMachine;
import trclib.robotcore.TrcTaskMgr;
import trclib.timer.TrcTimer;

/**
 * This class implements a ready-made ShootOperation that feeds a number of balls into the shooter one at a time. It
 * decides WHEN to feed; the season supplies HOW to feed as two stages: a feeder that pushes a ball into the flywheel
 * (required) and a loader that brings the next ball up to the feeder (optional). Shots are detected from the dip of
 * the flywheel velocity (shoot motor 1). It runs as a state machine in a periodic task on the robot thread.
 * <p>
 * Feed modes:
 * <ul>
 * <li>Metered: one ball at a time. After a shot, the feeder stops and the loader loads the next ball while the
 *     flywheel recovers. The next feed starts when the ball is loaded and the flywheel is back on target (and,
 *     optionally, within a tighter RPM gate). A feed that detects no shot is helped by an assist (loader on, feeder
 *     full speed), then an unjam (both reversed briefly), then times out. A second dip while recovering counts an
 *     extra ball (two balls leaving together).</li>
 * <li>Continuous (default): feeder and loader run until all balls are shot. Only shot detection is needed, so
 *     the minimal setup is a feeder stage (e.g. motorStage(transfer)) and default Params.</li>
 * </ul>
 * Metered mode is for shooters whose flywheel can't recover between balls fed back to back.
 */
public class TrcShootSequencer implements TrcShooter.ShootOperation
{
    /**
     * This interface is implemented by the season code for each feed stage (feeder or loader). The methods say what
     * the balls should do, so they read the same for a motor (run forward, stop, run backward) and a servo gate
     * (open, close).
     */
    public interface Stage
    {
        /**
         * This method lets balls move toward the flywheel. A motor runs forward at the given speed, a gate opens (it
         * may ignore the speed).
         *
         * @param owner specifies the owner ID of the shoot operation, can be null.
         * @param speed specifies the speed as a fraction of full speed (0 to 1).
         */
        void pass(String owner, double speed);

        /**
         * This method stops the balls. A motor stops, a gate closes.
         *
         * @param owner specifies the owner ID of the shoot operation, can be null.
         */
        void hold(String owner);

        /**
         * This method pushes balls back, away from the flywheel, to free a jam. A motor runs backward at the given
         * speed. A gate can't reverse, so it closes.
         *
         * @param owner specifies the owner ID of the shoot operation, can be null.
         * @param speed specifies the speed as a fraction of full speed (0 to 1).
         */
        void reverse(String owner, double speed);

        /**
         * This method checks if the stage is letting balls through (motor running forward, gate open).
         *
         * @return true if the stage is passing balls, false otherwise.
         */
        boolean isPassing();
    }   //interface Stage

    /**
     * This enum specifies the feed mode of a shoot request.
     */
    public enum FeedMode
    {
        Metered,
        Continuous
    }   //enum FeedMode

    /**
     * This class contains a shoot request.
     */
    public static class ShootRequest
    {
        public final int ballsToShoot;
        public final double timeout;
        public final FeedMode feedMode;

        /**
         * Constructor: Creates an instance of the object.
         *
         * @param ballsToShoot specifies the number of balls to shoot.
         * @param timeout specifies the timeout of the whole shoot in seconds, 0 for no timeout.
         * @param feedMode specifies the feed mode.
         */
        public ShootRequest(int ballsToShoot, double timeout, FeedMode feedMode)
        {
            this.ballsToShoot = ballsToShoot;
            this.timeout = timeout;
            this.feedMode = feedMode;
        }   //ShootRequest

        /**
         * Constructor: Creates an instance of the object with the continuous feed mode.
         *
         * @param ballsToShoot specifies the number of balls to shoot.
         * @param timeout specifies the timeout of the whole shoot in seconds, 0 for no timeout.
         */
        public ShootRequest(int ballsToShoot, double timeout)
        {
            this(ballsToShoot, timeout, FeedMode.Continuous);
        }   //ShootRequest

        /**
         * This method returns the string form of the request.
         *
         * @return string form of the request.
         */
        @Override
        public String toString()
        {
            return "(ballsToShoot=" + ballsToShoot + ",timeout=" + timeout + ",feedMode=" + feedMode + ")";
        }   //toString
    }   //class ShootRequest

    /**
     * This class contains the sequencer parameters. The defaults disable the optional features.
     */
    public static class Params
    {
        // Generic defaults. RPM thresholds are fractions of the flywheel target so they fit any flywheel; times are
        // conservative values from what a feed physically needs. Tune per robot with the full setters.
        public static final double DEF_DIP_FRACTION = 0.06;         // shot dip, fraction of target RPM
        public static final double DEF_RECOVER_FRACTION = 0.02;     // back on target, fraction of target RPM
        public static final double DEF_SETTLING_TIME = 0.02;        // in seconds
        public static final double DEF_FEED_TIMEOUT = 2.0;          // in seconds
        public static final double DEF_LOAD_TIME = 0.25;            // in seconds
        public static final double DEF_GATE_MAX_WAIT = 0.25;        // in seconds
        public static final double DEF_ASSIST_DELAY = 0.5;          // in seconds
        public static final double DEF_UNJAM_DELAY = 1.0;           // in seconds
        public static final double DEF_UNJAM_TIME = 0.2;            // in seconds
        public static final double DEF_DOUBLE_SHOT_RISE_FRACTION = 0.5;    // fraction of the dip threshold
        public static final double DEF_DOUBLE_SHOT_DROP_FRACTION = 1.0;    // fraction of the dip threshold

        // Shot detection, null means the default fraction of the target RPM.
        private Double dipThreshold = null;
        private Double recoverTolerance = null;
        private double settlingTime = DEF_SETTLING_TIME;
        // Feeder speeds.
        private double fullFeedSpeed = 1.0;
        private double firstFeedSpeed = 1.0;
        private double feedSpeed = 1.0;
        // Loader.
        private double loadSpeed = 1.0;
        private double unjamLoadSpeed = 1.0;
        private double firstLoadTime = 0.0;
        private double loadTime = 0.0;
        private double loaderOverlap = 0.0;
        // Feed gate, null tolerance means the recover tolerance.
        private boolean gateEnabled = false;
        private Double gateTolerance = null;
        private double gateMaxWait = 0.0;
        // Jam handling.
        private double assistDelay = 0.0;
        private double unjamDelay = 0.0;
        private double unjamTime = 0.0;
        private double firstFeedTimeout = DEF_FEED_TIMEOUT;
        private double feedTimeout = DEF_FEED_TIMEOUT;
        // Double shot detection, null means the default fraction of the dip threshold.
        private boolean doubleShotEnabled = false;
        private Double doubleShotRise = null;
        private Double doubleShotDrop = null;
        // Bang-bang recovery.
        private BooleanSupplier bangBangEnabled = null;
        private double bangBangLowPower = 0.0;
        private double bangBangHighPower = 1.0;
        private double bangBangExitError = 0.0;

        /**
         * This method returns the string form of the params.
         *
         * @return string form of the params.
         */
        @Override
        public String toString()
        {
            return "{dip=" + dipThreshold + ",recover=" + recoverTolerance + ",settling=" + settlingTime +
                   ",feedSpeeds=" + fullFeedSpeed + "/" + firstFeedSpeed + "/" + feedSpeed +
                   ",loadSpeeds=" + loadSpeed + "/" + unjamLoadSpeed +
                   ",loadTimes=" + firstLoadTime + "/" + loadTime + "/" + loaderOverlap +
                   ",gate=" + (gateEnabled? gateTolerance + "/" + gateMaxWait: "off") +
                   ",jam=" + assistDelay + "/" + unjamDelay + "/" + unjamTime + "/" + firstFeedTimeout + "/" +
                   feedTimeout +
                   ",doubleShot=" + (doubleShotEnabled? doubleShotRise + "/" + doubleShotDrop: "off") +
                   ",bangBang=" + (bangBangEnabled != null) + "}";
        }   //toString

        /**
         * This method sets the shot detection parameters. A shot is detected when the flywheel RPM leaves the target
         * +/- dipThreshold for settlingTime, after having been within it. The flywheel is back on target when the RPM
         * stays within the target +/- recoverTolerance for settlingTime. If not set, dipThreshold and recoverTolerance
         * are DEF_DIP_FRACTION and DEF_RECOVER_FRACTION of the target RPM, and settlingTime is DEF_SETTLING_TIME.
         *
         * @param dipThreshold specifies the RPM drop that detects a shot, must exceed the steady-state noise.
         * @param recoverTolerance specifies the RPM tolerance of "back on target".
         * @param settlingTime specifies the settling time in seconds.
         * @return this object for chaining.
         */
        public Params setShotDetection(double dipThreshold, double recoverTolerance, double settlingTime)
        {
            this.dipThreshold = dipThreshold;
            this.recoverTolerance = recoverTolerance;
            this.settlingTime = settlingTime;
            return this;
        }   //setShotDetection

        /**
         * This method sets the feeder speeds, as fractions of full speed (a gate feeder ignores them).
         *
         * @param fullFeedSpeed specifies the full feed speed, for continuous feed, assist and after unjam. Unjam
         *        reverses at this speed.
         * @param firstFeedSpeed specifies the metered feed speed of the first ball.
         * @param feedSpeed specifies the metered feed speed of the later balls.
         * @return this object for chaining.
         */
        public Params setFeedSpeeds(double fullFeedSpeed, double firstFeedSpeed, double feedSpeed)
        {
            this.fullFeedSpeed = fullFeedSpeed;
            this.firstFeedSpeed = firstFeedSpeed;
            this.feedSpeed = feedSpeed;
            return this;
        }   //setFeedSpeeds

        /**
         * This method sets a gentle feed speed for the metered feed, e.g. so two touching balls don't leave together.
         * The full feed speed is 1.0.
         *
         * @param gentleSpeed specifies the metered feed speed of every ball.
         * @return this object for chaining.
         */
        public Params setFeedSpeeds(double gentleSpeed)
        {
            return setFeedSpeeds(1.0, gentleSpeed, gentleSpeed);
        }   //setFeedSpeeds

        /**
         * This method sets the loader parameters.
         *
         * @param loadSpeed specifies the loader speed.
         * @param unjamLoadSpeed specifies the loader reverse speed while unjamming.
         * @param firstLoadTime specifies the loader pulse time in seconds before the first ball, 0 to feed the first
         *        ball right away.
         * @param loadTime specifies the loader time in seconds to bring the next ball up after a shot.
         * @param loaderOverlap specifies the time in seconds the loader keeps running after a feed (not the first)
         *        starts, to hand the ball to the feeder, 0 to stop it right away.
         * @return this object for chaining.
         */
        public Params setLoader(
            double loadSpeed, double unjamLoadSpeed, double firstLoadTime, double loadTime, double loaderOverlap)
        {
            this.loadSpeed = loadSpeed;
            this.unjamLoadSpeed = unjamLoadSpeed;
            this.firstLoadTime = firstLoadTime;
            this.loadTime = loadTime;
            this.loaderOverlap = loaderOverlap;
            return this;
        }   //setLoader

        /**
         * This method sets the loader with defaults: it loads the next ball for DEF_LOAD_TIME after each shot, with no
         * first load pulse and no overlap, and unjams at the load speed.
         *
         * @param loadSpeed specifies the loader speed.
         * @return this object for chaining.
         */
        public Params setLoader(double loadSpeed)
        {
            return setLoader(loadSpeed, loadSpeed, 0.0, DEF_LOAD_TIME, 0.0);
        }   //setLoader

        /**
         * This method sets the feed gate: a metered feed starts only when the flywheel RPM is within gateTolerance of
         * the target, so every ball starts from the same speed, or after gateMaxWait.
         *
         * @param gateTolerance specifies the RPM tolerance, 0 to disable the gate.
         * @param gateMaxWait specifies the maximum wait in seconds before feeding anyway.
         * @return this object for chaining.
         */
        public Params setFeedGate(double gateTolerance, double gateMaxWait)
        {
            this.gateEnabled = gateTolerance > 0.0;
            this.gateTolerance = gateTolerance;
            this.gateMaxWait = gateMaxWait;
            return this;
        }   //setFeedGate

        /**
         * This method enables the feed gate with defaults: the gate tolerance is the recover tolerance and the
         * maximum wait is DEF_GATE_MAX_WAIT.
         *
         * @return this object for chaining.
         */
        public Params setFeedGate()
        {
            this.gateEnabled = true;
            this.gateTolerance = null;
            this.gateMaxWait = DEF_GATE_MAX_WAIT;
            return this;
        }   //setFeedGate

        /**
         * This method sets the jam handling of a metered feed, all times are from the feed start.
         *
         * @param assistDelay specifies when to assist (loader on, feeder full speed) if no shot is detected, 0 to
         *        disable.
         * @param unjamDelay specifies when to unjam (reverse feeder and loader) if still no shot, 0 to disable.
         * @param unjamTime specifies how long to reverse in seconds.
         * @param firstFeedTimeout specifies when to end the shoot if the first feed detects no shot, 0 to disable
         *        (DEF_FEED_TIMEOUT if not set).
         * @param feedTimeout specifies when to end the shoot if a later feed detects no shot, 0 to disable
         *        (DEF_FEED_TIMEOUT if not set).
         * @return this object for chaining.
         */
        public Params setJamHandling(
            double assistDelay, double unjamDelay, double unjamTime, double firstFeedTimeout, double feedTimeout)
        {
            this.assistDelay = assistDelay;
            this.unjamDelay = unjamDelay;
            this.unjamTime = unjamTime;
            this.firstFeedTimeout = firstFeedTimeout;
            this.feedTimeout = feedTimeout;
            return this;
        }   //setJamHandling

        /**
         * This method enables the jam handling with defaults: assist after DEF_ASSIST_DELAY, unjam after
         * DEF_UNJAM_DELAY for DEF_UNJAM_TIME, end the shoot after DEF_FEED_TIMEOUT.
         *
         * @return this object for chaining.
         */
        public Params setJamHandling()
        {
            return setJamHandling(
                DEF_ASSIST_DELAY, DEF_UNJAM_DELAY, DEF_UNJAM_TIME, DEF_FEED_TIMEOUT, DEF_FEED_TIMEOUT);
        }   //setJamHandling

        /**
         * This method sets the double shot detection of the metered feed: if, after a shot, the RPM rises at least
         * rise from its low and then falls drop from its peak before it is back on target, an extra ball is counted.
         *
         * @param rise specifies the RPM rise after the dip.
         * @param drop specifies the RPM drop from the peak, 0 to disable.
         * @return this object for chaining.
         */
        public Params setDoubleShotDetection(double rise, double drop)
        {
            this.doubleShotEnabled = drop > 0.0;
            this.doubleShotRise = rise;
            this.doubleShotDrop = drop;
            return this;
        }   //setDoubleShotDetection

        /**
         * This method enables the double shot detection with defaults relative to the dip threshold: a rise of
         * DEF_DOUBLE_SHOT_RISE_FRACTION and a drop of DEF_DOUBLE_SHOT_DROP_FRACTION of it, i.e. a second dip about as
         * big as the dip of a shot.
         *
         * @return this object for chaining.
         */
        public Params setDoubleShotDetection()
        {
            this.doubleShotEnabled = true;
            this.doubleShotRise = null;
            this.doubleShotDrop = null;
            return this;
        }   //setDoubleShotDetection

        /**
         * This method sets the bang-bang recovery of the flywheel after each shot. Bang-bang mode is turned off when
         * the shoot ends.
         *
         * @param enabled specifies the method to check if bang-bang recovery is on.
         * @param lowPower specifies the bang-bang low power.
         * @param highPower specifies the bang-bang high power.
         * @param exitErrorRpm specifies the RPM error at which PID takes over.
         * @return this object for chaining.
         */
        public Params setBangBangRecovery(
            BooleanSupplier enabled, double lowPower, double highPower, double exitErrorRpm)
        {
            this.bangBangEnabled = enabled;
            this.bangBangLowPower = lowPower;
            this.bangBangHighPower = highPower;
            this.bangBangExitError = exitErrorRpm;
            return this;
        }   //setBangBangRecovery

    }   //class Params

    private enum State
    {
        LOAD,           // Metered: loading the next ball while the flywheel recovers.
        FEED_GATE,      // Metered: ball loaded and flywheel recovered, waiting for the RPM gate.
        FEED,           // Metered: feeding one ball, waiting for its shot.
        CONTINUOUS      // Continuous: feeding until all balls are shot.
    }   //enum State

    private enum DoubleShotState
    {
        IDLE,
        FALLING,
        RISING
    }   //enum DoubleShotState

    public final TrcDbgTrace tracer;
    private final String instanceName;
    private final TrcShooter shooter;
    private final Stage feeder;
    private final Stage loader;
    private final Params params;
    private final TrcStateMachine<State> sm;
    private final TrcTaskMgr.TaskObject sequencerTaskObj;
    // RPM within the shot dip range, and RPM back on target.
    private final TrcDebouncer dipDebouncer;
    private final TrcDebouncer recoverDebouncer;
    // Shoot state.
    private String owner = null;
    private TrcEvent completionEvent = null;
    private FeedMode feedMode = FeedMode.Metered;
    // Written only under this object's lock, atomic so getBallsRemaining can read it from other threads.
    private final AtomicInteger ballsRemaining = new AtomicInteger(0);
    private double shootDeadline = 0.0;
    private boolean loaderStarted = false;
    private boolean firstFeed = false;
    private boolean dipArmed = false;
    // Metered load and gate state.
    private double loadDeadline = 0.0;
    private boolean ballLoaded = false;
    private boolean flywheelRecovered = false;
    private double gateStartTime = 0.0;
    // Metered feed state.
    private double feedStartTime = 0.0;
    private double preFeedRpm = 0.0;
    private double overlapEndTime = 0.0;
    private boolean assisted = false;
    private boolean unjammed = false;
    private double unjamEndTime = 0.0;
    private double feedTimeoutTime = 0.0;
    // Double shot detection state.
    private DoubleShotState doubleShotState = DoubleShotState.IDLE;
    private double doubleShotMin = 0.0;
    private double doubleShotPeak = 0.0;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param instanceName specifies the instance name.
     * @param shooter specifies the shooter, for the flywheel velocity and bang-bang recovery.
     * @param feeder specifies the feeder stage that pushes a ball into the flywheel.
     * @param loader specifies the loader stage that brings the next ball up to the feeder, null if none.
     * @param params specifies the sequencer parameters.
     */
    public TrcShootSequencer(String instanceName, TrcShooter shooter, Stage feeder, Stage loader, Params params)
    {
        if (feeder == null)
        {
            throw new IllegalArgumentException(instanceName + ": Feeder stage must be provided.");
        }

        this.tracer = new TrcDbgTrace();
        this.instanceName = instanceName;
        this.shooter = shooter;
        this.feeder = feeder;
        this.loader = loader;
        this.params = params;
        this.sm = new TrcStateMachine<>(instanceName);
        this.sequencerTaskObj = TrcTaskMgr.createTask(instanceName + ".sequencerTask", this::sequencerTask);
        this.dipDebouncer = new TrcDebouncer(instanceName + ".dip", params.settlingTime);
        this.recoverDebouncer = new TrcDebouncer(instanceName + ".recover", params.settlingTime);
    }   //TrcShootSequencer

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
    // Ready-made stages.
    //

    /**
     * This method creates a stage for a motor (e.g. a transfer wheel or belt): pass runs it forward at the speed,
     * hold stops it, reverse runs it backward.
     *
     * @param motor specifies the motor.
     * @return stage for the motor.
     */
    public static Stage motorStage(TrcMotor motor)
    {
        return new Stage()
        {
            @Override
            public void pass(String owner, double speed)
            {
                motor.setPower(owner, 0.0, speed, 0.0, null);
            }   //pass

            @Override
            public void hold(String owner)
            {
                motor.cancel();
            }   //hold

            @Override
            public void reverse(String owner, double speed)
            {
                motor.setPower(owner, 0.0, -speed, 0.0, null);
            }   //reverse

            @Override
            public boolean isPassing()
            {
                return motor.getPower() > 0.0;
            }   //isPassing
        };
    }   //motorStage

    /**
     * This method creates a stage for anything driven by a power setter (e.g. a roller intake): pass sets the speed,
     * hold calls the stop method, reverse sets the negative speed.
     *
     * @param setPower specifies the method to set the power (-1 to 1).
     * @param stop specifies the method to stop.
     * @param getPower specifies the method to get the current power.
     * @return stage for the power setter.
     */
    public static Stage powerStage(DoubleConsumer setPower, Runnable stop, DoubleSupplier getPower)
    {
        return new Stage()
        {
            @Override
            public void pass(String owner, double speed)
            {
                setPower.accept(speed);
            }   //pass

            @Override
            public void hold(String owner)
            {
                stop.run();
            }   //hold

            @Override
            public void reverse(String owner, double speed)
            {
                setPower.accept(-speed);
            }   //reverse

            @Override
            public boolean isPassing()
            {
                return getPower.getAsDouble() > 0.0;
            }   //isPassing
        };
    }   //powerStage

    /**
     * This method creates a stage for anything driven by a power setter, stopped by setting the power to 0.
     *
     * @param setPower specifies the method to set the power (-1 to 1).
     * @param getPower specifies the method to get the current power.
     * @return stage for the power setter.
     */
    public static Stage powerStage(DoubleConsumer setPower, DoubleSupplier getPower)
    {
        return powerStage(setPower, () -> setPower.accept(0.0), getPower);
    }   //powerStage

    /**
     * This method creates a stage for a servo gate: pass opens it, hold closes it, and reverse closes it (a gate
     * can't push balls back, so turn off unjam in Params.setJamHandling). The speed is ignored.
     *
     * @param servo specifies the gate servo.
     * @param openPos specifies the open position.
     * @param closedPos specifies the closed position.
     * @return stage for the servo gate.
     */
    public static Stage servoGateStage(TrcServo servo, double openPos, double closedPos)
    {
        return new Stage()
        {
            private boolean open = false;

            @Override
            public void pass(String owner, double speed)
            {
                servo.setPosition(owner, 0.0, openPos, null, 0.0);
                open = true;
            }   //pass

            @Override
            public void hold(String owner)
            {
                servo.setPosition(owner, 0.0, closedPos, null, 0.0);
                open = false;
            }   //hold

            @Override
            public void reverse(String owner, double speed)
            {
                hold(owner);
            }   //reverse

            @Override
            public boolean isPassing()
            {
                return open;
            }   //isPassing
        };
    }   //servoGateStage

    /**
     * This method checks if a shoot is in progress.
     *
     * @return true if a shoot is in progress, false otherwise.
     */
    public boolean isActive()
    {
        return sm.isEnabled();
    }   //isActive

    /**
     * This method returns the number of balls still to shoot in the current shoot.
     *
     * @return balls remaining, 0 if no shoot is in progress.
     */
    public int getBallsRemaining()
    {
        return ballsRemaining.get();
    }   //getBallsRemaining

    /**
     * This method cancels the shoot in progress, if any. The completion event is canceled.
     */
    public synchronized void cancel()
    {
        if (sm.isEnabled())
        {
            tracer.traceInfo(instanceName, "Canceling shoot (ballsRemaining=%d).", ballsRemaining.get());
            finish(true);
        }
    }   //cancel

    //
    // Implements TrcShooter.ShootOperation interface.
    //

    /**
     * This method starts shooting the balls of the shoot request. It is called by TrcShooter when the shooter is on
     * target, or by the caller directly.
     *
     * @param owner specifies the owner ID for the feed stages, can be null.
     * @param completionEvent specifies the event to signal when all balls are shot, or to cancel if the shoot is
     *        canceled or times out, can be null.
     * @param context specifies the ShootRequest.
     */
    @Override
    public synchronized void shoot(String owner, TrcEvent completionEvent, Object context)
    {
        ShootRequest request = (ShootRequest) context;
        double now = TrcTimer.getCurrentTime();

        if (sm.isEnabled())
        {
            tracer.traceWarn(instanceName, "New shoot while shooting, canceling the previous one.");
            finish(true);
        }

        if (completionEvent != null)
        {
            completionEvent.clear();
        }
        this.owner = owner;
        this.completionEvent = completionEvent;
        feedMode = request.feedMode;
        ballsRemaining.set(request.ballsToShoot);
        shootDeadline = request.timeout > 0.0? now + request.timeout: 0.0;
        loaderStarted = false;
        firstFeed = true;
        doubleShotState = DoubleShotState.IDLE;
        tracer.traceInfo(instanceName, "shootRequest=%s", request);

        if (feedMode == FeedMode.Metered)
        {
            // The flywheel is on target when the shoot starts.
            flywheelRecovered = true;
            if (params.firstLoadTime > 0.0 && loader != null)
            {
                // Pulse the loader first to bring the first ball up to the feeder.
                passLoader(params.loadSpeed);
                loadDeadline = now + params.firstLoadTime;
                ballLoaded = false;
                sm.start(State.LOAD);
            }
            else
            {
                // The first ball is already at the feeder.
                ballLoaded = true;
                gateStartTime = now;
                sm.start(State.FEED_GATE);
            }
        }
        else
        {
            if (loader != null && !loader.isPassing())
            {
                passLoader(params.loadSpeed);
            }
            feeder.pass(owner, params.fullFeedSpeed);
            armDipDetection();
            sm.start(State.CONTINUOUS);
        }
        sequencerTaskObj.registerTask(TrcTaskMgr.TaskType.POST_PERIODIC_TASK);
        tracer.traceInfo(instanceName, "Shooting: ballsRemaining=%d", ballsRemaining.get());
    }   //shoot

    /**
     * This method is called every robot loop while shooting to run the state machine.
     *
     * @param taskType specifies the type of task being run.
     * @param runMode specifies the competition mode that is running.
     * @param slowPeriodicLoop specifies true if it is running the slow periodic loop on the main robot thread,
     *        false otherwise.
     */
    private synchronized void sequencerTask(
        TrcTaskMgr.TaskType taskType, TrcRobot.RunMode runMode, boolean slowPeriodicLoop)
    {
        State state = sm.checkReadyAndGetState();

        if (state != null)
        {
            double now = TrcTimer.getCurrentTime();
            double rpm = shooter.getShootMotor1RPM();
            double centerRpm = getCenterRpm();

            if (shootDeadline > 0.0 && now >= shootDeadline)
            {
                tracer.traceInfo(instanceName, "Shoot timed out (ballsRemaining=%d).", ballsRemaining.get());
                finish(true);
                return;
            }

            if (checkDoubleShot(rpm, centerRpm))
            {
                // Shot the last ball.
                return;
            }

            switch (state)
            {
                case LOAD:
                    if (!ballLoaded && now >= loadDeadline)
                    {
                        ballLoaded = true;
                        tracer.traceInfo(instanceName, "Metered: next ball loaded (rpm=%.0f).", rpm);
                    }

                    if (!flywheelRecovered &&
                        recoverDebouncer.update(
                            Math.abs(rpm - centerRpm) <= getRecoverTolerance(centerRpm), now))
                    {
                        flywheelRecovered = true;
                        tracer.traceInfo(instanceName, "Metered: flywheel back on target (rpm=%.0f).", rpm);
                    }

                    if (ballLoaded && flywheelRecovered)
                    {
                        gateStartTime = now;
                        sm.setState(State.FEED_GATE);
                    }
                    break;

                case FEED_GATE:
                    // Feed only when the RPM is within the gate, so every ball starts from the same speed, or after
                    // waiting gateMaxWait.
                    if (!params.gateEnabled || Math.abs(rpm - centerRpm) <= getGateTolerance(centerRpm) ||
                        now - gateStartTime >= params.gateMaxWait)
                    {
                        startMeteredFeed(now, rpm);
                        sm.setState(State.FEED);
                    }
                    break;

                case FEED:
                    if (detectShot(now, rpm, centerRpm))
                    {
                        handleShot(now, rpm);
                    }
                    else
                    {
                        runFeedTimers(now, rpm);
                    }
                    break;

                case CONTINUOUS:
                    if (detectShot(now, rpm, centerRpm))
                    {
                        handleShot(now, rpm);
                    }
                    break;
            }
        }
    }   //sequencerTask

    /**
     * This method starts a metered feed of one ball.
     *
     * @param now specifies the current time in seconds.
     * @param rpm specifies the current flywheel RPM.
     */
    private void startMeteredFeed(double now, double rpm)
    {
        double speed = firstFeed? params.firstFeedSpeed: params.feedSpeed;

        feedStartTime = now;
        preFeedRpm = rpm;
        tracer.traceInfo(
            instanceName, "Ball loaded and flywheel on target, feeding next ball (first=%s, rpm=%.0f, " +
            "target=%.0f, ballsRemaining=%d, speed=%.2f).",
            firstFeed, rpm, shooter.getShootMotor1TargetRPM(), ballsRemaining.get(), speed);
        feeder.pass(owner, speed);
        armDipDetection();
        doubleShotState = DoubleShotState.IDLE;
        assisted = params.assistDelay <= 0.0;
        unjammed = params.unjamDelay <= 0.0;
        unjamEndTime = 0.0;
        double timeout = firstFeed? params.firstFeedTimeout: params.feedTimeout;
        feedTimeoutTime = timeout > 0.0? now + timeout: 0.0;
        overlapEndTime = 0.0;
        if (firstFeed)
        {
            // No overlap on the first ball: the loader would push the second ball up with it.
            stopLoader();
        }
        else if (params.loaderOverlap > 0.0)
        {
            // The loader keeps pushing the ball into the feeder for a short time.
            overlapEndTime = now + params.loaderOverlap;
        }
        else
        {
            stopLoader();
        }
        firstFeed = false;
    }   //startMeteredFeed

    /**
     * This method runs the loader overlap and the jam handling of a metered feed that has not detected a shot yet.
     *
     * @param now specifies the current time in seconds.
     * @param rpm specifies the current flywheel RPM.
     */
    private void runFeedTimers(double now, double rpm)
    {
        if (overlapEndTime > 0.0 && now >= overlapEndTime)
        {
            overlapEndTime = 0.0;
            tracer.traceInfo(instanceName, "Metered: loader overlap done, loader off.");
            stopLoader();
        }

        if (unjamEndTime > 0.0 && now >= unjamEndTime)
        {
            unjamEndTime = 0.0;
            tracer.traceInfo(instanceName, "Unjam done, feeding again at full speed.");
            feeder.pass(owner, params.fullFeedSpeed);
            passLoader(params.loadSpeed);
        }

        if (!assisted && now - feedStartTime >= params.assistDelay)
        {
            assisted = true;
            tracer.traceInfo(
                instanceName, "No ball detected %.3fs after feeding, running loader to push the ball up (rpm=%.0f).",
                now - feedStartTime, rpm);
            // The ball is stalled at the gentle feed speed, so give it full speed. A stalled ball has not reached the
            // flywheel yet, so there is no double shot risk.
            overlapEndTime = 0.0;
            passLoader(params.loadSpeed);
            feeder.pass(owner, params.fullFeedSpeed);
        }

        if (!unjammed && now - feedStartTime >= params.unjamDelay)
        {
            unjammed = true;
            tracer.traceInfo(
                instanceName, "No ball detected %.3fs after feeding, reversing to free a wedged ball (rpm=%.0f).",
                now - feedStartTime, rpm);
            feeder.reverse(owner, params.fullFeedSpeed);
            if (loader != null)
            {
                loader.reverse(owner, params.unjamLoadSpeed);
                loaderStarted = true;
            }
            unjamEndTime = now + params.unjamTime;
        }

        if (feedTimeoutTime > 0.0 && now >= feedTimeoutTime)
        {
            tracer.traceWarn(
                instanceName, "No ball detected %.3fs after feeding, ending shoot (rpm=%.0f, rpmAtFeedStart=%.0f, " +
                "target=%.0f, ballsRemaining=%d).",
                now - feedStartTime, rpm, preFeedRpm, shooter.getShootMotor1TargetRPM(), ballsRemaining.get());
            finish(true);
        }
    }   //runFeedTimers

    /**
     * This method handles a detected shot: counts the ball and either finishes or prepares the next ball.
     *
     * @param now specifies the current time in seconds.
     * @param rpm specifies the current flywheel RPM.
     */
    private void handleShot(double now, double rpm)
    {
        tracer.traceInfo(
            instanceName, "Shot trigger: rpm=%.0f, rpmAtFeedStart=%.0f, target=%.0f, feedToTrigger=%.3fs, " +
            "ballsRemainingBefore=%d.",
            rpm, preFeedRpm, shooter.getShootMotor1TargetRPM(), now - feedStartTime, ballsRemaining.get());
        if (ballsRemaining.decrementAndGet() <= 0)
        {
            finish(false);
        }
        else
        {
            if (params.bangBangEnabled != null && params.bangBangEnabled.getAsBoolean())
            {
                TrcPidController velPidCtrl = shooter.shootMotor1.getVelocityPidController();
                if (velPidCtrl != null)
                {
                    // Recover with bang-bang. The PID controller works in RPS.
                    velPidCtrl.enableBangBangMode(
                        params.bangBangLowPower, params.bangBangHighPower, params.bangBangExitError/60.0);
                }
            }

            if (feedMode == FeedMode.Metered)
            {
                // Load the next ball while the flywheel recovers.
                tracer.traceInfo(
                    instanceName, "Ball shot, loading next ball while the flywheel recovers (rpm=%.0f, target=%.0f, " +
                    "ballsRemaining=%d).",
                    rpm, shooter.getShootMotor1TargetRPM(), ballsRemaining.get());
                feeder.hold(owner);
                overlapEndTime = 0.0;
                unjamEndTime = 0.0;
                passLoader(params.loadSpeed);
                loadDeadline = now + params.loadTime;
                ballLoaded = false;
                flywheelRecovered = false;
                recoverDebouncer.reset(false);
                if (params.doubleShotEnabled)
                {
                    doubleShotState = DoubleShotState.FALLING;
                    doubleShotMin = rpm;
                }
                sm.setState(State.LOAD);
            }
            else
            {
                // Keep feeding, detect the next dip after the flywheel is back in range.
                armDipDetection();
            }
        }
    }   //handleShot

    /**
     * This method watches the flywheel RPM after a metered shot for a second dip while it is recovering, which means
     * two balls left together.
     *
     * @param rpm specifies the current flywheel RPM.
     * @param centerRpm specifies the target RPM.
     * @return true if the extra ball was the last one and the shoot is finished, false otherwise.
     */
    private boolean checkDoubleShot(double rpm, double centerRpm)
    {
        boolean finished = false;

        switch (doubleShotState)
        {
            case FALLING:
                doubleShotMin = Math.min(doubleShotMin, rpm);
                if (rpm >= doubleShotMin + getDoubleShotRise(centerRpm))
                {
                    doubleShotState = DoubleShotState.RISING;
                    doubleShotPeak = rpm;
                }
                break;

            case RISING:
                doubleShotPeak = Math.max(doubleShotPeak, rpm);
                if (rpm >= centerRpm - getRecoverTolerance(centerRpm))
                {
                    // Back on target, a ripple from here on is not a ball.
                    doubleShotState = DoubleShotState.IDLE;
                }
                else if (doubleShotPeak - rpm >= getDoubleShotDrop(centerRpm))
                {
                    doubleShotState = DoubleShotState.IDLE;
                    int remaining = ballsRemaining.decrementAndGet();
                    tracer.traceInfo(
                        instanceName, "Double shot: second dip while recovering (rpm=%.0f, min=%.0f, peak=%.0f), " +
                        "counting an extra ball, ballsRemaining=%d.",
                        rpm, doubleShotMin, doubleShotPeak, remaining);
                    if (remaining <= 0)
                    {
                        finish(false);
                        finished = true;
                    }
                }
                break;

            default:
                break;
        }

        return finished;
    }   //checkDoubleShot

    /**
     * This method arms the shot detection: a dip is detected only after the RPM has been within the dip range.
     */
    private void armDipDetection()
    {
        dipArmed = false;
        dipDebouncer.reset(false);
    }   //armDipDetection

    /**
     * This method checks for a shot: the flywheel RPM leaving the target +/- dipThreshold after being within it.
     *
     * @param now specifies the current time in seconds.
     * @param rpm specifies the current flywheel RPM.
     * @param centerRpm specifies the target RPM.
     * @return true if a shot is detected, false otherwise.
     */
    private boolean detectShot(double now, double rpm, double centerRpm)
    {
        boolean shot = false;

        if (dipDebouncer.update(Math.abs(rpm - centerRpm) <= getDipThreshold(centerRpm), now))
        {
            dipArmed = true;
        }
        else if (dipArmed)
        {
            dipArmed = false;
            shot = true;
        }

        return shot;
    }   //detectShot

    /**
     * This method returns the dip threshold: the set value, or DEF_DIP_FRACTION of the target RPM.
     *
     * @param centerRpm specifies the target RPM.
     * @return dip threshold in RPM.
     */
    private double getDipThreshold(double centerRpm)
    {
        return params.dipThreshold != null? params.dipThreshold: Params.DEF_DIP_FRACTION*centerRpm;
    }   //getDipThreshold

    /**
     * This method returns the recover tolerance: the set value, or DEF_RECOVER_FRACTION of the target RPM.
     *
     * @param centerRpm specifies the target RPM.
     * @return recover tolerance in RPM.
     */
    private double getRecoverTolerance(double centerRpm)
    {
        return params.recoverTolerance != null? params.recoverTolerance: Params.DEF_RECOVER_FRACTION*centerRpm;
    }   //getRecoverTolerance

    /**
     * This method returns the feed gate tolerance: the set value, or the recover tolerance.
     *
     * @param centerRpm specifies the target RPM.
     * @return feed gate tolerance in RPM.
     */
    private double getGateTolerance(double centerRpm)
    {
        return params.gateTolerance != null? params.gateTolerance: getRecoverTolerance(centerRpm);
    }   //getGateTolerance

    /**
     * This method returns the double shot rise: the set value, or DEF_DOUBLE_SHOT_RISE_FRACTION of the dip threshold.
     *
     * @param centerRpm specifies the target RPM.
     * @return double shot rise in RPM.
     */
    private double getDoubleShotRise(double centerRpm)
    {
        return params.doubleShotRise != null?
            params.doubleShotRise: Params.DEF_DOUBLE_SHOT_RISE_FRACTION*getDipThreshold(centerRpm);
    }   //getDoubleShotRise

    /**
     * This method returns the double shot drop: the set value, or DEF_DOUBLE_SHOT_DROP_FRACTION of the dip threshold.
     *
     * @param centerRpm specifies the target RPM.
     * @return double shot drop in RPM.
     */
    private double getDoubleShotDrop(double centerRpm)
    {
        return params.doubleShotDrop != null?
            params.doubleShotDrop: Params.DEF_DOUBLE_SHOT_DROP_FRACTION*getDipThreshold(centerRpm);
    }   //getDoubleShotDrop

    /**
     * This method returns the RPM the shot detection is centered on: the flywheel target, or the current RPM if the
     * flywheel has no target.
     *
     * @return center RPM.
     */
    private double getCenterRpm()
    {
        double targetRpm = shooter.getShootMotor1TargetRPM();

        return targetRpm > 0.0? targetRpm: shooter.getShootMotor1RPM();
    }   //getCenterRpm

    /**
     * This method runs the loader forward and remembers that the shoot turned it on.
     *
     * @param speed specifies the loader speed.
     */
    private void passLoader(double speed)
    {
        if (loader != null)
        {
            loader.pass(owner, speed);
            loaderStarted = true;
        }
    }   //passLoader

    /**
     * This method stops the loader.
     */
    private void stopLoader()
    {
        if (loader != null)
        {
            loader.hold(owner);
        }
    }   //stopLoader

    /**
     * This method finishes the shoot: stops the feed stages, turns off bang-bang recovery, cancels the shooter
     * unless target tracking is on, and signals or cancels the completion event.
     *
     * @param canceled specifies true if the shoot was canceled or timed out, false if all balls were shot.
     */
    private void finish(boolean canceled)
    {
        TrcEvent event = completionEvent;
        TrcPidController velPidCtrl = shooter.shootMotor1.getVelocityPidController();

        sequencerTaskObj.unregisterTask();
        sm.stop();
        if (velPidCtrl != null)
        {
            velPidCtrl.disableBangBangMode();
        }
        feeder.hold(owner);
        if (loaderStarted)
        {
            loaderStarted = false;
            stopLoader();
            tracer.traceInfo(instanceName, "Shooting done: loader off.");
        }
        doubleShotState = DoubleShotState.IDLE;
        ballsRemaining.set(0);
        completionEvent = null;
        // Don't cancel the shooter if target tracking is on.
        if (!shooter.isTargetTrackingEnabled())
        {
            shooter.cancel();
        }

        if (event != null)
        {
            if (canceled)
            {
                event.cancel();
            }
            else
            {
                event.signal();
            }
        }
    }   //finish

}   //class TrcShootSequencer
