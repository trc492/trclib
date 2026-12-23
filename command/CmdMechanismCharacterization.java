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

package trclib.command;

import java.io.File;
import java.util.Arrays;
import java.util.Locale;

import trclib.controller.TrcMotorModel;
import trclib.controller.TrcMotorModel.Fit;
import trclib.controller.TrcMotorModel.FitAccumulator;
import trclib.controller.TrcMotorModel.PositionGains;
import trclib.controller.TrcPidController;
import trclib.dataprocessor.TrcUtil;
import trclib.driverio.TrcDashboard;
import trclib.motor.TrcMotor;
import trclib.robotcore.TrcBufferLogger;
import trclib.robotcore.TrcCommand;
import trclib.robotcore.TrcDbgTrace;
import trclib.robotcore.TrcRobot;
import trclib.robotcore.TrcStateMachine;
import trclib.robotcore.TrcWatchdogMgr;
import trclib.timer.TrcTimer;

/**
 * This class implements a mechanism characterization command. It finds the control gains of a mechanism (e.g. a
 * flywheel, a turret, an elevator, an arm) by driving its motor with open-loop power and measuring how the mechanism
 * responds. The motor's followers get the same power as in normal operation, so the result is for the whole mechanism
 * with all its motors, and the gains are for the motor's own PID control.
 * <p>
 * The model (see TrcMotorModel): to move the mechanism at velocity v while accelerating at a, the motor needs
 * u = kS*sign(v) + kV*v + kA*a. u is in volts (power times battery voltage), or in power for a motor whose power is a
 * command to its own controller (e.g. a CR servo, see Params.setPowerModel). Velocity and acceleration are in the
 * motor's scaled units (e.g. revolutions or degrees per second). An elevator or an arm also carries a gravity load:
 * u gets kG*g more, with g = 1 for an elevator and g = cos(angle from horizontal) for an arm (Params.getGravity).
 * </p>
 * <p>
 * Runs, in this order: quasistatic forward, quasistatic backward, dynamic forward, dynamic backward.
 * <ul>
 *   <li>Quasistatic run: the voltage starts at 0 and rises slowly (1 V per second). The mechanism speeds up so slowly
 *       that acceleration is almost zero, so the voltage shows kS (where it starts to move) and kV (how the speed
 *       grows with the voltage).</li>
 *   <li>Dynamic run: the voltage jumps from 0 to a step voltage and stays there. The mechanism accelerates hard: that
 *       shows kA.</li>
 *   <li>Velocity mechanism (e.g. a flywheel): a quasistatic run ends at QUASISTATIC_MAX_VOLTAGE, a dynamic run when
 *       the speed stops rising; the step voltage is DEF_STEP_VOLTAGE.</li>
 *   <li>Position mechanism (e.g. a turret): the runs go between the ends of the given travel range. The command first
 *       moves the mechanism slowly to the lower end; each run then goes to the other end, and stops early enough to
 *       stop inside the range. The step voltage is worked out from the quasistatic runs so the step still has room
 *       to accelerate, up to DEF_STEP_VOLTAGE. The motor's soft limits stay as a backstop.</li>
 *   <li>Elevator and arm: as a position mechanism, plus holding against gravity. Before anything else, the command
 *       finds the power that holds the mechanism up: it ramps the voltage up slowly until the mechanism starts
 *       rising (u_up = kG*g + kS; from below the travel range, until it reaches the lower end), then down until it
 *       starts falling (u_down = kG*g - kS), so kG is (u_up + u_down)/(g_up + g_down). From then on, the hold
 *       voltage kG*g at the current position is added to everything the command applies: the runs, the move to the
 *       lower end, and the rests (plus a gentle correction toward the position where the rest started), so the
 *       mechanism doesn't fall when the run voltage is 0. The fit finds kG again from the runs: that kG is the
 *       result.</li>
 *   <li>Before each run, the mechanism comes to a stop (a flywheel may take seconds to coast down).</li>
 * </ul>
 * </p>
 * <p>
 * Position, velocity and power of the motor and the battery voltage are recorded at every IO loop. After the last
 * run, the model is fitted (forward, backward and both together; both together is the recommended set; with gravity,
 * only both together, since in one direction kS and kG can't be told apart) and the feedback gains are computed with
 * LQR: the velocity PID kP for a velocity mechanism, the position PID kP and kD for a position mechanism, elevator or
 * arm. The results go to the trace log, and the samples to a CSV file in the trace log folder. With gains in volts,
 * the PID needs voltage gain enabled (TrcMotor.PidParams.setVoltageGainEnabled).
 * </p>
 */
public class CmdMechanismCharacterization extends TrcCommand
{
    public static final double DEF_STEP_VOLTAGE         = 7.0;      //in volts
    public static final double DEF_RUN_TIMEOUT          = 12.0;     //in seconds
    public static final double DEF_MAX_CONTROL_EFFORT   = 7.0;      //in volts
    public static final double DEF_CONTROL_PERIOD       = 0.02;     //in seconds
    // Motion profile limits: the part of the run's maximum effort the profile may use (the rest is left for the
    // feedback), and the part of it (after friction and gravity) that goes to the velocity.
    public static final double DEF_PROFILE_HEADROOM     = 0.8;
    public static final double DEF_PROFILE_VEL_RATIO    = 0.75;
    // Quasistatic voltage ramp, and the voltage at which a velocity mechanism's quasistatic run ends.
    private static final double RAMP_RATE               = 1.0;      //in volts per second
    private static final double QUASISTATIC_MAX_VOLTAGE = 10.0;     //in volts
    // Voltage of the slow move of a position mechanism to the lower end of its travel.
    private static final double MOVE_TO_START_VOLTAGE   = 2.0;      //in volts
    // Elevator and arm: the hold search sees the mechanism start to rise (or fall) once it has moved this fraction of
    // the travel range. The rest correction applies HOLD_CORRECTION_VOLTAGE at an error of HOLD_CORRECTION_RATIO of
    // the travel range. A hold estimate needs g_up + g_down of at least MIN_HOLD_GRAVITY (an arm near vertical has
    // almost no gravity load to measure).
    private static final double MOTION_RATIO            = 0.01;
    private static final double HOLD_CORRECTION_VOLTAGE = 1.0;      //in volts
    private static final double HOLD_CORRECTION_RATIO   = 0.05;
    private static final double MIN_HOLD_GRAVITY        = 0.2;
    // Before a run, the mechanism rests at least REST_TIME and until its speed is below STILL_VELOCITY_RATIO of the
    // top speed so far (at most STILL_TIMEOUT).
    private static final double REST_TIME               = 1.0;      //in seconds
    private static final double STILL_TIMEOUT           = 15.0;     //in seconds
    private static final double STILL_VELOCITY_RATIO    = 0.02;
    // A dynamic run of a velocity mechanism ends when the speed changed by less than this fraction over PLATEAU_TIME.
    private static final double PLATEAU_TIME            = 0.5;      //in seconds
    private static final double PLATEAU_RATIO           = 0.01;
    // A position run stops when the travel left is less than the distance covered in STOP_TIME at the current speed
    // plus STOP_MARGIN_RATIO of the travel range.
    private static final double STOP_TIME               = 0.2;      //in seconds
    private static final double STOP_MARGIN_RATIO       = 0.05;
    // The step of a position mechanism should take at least this long to cross the travel at its steady speed.
    private static final double DYNAMIC_MIN_TIME        = 1.0;      //in seconds
    // Velocity LQR: a velocity error of this fraction of the top speed is considered large.
    private static final double VEL_ERROR_RATIO         = 0.02;
    // Position LQR without a PID tolerance: a position error of this fraction of the travel is considered large.
    private static final double POS_ERROR_RATIO         = 0.01;
    private static final double BATTERY_READ_INTERVAL   = 0.1;      //in seconds
    // The fit skips the start of a dynamic run (the velocity reading lags the voltage jump) and samples where the
    // mechanism is slower than MIN_VELOCITY_RATIO of its top speed.
    private static final double STEP_SKIP_TIME          = 0.1;      //in seconds
    private static final double ACCEL_HALF_WINDOW       = 0.05;     //in seconds
    private static final double MIN_VELOCITY_RATIO      = 0.05;
    private static final double MIN_R_SQUARED           = 0.9;
    private static final double MAX_GAIN_SPREAD         = 0.2;
    // Logger fields of a sample.
    private static final int FIELD_RUN                  = 0;
    private static final int FIELD_RUN_TIME             = 1;
    private static final int FIELD_BATTERY              = 2;
    private static final int FIELD_POWER                = 3;
    private static final int FIELD_POS                  = 4;
    private static final int FIELD_VEL                  = 5;

    /**
     * This enum specifies how the mechanism is controlled.
     */
    public enum MechanismType
    {
        Velocity,
        Position,
        Elevator,
        Arm
    }   //enum MechanismType

    /**
     * This class contains the characterization parameters. Create it with forVelocity, forPosition, forElevator or
     * forArm.
     */
    public static class Params
    {
        public final MechanismType mechanismType;
        public final double lowerPos;
        public final double upperPos;
        public final double horizontalPos;
        public boolean powerModel = false;
        public double maxPower = 1.0;
        public double runTimeout = DEF_RUN_TIMEOUT;
        public Double maxPosError = null;
        public double maxControlEffort = DEF_MAX_CONTROL_EFFORT;
        public double controlPeriod = DEF_CONTROL_PERIOD;
        public double profileHeadroom = DEF_PROFILE_HEADROOM;
        public double profileVelocityRatio = DEF_PROFILE_VEL_RATIO;

        /**
         * Constructor: Creates an instance of the object.
         *
         * @param mechanismType specifies the mechanism type.
         * @param lowerPos specifies the lower end of the travel range (not used by a velocity mechanism).
         * @param upperPos specifies the upper end of the travel range (not used by a velocity mechanism).
         * @param horizontalPos specifies the position where an arm is horizontal (arm only).
         * @throws IllegalArgumentException if a mechanism with a travel range has lowerPos not less than upperPos.
         */
        private Params(MechanismType mechanismType, double lowerPos, double upperPos, double horizontalPos)
        {
            if (mechanismType != MechanismType.Velocity && lowerPos >= upperPos)
            {
                throw new IllegalArgumentException("lowerPos must be less than upperPos.");
            }

            this.mechanismType = mechanismType;
            this.lowerPos = lowerPos;
            this.upperPos = upperPos;
            this.horizontalPos = horizontalPos;
        }   //Params

        /**
         * This method creates the parameters of a velocity mechanism (e.g. a flywheel). It must be free to spin in
         * both directions.
         *
         * @return parameters.
         */
        public static Params forVelocity()
        {
            return new Params(MechanismType.Velocity, 0.0, 0.0, 0.0);
        }   //forVelocity

        /**
         * This method creates the parameters of a position mechanism (e.g. a turret). The runs stay within the travel
         * range, usually the soft limits of the mechanism.
         *
         * @param lowerPos specifies the lower end of the travel range in the motor's scaled units.
         * @param upperPos specifies the upper end of the travel range in the motor's scaled units.
         * @return parameters.
         * @throws IllegalArgumentException if lowerPos is not less than upperPos.
         */
        public static Params forPosition(double lowerPos, double upperPos)
        {
            return new Params(MechanismType.Position, lowerPos, upperPos, 0.0);
        }   //forPosition

        /**
         * This method creates the parameters of an elevator (a constant gravity load, e.g. a lift or a telescope arm
         * extension). The runs stay within the travel range, usually the soft limits; positive is up.
         *
         * @param lowerPos specifies the lower end of the travel range in the motor's scaled units.
         * @param upperPos specifies the upper end of the travel range in the motor's scaled units.
         * @return parameters.
         * @throws IllegalArgumentException if lowerPos is not less than upperPos.
         */
        public static Params forElevator(double lowerPos, double upperPos)
        {
            return new Params(MechanismType.Elevator, lowerPos, upperPos, 0.0);
        }   //forElevator

        /**
         * This method creates the parameters of an arm (a gravity load that changes with the angle). The runs stay
         * within the travel range, usually the soft limits; positive raises the arm from the lower end.
         *
         * @param lowerPos specifies the lower end of the travel range in degrees (the motor's scaled units must be
         *        degrees).
         * @param upperPos specifies the upper end of the travel range in degrees.
         * @param horizontalPos specifies the motor position in degrees where the arm is horizontal (gravity load
         *        largest).
         * @return parameters.
         * @throws IllegalArgumentException if lowerPos is not less than upperPos.
         */
        public static Params forArm(double lowerPos, double upperPos, double horizontalPos)
        {
            return new Params(MechanismType.Arm, lowerPos, upperPos, horizontalPos);
        }   //forArm

        /**
         * This method returns the parameters in string form.
         *
         * @return parameters in string form.
         */
        @Override
        public String toString()
        {
            return String.format(
                Locale.US,
                "type=%s, range=[%.2f, %.2f], horizontalPos=%.2f, powerModel=%s, maxPower=%.2f, runTimeout=%.1f, " +
                "maxPosError=%s, maxControlEffort=%.1f, controlPeriod=%.3f",
                mechanismType, lowerPos, upperPos, horizontalPos, powerModel, maxPower, runTimeout, maxPosError,
                maxControlEffort, controlPeriod);
        }   //toString

        /**
         * This method checks if the mechanism runs between the ends of a travel range (position, elevator, arm).
         *
         * @return true if it has a travel range, false for a velocity mechanism.
         */
        public boolean hasTravelRange()
        {
            return mechanismType != MechanismType.Velocity;
        }   //hasTravelRange

        /**
         * This method checks if the mechanism carries a gravity load (elevator, arm).
         *
         * @return true if it has a gravity load, false otherwise.
         */
        public boolean hasGravity()
        {
            return mechanismType == MechanismType.Elevator || mechanismType == MechanismType.Arm;
        }   //hasGravity

        /**
         * This method returns the gravity factor g at a position: the model's gravity term is kG*g. Teamcode can use
         * it to apply the fitted kG (e.g. in TrcMotor.setPositionPidPowerComp).
         *
         * @param position specifies the mechanism position in the motor's scaled units (degrees for an arm).
         * @return 1 for an elevator, cos(position - horizontalPos) for an arm, 0 for a mechanism without gravity.
         */
        public double getGravity(double position)
        {
            return mechanismType == MechanismType.Elevator? 1.0:
                   mechanismType == MechanismType.Arm? Math.cos(Math.toRadians(position - horizontalPos)): 0.0;
        }   //getGravity

        /**
         * This method sets whether the motor's power is a command to its own controller (e.g. a CR servo, whose
         * electronics run it from a regulated supply) rather than a voltage. The fit then uses power in place of
         * volts, the gains come out in power units, and the PID must not use voltage gain.
         *
         * @param powerModel specifies true if the power is not a voltage, false otherwise.
         * @return this object for chaining.
         */
        public Params setPowerModel(boolean powerModel)
        {
            this.powerModel = powerModel;
            return this;
        }   //setPowerModel

        /**
         * This method sets the maximum power the test applies, for a mechanism that must not run at full power
         * (e.g. a turret with a power limit). A velocity mechanism's quasistatic run ends when it reaches it.
         *
         * @param maxPower specifies the maximum power (range 0.0 to 1.0).
         * @return this object for chaining.
         */
        public Params setMaxPower(double maxPower)
        {
            this.maxPower = maxPower;
            return this;
        }   //setMaxPower

        /**
         * This method sets the run timeout: a run that hasn't ended by then is stopped.
         *
         * @param runTimeout specifies the run timeout in seconds.
         * @return this object for chaining.
         */
        public Params setRunTimeout(double runTimeout)
        {
            this.runTimeout = runTimeout;
            return this;
        }   //setRunTimeout

        /**
         * This method sets the LQR parameters (see TrcMotorModel.velocityKp and positionGains).
         *
         * @param maxPosError specifies the position error considered large in scaled units, null for the motor's
         *        position PID tolerance (position mechanism only).
         * @param maxControlEffort specifies the correction considered large in volts (DEF_MAX_CONTROL_EFFORT).
         * @param controlPeriod specifies the control loop period in seconds (DEF_CONTROL_PERIOD).
         * @return this object for chaining.
         */
        public Params setLqrParams(Double maxPosError, double maxControlEffort, double controlPeriod)
        {
            this.maxPosError = maxPosError;
            this.maxControlEffort = maxControlEffort;
            this.controlPeriod = controlPeriod;
            return this;
        }   //setLqrParams

        /**
         * This method sets the parameters of the motion profile limits (see TrcMotorModel.profileLimits; position
         * mechanisms only).
         *
         * @param headroom specifies the part of the maximum effort (maxPower) the profile may use
         *        (DEF_PROFILE_HEADROOM).
         * @param velocityRatio specifies the part of that effort, after friction and gravity, that goes to the
         *        velocity (DEF_PROFILE_VEL_RATIO).
         * @return this object for chaining.
         */
        public Params setProfileParams(double headroom, double velocityRatio)
        {
            this.profileHeadroom = headroom;
            this.profileVelocityRatio = velocityRatio;
            return this;
        }   //setProfileParams

        /**
         * This method returns the range of the gravity factor g over the travel range (see getGravity).
         *
         * @return {smallest g, largest g}: {1, 1} for an elevator, the cos range for an arm, {0, 0} otherwise.
         */
        public double[] getGravityRange()
        {
            double[] range = {0.0, 0.0};

            if (mechanismType == MechanismType.Elevator)
            {
                range[0] = range[1] = 1.0;
            }
            else if (mechanismType == MechanismType.Arm)
            {
                // cos is largest at horizontal and smallest at the opposite horizontal; elsewhere at the ends.
                double gLower = getGravity(lowerPos);
                double gUpper = getGravity(upperPos);
                range[0] = Math.min(gLower, gUpper);
                range[1] = Math.max(gLower, gUpper);
                for (int k = -1; k <= 1; k++)
                {
                    if (isInRange(horizontalPos + 360.0*k)) range[1] = 1.0;
                    if (isInRange(horizontalPos + 180.0 + 360.0*k)) range[0] = -1.0;
                }
            }

            return range;
        }   //getGravityRange

        /**
         * This method checks if a position is within the travel range.
         *
         * @param position specifies the position.
         * @return true if it is within the travel range, false otherwise.
         */
        private boolean isInRange(double position)
        {
            return position >= Math.min(lowerPos, upperPos) && position <= Math.max(lowerPos, upperPos);
        }   //isInRange

    }   //class Params

    /**
     * This class describes a run: quasistatic or dynamic, and the direction.
     */
    private static class Run
    {
        final boolean dynamic;
        final double direction;

        /**
         * Constructor: Creates an instance of the object.
         *
         * @param dynamic specifies true for a voltage step, false for a voltage ramp.
         * @param direction specifies 1.0 for forward, -1.0 for backward.
         */
        Run(boolean dynamic, double direction)
        {
            this.dynamic = dynamic;
            this.direction = direction;
        }   //Run

        /**
         * This method returns the run in string form.
         *
         * @return run in string form.
         */
        @Override
        public String toString()
        {
            return (dynamic? "Dynamic": "Quasistatic") + (direction > 0.0? "+": "-");
        }   //toString

    }   //class Run

    private enum State
    {
        START,          //Find the hold voltage (gravity), move to the lower end (travel range), else rest.
        FIND_HOLD_UP,   //Ramp the voltage up until the mechanism starts rising.
        FIND_HOLD_DOWN, //Ramp the voltage down until it starts falling, work out the hold estimate, go to the start.
        MOVE_TO_START,  //Move slowly to the lower end of the travel, then rest.
        REST,           //Wait until the mechanism has stopped, then go on to nextState.
        START_RUN,      //Start a run.
        RUN,            //Drive the run until it ends, then rest.
        FIT             //Stop recording, fit the model, write the results and finish.
    }   //enum State

    private static final Run[] runs =
        {new Run(false, 1.0), new Run(false, -1.0), new Run(true, 1.0), new Run(true, -1.0)};
    private final TrcDashboard dashboard = TrcDashboard.getInstance();
    private final TrcMotor motor;
    private final TrcBufferLogger.Column[] logColumns;
    private final TrcStateMachine<State> sm;
    private Params params = null;
    private TrcBufferLogger logger = null;
    private double loggerRunTimeout = 0.0;
    private int runIndex = 0;
    private State nextState = null;
    private double stateStartTime = 0.0;
    private double batteryReadTime = 0.0;
    private double stepVoltage = DEF_STEP_VOLTAGE;
    private double topSpeed = 0.0;
    private double plateauTime = 0.0;
    private double plateauSpeed = 0.0;
    private Double restingVoltage = null;
    // Gravity: estimated kG of the hold voltage (in volts), the hold search, and the position a rest holds.
    private double holdKg = 0.0;
    private double holdStartPos = 0.0;
    private double holdUpVoltage = 0.0;
    private double holdUpGravity = 0.0;
    private double holdMaxPos = 0.0;
    private double restTarget = 0.0;
    // Sums for a straight line fit of u = kS + kV*speed over the quasistatic runs, to size the position step.
    private int quasiCount = 0;
    private double quasiSumV = 0.0;
    private double quasiSumU = 0.0;
    private double quasiSumVV = 0.0;
    private double quasiSumVU = 0.0;
    // Read by the logger on the IO thread. sampleRun is the index of the run being driven, -1 between runs.
    private volatile int sampleRun = -1;
    private volatile double runStartTime = 0.0;
    private volatile double batteryVoltage = 0.0;
    // Results.
    private Fit fit = null;
    private Double velocityKp = null;
    private PositionGains positionGains = null;
    private TrcMotorModel.ProfileLimits profileLimits = null;

    /**
     * Constructor: Creates an instance of the object. Call setParams before start. Create it once (e.g. at init) and
     * call setParams again to run it with other parameters.
     *
     * @param instanceName specifies the instance name.
     * @param motor specifies the motor of the mechanism to characterize (the one its followers follow, if any).
     */
    public CmdMechanismCharacterization(String instanceName, TrcMotor motor)
    {
        super(instanceName);
        this.motor = motor;

        TrcBufferLogger.Column[] columns = new TrcBufferLogger.Column[FIELD_VEL + 1];
        columns[FIELD_RUN] = new TrcBufferLogger.Column("run", "%.0f", () -> sampleRun);
        columns[FIELD_RUN_TIME] = new TrcBufferLogger.Column(
            "runTime", "%.3f", () -> TrcTimer.getCurrentTime() - runStartTime);
        columns[FIELD_BATTERY] = new TrcBufferLogger.Column("battery", "%.2f", () -> batteryVoltage);
        columns[FIELD_POWER] = new TrcBufferLogger.Column(motor.getName() + ".power", "%.3f", motor::getPower);
        columns[FIELD_POS] = new TrcBufferLogger.Column(motor.getName() + ".pos", "%.3f", motor::getPosition);
        columns[FIELD_VEL] = new TrcBufferLogger.Column(motor.getName() + ".vel", "%.3f", motor::getVelocity);
        this.logColumns = columns;
        this.sm = new TrcStateMachine<>(instanceName);
    }   //CmdMechanismCharacterization

    /**
     * This method sets the characterization parameters for the next start. Call it at init time where possible: when
     * the run timeout changes, it allocates a new sample buffer.
     *
     * @param params specifies the characterization parameters.
     * @throws IllegalStateException if the characterization is running.
     */
    public void setParams(Params params)
    {
        if (isActive())
        {
            throw new IllegalStateException(instanceName + ": can't change the parameters while running.");
        }

        this.params = params;
        if (logger == null || params.runTimeout != loggerRunTimeout)
        {
            // A buffer big enough for all the runs and the move to the start at their timeout, plus the rests.
            logger = TrcBufferLogger.createByDuration(
                instanceName, (runs.length + 1)*(params.runTimeout + STILL_TIMEOUT), logColumns);
            loggerRunTimeout = params.runTimeout;
        }
    }   //setParams

    /**
     * This method returns the results in string form.
     *
     * @return results in string form.
     */
    @Override
    public String toString()
    {
        return "fit=(" + fit + "), velocityKp=" + velocityKp + ", positionGains=(" + positionGains + ")";
    }   //toString

    //
    // Implements the TrcCommand abstract methods.
    //

    /**
     * This method is called by start to set up the characterization to run from the beginning. It needs the battery
     * voltage, so the platform must have registered it with TrcRobot.setBatteryVoltageSupplier.
     *
     * @throws IllegalStateException if setParams was not called, or the platform does not provide the battery
     *         voltage.
     */
    @Override
    protected void startCommand()
    {
        Double voltage = TrcRobot.getBatteryVoltage();

        if (params == null)
        {
            throw new IllegalStateException(instanceName + ": setParams must be called before start.");
        }
        else if (voltage == null)
        {
            throw new IllegalStateException(instanceName + ": the platform does not provide the battery voltage.");
        }

        batteryVoltage = voltage;
        batteryReadTime = TrcTimer.getCurrentTime();
        restingVoltage = null;
        holdKg = 0.0;
        fit = null;
        velocityKp = null;
        positionGains = null;
        profileLimits = null;
        stepVoltage = DEF_STEP_VOLTAGE;
        topSpeed = 0.0;
        quasiCount = 0;
        quasiSumV = quasiSumU = quasiSumVV = quasiSumVU = 0.0;
        // The test drives the motor by power: stop any PID control first.
        motor.cancel();
        runIndex = 0;
        sampleRun = -1;
        tracer.traceInfo(instanceName, "Start: motor=%s, params=(%s)", motor.getName(), params);
        logger.start();
        sm.start(State.START);
    }   //startCommand

    /**
     * This method is called when the characterization is completed or canceled. When canceled, it stops the motor and
     * discards the samples.
     *
     * @param completed specifies true if the command completed, false if it was canceled.
     */
    @Override
    protected void stopCommand(boolean completed)
    {
        if (sm.isEnabled())
        {
            stopMotor();
            tracer.traceInfo(instanceName, "Canceled in %s.", sm.getState());
            sm.stop();
        }
    }   //stopCommand

    /**
     * This method is called periodically on the main robot thread to run the characterization.
     *
     * @param elapsedTime specifies the elapsed time in seconds since the start of the robot mode.
     * @return true if the characterization is done, false otherwise.
     */
    @Override
    protected boolean runCmdTask(double elapsedTime)
    {
        double currTime = TrcTimer.getCurrentTime();

        if (sm.isEnabled() && currTime - batteryReadTime >= BATTERY_READ_INTERVAL)
        {
            Double voltage = TrcRobot.getBatteryVoltage();
            // Keep the last reading if this one is missing or dead (e.g. 0 V would blow up the division).
            if (voltage != null && voltage > 1.0) batteryVoltage = voltage;
            batteryReadTime = currTime;
        }

        State state = sm.checkReadyAndGetState();

        if (state != null)
        {
            double position = motor.getPosition();
            double velocity = motor.getVelocity();

            switch (state)
            {
                case START:
                    if (params.hasGravity())
                    {
                        // Find the hold voltage first, starting where the mechanism is (usually resting low).
                        holdStartPos = position;
                        stateStartTime = currTime;
                        sm.setState(State.FIND_HOLD_UP);
                    }
                    else
                    {
                        goToStart(currTime, position);
                    }
                    break;

                case FIND_HOLD_UP:
                    // Ramp up until the mechanism has risen MOTION_RATIO of the travel: u_up = kG*g + kS there. A
                    // mechanism resting below its travel range (e.g. an arm hanging down, with almost no gravity
                    // load) keeps rising to the lower end first, so the load is measured where it matters.
                    double upVoltage = RAMP_RATE*(currTime - stateStartTime);
                    if (position - holdStartPos >= getMotionDistance() && position >= params.lowerPos)
                    {
                        holdUpVoltage = upVoltage;
                        holdUpGravity = params.getGravity(position);
                        holdMaxPos = position;
                        stateStartTime = currTime;
                        tracer.traceInfo(
                            instanceName, "Hold search: rising at %.2f V (pos=%.2f, g=%.3f).",
                            upVoltage, position, holdUpGravity);
                        sm.setState(State.FIND_HOLD_DOWN);
                    }
                    else if (toPower(upVoltage) >= params.maxPower || position >= params.upperPos - getStopMargin() ||
                             currTime - stateStartTime >= params.runTimeout)
                    {
                        tracer.traceWarn(
                            instanceName, "Hold search: no rise up to %.2f V (pos=%.2f): no hold voltage, the " +
                            "rests rely on the position correction only.", upVoltage, position);
                        goToStart(currTime, position);
                    }
                    else
                    {
                        motor.setPower(toSignedPower(upVoltage));
                    }
                    break;

                case FIND_HOLD_DOWN:
                    // Ramp down from u_up until the mechanism has fallen MOTION_RATIO of the travel from the highest
                    // point it reached: u_down = kG*g - kS there. Adding the two cancels kS.
                    double downVoltage = holdUpVoltage - RAMP_RATE*(currTime - stateStartTime);
                    holdMaxPos = Math.max(holdMaxPos, position);
                    if (holdMaxPos - position >= getMotionDistance())
                    {
                        double gravitySum = holdUpGravity + params.getGravity(position);
                        if (gravitySum >= MIN_HOLD_GRAVITY)
                        {
                            holdKg = (holdUpVoltage + downVoltage)/gravitySum;
                            tracer.traceInfo(
                                instanceName, "Hold search: falling at %.2f V (pos=%.2f): estimated kG=%.2f V.",
                                downVoltage, position, holdKg);
                        }
                        else
                        {
                            tracer.traceWarn(
                                instanceName, "Hold search: too little gravity load where it was measured " +
                                "(g_up + g_down=%.3f): no hold voltage.", gravitySum);
                        }
                        goToStart(currTime, position);
                    }
                    else if (position >= params.upperPos - getStopMargin() ||
                             currTime - stateStartTime >= params.runTimeout)
                    {
                        // No fall seen: kS can't be separated, so u_up/g is the estimate (too high by kS/g).
                        holdKg = holdUpGravity >= MIN_HOLD_GRAVITY/2.0? holdUpVoltage/holdUpGravity: 0.0;
                        tracer.traceWarn(
                            instanceName, "Hold search: no fall before the upper end or the timeout (pos=%.2f): " +
                            "estimated kG=%.2f V from the rise only.", position, holdKg);
                        goToStart(currTime, position);
                    }
                    else
                    {
                        motor.setPower(toSignedPower(downVoltage));
                    }
                    break;

                case MOVE_TO_START:
                    // Move slowly down to the lower end of the travel (or until the run timeout), then rest.
                    if (position <= params.lowerPos + getStopMargin() || currTime - stateStartTime >= params.runTimeout)
                    {
                        motor.setPower(toSignedPower(getHoldVoltage(position)));
                        tracer.traceInfo(
                            instanceName, "Moved to start: pos=%.2f in %.1f s.", position, currTime - stateStartTime);
                        rest(currTime, position, State.START_RUN);
                    }
                    else
                    {
                        motor.setPower(toSignedPower(getHoldVoltage(position) - MOVE_TO_START_VOLTAGE));
                    }
                    break;

                case REST:
                    // Rest at least REST_TIME and until the mechanism has stopped (at most STILL_TIMEOUT). Before the
                    // first run there is no top speed yet: REST_TIME only. With gravity, hold the mechanism where the
                    // rest started.
                    double restTime = currTime - stateStartTime;
                    if (params.hasGravity())
                    {
                        motor.setPower(toSignedPower(getRestVoltage(position)));
                    }
                    if (restTime >= REST_TIME &&
                        (topSpeed == 0.0 || Math.abs(velocity) <= STILL_VELOCITY_RATIO*topSpeed ||
                         restTime >= STILL_TIMEOUT))
                    {
                        if (restTime >= STILL_TIMEOUT)
                        {
                            tracer.traceWarn(
                                instanceName, "Still moving after %.1f s (vel=%.2f).", restTime, velocity);
                        }
                        sm.setState(nextState);
                    }
                    break;

                case START_RUN:
                    if (restingVoltage == null)
                    {
                        restingVoltage = batteryVoltage;
                    }

                    if (runs[runIndex].dynamic && params.hasTravelRange())
                    {
                        stepVoltage = computePositionStepVoltage();
                    }
                    runStartTime = currTime;
                    plateauTime = currTime;
                    plateauSpeed = 0.0;
                    sampleRun = runIndex;
                    sm.setState(State.RUN);
                    //
                    // Intentionally falling through to RUN.
                    //
                case RUN:
                    Run run = runs[runIndex];
                    double runTime = currTime - runStartTime;
                    double voltage = run.dynamic? stepVoltage: RAMP_RATE*runTime;
                    double speed = Math.abs(velocity);
                    boolean done;

                    // With gravity, the run voltage comes on top of the hold voltage.
                    double holdVoltage = getHoldVoltage(position);
                    motor.setPower(toSignedPower(holdVoltage + voltage*run.direction));
                    topSpeed = Math.max(topSpeed, speed);
                    if (!run.dynamic && speed > 0.0)
                    {
                        // The voltage beyond the hold voltage is what moves the mechanism.
                        addQuasistaticSample(speed, Math.abs(motor.getPower()*getUScale() - toU(holdVoltage)));
                    }

                    if (params.hasTravelRange())
                    {
                        // Stop early enough to stop inside the travel range.
                        double travelLeft =
                            run.direction > 0.0? params.upperPos - position: position - params.lowerPos;
                        done = travelLeft <= speed*STOP_TIME + getStopMargin();
                    }
                    else if (run.dynamic)
                    {
                        // The speed has stopped rising.
                        done = false;
                        if (currTime - plateauTime >= PLATEAU_TIME)
                        {
                            done = speed > 0.0 && Math.abs(speed - plateauSpeed) <= PLATEAU_RATIO*speed;
                            plateauSpeed = speed;
                            plateauTime = currTime;
                        }
                    }
                    else
                    {
                        done = voltage >= QUASISTATIC_MAX_VOLTAGE || toPower(voltage) >= params.maxPower;
                    }

                    if (done || runTime >= params.runTimeout)
                    {
                        // Stop (with gravity: hold, the rest does that from the next loop).
                        motor.setPower(toSignedPower(holdVoltage));
                        sampleRun = -1;
                        if (done)
                        {
                            tracer.traceInfo(
                                instanceName, "%s done: %.1f s, pos=%.2f, speed=%.2f.", run, runTime, position, speed);
                        }
                        else
                        {
                            tracer.traceWarn(
                                instanceName, "%s timed out after %.1f s (pos=%.2f, speed=%.2f).",
                                run, runTime, position, speed);
                        }
                        rest(currTime, position, ++runIndex < runs.length? State.START_RUN: State.FIT);
                    }
                    break;

                case FIT:
                default:
                    // The mechanism has stopped: fit the model, write the results to the trace log and the samples to
                    // a CSV file, and finish. Writing the CSV file can hold up the loop for a second or two, which is
                    // fine here since nothing is moving. The watchdog of this thread is paused meanwhile, and the
                    // heartbeat sent afterwards resumes it.
                    TrcWatchdogMgr.Watchdog watchdog = TrcWatchdogMgr.getWatchdog();

                    stopMotor();
                    if (watchdog != null) watchdog.pauseWatch();
                    fitAndReport();
                    if (watchdog != null) watchdog.sendHeartBeat();
                    sm.stop();
                    break;
            }
        }

        return !sm.isEnabled();
    }   //runCmdTask

    /**
     * This method moves a mechanism with a travel range to the lower end if it isn't there yet, else starts the rest
     * before the first run.
     *
     * @param currTime specifies the current time in seconds.
     * @param position specifies the current position.
     */
    private void goToStart(double currTime, double position)
    {
        if (params.hasTravelRange() && position > params.lowerPos + getStopMargin())
        {
            stateStartTime = currTime;
            sm.setState(State.MOVE_TO_START);
        }
        else
        {
            rest(currTime, position, State.START_RUN);
        }
    }   //goToStart

    /**
     * This method starts a rest: the mechanism stops (with gravity: holds where it is) and the state machine waits in
     * REST before going on.
     *
     * @param currTime specifies the current time in seconds.
     * @param position specifies the current position, where a mechanism with gravity is held during the rest.
     * @param next specifies the state after the rest.
     */
    private void rest(double currTime, double position, State next)
    {
        stateStartTime = currTime;
        restTarget = position;
        nextState = next;
        sm.setState(State.REST);
    }   //rest

    /**
     * This method returns the voltage that holds a mechanism with gravity up at a position: the estimated kG times g.
     *
     * @param position specifies the position.
     * @return hold voltage in volts, 0 without gravity.
     */
    private double getHoldVoltage(double position)
    {
        return holdKg*params.getGravity(position);
    }   //getHoldVoltage

    /**
     * This method returns the voltage of a rest of a mechanism with gravity: the hold voltage plus a gentle
     * proportional correction toward the position where the rest started (HOLD_CORRECTION_VOLTAGE at an error of
     * HOLD_CORRECTION_RATIO of the travel), which also covers an inexact hold estimate.
     *
     * @param position specifies the current position.
     * @return rest voltage in volts.
     */
    private double getRestVoltage(double position)
    {
        double correctionGain = HOLD_CORRECTION_VOLTAGE/(HOLD_CORRECTION_RATIO*(params.upperPos - params.lowerPos));

        return getHoldVoltage(position) + correctionGain*(restTarget - position);
    }   //getRestVoltage

    /**
     * This method returns the scale from motor power to the model's u: the battery voltage, or 1.0 with the power
     * model.
     *
     * @return power to u scale.
     */
    private double getUScale()
    {
        return params.powerModel? 1.0: batteryVoltage;
    }   //getUScale

    /**
     * This method converts a voltage to motor power. With the power model, the voltage is taken relative to the
     * nominal battery voltage (e.g. 7 V is 7/12 power).
     *
     * @param voltage specifies the voltage in volts.
     * @return motor power (range 0.0 to Params.maxPower).
     */
    private double toPower(double voltage)
    {
        return TrcUtil.clipRange(
            voltage/(params.powerModel? TrcPidController.DEF_NOMINAL_VOLTAGE: batteryVoltage), 0.0, params.maxPower);
    }   //toPower

    /**
     * This method converts a signed voltage to motor power, as toPower but keeping the sign (e.g. for the hold
     * voltage plus a run voltage).
     *
     * @param voltage specifies the voltage in volts.
     * @return motor power (range -Params.maxPower to Params.maxPower).
     */
    private double toSignedPower(double voltage)
    {
        return Math.signum(voltage)*toPower(Math.abs(voltage));
    }   //toSignedPower

    /**
     * This method converts a voltage to the model's u units: volts, or power relative to the nominal battery voltage
     * with the power model.
     *
     * @param voltage specifies the voltage in volts.
     * @return voltage in u units.
     */
    private double toU(double voltage)
    {
        return params.powerModel? voltage/TrcPidController.DEF_NOMINAL_VOLTAGE: voltage;
    }   //toU

    /**
     * This method returns how far a mechanism with gravity must move for the hold search to see it start to rise or
     * fall: MOTION_RATIO of the travel range.
     *
     * @return motion distance in scaled units.
     */
    private double getMotionDistance()
    {
        return MOTION_RATIO*(params.upperPos - params.lowerPos);
    }   //getMotionDistance

    /**
     * This method returns the stop margin of a position mechanism: STOP_MARGIN_RATIO of the travel range.
     *
     * @return stop margin in scaled units.
     */
    private double getStopMargin()
    {
        return STOP_MARGIN_RATIO*(params.upperPos - params.lowerPos);
    }   //getStopMargin

    /**
     * This method adds a quasistatic sample to the straight line fit of u = kS + kV*speed.
     *
     * @param speed specifies the speed (absolute velocity).
     * @param u specifies the applied u (absolute).
     */
    private void addQuasistaticSample(double speed, double u)
    {
        quasiCount++;
        quasiSumV += speed;
        quasiSumU += u;
        quasiSumVV += speed*speed;
        quasiSumVU += speed*u;
    }   //addQuasistaticSample

    /**
     * This method works out the step voltage of a position mechanism from the quasistatic runs: the voltage whose
     * steady speed takes DYNAMIC_MIN_TIME to cross the usable travel, so the step still has room to accelerate, up to
     * DEF_STEP_VOLTAGE.
     *
     * @return step voltage in volts.
     */
    private double computePositionStepVoltage()
    {
        double denominator = quasiCount*quasiSumVV - quasiSumV*quasiSumV;
        double stepVolts = DEF_STEP_VOLTAGE/2.0;

        if (quasiCount >= 2 && denominator > 0.0)
        {
            double kV = (quasiCount*quasiSumVU - quasiSumV*quasiSumU)/denominator;
            double kS = (quasiSumU - kV*quasiSumV)/quasiCount;
            double travel = params.upperPos - params.lowerPos - 2.0*getStopMargin();

            if (kV > 0.0)
            {
                // kS and kV are in u units: convert the voltage back to volts.
                double stepU = Math.max(kS, 0.0) + kV*travel/DYNAMIC_MIN_TIME;
                stepVolts = params.powerModel? stepU*TrcPidController.DEF_NOMINAL_VOLTAGE: stepU;
            }
        }
        stepVolts = Math.min(stepVolts, DEF_STEP_VOLTAGE);
        tracer.traceInfo(instanceName, "Position step voltage: %.2f V.", stepVolts);

        return stepVolts;
    }   //computePositionStepVoltage

    /**
     * This method stops the motor and the recording.
     */
    private void stopMotor()
    {
        motor.setPower(0.0);
        sampleRun = -1;
        logger.stop();
    }   //stopMotor

    /**
     * This method fits the model to the recorded samples, computes the feedback gains, writes the results to the
     * trace log and the samples to a CSV file.
     */
    private void fitAndReport()
    {
        // With gravity, only the combined fit: in one direction sign(v) is constant like an elevator's g, so kS and
        // kG can't be told apart.
        boolean withGravity = params.hasGravity();
        FitAccumulator fwdAccum = withGravity? null: new FitAccumulator();
        FitAccumulator revAccum = withGravity? null: new FitAccumulator();
        FitAccumulator allAccum = new FitAccumulator(withGravity);
        double maxSpeed = 0.0;

        // Pass 1: top speed over the runs, for the low velocity threshold.
        for (int i = 0; i < logger.getSampleCount(); i++)
        {
            if (logger.getField(i, FIELD_RUN) >= 0)
            {
                maxSpeed = Math.max(maxSpeed, Math.abs(logger.getField(i, FIELD_VEL)));
            }
        }
        // Pass 2: add each usable sample to the fits (see TrcMotorModel.forEachWindowedSample for the acceleration).
        final double minSpeed = MIN_VELOCITY_RATIO*maxSpeed;
        TrcMotorModel.forEachWindowedSample(
            logger, FIELD_RUN, ACCEL_HALF_WINDOW,
            (i, lo, hi) ->
            {
                Run run = runs[(int) logger.getField(i, FIELD_RUN)];
                double power = logger.getField(i, FIELD_POWER);
                double velocity = logger.getField(i, FIELD_VEL);

                if (run.dynamic && logger.getField(i, FIELD_RUN_TIME) < STEP_SKIP_TIME ||
                    power == 0.0 || Math.abs(velocity) < minSpeed)
                {
                    return;
                }

                double acceleration =
                    (logger.getField(hi, FIELD_VEL) - logger.getField(lo, FIELD_VEL))/
                    (logger.getTimestamp(hi) - logger.getTimestamp(lo));
                double u = params.powerModel? power: power*logger.getField(i, FIELD_BATTERY);

                if (withGravity)
                {
                    allAccum.add(
                        velocity, acceleration, params.getGravity(logger.getField(i, FIELD_POS)), u);
                }
                else
                {
                    (run.direction > 0.0? fwdAccum: revAccum).add(velocity, acceleration, u);
                    allAccum.add(velocity, acceleration, u);
                }
            });

        Fit fwdFit = withGravity? null: fwdAccum.fit();
        Fit revFit = withGravity? null: revAccum.fit();
        double effort = toU(params.maxControlEffort);
        fit = allAccum.fit();
        if (params.mechanismType == MechanismType.Velocity)
        {
            velocityKp = TrcMotorModel.velocityKp(fit, VEL_ERROR_RATIO*maxSpeed, effort, params.controlPeriod);
        }
        else
        {
            positionGains = TrcMotorModel.positionGains(
                fit, getMaxPosError(), maxSpeed, effort, params.controlPeriod);
            // The profile may plan to use headroom of the run's maximum power (in volts: at the nominal voltage).
            double[] gravityRange = params.getGravityRange();
            profileLimits = TrcMotorModel.profileLimits(
                fit, params.profileHeadroom*toU(params.maxPower*TrcPidController.DEF_NOMINAL_VOLTAGE),
                gravityRange[0], gravityRange[1], params.profileVelocityRatio);
        }

        report(fwdFit, revFit, maxSpeed);
        writeCsv();
    }   //fitAndReport

    /**
     * This method returns the position error considered large for the position LQR: Params.maxPosError, else the
     * motor's position PID tolerance, else POS_ERROR_RATIO of the travel range.
     *
     * @return max position error in scaled units.
     */
    private double getMaxPosError()
    {
        TrcMotor.PidParams pidParams = motor.getPositionPidParameters();

        return params.maxPosError != null? params.maxPosError:
               pidParams != null && pidParams.pidTolerance > 0.0? pidParams.pidTolerance:
               POS_ERROR_RATIO*(params.upperPos - params.lowerPos);
    }   //getMaxPosError

    /**
     * This method writes the results to the trace log, with warnings for poor fits and for directions whose gains
     * differ.
     *
     * @param fwdFit specifies the fit of the forward runs.
     * @param revFit specifies the fit of the backward runs.
     * @param maxSpeed specifies the top speed over the runs.
     */
    private void report(Fit fwdFit, Fit revFit, double maxSpeed)
    {
        String unit = params.powerModel? "power": "V";

        tracer.traceInfo(
            instanceName, "Battery resting=%s V, top speed=%.2f, u in %s.",
            restingVoltage != null? String.format(Locale.US, "%.2f", restingVoltage): "n/a", maxSpeed, unit);
        if (params.hasGravity())
        {
            tracer.traceInfo(
                instanceName, "Gravity: hold estimate kG=%.3f %s; forward and backward fits skipped (kS and kG can't " +
                "be told apart in one direction).", toU(holdKg), unit);
        }
        else
        {
            tracer.traceInfo(instanceName, "Forward: %s", fwdFit);
            tracer.traceInfo(instanceName, "Backward: %s", revFit);
        }
        if (fwdFit != null && revFit != null && (differs(fwdFit.kS, revFit.kS) || differs(fwdFit.kV, revFit.kV)))
        {
            tracer.traceWarn(
                instanceName, "Forward and backward kS or kV differ by more than %.0f%% (check friction, gravity, " +
                "binding in one direction).", MAX_GAIN_SPREAD*100.0);
        }
        tracer.traceInfo(instanceName, "Recommended (both directions): %s", fit);
        if (fit == null)
        {
            tracer.traceWarn(instanceName, "No fit (too few samples or no acceleration data).");
        }
        else if (fit.rSquared < MIN_R_SQUARED || fit.kV <= 0.0 || fit.kA < 0.0)
        {
            tracer.traceWarn(
                instanceName, "Poor fit (R2 < %.1f, kV <= 0 or kA < 0): check the motor direction, the encoder, " +
                "backlash and binding.", MIN_R_SQUARED);
        }

        if (params.mechanismType == MechanismType.Velocity)
        {
            tracer.traceInfo(
                instanceName, "Velocity kP=%s %s per unit/s (LQR: maxVelError=%.2f, maxControlEffort=%.2f %s).",
                velocityKp, unit, VEL_ERROR_RATIO*maxSpeed, toU(params.maxControlEffort), unit);
        }
        else
        {
            tracer.traceInfo(
                instanceName, "Position gains (%s per unit): %s (LQR: maxPosError=%.2f, maxVelError=%.2f, " +
                "maxControlEffort=%.2f %s).",
                unit, positionGains, getMaxPosError(), maxSpeed, toU(params.maxControlEffort), unit);
        }
        if (params.hasTravelRange())
        {
            tracer.traceInfo(
                instanceName, "Motion profile limits (headroom=%.2f, velRatio=%.2f): %s",
                params.profileHeadroom, params.profileVelocityRatio, profileLimits);
            if (profileLimits != null &&
                Math.max(profileLimits.maxVelocity, profileLimits.negMaxVelocity) > maxSpeed)
            {
                tracer.traceWarn(
                    instanceName, "Profile max velocity is above the top speed of the runs (%.2f): extrapolated, " +
                    "check it on the mechanism.", maxSpeed);
            }
        }
        if (params.hasGravity() && fit != null)
        {
            tracer.traceInfo(
                instanceName, "Gravity compensation: kG=%.3f %s times %s.",
                fit.kG, unit, params.mechanismType == MechanismType.Arm?
                    String.format(Locale.US, "cos(pos - %.2f)", params.horizontalPos): "1");
        }
        tracer.traceInfo(
            instanceName, "Use with PidParams.setVoltageGainEnabled(%s).", params.powerModel? "false": "true");
    }   //report

    /**
     * This method checks if a value differs from a reference by more than MAX_GAIN_SPREAD.
     *
     * @param value specifies the value.
     * @param reference specifies the reference.
     * @return true if it differs by more than MAX_GAIN_SPREAD, false otherwise.
     */
    private static boolean differs(double value, double reference)
    {
        return Math.abs(value - reference) > MAX_GAIN_SPREAD*Math.abs(reference);
    }   //differs

    /**
     * This method writes the samples to a CSV file in the trace log folder.
     */
    private void writeCsv()
    {
        String traceLogName = TrcDbgTrace.getTraceLogName();

        if (traceLogName == null)
        {
            tracer.traceWarn(instanceName, "Samples not saved: no trace log is open.");
        }
        else
        {
            String filePath =
                new File(traceLogName).getParent() + File.separator + TrcTimer.getEpochTimeString() + "_" +
                instanceName + ".csv";

            if (logger.dumpCsv(filePath))
            {
                tracer.traceInfo(instanceName, "Samples written to %s, runs=%s", filePath, Arrays.toString(runs));
            }
            else
            {
                tracer.traceWarn(instanceName, "Failed to write %s.", filePath);
            }
        }
    }   //writeCsv

    /**
     * This method displays the characterization status on the dashboard (3 lines).
     *
     * @param lineNum specifies the first dashboard line to use.
     * @return next available dashboard line.
     */
    public int displayStatus(int lineNum)
    {
        dashboard.displayPrintf(
            lineNum++, "MotorChar: %s %s, battery=%.2f V", sm.isEnabled()? sm.getState(): "Stopped",
            runIndex < runs.length? (runIndex + 1) + "/" + runs.length + " " + runs[runIndex]: "", batteryVoltage);
        dashboard.displayPrintf(
            lineNum++, "Fit: %s", fit != null?
                String.format(
                    Locale.US, "kS=%.4f kV=%.5f kA=%.5f kG=%.4f R2=%.3f", fit.kS, fit.kV, fit.kA, fit.kG,
                    fit.rSquared):
                "n/a");
        dashboard.displayPrintf(
            lineNum++, "Gains: %s",
            velocityKp != null? String.format(Locale.US, "kP=%.5f", velocityKp):
            positionGains != null? positionGains.toString(): "n/a");

        return lineNum;
    }   //displayStatus

    /**
     * This method returns the model fit of both directions, the recommended feedforward gains.
     *
     * @return fit, null if not available.
     */
    public Fit getFit()
    {
        return fit;
    }   //getFit

    /**
     * This method checks if the last characterization gave a result good enough to try: a fit with R2 of at least
     * MIN_R_SQUARED, kV > 0, kA >= 0, and the feedback gains.
     *
     * @return true if the result is usable, false otherwise (also while running or after a cancel).
     */
    public boolean hasUsableResult()
    {
        return fit != null && fit.rSquared >= MIN_R_SQUARED && fit.kV > 0.0 && fit.kA >= 0.0 &&
               (velocityKp != null || positionGains != null);
    }   //hasUsableResult

    /**
     * This method returns the velocity PID kP computed with LQR (velocity mechanism).
     *
     * @return kP in volts (or power) per unit per second, null if not available.
     */
    public Double getVelocityKp()
    {
        return velocityKp;
    }   //getVelocityKp

    /**
     * This method returns the position PID kP and kD computed with LQR (position mechanism).
     *
     * @return position gains, null if not available.
     */
    public PositionGains getPositionGains()
    {
        return positionGains;
    }   //getPositionGains

    /**
     * This method returns the motion profile limits computed from the fit (position mechanism, see
     * TrcMotorModel.profileLimits and Params.setProfileParams).
     *
     * @return profile limits, null if not available.
     */
    public TrcMotorModel.ProfileLimits getProfileLimits()
    {
        return profileLimits;
    }   //getProfileLimits

}   //class CmdMechanismCharacterization
