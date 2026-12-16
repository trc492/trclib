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

import trclib.dataprocessor.TrcUtil;
import trclib.drivebase.TrcDriveBase;
import trclib.drivebase.TrcMecanumDrive;
import trclib.driverio.TrcDashboard;
import trclib.motor.TrcMotor;
import trclib.robotcore.TrcBufferLogger;
import trclib.robotcore.TrcCommand;
import trclib.robotcore.TrcDbgTrace;
import trclib.robotcore.TrcEvent;
import trclib.robotcore.TrcRobot;
import trclib.robotcore.TrcStateMachine;
import trclib.robotcore.TrcWatchdogMgr;
import trclib.timer.TrcTimer;

/**
 * This class implements a drive base characterization command. It finds the drive velocity control gains of a drive
 * base by driving the robot by itself and measuring how its wheels respond.
 * <p>
 * The wheel model: to turn a wheel at velocity v (inches per second) while accelerating at a (inches per second
 * squared), the motor needs V = kS*sign(v) + kV*v + kA*a volts. kS is the voltage it takes to overcome friction and
 * start moving, kV is the extra voltage per inch per second of speed, and kA is the extra voltage per inch per
 * second squared of acceleration. These are the feedforward gains of drive velocity control (in volts).
 * </p>
 * <p>
 * Test sequence:
 * <ul>
 *   <li>Three tests, each a different load on the wheels: Straight (forward and backward), Turn (in place, both
 *       ways) and Strafe (left and right, mecanum drive bases only). A mecanum wheel strafes with its rollers
 *       slipping, which is a different load than driving straight. A swerve module strafes like it drives
 *       straight, only steered 90 degrees, so a strafe would repeat the straight test.</li>
 *   <li>All tests use one clear line in front of the robot: every run goes forward first and comes back. Before
 *       the strafe test, the robot turns 90 degrees to the left of its start heading, so its right side faces down
 *       the line and the first strafe run (to the right) goes down the line too; after the strafe test, it turns
 *       back to its start heading. These turns go slowly at a fixed voltage and stop when the
 *       heading reaches the target, so they don't need a tuned turn PID (the drive base PIDs are tuned after this
 *       characterization). Being a few degrees off only moves the robot a little to the side of the line.</li>
 *   <li>Each test has four runs, in this order: quasistatic forward, quasistatic backward, dynamic forward, dynamic
 *       backward (12 runs on mecanum, 8 on other drive bases).</li>
 *   <li>Quasistatic run: the voltage starts at 0 and rises slowly (rampRate, 1 V per second by default). The robot
 *       speeds up so slowly that acceleration is almost zero, so the voltage only has to cover friction and speed
 *       (V = kS + kV*v): the voltage at which the wheels start to move shows kS, and how the speed grows with the
 *       voltage shows kV.</li>
 *   <li>Dynamic run: the voltage jumps from 0 to stepVoltage (7 V by default) at once and stays there. The robot
 *       accelerates hard, so the voltage left over after friction and speed is what accelerates the robot: that
 *       shows kA.</li>
 *   <li>Forward then backward: the robot comes back to about where it started, and kS, kV and kA are measured in
 *       both directions.</li>
 *   <li>A run ends when the wheels have traveled the test distance on average, or after the run timeout. The robot
 *       needs a clear run of the test distance in front of it. In a strafe the robot travels less than its
 *       wheels because the rollers slip; in a turn the wheels travel the test distance along their arcs.</li>
 *   <li>With a start offset (Params.setStartOffset), the robot first drives slowly forward by that distance, e.g.
 *       from a start position against a wall to where it has room to turn in place. All runs start from there.</li>
 *   <li>The robot stands still for one second before the first run (the battery voltage read then is the resting
 *       voltage), between runs, and before and after each turn to a heading.</li>
 *   <li>After the last run, the model is fitted and the results are written to the trace log.</li>
 * </ul>
 * </p>
 * <p>
 * The battery voltage and the power, position and velocity of every wheel are recorded at every IO loop. The voltage
 * a wheel got is its power times the battery voltage. Each recorded sample says: at this speed and acceleration,
 * the wheel got this voltage. The model gives a voltage for any speed and acceleration once kS, kV and kA are known.
 * Fitting the model means finding the kS, kV and kA for which the model's voltage matches the voltages the wheels
 * actually got as closely as possible, over all the samples (the samples are noisy, so no values match them all
 * exactly). It is the same idea as drawing the best straight line through scattered points on a graph, with three
 * unknowns instead of two. Least squares is the usual measure of "as closely as possible": it picks the values that
 * make the sum of the squared voltage differences the smallest. The result is called a fit; R2 says how well it
 * matches the samples (1.0 = perfectly). The fit is done per wheel and per test, per test with all wheels together,
 * and over the straight and turn tests together. The last one is the recommended gain set. The others are
 * diagnostics: a wheel with clearly higher kS or kV than the others has extra friction, and a strafe or turn with
 * clearly higher kS or kA than straight has extra roller scrub. The strafe test is only a diagnostic: it tells
 * whether strafing needs more feedforward than driving straight, and doesn't change the recommended gains.
 * </p>
 * <p>
 * From the model, the command also computes the velocity PID kP with LQR (linear quadratic regulator): the kP that
 * best balances correcting a velocity error quickly (maxVelError) against the voltage spent on the correction
 * (maxControlEffort). With a battery swap voltage (minBatteryVoltage), it computes maxWheelVelocity: the speed a
 * wheel can still hold with the weakest battery the team drives with.
 * </p>
 * The results go to the trace log, and the recorded samples to a CSV file in the trace log folder.
 * Positions and velocities must be in inches (see Params.setWheelPosScale).
 */
public class CmdDriveCharacterization extends TrcCommand
{
    public static final double DEF_RAMP_RATE            = 1.0;      //in volts per second
    public static final double DEF_STEP_VOLTAGE         = 7.0;      //in volts
    public static final double DEF_RUN_TIMEOUT          = 10.0;     //in seconds
    public static final double DEF_MAX_VEL_ERROR        = 2.0;      //in inches per second
    public static final double DEF_MAX_CONTROL_EFFORT   = 7.0;      //in volts
    public static final double DEF_CONTROL_PERIOD       = 0.02;     //in seconds
    // Voltage of the slow turns to a heading before and after the strafe test, and of the start offset move.
    private static final double HEADING_TURN_VOLTAGE    = 3.0;      //in volts
    private static final double START_OFFSET_VOLTAGE    = 3.0;      //in volts
    // Pause before the first run and between runs, so the robot comes to a stop and the battery recovers.
    private static final double REST_TIME               = 1.0;      //in seconds
    // TrcRobot.getBatteryVoltage may not be cached, so it is not read every loop.
    private static final double BATTERY_READ_INTERVAL   = 0.1;      //in seconds
    // The fit skips the start of a dynamic run: the velocity reading lags the voltage jump.
    private static final double STEP_SKIP_TIME          = 0.1;      //in seconds
    // Acceleration is the velocity change from this much before a sample to this much after it.
    private static final double ACCEL_HALF_WINDOW       = 0.05;     //in seconds
    // The fit skips samples where a wheel is slower than this fraction of its top speed (barely moving).
    private static final double MIN_VELOCITY_RATIO      = 0.05;
    // A fit whose R2 is below this (1.0 = the model explains the data perfectly) gets a warning.
    private static final double MIN_R_SQUARED           = 0.9;
    // A wheel or test whose gains differ from the others by more than this fraction gets a warning.
    private static final double MAX_GAIN_SPREAD         = 0.2;
    private static final int MIN_FIT_SAMPLES            = 10;
    // Logger fields of a sample: run index, time since the run started, battery voltage, then power, position and
    // velocity of each wheel.
    private static final int FIELD_RUN                  = 0;
    private static final int FIELD_RUN_TIME             = 1;
    private static final int FIELD_BATTERY              = 2;
    private static final int FIELD_FIRST_WHEEL          = 3;
    private static final int FIELDS_PER_WHEEL           = 3;

    /**
     * This enum specifies the characterization tests.
     */
    public enum TestType
    {
        Straight,
        Strafe,
        Turn
    }   //enum TestType

    /**
     * This class contains the characterization parameters. The test distance is required, everything else has a
     * default. See the class description for what the runs do with rampRate and stepVoltage.
     */
    public static class Params
    {
        public final double testDistance;
        public Double wheelPosScale = null;
        public double rampRate = DEF_RAMP_RATE;
        public double stepVoltage = DEF_STEP_VOLTAGE;
        public double runTimeout = DEF_RUN_TIMEOUT;
        public Double minBatteryVoltage = null;
        public double maxVelError = DEF_MAX_VEL_ERROR;
        public double maxControlEffort = DEF_MAX_CONTROL_EFFORT;
        public double controlPeriod = DEF_CONTROL_PERIOD;
        public double startOffset = 0.0;

        /**
         * Constructor: Creates an instance of the object.
         *
         * @param testDistance specifies the distance in inches the wheels travel in each run, i.e. the clear run
         *        available to the robot.
         */
        public Params(double testDistance)
        {
            if (testDistance <= 0.0)
            {
                throw new IllegalArgumentException("testDistance must be greater than zero.");
            }

            this.testDistance = testDistance;
        }   //Params

        /**
         * This method returns the parameters in string form.
         *
         * @return parameters in string form.
         */
        @Override
        public String toString()
        {
            return "testDistance=" + testDistance +
                   ",wheelPosScale=" + wheelPosScale +
                   ",rampRate=" + rampRate +
                   ",stepVoltage=" + stepVoltage +
                   ",runTimeout=" + runTimeout +
                   ",minBatteryVoltage=" + minBatteryVoltage +
                   ",maxVelError=" + maxVelError +
                   ",maxControlEffort=" + maxControlEffort +
                   ",controlPeriod=" + controlPeriod +
                   ",startOffset=" + startOffset;
        }   //toString

        /**
         * This method sets the wheel position scale. The command multiplies what the drive motors' getPosition and
         * getVelocity return by this scale to get inches. Set it only if the drive motors don't report inches,
         * i.e. their position scale was not set (e.g. FTC drive motors before drive velocity control is set up with
         * a wheel position scale). Leave it unset if it was (e.g. FRC drive motors scaled by the platform).
         *
         * @param wheelPosScale specifies the wheel travel in inches per drive motor position unit.
         * @return this object for chaining.
         */
        public Params setWheelPosScale(double wheelPosScale)
        {
            this.wheelPosScale = wheelPosScale;
            return this;
        }   //setWheelPosScale

        /**
         * This method sets the voltage ramp rate of the quasistatic runs: the voltage starts at 0 and rises by this
         * much every second until the wheels have travelled the test distance. It must be slow enough that the
         * robot barely accelerates.
         *
         * @param rampRate specifies the ramp rate in volts per second.
         * @return this object for chaining.
         */
        public Params setRampRate(double rampRate)
        {
            this.rampRate = rampRate;
            return this;
        }   //setRampRate

        /**
         * This method sets the step voltage of the dynamic runs: the voltage applied all at once from standstill,
         * so the robot accelerates hard. It must leave the wheels below their top speed by the end of the test
         * distance, or the run has little acceleration left to measure.
         *
         * @param stepVoltage specifies the step voltage in volts.
         * @return this object for chaining.
         */
        public Params setStepVoltage(double stepVoltage)
        {
            this.stepVoltage = stepVoltage;
            return this;
        }   //setStepVoltage

        /**
         * This method sets the timeout of a run, in case the wheels never reach the test distance.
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
         * This method sets the battery voltage at which the team swaps batteries. With it, the command computes
         * maxWheelVelocity for the drive velocity control parameters: the wheel speed the model can still hold with
         * that battery minus the load sag measured during the dynamic runs.
         *
         * @param minBatteryVoltage specifies the resting battery voltage in volts at which batteries are swapped
         *        (e.g. 12.0 for FTC NiMH).
         * @return this object for chaining.
         */
        public Params setMinBatteryVoltage(double minBatteryVoltage)
        {
            this.minBatteryVoltage = minBatteryVoltage;
            return this;
        }   //setMinBatteryVoltage

        /**
         * This method sets the LQR parameters for computing kP.
         *
         * @param maxVelError specifies the acceptable wheel velocity error in inches per second.
         * @param maxControlEffort specifies the acceptable control effort in volts.
         * @param controlPeriod specifies the period of the velocity control loop in seconds.
         * @return this object for chaining.
         */
        public Params setLqrParams(double maxVelError, double maxControlEffort, double controlPeriod)
        {
            this.maxVelError = maxVelError;
            this.maxControlEffort = maxControlEffort;
            this.controlPeriod = controlPeriod;
            return this;
        }   //setLqrParams

        /**
         * This method sets the start offset: before the first run, the robot drives slowly forward by this distance,
         * e.g. from a start position against a wall to where it has room to turn in place. All runs start from
         * there, so the clear run in front of the robot is measured from there too.
         *
         * @param startOffset specifies the start offset in inches (wheel travel), 0 for none.
         * @return this object for chaining.
         */
        public Params setStartOffset(double startOffset)
        {
            this.startOffset = startOffset;
            return this;
        }   //setStartOffset

    }   //class Params

    /**
     * This class contains the result of a model fit.
     */
    public static class Fit
    {
        public final double kS;
        public final double kV;
        public final double kA;
        public final double rSquared;
        public final double rmse;
        public final int numSamples;

        /**
         * Constructor: Creates an instance of the object.
         *
         * @param kS specifies the static gain in volts.
         * @param kV specifies the velocity gain in volts per inch per second.
         * @param kA specifies the acceleration gain in volts per inch per second squared.
         * @param rSquared specifies the coefficient of determination of the fit.
         * @param rmse specifies the root-mean-square error of the fit in volts.
         * @param numSamples specifies the number of samples in the fit.
         */
        public Fit(double kS, double kV, double kA, double rSquared, double rmse, int numSamples)
        {
            this.kS = kS;
            this.kV = kV;
            this.kA = kA;
            this.rSquared = rSquared;
            this.rmse = rmse;
            this.numSamples = numSamples;
        }   //Fit

        /**
         * This method returns the fit in string form.
         *
         * @return fit in string form.
         */
        @Override
        public String toString()
        {
            return String.format(
                Locale.US, "kS=%.3f, kV=%.4f, kA=%.4f, R2=%.3f, RMSE=%.3f, n=%d",
                kS, kV, kA, rSquared, rmse, numSamples);
        }   //toString

    }   //class Fit

    /**
     * This class describes a run: the test, quasistatic or dynamic, and the direction.
     */
    private static class Run
    {
        final TestType test;
        final boolean dynamic;
        final double direction;

        /**
         * Constructor: Creates an instance of the object.
         *
         * @param test specifies the test.
         * @param dynamic specifies true for a voltage step, false for a voltage ramp.
         * @param direction specifies 1.0 for forward, -1.0 for backward.
         */
        Run(TestType test, boolean dynamic, double direction)
        {
            this.test = test;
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
            return test + (dynamic? " Dynamic": " Quasistatic") + (direction > 0.0? "+": "-");
        }   //toString

    }   //class Run

    /**
     * This class does the least squares fit of V = kS*sign(v) + kV*v + kA*a: it finds the kS, kV and kA that make the
     * sum of the squared differences between the model's voltage and the applied voltage the smallest. That best set
     * is the solution of three linear equations in kS, kV and kA (the normal equations), whose coefficients are sums
     * over the samples. So each sample is added to the sums as it comes (add), and the equations are solved at the
     * end (fit), without storing the samples.
     */
    private static class FitAccumulator
    {
        private final double[][] xtx = new double[3][3];
        private final double[] xty = new double[3];
        private final double[] row = new double[3];
        private double sumY = 0.0;
        private double sumYY = 0.0;
        private int n = 0;

        /**
         * This method adds a sample.
         *
         * @param velocity specifies the wheel velocity.
         * @param acceleration specifies the wheel acceleration.
         * @param voltage specifies the applied voltage.
         */
        void add(double velocity, double acceleration, double voltage)
        {
            row[0] = Math.signum(velocity);
            row[1] = velocity;
            row[2] = acceleration;
            for (int i = 0; i < 3; i++)
            {
                for (int j = 0; j < 3; j++)
                {
                    xtx[i][j] += row[i]*row[j];
                }
                xty[i] += row[i]*voltage;
            }
            sumY += voltage;
            sumYY += voltage*voltage;
            n++;
        }   //add

        /**
         * This method solves the normal equations.
         *
         * @return the fit, null if there are too few samples or the equations are singular (e.g. no acceleration).
         */
        Fit fit()
        {
            if (n < MIN_FIT_SAMPLES)
            {
                return null;
            }

            double det = determinant(xtx[0], xtx[1], xtx[2]);
            if (Math.abs(det) < 1.0e-12)
            {
                return null;
            }
            // Cramer's rule: replace column k with X'y.
            double[] beta = new double[3];
            for (int k = 0; k < 3; k++)
            {
                double[][] m = new double[3][];
                for (int i = 0; i < 3; i++)
                {
                    m[i] = xtx[i].clone();
                    m[i][k] = xty[i];
                }
                beta[k] = determinant(m[0], m[1], m[2])/det;
            }
            // SSres = y'y - 2*beta'X'y + beta'X'X*beta.
            double ssRes = sumYY;
            for (int i = 0; i < 3; i++)
            {
                ssRes -= 2.0*beta[i]*xty[i];
                for (int j = 0; j < 3; j++)
                {
                    ssRes += beta[i]*xtx[i][j]*beta[j];
                }
            }
            ssRes = Math.max(ssRes, 0.0);
            double ssTot = sumYY - sumY*sumY/n;

            return new Fit(beta[0], beta[1], beta[2], ssTot > 0.0? 1.0 - ssRes/ssTot: 0.0, Math.sqrt(ssRes/n), n);
        }   //fit

        /**
         * This method calculates the determinant of a 3x3 matrix.
         *
         * @param r0 specifies row 0.
         * @param r1 specifies row 1.
         * @param r2 specifies row 2.
         * @return determinant.
         */
        private static double determinant(double[] r0, double[] r1, double[] r2)
        {
            return r0[0]*(r1[1]*r2[2] - r1[2]*r2[1]) -
                   r0[1]*(r1[0]*r2[2] - r1[2]*r2[0]) +
                   r0[2]*(r1[0]*r2[1] - r1[1]*r2[0]);
        }   //determinant

    }   //class FitAccumulator

    private enum State
    {
        START,          //Start the start offset move if there is one, else wait for the robot to stand still.
        START_OFFSET,   //Drive forward by the start offset, then rest before the first run.
        START_RUN,      //Remember where the wheels are and start a run.
        RUN,            //Drive the run until the wheels have traveled the test distance, then rest.
        START_TURN,     //Start a slow turn to targetHeading (before and after the strafe test).
        TURN,           //Turn until the heading reaches targetHeading, then rest.
        FIT             //Stop recording, fit the model, write the results and finish.
    }   //enum State

    private final TrcDashboard dashboard = TrcDashboard.getInstance();
    private final TrcDriveBase driveBase;
    private final TrcMotor[] wheelMotors;
    // The runs of all the tests, in order.
    private final Run[] runs;
    // The wheel positions in inches at the start of the current move (start offset or run), to measure how far the
    // wheels travelled (see markWheelPositions and getWheelTravel).
    private final double[] wheelStartPositions;
    private final TrcBufferLogger.Column[] logColumns;
    private final TrcEvent event;
    private final TrcTimer timer;
    private final TrcStateMachine<State> sm;
    // Set by setParams (params is null until then). posScale converts what the drive motors' getPosition and
    // getVelocity return into inches: Params.wheelPosScale, or 1.0 if the motors already report inches. The logger
    // buffer is sized for the run timeout it was created for.
    private Params params = null;
    private double posScale = 1.0;
    private TrcBufferLogger logger = null;
    private double loggerRunTimeout = 0.0;
    private boolean restoreVelocityControl = false;
    private int runIndex = 0;
    private double batteryReadTime = 0.0;
    // Robot heading before the first run, the target of a turn to a heading, when that turn started, and its turn
    // direction (1.0 or -1.0).
    private double startHeading = 0.0;
    private double targetHeading = 0.0;
    private double headingTurnStartTime = 0.0;
    private double headingTurnDirection = 0.0;
    // When the start offset move started.
    private double startOffsetTime = 0.0;
    // Battery voltage with the robot standing still before the first run, and the lowest battery voltage during the
    // dynamic runs: the difference is the voltage drop under drive load (sag), used for maxWheelVelocity.
    private Double restingVoltage = null;
    private Double minLoadVoltage = null;
    // Read by the logger on the IO thread. sampleRun is the index of the run being driven, -1 between runs.
    private volatile int sampleRun = -1;
    private volatile double runStartTime = 0.0;
    private volatile double batteryVoltage = 0.0;
    // Results of the fit.
    private Fit fit = null;
    private Fit[] testFits = null;
    private Double kP = null;
    private Double maxWheelVelocity = null;

    /**
     * Constructor: Creates an instance of the object. Call setParams before start. Create it once (e.g. at init) and
     * call setParams again to run it with other parameters.
     *
     * @param instanceName specifies the instance name.
     * @param driveBase specifies the drive base to characterize.
     */
    public CmdDriveCharacterization(String instanceName, TrcDriveBase driveBase)
    {
        super(instanceName);
        this.driveBase = driveBase;
        this.wheelMotors = driveBase.getMotors();

        // Tests in this order: Straight, Turn, then Strafe on mecanum only. Four runs per test, in this order:
        // quasistatic forward and backward, dynamic forward and backward.
        TestType[] tests = driveBase instanceof TrcMecanumDrive?
            new TestType[] {TestType.Straight, TestType.Turn, TestType.Strafe}:
            new TestType[] {TestType.Straight, TestType.Turn};
        this.runs = new Run[tests.length*4];
        for (int i = 0; i < tests.length; i++)
        {
            runs[i*4] = new Run(tests[i], false, 1.0);
            runs[i*4 + 1] = new Run(tests[i], false, -1.0);
            runs[i*4 + 2] = new Run(tests[i], true, 1.0);
            runs[i*4 + 3] = new Run(tests[i], true, -1.0);
        }
        this.wheelStartPositions = new double[wheelMotors.length];

        // The logger (created by setParams) records a sample of these columns every IO loop.
        TrcBufferLogger.Column[] columns =
            new TrcBufferLogger.Column[FIELD_FIRST_WHEEL + FIELDS_PER_WHEEL*wheelMotors.length];
        columns[FIELD_RUN] = new TrcBufferLogger.Column("run", "%.0f", () -> sampleRun);
        columns[FIELD_RUN_TIME] = new TrcBufferLogger.Column(
            "runTime", "%.3f", () -> TrcTimer.getCurrentTime() - runStartTime);
        columns[FIELD_BATTERY] = new TrcBufferLogger.Column("battery", "%.2f", () -> batteryVoltage);
        for (int i = 0; i < wheelMotors.length; i++)
        {
            final TrcMotor motor = wheelMotors[i];
            final int field = FIELD_FIRST_WHEEL + FIELDS_PER_WHEEL*i;
            columns[field] = new TrcBufferLogger.Column(motor.getName() + ".power", "%.3f", motor::getPower);
            columns[field + 1] = new TrcBufferLogger.Column(
                motor.getName() + ".pos", "%.2f", () -> motor.getPosition()*posScale);
            columns[field + 2] = new TrcBufferLogger.Column(
                motor.getName() + ".vel", "%.2f", () -> motor.getVelocity()*posScale);
        }
        this.logColumns = columns;

        this.event = new TrcEvent(instanceName);
        this.timer = new TrcTimer(instanceName);
        this.sm = new TrcStateMachine<>(instanceName);
    }   //CmdDriveCharacterization

    /**
     * Constructor: Creates an instance of the object with the given parameters (see setParams).
     *
     * @param instanceName specifies the instance name.
     * @param driveBase specifies the drive base to characterize.
     * @param params specifies the characterization parameters.
     */
    public CmdDriveCharacterization(String instanceName, TrcDriveBase driveBase, Params params)
    {
        this(instanceName, driveBase);
        setParams(params);
    }   //CmdDriveCharacterization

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
        this.posScale = params.wheelPosScale != null? params.wheelPosScale: 1.0;
        if (logger == null || params.runTimeout != loggerRunTimeout)
        {
            // A buffer big enough for all the runs, the start offset move and the two turns to a heading at their
            // timeout, plus the rests.
            logger = TrcBufferLogger.createByDuration(
                instanceName, (runs.length + 3)*(params.runTimeout + REST_TIME) + 2.0*REST_TIME, logColumns);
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
        return "fit=(" + fit + "), kP=" + kP + ", maxWheelVelocity=" + maxWheelVelocity;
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
        minLoadVoltage = null;
        fit = null;
        testFits = null;
        kP = null;
        maxWheelVelocity = null;
        // The test drives the wheels by voltage, so velocity control must be off.
        restoreVelocityControl = driveBase.isDriveVelocityControlEnabled();
        if (restoreVelocityControl)
        {
            driveBase.setDriveVelocityControlEnabled(false);
        }
        driveBase.stop();
        runIndex = 0;
        sampleRun = -1;
        tracer.traceInfo(instanceName, "Start: params=(%s), runs=%s", params, Arrays.toString(runs));
        logger.start();
        sm.start(State.START);
    }   //startCommand

    /**
     * This method is called when the characterization is completed or canceled. When canceled, it stops the robot and
     * discards the samples.
     *
     * @param completed specifies true if the command completed, false if it was canceled.
     */
    @Override
    protected void stopCommand(boolean completed)
    {
        timer.cancel();
        if (sm.isEnabled())
        {
            stopDriving();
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

        // Keep reading the battery while waiting too (checkReadyAndGetState returns null then): the resting voltage
        // is read at the end of the first wait, and the logger records the battery voltage during the rests.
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
            switch (state)
            {
                case START:
                    // With no start offset, rest so START_RUN reads the resting battery voltage. With one, drive the
                    // start offset first: START_OFFSET rests after the move, before the first run.
                    if (params.startOffset <= 0.0)
                    {
                        timer.set(REST_TIME, event);
                        sm.waitForEvents(State.START_RUN, event);
                        break;
                    }
                    markWheelPositions();
                    startOffsetTime = currTime;
                    sm.setState(State.START_OFFSET);
                    //
                    // Intentionally falling through to START_OFFSET.
                    //
                case START_OFFSET:
                    // Drive slowly forward at START_OFFSET_VOLTAGE until the wheels have travelled the start offset
                    // on average (or at runTimeout), then rest before the first run (the rest also gives START_RUN
                    // the resting battery voltage).
                    double offsetTravel = getWheelTravel();

                    drive(TestType.Straight, TrcUtil.clipRange(START_OFFSET_VOLTAGE/batteryVoltage));

                    if (offsetTravel >= params.startOffset || currTime - startOffsetTime >= params.runTimeout)
                    {
                        driveBase.stop();
                        tracer.traceInfo(
                            instanceName, "Start offset: %.1f of %.1f in in %.1f s.",
                            offsetTravel, params.startOffset, currTime - startOffsetTime);
                        timer.set(REST_TIME, event);
                        sm.waitForEvents(State.START_RUN, event);
                    }
                    break;

                case START_RUN:
                    // The robot has been standing still for REST_TIME (before the first run or since the last one).
                    if (restingVoltage == null)
                    {
                        restingVoltage = batteryVoltage;
                        startHeading = driveBase.getHeading();
                    }
                    // Mark the wheel positions to measure in RUN how far the wheels travelled, start the run clock,
                    // and tell the logger which run the samples belong to.
                    markWheelPositions();
                    runStartTime = currTime;
                    sampleRun = runIndex;
                    sm.setState(State.RUN);
                    //
                    // Intentionally falling through to RUN.
                    //
                case RUN:
                    // Apply the run's voltage: the ramp (rampRate times the time since the run started) or the step
                    // (stepVoltage). Motors take power, so the voltage is divided by the battery voltage; the sign
                    // gives the direction. The run ends when the wheels have travelled testDistance on average (or
                    // at runTimeout); then the robot rests for REST_TIME before the next run, or the fit starts.
                    Run run = runs[runIndex];
                    double runTime = currTime - runStartTime;
                    double voltage = run.dynamic? params.stepVoltage: params.rampRate*runTime;
                    double travel = getWheelTravel();

                    drive(run.test, TrcUtil.clipRange(voltage/batteryVoltage)*run.direction);
                    // The battery voltage drops most under the dynamic step: remember the lowest reading.
                    if (run.dynamic)
                    {
                        minLoadVoltage =
                            minLoadVoltage == null? batteryVoltage: Math.min(minLoadVoltage, batteryVoltage);
                    }

                    if (travel >= params.testDistance || runTime >= params.runTimeout)
                    {
                        driveBase.stop();
                        sampleRun = -1;
                        if (travel < params.testDistance)
                        {
                            tracer.traceWarn(
                                instanceName, "%s timed out after %.1f s at %.1f in.", run, runTime, travel);
                        }
                        else
                        {
                            tracer.traceInfo(instanceName, "%s done: %.1f s.", run, runTime);
                        }

                        // After a rest: turn the robot's side toward the clear line before the strafe test, turn it
                        // back after the strafe test, otherwise start the next run, or fit after the last run.
                        TestType prevTest = run.test;
                        TestType nextTest = ++runIndex < runs.length? runs[runIndex].test: null;
                        State nextState;

                        if (nextTest == TestType.Strafe && prevTest != TestType.Strafe)
                        {
                            // Heading is clockwise positive: -90 turns the robot left, so a strafe to the right goes
                            // the way the robot faced at the start.
                            targetHeading = startHeading - 90.0;
                            nextState = State.START_TURN;
                        }
                        else if (nextTest == null && prevTest == TestType.Strafe)
                        {
                            targetHeading = startHeading;
                            nextState = State.START_TURN;
                        }
                        else
                        {
                            nextState = nextTest != null? State.START_RUN: State.FIT;
                        }
                        timer.set(REST_TIME, event);
                        sm.waitForEvents(nextState, event);
                    }
                    break;

                case START_TURN:
                    // Turn toward targetHeading the short way. The heading error is normalized because the heading
                    // may or may not be wrapped. Positive turn power increases the heading (as in TrcPidDrive).
                    headingTurnDirection =
                        Math.signum(TrcUtil.normalizeAngle(targetHeading - driveBase.getHeading()));
                    headingTurnStartTime = currTime;
                    sm.setState(State.TURN);
                    //
                    // Intentionally falling through to TURN.
                    //
                case TURN:
                    // Turn slowly at HEADING_TURN_VOLTAGE until the heading reaches or passes targetHeading (the
                    // error changes sign), so it never oscillates around the target; then stop and rest before the
                    // next run, or before the fit after the strafe test.
                    double headingError = TrcUtil.normalizeAngle(targetHeading - driveBase.getHeading());
                    double turnTime = currTime - headingTurnStartTime;

                    if (headingError*headingTurnDirection <= 0.0 || turnTime >= params.runTimeout)
                    {
                        driveBase.stop();
                        if (headingError*headingTurnDirection > 0.0)
                        {
                            tracer.traceWarn(
                                instanceName, "Turn to heading %.1f timed out after %.1f s, %.1f deg short.",
                                targetHeading, turnTime, Math.abs(headingError));
                        }
                        else
                        {
                            tracer.traceInfo(
                                instanceName, "Turned to heading %.1f in %.1f s.", targetHeading, turnTime);
                        }
                        timer.set(REST_TIME, event);
                        sm.waitForEvents(runIndex < runs.length? State.START_RUN: State.FIT, event);
                    }
                    else
                    {
                        drive(
                            TestType.Turn,
                            TrcUtil.clipRange(HEADING_TURN_VOLTAGE/batteryVoltage)*headingTurnDirection);
                    }
                    break;

                case FIT:
                default:
                    // The robot has stopped: fit the model, write the results to the trace log and the samples to a
                    // CSV file, and finish. Writing the CSV file can hold up the loop for a second or two, which is
                    // fine here since nothing is moving. The watchdog of this thread is paused meanwhile, and the
                    // heartbeat sent afterwards resumes it.
                    TrcWatchdogMgr.Watchdog watchdog = TrcWatchdogMgr.getWatchdog();

                    stopDriving();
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
     * This method drives the robot for a test with the given wheel power.
     *
     * @param test specifies the test.
     * @param power specifies the wheel power (range -1.0 to 1.0).
     */
    private void drive(TestType test, double power)
    {
        boolean holonomic = driveBase.supportsHolonomicDrive();

        switch (test)
        {
            case Straight:
                if (holonomic)
                {
                    driveBase.holonomicDrive(0.0, power, 0.0);
                }
                else
                {
                    driveBase.tankDrive(power, power);
                }
                break;

            case Strafe:
                driveBase.holonomicDrive(power, 0.0, 0.0);
                break;

            case Turn:
                if (holonomic)
                {
                    driveBase.holonomicDrive(0.0, 0.0, power);
                }
                else
                {
                    driveBase.tankDrive(power, -power);
                }
                break;
        }
    }   //drive

    /**
     * This method remembers where each wheel is (in inches), to measure later how far the wheels travelled.
     */
    private void markWheelPositions()
    {
        for (int i = 0; i < wheelMotors.length; i++)
        {
            wheelStartPositions[i] = wheelMotors[i].getPosition()*posScale;
        }
    }   //markWheelPositions

    /**
     * This method returns how far the wheels travelled since markWheelPositions, averaged over all wheels.
     *
     * @return average wheel travel in inches.
     */
    private double getWheelTravel()
    {
        double travel = 0.0;

        for (int i = 0; i < wheelMotors.length; i++)
        {
            travel += Math.abs(wheelMotors[i].getPosition()*posScale - wheelStartPositions[i]);
        }

        return travel/wheelMotors.length;
    }   //getWheelTravel

    /**
     * This method stops the robot and the recording, and restores drive velocity control if it was on.
     */
    private void stopDriving()
    {
        driveBase.stop();
        sampleRun = -1;
        logger.stop();
        if (restoreVelocityControl)
        {
            driveBase.setDriveVelocityControlEnabled(true);
            restoreVelocityControl = false;
        }
    }   //stopDriving

    /**
     * This method fits the model to the recorded samples, writes the results to the trace log and the samples to a
     * CSV file.
     */
    private void fitAndReport()
    {
        int numWheels = wheelMotors.length;
        int numTests = TestType.values().length;
        int numSamples = logger.getSampleCount();
        FitAccumulator[][] wheelAccums = new FitAccumulator[numTests][numWheels];
        FitAccumulator[] testAccums = new FitAccumulator[numTests];
        FitAccumulator allAccum = new FitAccumulator();
        double[] maxSpeeds = new double[numWheels];
        double topSpeed = 0.0;
        double topSpeedBattery = 0.0;

        for (int t = 0; t < numTests; t++)
        {
            testAccums[t] = new FitAccumulator();
            for (int w = 0; w < numWheels; w++)
            {
                wheelAccums[t][w] = new FitAccumulator();
            }
        }
        // The logger holds every sample of every run in order. Samples recorded between runs have run index -1.
        // Pass 1: top speed of each wheel, for the low velocity threshold and the report.
        for (int i = 0; i < numSamples; i++)
        {
            int run = (int) logger.getField(i, FIELD_RUN);

            if (run >= 0)
            {
                for (int w = 0; w < numWheels; w++)
                {
                    double speed = Math.abs(logger.getField(i, velField(w)));

                    maxSpeeds[w] = Math.max(maxSpeeds[w], speed);
                    if (runs[run].test == TestType.Straight && speed > topSpeed)
                    {
                        topSpeed = speed;
                        topSpeedBattery = logger.getField(i, FIELD_BATTERY);
                    }
                }
            }
        }
        // Pass 2: add each usable sample to the fits. A sample's acceleration is (velocity at sample hi -
        // velocity at sample lo)/(time between them), where lo is the last sample at least ACCEL_HALF_WINDOW
        // before it and hi the first sample at least ACCEL_HALF_WINDOW after it. lo and hi only move forward as
        // i does. A sample is skipped if it is between runs, in the first STEP_SKIP_TIME of a dynamic run, or if
        // lo or hi is missing or in another run.
        int lo = 0;
        int hi = 0;
        for (int i = 0; i < numSamples; i++)
        {
            int run = (int) logger.getField(i, FIELD_RUN);
            double time = logger.getTimestamp(i);

            while (lo + 1 < i && time - logger.getTimestamp(lo + 1) >= ACCEL_HALF_WINDOW)
            {
                lo++;
            }

            if (hi <= i)
            {
                hi = i + 1;
            }

            while (hi < numSamples && logger.getTimestamp(hi) - time < ACCEL_HALF_WINDOW)
            {
                hi++;
            }

            if (run < 0 || runs[run].dynamic && logger.getField(i, FIELD_RUN_TIME) < STEP_SKIP_TIME ||
                time - logger.getTimestamp(lo) < ACCEL_HALF_WINDOW ||
                (int) logger.getField(lo, FIELD_RUN) != run ||
                hi >= numSamples || (int) logger.getField(hi, FIELD_RUN) != run)
            {
                continue;
            }

            int test = runs[run].test.ordinal();
            double battery = logger.getField(i, FIELD_BATTERY);
            double dt = logger.getTimestamp(hi) - logger.getTimestamp(lo);
            for (int w = 0; w < numWheels; w++)
            {
                double power = logger.getField(i, FIELD_FIRST_WHEEL + FIELDS_PER_WHEEL*w);
                double velocity = logger.getField(i, velField(w));

                // A wheel's sample is skipped if it has no power or the wheel is barely moving.
                if (power != 0.0 && Math.abs(velocity) >= MIN_VELOCITY_RATIO*maxSpeeds[w])
                {
                    double acceleration =
                        (logger.getField(hi, velField(w)) - logger.getField(lo, velField(w)))/dt;
                    double voltage = power*battery;

                    wheelAccums[test][w].add(velocity, acceleration, voltage);
                    testAccums[test].add(velocity, acceleration, voltage);
                    // The strafe test is a diagnostic only, it doesn't go into the recommended gains.
                    if (test != TestType.Strafe.ordinal())
                    {
                        allAccum.add(velocity, acceleration, voltage);
                    }
                }
            }
        }

        Fit[] fits = new Fit[numTests];
        Fit allFit = allAccum.fit();
        for (int t = 0; t < numTests; t++)
        {
            fits[t] = testAccums[t].fit();
        }
        testFits = fits;
        fit = allFit;
        kP = computeKp(allFit);
        maxWheelVelocity = computeMaxWheelVelocity(allFit);

        report(wheelAccums, fits, allFit, topSpeed, topSpeedBattery);
        writeCsv();
    }   //fitAndReport

    /**
     * This method returns the logger field index of a wheel's velocity.
     *
     * @param wheel specifies the wheel index.
     * @return field index.
     */
    private static int velField(int wheel)
    {
        return FIELD_FIRST_WHEEL + FIELDS_PER_WHEEL*wheel + 2;
    }   //velField

    /**
     * This method computes the velocity PID kP with LQR. Between two control loops (controlPeriod apart), the model
     * says a wheel's velocity changes as v' = a*v + b*u, where u is the voltage beyond the feedforward. LQR finds the
     * kP (u = kP*error) that minimizes the sum over time of (error/maxVelError)^2 + (u/maxControlEffort)^2: a smaller
     * maxVelError gives a larger kP (corrects harder), a smaller maxControlEffort a smaller kP (spends fewer volts).
     * For a model with one variable, the equation for that kP (the discrete algebraic Riccati equation) is a
     * quadratic, solved directly here.
     *
     * @param modelFit specifies the model fit.
     * @return kP in volts per inch per second, null if the fit has no usable kV and kA.
     */
    private Double computeKp(Fit modelFit)
    {
        if (modelFit == null || modelFit.kV <= 0.0 || modelFit.kA <= 0.0)
        {
            return null;
        }

        double a = Math.exp(-modelFit.kV*params.controlPeriod/modelFit.kA);
        double b = (1.0 - a)/modelFit.kV;
        double q = 1.0/(params.maxVelError*params.maxVelError);
        double r = 1.0/(params.maxControlEffort*params.maxControlEffort);
        // P is the positive root of b^2*P^2 + (r*(1 - a^2) - q*b^2)*P - q*r = 0.
        double c1 = b*b;
        double c2 = r*(1.0 - a*a) - q*b*b;
        double c3 = -q*r;
        double p = (-c2 + Math.sqrt(c2*c2 - 4.0*c1*c3))/(2.0*c1);

        return a*b*p/(r + b*b*p);
    }   //computeKp

    /**
     * This method computes the maximum wheel velocity for the drive velocity control parameters: the steady speed
     * the model can hold with the voltage left under load when the battery is at the swap voltage.
     *
     * @param modelFit specifies the model fit.
     * @return max wheel velocity in inches per second, null if minBatteryVoltage is not set or the fit is not
     *         usable.
     */
    private Double computeMaxWheelVelocity(Fit modelFit)
    {
        if (modelFit == null || modelFit.kV <= 0.0 || params.minBatteryVoltage == null || restingVoltage == null ||
            minLoadVoltage == null)
        {
            return null;
        }

        double loadVoltage = params.minBatteryVoltage - (restingVoltage - minLoadVoltage);
        return Math.max((loadVoltage - modelFit.kS)/modelFit.kV, 0.0);
    }   //computeMaxWheelVelocity

    /**
     * This method writes the results to the trace log, with warnings for poor fits and for wheels or tests whose
     * gains differ from the others.
     *
     * @param wheelAccums specifies the per wheel accumulators of each test.
     * @param fits specifies the pooled fit of each test.
     * @param allFit specifies the fit pooled over the straight and turn tests.
     * @param topSpeed specifies the top wheel speed in the straight runs.
     * @param topSpeedBattery specifies the battery voltage at the top speed.
     */
    private void report(
        FitAccumulator[][] wheelAccums, Fit[] fits, Fit allFit, double topSpeed, double topSpeedBattery)
    {
        Fit straightFit = fits[TestType.Straight.ordinal()];

        tracer.traceInfo(
            instanceName, "Battery: resting=%s V, min under load=%s V.",
            formatVoltage(restingVoltage), formatVoltage(minLoadVoltage));
        for (TestType test: TestType.values())
        {
            Fit testFit = fits[test.ordinal()];

            if (testFit == null)
            {
                continue;
            }

            tracer.traceInfo(instanceName, "%s pooled: %s", test, testFit);
            checkFit(test.toString(), testFit);
            for (int w = 0; w < wheelMotors.length; w++)
            {
                Fit wheelFit = wheelAccums[test.ordinal()][w].fit();

                tracer.traceInfo(instanceName, "%s %s: %s", test, wheelMotors[w].getName(), wheelFit);
                if (wheelFit != null &&
                    (differs(wheelFit.kS, testFit.kS) || differs(wheelFit.kV, testFit.kV)))
                {
                    tracer.traceWarn(
                        instanceName, "%s %s: kS or kV differs from the other wheels by more than %.0f%% " +
                        "(check friction, bearings and gearbox).",
                        test, wheelMotors[w].getName(), MAX_GAIN_SPREAD*100.0);
                }
            }

            if (test != TestType.Straight && straightFit != null &&
                (differs(testFit.kS, straightFit.kS) || differs(testFit.kA, straightFit.kA)))
            {
                tracer.traceWarn(
                    instanceName, "%s kS or kA differs from Straight by more than %.0f%%: the load depends on the " +
                    "motion, a blended feedforward may be needed.", test, MAX_GAIN_SPREAD*100.0);
            }
        }

        tracer.traceInfo(instanceName, "Recommended (straight and turn pooled): %s", allFit);
        checkFit("Straight and turn", allFit);
        tracer.traceInfo(
            instanceName, "kP=%s V per in/s (LQR: maxVelError=%.1f in/s, maxControlEffort=%.1f V, period=%.3f s).",
            kP, params.maxVelError, params.maxControlEffort, params.controlPeriod);
        tracer.traceInfo(instanceName, "Top straight wheel speed: %.1f in/s at %.2f V.", topSpeed, topSpeedBattery);
        if (maxWheelVelocity != null)
        {
            tracer.traceInfo(
                instanceName, "maxWheelVelocity=%.1f in/s (swap voltage %.2f V - sag %.2f V).",
                maxWheelVelocity, params.minBatteryVoltage, restingVoltage - minLoadVoltage);
        }
        else
        {
            tracer.traceInfo(instanceName, "maxWheelVelocity not computed (needs minBatteryVoltage and a usable fit).");
        }
    }   //report

    /**
     * This method warns about a fit that is missing or doesn't look physical.
     *
     * @param name specifies the name of the fit.
     * @param modelFit specifies the fit.
     */
    private void checkFit(String name, Fit modelFit)
    {
        if (modelFit == null)
        {
            tracer.traceWarn(instanceName, "%s: no fit (too few samples or no acceleration data).", name);
        }
        else if (modelFit.rSquared < MIN_R_SQUARED || modelFit.kV <= 0.0 || modelFit.kA < 0.0)
        {
            tracer.traceWarn(
                instanceName, "%s: poor fit (R2 < %.1f, kV <= 0 or kA < 0): check wheel directions and encoders.",
                name, MIN_R_SQUARED);
        }
    }   //checkFit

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
     * This method formats a voltage for display.
     *
     * @param voltage specifies the voltage in volts, can be null.
     * @return formatted voltage, "n/a" if null.
     */
    private static String formatVoltage(Double voltage)
    {
        return voltage != null? String.format(Locale.US, "%.2f", voltage): "n/a";
    }   //formatVoltage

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
                new File(traceLogName).getParent() + File.separator + TrcTimer.getCurrentTimeString() + "_" +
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
     * This method displays the characterization status on the dashboard (4 lines).
     *
     * @param lineNum specifies the first dashboard line to use.
     * @return next available dashboard line.
     */
    public int displayStatus(int lineNum)
    {
        dashboard.displayPrintf(
            lineNum++, "DriveChar: %s %s", sm.isEnabled()? sm.getState(): "Stopped",
            runIndex < runs.length? (runIndex + 1) + "/" + runs.length + " " + runs[runIndex]: "");
        dashboard.displayPrintf(
            lineNum++, "Battery: %.2f V (rest=%s, minLoad=%s)",
            batteryVoltage, formatVoltage(restingVoltage), formatVoltage(minLoadVoltage));
        dashboard.displayPrintf(
            lineNum++, "Fit: %s", fit != null?
                String.format(Locale.US, "kS=%.3f kV=%.4f kA=%.4f R2=%.3f", fit.kS, fit.kV, fit.kA, fit.rSquared):
                "n/a");
        dashboard.displayPrintf(
            lineNum++, "kP=%s, maxWheelVel=%s",
            kP != null? String.format(Locale.US, "%.3f", kP): "n/a",
            maxWheelVelocity != null? String.format(Locale.US, "%.1f", maxWheelVelocity): "n/a");

        return lineNum;
    }   //displayStatus

    /**
     * This method returns the fit pooled over the straight and turn tests and all wheels, the recommended feedforward
     * gains.
     *
     * @return pooled fit, null if not available.
     */
    public Fit getFit()
    {
        return fit;
    }   //getFit

    /**
     * This method returns the fit of a test pooled over all wheels.
     *
     * @param test specifies the test.
     * @return pooled fit of the test, null if not available.
     */
    public Fit getTestFit(TestType test)
    {
        return testFits != null? testFits[test.ordinal()]: null;
    }   //getTestFit

    /**
     * This method returns the velocity PID kP computed with LQR from the pooled fit.
     *
     * @return kP in volts per inch per second, null if not available.
     */
    public Double getKp()
    {
        return kP;
    }   //getKp

    /**
     * This method returns the maximum wheel velocity for the drive velocity control parameters.
     *
     * @return max wheel velocity in inches per second, null if not available (see Params.setMinBatteryVoltage).
     */
    public Double getMaxWheelVelocity()
    {
        return maxWheelVelocity;
    }   //getMaxWheelVelocity

}   //class CmdDriveCharacterization
