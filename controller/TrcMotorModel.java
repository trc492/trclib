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

package trclib.controller;

import java.util.Locale;

import trclib.robotcore.TrcBufferLogger;

/**
 * This class contains the motor model math shared by the characterization commands (e.g. CmdDriveCharacterization,
 * CmdMechanismCharacterization).
 * <p>
 * The model: to move a mechanism at velocity v while accelerating at a, the motor needs u = kS*sign(v) + kV*v + kA*a.
 * kS is what it takes to overcome friction and start moving, kV the extra per unit of speed, kA the extra per unit of
 * acceleration. A mechanism that lifts a load against gravity needs kG*g more: g = 1 for an elevator (constant load),
 * or g = cos(angle from horizontal) for an arm (the load's torque is largest with the arm horizontal). u is in volts
 * for a motor whose power is a voltage (power times battery voltage), or in power for a motor whose power is a
 * command to its own controller (e.g. a CR servo). Velocity and acceleration are in the mechanism's units (e.g.
 * inches, degrees or revolutions per second).
 * </p>
 * <p>
 * Fitting the model means finding the kS, kV, kA (and kG) whose u matches the recorded u as closely as possible over
 * all the samples, by least squares (the sum of the squared differences is the smallest). From the model, LQR (linear
 * quadratic regulator) computes the feedback gains that best balance correcting an error quickly against the effort
 * spent on the correction.
 * </p>
 */
public class TrcMotorModel
{
    private static final int MIN_FIT_SAMPLES            = 10;
    private static final int MAX_RICCATI_ITERATIONS     = 10000;
    private static final double RICCATI_TOLERANCE       = 1.0e-9;

    /**
     * This class contains the result of a model fit.
     */
    public static class Fit
    {
        public final double kS;
        public final double kV;
        public final double kA;
        public final double kG;
        public final double rSquared;
        public final double rmse;
        public final int numSamples;

        /**
         * Constructor: Creates an instance of the object.
         *
         * @param kS specifies the static gain in volts (or power).
         * @param kV specifies the velocity gain in volts (or power) per unit per second.
         * @param kA specifies the acceleration gain in volts (or power) per unit per second squared.
         * @param kG specifies the gravity gain in volts (or power), 0 for a model without gravity.
         * @param rSquared specifies the coefficient of determination of the fit (1.0 = perfect).
         * @param rmse specifies the root-mean-square error of the fit in volts (or power).
         * @param numSamples specifies the number of samples in the fit.
         */
        public Fit(double kS, double kV, double kA, double kG, double rSquared, double rmse, int numSamples)
        {
            this.kS = kS;
            this.kV = kV;
            this.kA = kA;
            this.kG = kG;
            this.rSquared = rSquared;
            this.rmse = rmse;
            this.numSamples = numSamples;
        }   //Fit

        /**
         * This method returns the FeedForward coefficients of the fit (kG isn't one of them).
         *
         * @return FeedForward coefficients.
         */
        public TrcPidController.FFCoefficients getFFCoefficients()
        {
            return new TrcPidController.FFCoefficients(kS, kV, kA);
        }   //getFFCoefficients

        /**
         * This method returns the fit in string form.
         *
         * @return fit in string form.
         */
        @Override
        public String toString()
        {
            return String.format(
                Locale.US, "kS=%.3f, kV=%.4f, kA=%.4f, kG=%.3f, R2=%.3f, RMSE=%.3f, n=%d",
                kS, kV, kA, kG, rSquared, rmse, numSamples);
        }   //toString

    }   //class Fit

    /**
     * This class contains the position feedback gains computed by positionGains.
     */
    public static class PositionGains
    {
        public final double kP;
        public final double kD;

        /**
         * Constructor: Creates an instance of the object.
         *
         * @param kP specifies the proportional gain in volts (or power) per unit of position error.
         * @param kD specifies the derivative gain in volts (or power) per unit per second of error rate.
         */
        public PositionGains(double kP, double kD)
        {
            this.kP = kP;
            this.kD = kD;
        }   //PositionGains

        /**
         * This method returns the gains in string form.
         *
         * @return gains in string form.
         */
        @Override
        public String toString()
        {
            return String.format(Locale.US, "kP=%.5f, kD=%.5f", kP, kD);
        }   //toString

    }   //class PositionGains

    /**
     * This class contains the motion profile limits computed by profileLimits, for each direction: the positive
     * direction (increasing position) and the negative one.
     */
    public static class ProfileLimits
    {
        public final double maxVelocity;
        public final double maxAcceleration;
        public final double maxDeceleration;
        public final double negMaxVelocity;
        public final double negMaxAcceleration;
        public final double negMaxDeceleration;

        /**
         * Constructor: Creates an instance of the object.
         *
         * @param maxVelocity specifies the positive direction maximum velocity in units per second.
         * @param maxAcceleration specifies the positive direction maximum acceleration in units per second squared.
         * @param maxDeceleration specifies the positive direction maximum deceleration in units per second squared.
         * @param negMaxVelocity specifies the negative direction maximum velocity in units per second.
         * @param negMaxAcceleration specifies the negative direction maximum acceleration in units per second
         *        squared.
         * @param negMaxDeceleration specifies the negative direction maximum deceleration in units per second
         *        squared.
         */
        public ProfileLimits(
            double maxVelocity, double maxAcceleration, double maxDeceleration, double negMaxVelocity,
            double negMaxAcceleration, double negMaxDeceleration)
        {
            this.maxVelocity = maxVelocity;
            this.maxAcceleration = maxAcceleration;
            this.maxDeceleration = maxDeceleration;
            this.negMaxVelocity = negMaxVelocity;
            this.negMaxAcceleration = negMaxAcceleration;
            this.negMaxDeceleration = negMaxDeceleration;
        }   //ProfileLimits

        /**
         * This method creates a motion profile with these limits.
         *
         * @return motion profile.
         */
        public TrcTrapezoidProfile createProfile()
        {
            return new TrcTrapezoidProfile(maxVelocity, maxAcceleration, maxDeceleration).setNegativeDirectionLimits(
                negMaxVelocity, negMaxAcceleration, negMaxDeceleration);
        }   //createProfile

        /**
         * This method returns the limits in string form.
         *
         * @return limits in string form.
         */
        @Override
        public String toString()
        {
            return String.format(
                Locale.US, "positive: vel=%.2f, accel=%.2f, decel=%.2f; negative: vel=%.2f, accel=%.2f, decel=%.2f",
                maxVelocity, maxAcceleration, maxDeceleration, negMaxVelocity, negMaxAcceleration,
                negMaxDeceleration);
        }   //toString

    }   //class ProfileLimits

    /**
     * This class does the least squares fit of u = kS*sign(v) + kV*v + kA*a (+ kG*g with gravity): it finds the gains
     * that make the sum of the squared differences between the model's u and the recorded u the smallest. That best
     * set is the solution of linear equations in the gains (the normal equations, one per gain), whose coefficients
     * are sums over the samples. So each sample is added to the sums as it comes (add), and the equations are solved
     * at the end (fit), without storing the samples.
     */
    public static class FitAccumulator
    {
        // Columns of a sample row: sign(v), v, a, and g with gravity.
        private final int numCols;
        private final double[][] xtx;
        private final double[] xty;
        private final double[] row;
        private double sumY = 0.0;
        private double sumYY = 0.0;
        private int n = 0;

        /**
         * Constructor: Creates an instance of the object.
         *
         * @param withGravity specifies true to fit kG too (samples added with add(velocity, acceleration, gravity,
         *        u)), false otherwise (samples added with add(velocity, acceleration, u)).
         */
        public FitAccumulator(boolean withGravity)
        {
            numCols = withGravity? 4: 3;
            xtx = new double[numCols][numCols];
            xty = new double[numCols];
            row = new double[numCols];
        }   //FitAccumulator

        /**
         * Constructor: Creates an instance of the object, for a model without gravity.
         */
        public FitAccumulator()
        {
            this(false);
        }   //FitAccumulator

        /**
         * This method adds a sample to a fit without gravity.
         *
         * @param velocity specifies the velocity.
         * @param acceleration specifies the acceleration.
         * @param u specifies the applied voltage (or power).
         * @throws IllegalStateException if the fit is with gravity.
         */
        public void add(double velocity, double acceleration, double u)
        {
            if (numCols != 3)
            {
                throw new IllegalStateException("A fit with gravity needs the gravity of each sample.");
            }
            addRow(velocity, acceleration, 0.0, u);
        }   //add

        /**
         * This method adds a sample to a fit with gravity.
         *
         * @param velocity specifies the velocity.
         * @param acceleration specifies the acceleration.
         * @param gravity specifies the gravity factor g at the sample's position (1 for an elevator,
         *        cos(angle from horizontal) for an arm).
         * @param u specifies the applied voltage (or power).
         * @throws IllegalStateException if the fit is without gravity.
         */
        public void add(double velocity, double acceleration, double gravity, double u)
        {
            if (numCols != 4)
            {
                throw new IllegalStateException("A fit without gravity takes no gravity.");
            }
            addRow(velocity, acceleration, gravity, u);
        }   //add

        /**
         * This method adds a sample row to the sums of the normal equations.
         *
         * @param velocity specifies the velocity.
         * @param acceleration specifies the acceleration.
         * @param gravity specifies the gravity factor (not used without gravity).
         * @param u specifies the applied voltage (or power).
         */
        private void addRow(double velocity, double acceleration, double gravity, double u)
        {
            row[0] = Math.signum(velocity);
            row[1] = velocity;
            row[2] = acceleration;
            if (numCols == 4)
            {
                row[3] = gravity;
            }

            for (int i = 0; i < numCols; i++)
            {
                for (int j = 0; j < numCols; j++)
                {
                    xtx[i][j] += row[i]*row[j];
                }
                xty[i] += row[i]*u;
            }
            sumY += u;
            sumYY += u*u;
            n++;
        }   //addRow

        /**
         * This method solves the normal equations.
         *
         * @return the fit, null if there are too few samples or the equations are singular (e.g. no acceleration, or
         *         for gravity, samples in one direction only).
         */
        public Fit fit()
        {
            if (n < MIN_FIT_SAMPLES)
            {
                return null;
            }

            double[] beta = solve(xtx, xty);
            if (beta == null)
            {
                return null;
            }
            // SSres = y'y - 2*beta'X'y + beta'X'X*beta.
            double ssRes = sumYY;
            for (int i = 0; i < numCols; i++)
            {
                ssRes -= 2.0*beta[i]*xty[i];
                for (int j = 0; j < numCols; j++)
                {
                    ssRes += beta[i]*xtx[i][j]*beta[j];
                }
            }
            ssRes = Math.max(ssRes, 0.0);
            double ssTot = sumYY - sumY*sumY/n;

            return new Fit(
                beta[0], beta[1], beta[2], numCols == 4? beta[3]: 0.0, ssTot > 0.0? 1.0 - ssRes/ssTot: 0.0,
                Math.sqrt(ssRes/n), n);
        }   //fit

        /**
         * This method solves the linear equations m*x = b by Gaussian elimination with partial pivoting: for each
         * column, the row with the largest value in that column is swapped up (so the division is by the largest
         * number, which keeps rounding errors small), then the column is eliminated from the rows below. The
         * resulting triangle is solved from the bottom up. The arguments are not changed.
         *
         * @param m specifies the square matrix.
         * @param b specifies the right hand side.
         * @return solution x, null if the matrix is singular.
         */
        private static double[] solve(double[][] m, double[] b)
        {
            int size = b.length;
            double[][] a = new double[size][];
            double[] y = b.clone();
            double scale = 0.0;

            for (int i = 0; i < size; i++)
            {
                a[i] = m[i].clone();
                for (int j = 0; j < size; j++)
                {
                    scale = Math.max(scale, Math.abs(a[i][j]));
                }
            }
            // A pivot this much smaller than the largest coefficient means the columns are (nearly) dependent.
            double minPivot = 1.0e-12*scale;

            for (int col = 0; col < size; col++)
            {
                int pivotRow = col;
                for (int r = col + 1; r < size; r++)
                {
                    if (Math.abs(a[r][col]) > Math.abs(a[pivotRow][col]))
                    {
                        pivotRow = r;
                    }
                }

                if (Math.abs(a[pivotRow][col]) <= minPivot)
                {
                    return null;
                }

                double[] tmpRow = a[col];
                a[col] = a[pivotRow];
                a[pivotRow] = tmpRow;
                double tmp = y[col];
                y[col] = y[pivotRow];
                y[pivotRow] = tmp;

                for (int r = col + 1; r < size; r++)
                {
                    double factor = a[r][col]/a[col][col];
                    for (int c = col; c < size; c++)
                    {
                        a[r][c] -= factor*a[col][c];
                    }
                    y[r] -= factor*y[col];
                }
            }

            double[] x = new double[size];
            for (int r = size - 1; r >= 0; r--)
            {
                double sum = y[r];
                for (int c = r + 1; c < size; c++)
                {
                    sum -= a[r][c]*x[c];
                }
                x[r] = sum/a[r][r];
            }

            return x;
        }   //solve

    }   //class FitAccumulator

    /**
     * This interface is called by forEachWindowedSample for each sample that has a full acceleration window.
     */
    @FunctionalInterface
    public interface WindowedSampleVisitor
    {
        /**
         * This method is called for a sample. The acceleration at the sample is (velocity at hi - velocity at lo)/
         * (timestamp of hi - timestamp of lo).
         *
         * @param index specifies the sample index.
         * @param lo specifies the index of the last sample at least the half window before it.
         * @param hi specifies the index of the first sample at least the half window after it.
         */
        void visit(int index, int lo, int hi);

    }   //interface WindowedSampleVisitor

    /**
     * This method calls the visitor for each recorded sample of a run that has a full acceleration window in the same
     * run: lo, the last sample at least halfWindow before it, and hi, the first sample at least halfWindow after it.
     * Samples whose run field is negative (recorded between runs) are skipped. lo and hi only move forward, so this
     * is one pass over the samples.
     *
     * @param logger specifies the logger holding the samples in time order.
     * @param runField specifies the logger field holding the run index of a sample (negative between runs).
     * @param halfWindow specifies the half acceleration window in seconds.
     * @param visitor specifies the visitor.
     */
    public static void forEachWindowedSample(
        TrcBufferLogger logger, int runField, double halfWindow, WindowedSampleVisitor visitor)
    {
        int numSamples = logger.getSampleCount();
        int lo = 0;
        int hi = 0;

        for (int i = 0; i < numSamples; i++)
        {
            int run = (int) logger.getField(i, runField);
            double time = logger.getTimestamp(i);

            while (lo + 1 < i && time - logger.getTimestamp(lo + 1) >= halfWindow)
            {
                lo++;
            }

            if (hi <= i)
            {
                hi = i + 1;
            }

            while (hi < numSamples && logger.getTimestamp(hi) - time < halfWindow)
            {
                hi++;
            }

            if (run >= 0 && time - logger.getTimestamp(lo) >= halfWindow &&
                (int) logger.getField(lo, runField) == run &&
                hi < numSamples && (int) logger.getField(hi, runField) == run)
            {
                visitor.visit(i, lo, hi);
            }
        }
    }   //forEachWindowedSample

    /**
     * This method computes the velocity PID kP with LQR. Between two control loops (controlPeriod apart), the model
     * says the velocity changes as v' = a*v + b*u, where u is the voltage (or power) beyond the feedforward. LQR finds
     * the kP (u = kP*error) that minimizes the sum over time of (error/maxVelError)^2 + (u/maxControlEffort)^2: a
     * smaller maxVelError gives a larger kP (corrects harder), a smaller maxControlEffort a smaller kP (spends less
     * effort). For a model with one variable, the equation for that kP (the discrete algebraic Riccati equation) is a
     * quadratic, solved directly here.
     *
     * @param fit specifies the model fit.
     * @param maxVelError specifies the velocity error considered large, in units per second.
     * @param maxControlEffort specifies the correction considered large, in volts (or power).
     * @param controlPeriod specifies the control loop period in seconds.
     * @return kP in volts (or power) per unit per second, null if the fit has no usable kV and kA.
     */
    public static Double velocityKp(Fit fit, double maxVelError, double maxControlEffort, double controlPeriod)
    {
        if (fit == null || fit.kV <= 0.0 || fit.kA <= 0.0)
        {
            return null;
        }

        double a = Math.exp(-fit.kV*controlPeriod/fit.kA);
        double b = (1.0 - a)/fit.kV;
        double q = 1.0/(maxVelError*maxVelError);
        double r = 1.0/(maxControlEffort*maxControlEffort);
        // P is the positive root of b^2*P^2 + (r*(1 - a^2) - q*b^2)*P - q*r = 0.
        double c1 = b*b;
        double c2 = r*(1.0 - a*a) - q*b*b;
        double c3 = -q*r;
        double p = (-c2 + Math.sqrt(c2*c2 - 4.0*c1*c3))/(2.0*c1);

        return a*b*p/(r + b*b*p);
    }   //velocityKp

    /**
     * This method computes the position PID kP and kD with LQR on the two variables position and velocity. Between
     * two control loops (controlPeriod apart), the model (without kS, which the feedforward covers) says velocity and
     * position change as v' = a*v + b*u and p' = p + c*v + d*u, with a = exp(-kV*T/kA), b = (1 - a)/kV,
     * c = (kA/kV)*(1 - a) and d = (T - c)/kV (T = controlPeriod). LQR finds the gains of u = kP*error - kV'*velocity
     * that minimize the sum over time of (error/maxPosError)^2 + (velocity/maxVelError)^2 + (u/maxControlEffort)^2.
     * The discrete algebraic Riccati equation has no simple closed form for two variables, so it is solved by
     * iteration. With a fixed target, the PID D term kD*d(error)/dt is -kD*velocity, so kD = kV'.
     *
     * @param fit specifies the model fit.
     * @param maxPosError specifies the position error considered large, in units.
     * @param maxVelError specifies the velocity considered large, in units per second.
     * @param maxControlEffort specifies the correction considered large, in volts (or power).
     * @param controlPeriod specifies the control loop period in seconds.
     * @return position gains, null if the fit has no usable kV and kA or the iteration doesn't converge.
     */
    public static PositionGains positionGains(
        Fit fit, double maxPosError, double maxVelError, double maxControlEffort, double controlPeriod)
    {
        if (fit == null || fit.kV <= 0.0 || fit.kA <= 0.0)
        {
            return null;
        }

        double a = Math.exp(-fit.kV*controlPeriod/fit.kA);
        double b = (1.0 - a)/fit.kV;
        double c = fit.kA/fit.kV*(1.0 - a);
        double d = (controlPeriod - c)/fit.kV;
        double q0 = 1.0/(maxPosError*maxPosError);
        double q1 = 1.0/(maxVelError*maxVelError);
        double r = 1.0/(maxControlEffort*maxControlEffort);
        // State x = (position, velocity): A = [[1, c], [0, a]], B = [d, b]. P is symmetric: p00, p01, p11.
        double p00 = q0;
        double p01 = 0.0;
        double p11 = q1;

        for (int i = 0; i < MAX_RICCATI_ITERATIONS; i++)
        {
            // m = B'P, s = R + B'PB, K = B'PA/s.
            double m0 = d*p00 + b*p01;
            double m1 = d*p01 + b*p11;
            double s = r + m0*d + m1*b;
            // B'PA = [m0, m0*c + m1*a].
            double g0 = m0;
            double g1 = m0*c + m1*a;
            // A'PA.
            double ap00 = p00;
            double ap01 = p00*c + p01*a;
            double ap11 = c*(p00*c + p01*a) + a*(p01*c + p11*a);
            // P' = A'PA - (B'PA)'(B'PA)/s + Q.
            double n00 = ap00 - g0*g0/s + q0;
            double n01 = ap01 - g0*g1/s;
            double n11 = ap11 - g1*g1/s + q1;
            double change = Math.abs(n00 - p00) + Math.abs(n01 - p01) + Math.abs(n11 - p11);

            p00 = n00;
            p01 = n01;
            p11 = n11;
            if (change <= RICCATI_TOLERANCE*(Math.abs(p00) + Math.abs(p11)))
            {
                // u = -K*x with x = (position - target, velocity) and K = B'PA/s: kP = K[0], kD = K[1].
                return new PositionGains(g0/s, g1/s);
            }
        }

        return null;
    }   //positionGains

    /**
     * This method computes motion profile limits (see TrcTrapezoidProfile) that the mechanism can follow within an
     * effort budget, from the model u = kS*sign(v) + kV*v + kA*a + kG*g, for each direction. The budget is the effort
     * the profile may plan to use, less than the motor's maximum so the feedback keeps some to correct errors. The
     * profile asks for the most while accelerating as it reaches the maximum velocity: velocityRatio of the budget
     * left after friction and gravity goes to the velocity (kV*maxVelocity), the rest to the acceleration
     * (kA*maxAcceleration). Decelerating needs the most at low speed, where the velocity term no longer helps brake:
     * maxDeceleration uses the whole budget plus friction (which helps braking). Gravity: g ranges over
     * [gravityMin, gravityMax] over the travel (1 and 1 for an elevator, the cos range for an arm, 0 and 0 without
     * gravity), and each limit uses the worst g for it, e.g. going up an elevator gets a lower velocity than going
     * down. Positive kG is a load toward the negative direction.
     *
     * @param fit specifies the model fit.
     * @param effortBudget specifies the effort the profile may use, in volts (or power).
     * @param gravityMin specifies the smallest gravity factor g over the travel.
     * @param gravityMax specifies the largest gravity factor g over the travel.
     * @param velocityRatio specifies the part of the effort left after friction and gravity that goes to the velocity
     *        (e.g. 0.75), the rest goes to the acceleration.
     * @return profile limits, null if the fit has no usable kV and kA or the budget can't move the mechanism in a
     *         direction.
     */
    public static ProfileLimits profileLimits(
        Fit fit, double effortBudget, double gravityMin, double gravityMax, double velocityRatio)
    {
        if (fit == null || fit.kV <= 0.0 || fit.kA <= 0.0)
        {
            return null;
        }

        // Effort left for motion after friction and the worst gravity, moving up (positive) and down.
        double posMotion = effortBudget - fit.kS - fit.kG*gravityMax;
        double negMotion = effortBudget - fit.kS + fit.kG*gravityMin;
        // Braking at low speed: the motor pushes back with the budget, friction helps, gravity helps or hinders.
        double posBraking = effortBudget + fit.kS + fit.kG*gravityMin;
        double negBraking = effortBudget + fit.kS - fit.kG*gravityMax;

        if (posMotion <= 0.0 || negMotion <= 0.0 || posBraking <= 0.0 || negBraking <= 0.0)
        {
            return null;
        }

        return new ProfileLimits(
            velocityRatio*posMotion/fit.kV, (1.0 - velocityRatio)*posMotion/fit.kA, posBraking/fit.kA,
            velocityRatio*negMotion/fit.kV, (1.0 - velocityRatio)*negMotion/fit.kA, negBraking/fit.kA);
    }   //profileLimits

}   //class TrcMotorModel
