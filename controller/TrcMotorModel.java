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
 * acceleration. u is in volts for a motor whose power is a voltage (power times battery voltage), or in power for a
 * motor whose power is a command to its own controller (e.g. a CR servo). Velocity and acceleration are in the
 * mechanism's units (e.g. inches, degrees or revolutions per second).
 * </p>
 * <p>
 * Fitting the model means finding the kS, kV and kA whose u matches the recorded u as closely as possible over all
 * the samples, by least squares (the sum of the squared differences is the smallest). From the model, LQR (linear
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
        public final double rSquared;
        public final double rmse;
        public final int numSamples;

        /**
         * Constructor: Creates an instance of the object.
         *
         * @param kS specifies the static gain in volts (or power).
         * @param kV specifies the velocity gain in volts (or power) per unit per second.
         * @param kA specifies the acceleration gain in volts (or power) per unit per second squared.
         * @param rSquared specifies the coefficient of determination of the fit (1.0 = perfect).
         * @param rmse specifies the root-mean-square error of the fit in volts (or power).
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
     * This class does the least squares fit of u = kS*sign(v) + kV*v + kA*a: it finds the kS, kV and kA that make the
     * sum of the squared differences between the model's u and the recorded u the smallest. That best set is the
     * solution of three linear equations in kS, kV and kA (the normal equations), whose coefficients are sums over
     * the samples. So each sample is added to the sums as it comes (add), and the equations are solved at the end
     * (fit), without storing the samples.
     */
    public static class FitAccumulator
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
         * @param velocity specifies the velocity.
         * @param acceleration specifies the acceleration.
         * @param u specifies the applied voltage (or power).
         */
        public void add(double velocity, double acceleration, double u)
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
                xty[i] += row[i]*u;
            }
            sumY += u;
            sumYY += u*u;
            n++;
        }   //add

        /**
         * This method solves the normal equations.
         *
         * @return the fit, null if there are too few samples or the equations are singular (e.g. no acceleration).
         */
        public Fit fit()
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

}   //class TrcMotorModel
