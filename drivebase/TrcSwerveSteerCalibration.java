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

package trclib.drivebase;

import java.io.FileNotFoundException;
import java.io.FileOutputStream;
import java.io.FileReader;
import java.io.PrintStream;
import java.util.Arrays;
import java.util.Scanner;
import java.util.function.IntToDoubleFunction;

import trclib.driverio.TrcDashboard;
import trclib.robotcore.TrcDbgTrace;
import trclib.robotcore.TrcRobot;
import trclib.robotcore.TrcTaskMgr;
import trclib.timer.TrcTimer;

/**
 * This class implements a platform independent steer zero calibration of a swerve drive. The steer zeros are the
 * readings of the absolute steer encoders when the wheels are pointing straight forward. They are kept in a file, so
 * they are still there when the robot code restarts.
 * <p>
 * To calibrate, point all wheels straight forward and call start. It averages the encoder readings for the given time,
 * then saves and applies the zeros.
 */
public class TrcSwerveSteerCalibration
{
    private static final String moduleName = TrcSwerveSteerCalibration.class.getSimpleName();

    /**
     * This interface applies a steer zero to the steering of a swerve module.
     */
    public interface ZeroHandler
    {
        /**
         * This method applies a steer zero to the steering of a swerve module.
         *
         * @param index specifies the swerve module index.
         * @param zero specifies the steer zero in raw encoder units (0.0 to 1.0).
         */
        void applyZero(int index, double zero);

    }   //interface ZeroHandler

    private final TrcDbgTrace tracer = new TrcDbgTrace();
    private final TrcDashboard dashboard = TrcDashboard.getInstance();
    private final String[] encoderNames;
    private final String zerosFilePath;
    private final IntToDoubleFunction encoderReader;
    private final ZeroHandler zeroHandler;
    // Steer zeros in effect, in raw encoder units.
    private final double[] zeros;
    // Sums of the sine and cosine of the readings of each encoder (as an angle), see getAverageZeros.
    private final double[] sinSums;
    private final double[] cosSums;
    private int sampleCount = 0;
    private final TrcTaskMgr.TaskObject calibrationTaskObj;
    // Time the sampling ends, null if not calibrating.
    private Double endTime = null;

    /**
     * Constructor: Creates an instance of the object. It reads the steer zeros from the file. The caller has to apply
     * them (see getZero) when it creates the steer encoders and motors.
     *
     * @param encoderNames specifies the name of the steer encoder of each swerve module, used in the file.
     * @param defaultZeros specifies the steer zeros in raw encoder units if there is no good file, null for all zeros
     *        being 0.0.
     * @param zerosFilePath specifies the path of the file, null if none. Without a file, a calibration is lost when the
     *        robot code restarts.
     * @param encoderReader specifies the method that returns the reading of the steer encoder of a swerve module index
     *        in raw encoder units (0.0 to 1.0 for a turn), without any zero taken out.
     * @param zeroHandler specifies the method that applies a new steer zero after a calibration.
     */
    public TrcSwerveSteerCalibration(
        String[] encoderNames, double[] defaultZeros, String zerosFilePath, IntToDoubleFunction encoderReader,
        ZeroHandler zeroHandler)
    {
        this.encoderNames = encoderNames;
        this.zerosFilePath = zerosFilePath;
        this.encoderReader = encoderReader;
        this.zeroHandler = zeroHandler;

        double[] savedZeros = zerosFilePath != null? readZeros(): null;
        if (savedZeros != null)
        {
            zeros = savedZeros;
        }
        else
        {
            zeros = defaultZeros != null? defaultZeros.clone(): new double[encoderNames.length];
        }
        tracer.traceInfo(
            moduleName, "Steer zeros %s=%s (%s)", Arrays.toString(encoderNames), Arrays.toString(zeros),
            savedZeros != null? zerosFilePath: "built-in defaults");
        sinSums = new double[encoderNames.length];
        cosSums = new double[encoderNames.length];
        calibrationTaskObj = TrcTaskMgr.createTask(moduleName + ".calibrationTask", this::calibrationTask);
    }   //TrcSwerveSteerCalibration

    /**
     * This method returns the steer zero in effect.
     *
     * @param index specifies the swerve module index.
     * @return steer zero in raw encoder units.
     */
    public double getZero(int index)
    {
        return zeros[index];
    }   //getZero

    /**
     * This method starts the calibration: all wheels must be pointing straight forward. A task on the main robot thread
     * samples the steer encoders for the given time, then saves and applies the zeros (see stop).
     *
     * @param sampleTime specifies how long to sample the steer encoders in seconds.
     */
    public void start(double sampleTime)
    {
        sampleCount = 0;
        Arrays.fill(sinSums, 0.0);
        Arrays.fill(cosSums, 0.0);
        endTime = TrcTimer.getCurrentTime() + sampleTime;
        calibrationTaskObj.registerTask(TrcTaskMgr.TaskType.POST_PERIODIC_TASK);
    }   //start

    /**
     * This method checks if the calibration is running.
     *
     * @return true if the calibration is running, false otherwise.
     */
    public boolean isActive()
    {
        return endTime != null;
    }   //isActive

    /**
     * This method cancels the calibration without saving or applying anything.
     */
    public void cancel()
    {
        calibrationTaskObj.unregisterTask();
        endTime = null;
        sampleCount = 0;
    }   //cancel

    /**
     * This method stops the calibration. It applies the averaged zeros and saves them to the file.
     *
     * @return true if the zeros were applied and saved, false if no sample was taken (nothing is applied) or the zeros
     *         could not be saved.
     */
    public boolean stop()
    {
        double[] newZeros = getAverageZeros();
        boolean saved = false;

        cancel();
        if (newZeros != null)
        {
            for (int i = 0; i < zeros.length; i++)
            {
                zeros[i] = newZeros[i];
                zeroHandler.applyZero(i, zeros[i]);
            }

            saved = saveZeros();
            if (saved)
            {
                tracer.traceInfo(moduleName, "Steer zeros applied and saved: %s", Arrays.toString(zeros));
            }
            else
            {
                tracer.traceErr(
                    moduleName, "Steer zeros applied but NOT saved, they are lost at the next restart: %s",
                    Arrays.toString(zeros));
            }
        }
        else
        {
            tracer.traceWarn(moduleName, "Steer zero calibration stopped without samples, nothing changed.");
        }

        return saved;
    }   //stop

    /**
     * This method samples the steer encoders periodically on the main robot thread until the sample time is over, then
     * saves and applies the zeros.
     *
     * @param taskType specifies the type of task being run.
     * @param runMode specifies the competition mode that is running.
     * @param slowPeriodicLoop specifies true if it is running the slow periodic loop on the main robot thread,
     *        false otherwise.
     */
    private void calibrationTask(TrcTaskMgr.TaskType taskType, TrcRobot.RunMode runMode, boolean slowPeriodicLoop)
    {
        for (int i = 0; i < zeros.length; i++)
        {
            double angle = encoderReader.applyAsDouble(i)*2.0*Math.PI;

            sinSums[i] += Math.sin(angle);
            cosSums[i] += Math.cos(angle);
        }
        sampleCount++;

        if (TrcTimer.getCurrentTime() >= endTime)
        {
            stop();
        }
    }   //calibrationTask

    /**
     * This method returns the steer zeros averaged so far: the circular mean of the readings of each encoder.
     * <p>
     * A plain average fails when a wheel's forward position is at the encoder's wrap point: readings jittering
     * between 0.99 and 0.01 average to 0.50, half a turn off. The circular mean treats each reading as a point on a
     * circle (the tip of a clock hand: cos and sin of the reading as an angle), averages the points, and takes the
     * angle of the average point (atan2). Points at 0.99 and 0.01 sit on either side of 12 o'clock, so their average
     * is at 12 o'clock, i.e. 0.00.
     * </p>
     *
     * @return steer zeros averaged so far in raw encoder units (0.0 to 1.0), null if no sample has been taken.
     */
    private double[] getAverageZeros()
    {
        double[] averages = null;

        if (sampleCount > 0)
        {
            averages = new double[zeros.length];
            for (int i = 0; i < averages.length; i++)
            {
                double average = Math.atan2(sinSums[i], cosSums[i])/(2.0*Math.PI);
                averages[i] = average < 0.0? average + 1.0: average;
            }
        }

        return averages;
    }   //getAverageZeros

    /**
     * This method displays the progress of the calibration on the dashboard: the sample count, and for each steer
     * encoder its reading and the zero averaged so far. It displays nothing if the calibration isn't running.
     *
     * @param lineNum specifies the starting line number to display the info on the dashboard.
     * @return updated line number to the next available line on the dashboard.
     */
    public int displayProgress(int lineNum)
    {
        double[] averages = getAverageZeros();

        if (averages != null)
        {
            dashboard.displayPrintf(lineNum++, "Count = %d", sampleCount);
            for (int i = 0; i < averages.length; i++)
            {
                dashboard.displayPrintf(
                    lineNum++, "Encoder: %s=%.3f/%f", encoderNames[i], encoderReader.applyAsDouble(i), averages[i]);
            }
        }

        return lineNum;
    }   //displayProgress

    /**
     * This method saves the steer zeros in effect to the file.
     *
     * @return true if successful, false if there is no file path or the file can't be written.
     */
    private boolean saveZeros()
    {
        boolean success = false;

        if (zerosFilePath != null)
        {
            try (PrintStream out = new PrintStream(new FileOutputStream(zerosFilePath)))
            {
                for (int i = 0; i < zeros.length; i++)
                {
                    out.println(encoderNames[i] + ": " + zeros[i]);
                }
                // PrintStream doesn't throw exceptions when it can't write.
                success = !out.checkError();
            }
            catch (FileNotFoundException e)
            {
                tracer.traceErr(moduleName, "Can't create the steer zeros file: %s", e.getMessage());
            }
        }
        else
        {
            tracer.traceWarn(moduleName, "There is no steer zeros file path.");
        }

        return success;
    }   //saveZeros

    /**
     * This method reads the steer zeros from the file.
     *
     * @return steer zeros in raw encoder units, null if the file doesn't exist or its content is bad.
     */
    private double[] readZeros()
    {
        double[] savedZeros = new double[encoderNames.length];

        try (Scanner in = new Scanner(new FileReader(zerosFilePath)))
        {
            for (int i = 0; i < savedZeros.length; i++)
            {
                String line = in.hasNextLine()? in.nextLine(): "";
                String prefix = encoderNames[i] + ":";

                if (!line.startsWith(prefix))
                {
                    throw new IllegalArgumentException("expected " + prefix + " in line \"" + line + "\"");
                }
                savedZeros[i] = Double.parseDouble(line.substring(prefix.length()));
            }
        }
        catch (FileNotFoundException e)
        {
            tracer.traceWarn(moduleName, "Steer zeros file %s not found, using the built-in defaults.", zerosFilePath);
            savedZeros = null;
        }
        catch (IllegalArgumentException e)
        {
            // A line is missing or wrong, or it has a bad number.
            tracer.traceErr(
                moduleName, "Bad steer zeros file %s, using the built-in defaults, calibrate again: %s",
                zerosFilePath, e.getMessage());
            savedZeros = null;
        }

        return savedZeros;
    }   //readZeros

}   //class TrcSwerveSteerCalibration
