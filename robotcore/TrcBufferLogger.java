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

package trclib.robotcore;

import java.io.FileNotFoundException;
import java.io.PrintStream;
import java.util.Locale;

import trclib.timer.TrcTimer;

/**
 * This class implements a high resolution data logger. It records samples of numeric fields with a timestamp into a
 * preallocated ring buffer. Sampling does no formatting and no memory allocation, so it can run at a high rate with
 * very little overhead. When the buffer is full, the oldest samples are overwritten. After the logger is stopped, the
 * samples can be read back or dumped to the trace log or a CSV file for post mortem analysis.
 * Samples are taken by a task, either on the IO thread (INPUT_TASK, once per IO loop after the inputs are refreshed)
 * or on its own thread at a specified interval (STANDALONE_TASK).
 */
public class TrcBufferLogger
{
    /**
     * This interface is implemented by the caller to provide the data of a sample.
     */
    public interface SampleSource
    {
        /**
         * This method is called to fill in the fields of a sample. It is called with the logger locked, so it must
         * not block. It should not allocate memory either.
         *
         * @param fields specifies the array to fill in, one element per field.
         */
        void sample(double[] fields);
    }   //interface SampleSource

    private final String instanceName;
    private final TrcTaskMgr.TaskType taskType;
    private final long taskInterval;
    private final double[] timestamps;
    private final double[][] samples;
    private final TrcTaskMgr.TaskObject samplingTaskObj;
    private final Object lock = new Object();
    private SampleSource source = null;
    private volatile boolean active = false;
    private Double stopTime = null;
    // Index of the next sample to be written.
    private int head = 0;
    // Number of valid samples in the buffer.
    private int count = 0;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param instanceName specifies the instance name.
     * @param bufferSize specifies the maximum number of samples in the ring buffer.
     * @param numFields specifies the number of fields in each sample.
     * @param taskType specifies the task type that takes the samples: INPUT_TASK samples on the IO thread once per IO
     *        loop, after the inputs are refreshed, so it adds no hardware reads. STANDALONE_TASK samples on its own
     *        thread at taskInterval. Note that sensor values may be cached by the platform (e.g. bulk caching), so
     *        sampling faster than the cache is refreshed only records duplicate values.
     * @param taskInterval specifies the sampling interval in msec for STANDALONE_TASK, 0 to sample in a tight loop.
     *        It is ignored for INPUT_TASK.
     */
    public TrcBufferLogger(
        String instanceName, int bufferSize, int numFields, TrcTaskMgr.TaskType taskType, long taskInterval)
    {
        if (bufferSize <= 0 || numFields <= 0)
        {
            throw new IllegalArgumentException(
                instanceName + ": bufferSize and numFields must be greater than zero.");
        }

        if (taskType != TrcTaskMgr.TaskType.INPUT_TASK && taskType != TrcTaskMgr.TaskType.STANDALONE_TASK)
        {
            throw new IllegalArgumentException(instanceName + ": taskType must be INPUT_TASK or STANDALONE_TASK.");
        }

        if (taskInterval < 0)
        {
            throw new IllegalArgumentException(instanceName + ": taskInterval must not be negative.");
        }

        this.instanceName = instanceName;
        this.taskType = taskType;
        this.taskInterval = taskInterval;
        this.timestamps = new double[bufferSize];
        this.samples = new double[bufferSize][numFields];
        this.samplingTaskObj = TrcTaskMgr.createTask(instanceName + ".samplingTask", this::samplingTask);
    }   //TrcBufferLogger

    /**
     * Constructor: Creates an instance of the object. It samples on the IO thread (INPUT_TASK), once per IO loop
     * after the inputs are refreshed.
     *
     * @param instanceName specifies the instance name.
     * @param bufferSize specifies the maximum number of samples in the ring buffer.
     * @param numFields specifies the number of fields in each sample.
     */
    public TrcBufferLogger(String instanceName, int bufferSize, int numFields)
    {
        this(instanceName, bufferSize, numFields, TrcTaskMgr.TaskType.INPUT_TASK, 0);
    }   //TrcBufferLogger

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
     * This method clears the buffer and starts sampling. If the logger is already active, it is restarted.
     *
     * @param source specifies the object that provides the sample data.
     */
    public void start(SampleSource source)
    {
        if (source == null)
        {
            throw new IllegalArgumentException(instanceName + ": source must not be null.");
        }

        synchronized (lock)
        {
            if (active)
            {
                stopSampling();
            }

            this.source = source;
            head = 0;
            count = 0;
            stopTime = null;
            active = true;
            if (taskType == TrcTaskMgr.TaskType.STANDALONE_TASK)
            {
                samplingTaskObj.registerTask(taskType, taskInterval);
            }
            else
            {
                samplingTaskObj.registerTask(taskType);
            }
        }
    }   //start

    /**
     * This method stops sampling. The samples in the buffer are kept.
     */
    public void stop()
    {
        synchronized (lock)
        {
            if (active)
            {
                stopSampling();
            }
        }
    }   //stop

    /**
     * This method stops sampling after the specified delay, like the post trigger time of an oscilloscope. It has no
     * effect if the logger is not active.
     *
     * @param delay specifies the delay in seconds.
     */
    public void stopAfter(double delay)
    {
        synchronized (lock)
        {
            if (active)
            {
                stopTime = TrcTimer.getCurrentTime() + delay;
            }
        }
    }   //stopAfter

    /**
     * This method stops sampling. It must be called with the lock held.
     */
    private void stopSampling()
    {
        active = false;
        stopTime = null;
        samplingTaskObj.unregisterTask();
    }   //stopSampling

    /**
     * This method checks if the logger is sampling.
     *
     * @return true if the logger is sampling, false otherwise.
     */
    public boolean isActive()
    {
        return active;
    }   //isActive

    /**
     * This method is called periodically to take a sample and record it in the buffer.
     *
     * @param taskType specifies the type of task being run.
     * @param runMode specifies the competition mode (e.g. Autonomous, TeleOp, Test).
     * @param slowPeriodicLoop specifies true if it is running the slow periodic loop on the main robot thread,
     *        false otherwise.
     */
    private void samplingTask(TrcTaskMgr.TaskType taskType, TrcRobot.RunMode runMode, boolean slowPeriodicLoop)
    {
        synchronized (lock)
        {
            if (active)
            {
                double currTime = TrcTimer.getCurrentTime();

                timestamps[head] = currTime;
                source.sample(samples[head]);
                head = (head + 1)%timestamps.length;
                if (count < timestamps.length)
                {
                    count++;
                }

                if (stopTime != null && currTime >= stopTime)
                {
                    stopSampling();
                }
            }
        }
    }   //samplingTask

    /**
     * This method returns the number of samples in the buffer.
     *
     * @return number of samples.
     */
    public int getSampleCount()
    {
        synchronized (lock)
        {
            return count;
        }
    }   //getSampleCount

    /**
     * This method returns the timestamp of the specified sample.
     *
     * @param index specifies the sample index, 0 being the oldest sample.
     * @return timestamp of the sample in seconds.
     */
    public double getTimestamp(int index)
    {
        synchronized (lock)
        {
            return timestamps[getBufferIndex(index)];
        }
    }   //getTimestamp

    /**
     * This method returns the value of a field of the specified sample.
     *
     * @param index specifies the sample index, 0 being the oldest sample.
     * @param field specifies the field index.
     * @return field value.
     */
    public double getField(int index, int field)
    {
        synchronized (lock)
        {
            return samples[getBufferIndex(index)][field];
        }
    }   //getField

    /**
     * This method converts a sample index to the buffer index. It must be called with the lock held.
     *
     * @param index specifies the sample index, 0 being the oldest sample.
     * @return buffer index.
     */
    private int getBufferIndex(int index)
    {
        if (index < 0 || index >= count)
        {
            throw new IndexOutOfBoundsException(
                instanceName + ": index " + index + " out of range [0, " + count + ").");
        }

        return (head - count + index + timestamps.length)%timestamps.length;
    }   //getBufferIndex

    /**
     * This method dumps the samples to the trace log, one line per sample, as "t=<timestamp>, " followed by the
     * fields formatted with the given format. The logger must be stopped.
     *
     * @param tracer specifies the tracer to log to.
     * @param format specifies the format of the fields, one floating point conversion (e.g. %.3f, %.0f) per field in
     *        field order, e.g. "rev=%.3f, rpm=%.0f".
     */
    public void dump(TrcDbgTrace tracer, String format)
    {
        synchronized (lock)
        {
            checkStopped();
            String lineFormat = "t=%.4f, " + format;
            Object[] args = new Object[samples[0].length + 1];

            for (int i = 0; i < count; i++)
            {
                tracer.traceInfo(instanceName, formatSample(lineFormat, args, i));
            }
        }
    }   //dump

    /**
     * This method writes the samples to a CSV file: the header line, then one line per sample with the timestamp in
     * the first column followed by the fields formatted with the given format. The logger must be stopped.
     *
     * @param filePath specifies the path of the CSV file.
     * @param header specifies the header line, e.g. "time,rev,rpm".
     * @param format specifies the format of the fields, one floating point conversion per field in field order,
     *        e.g. "%.3f,%.0f".
     * @return true if successful, false if the file cannot be written.
     */
    public boolean dumpCsv(String filePath, String header, String format)
    {
        synchronized (lock)
        {
            checkStopped();
            try (PrintStream out = new PrintStream(filePath))
            {
                String lineFormat = "%.4f," + format;
                Object[] args = new Object[samples[0].length + 1];

                out.print(header + "\r\n");
                for (int i = 0; i < count; i++)
                {
                    out.print(formatSample(lineFormat, args, i) + "\r\n");
                }
                return !out.checkError();
            }
            catch (FileNotFoundException e)
            {
                return false;
            }
        }
    }   //dumpCsv

    /**
     * This method throws an exception if the logger is still sampling.
     */
    private void checkStopped()
    {
        if (active)
        {
            throw new IllegalStateException(instanceName + ": logger must be stopped before dumping.");
        }
    }   //checkStopped

    /**
     * This method formats a sample with the timestamp as the first argument. It must be called with the lock held.
     *
     * @param lineFormat specifies the format, with the timestamp conversion first.
     * @param args specifies the argument array to reuse, one element larger than the number of fields.
     * @param index specifies the sample index, 0 being the oldest sample.
     * @return formatted sample.
     */
    private String formatSample(String lineFormat, Object[] args, int index)
    {
        int bufIndex = getBufferIndex(index);
        double[] fields = samples[bufIndex];

        args[0] = timestamps[bufIndex];
        for (int i = 0; i < fields.length; i++)
        {
            args[i + 1] = fields[i];
        }

        return String.format(Locale.US, lineFormat, args);
    }   //formatSample

}   //class TrcBufferLogger
