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

import java.io.File;
import java.io.FileNotFoundException;
import java.io.PrintStream;
import java.util.Locale;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

import trclib.timer.TrcTimer;

/**
 * This class implements a high resolution data logger. It records samples of numeric fields with a timestamp into a
 * preallocated ring buffer. Sampling does no formatting and no memory allocation, so it can run at a high rate with
 * very little overhead. When the buffer is full, the oldest samples are overwritten. After the logger is stopped, the
 * samples can be read back or dumped to the trace log or a CSV file for post mortem analysis.
 * Samples are taken by a task, either on the IO thread (INPUT_TASK, once per IO loop after the inputs are refreshed)
 * or on its own thread at a specified interval (STANDALONE_TASK).
 * <p>
 * The simplest use is to create it with named columns (name, format, value supplier) and turn on auto-record with a
 * trigger: it records while the trigger is true plus a tail, then dumps the recording on a background thread to the
 * trace log, or to a CSV file next to the trace log file if it is long.
 * </p><p>
 * Streaming: with a stream writer (TrcDataLogWriter), every sample also goes to the writer as it is taken, e.g. into
 * a wpilog file that WPILib's tools and AdvantageScope can graph. The writer writes to storage on its own thread, so
 * a crash loses at most its last flush period instead of the whole recording. startStreaming records the named
 * columns continuously into a wpilog file next to the trace log; setStreamWriter streams with any writer, also
 * together with auto-record (then only the triggered recordings are streamed).
 * </p><p>
 * Life cycle. Sampling is done by the sampling task, which is registered only while the logger is active:
 * <ul>
 * <li>start() / start(source): clears the buffer (head and count back to 0), marks the logger active and registers
 *     the sampling task. Calling it while active restarts the recording from an empty buffer.</li>
 * <li>Each run of the sampling task records one sample (timestamp plus fields) at head, passes it to the stream
 *     writer if there is one, and advances head around the ring buffer.</li>
 * <li>stop(): unregisters the sampling task right away. stopAfter(delay): sets stopTime, and the sampling task
 *     stops itself on the first sample at or after it, so the samples up to stopTime are included. Either way the
 *     samples stay in the buffer until the next start.</li>
 * <li>After the stop, the samples are read with getSampleCount/getTimestamp/getField or written out with dump
 *     (trace log) or dumpCsv (CSV file).</li>
 * </ul>
 * Auto-record drives the same calls from its own task (autoRecordTask, once per IO loop), in this cycle:
 * idle (not active) -> trigger turns true: start -> recording -> trigger turns false: stopTime = now + tailTime ->
 * tail (still active; a true trigger during the tail cancels the stop and the recording continues) -> the sampling
 * task stops itself at the end of the tail -> not active with a recording pending: autoRecordTask starts the dump
 * thread -> idle once the dump is done. While the dump thread is reading the buffer, a true trigger doesn't start a
 * new recording (that data is not recorded); the next loop after the dump starts it.
 * </p><p>
 * Streaming adds a writer to the sampling task: setStreamWriter begins the writer and from then on every sample also
 * goes to it; setStreamWriter(null) or another writer closes it. startStreaming = setStreamWriter(wpilog writer
 * next to the trace log) + start(); stopStreaming = stop() + setStreamWriter(null). The writer only gets samples
 * while the logger is active.
 * </p>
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

    /**
     * This class describes a named column: its name (trace log label, CSV header and stream entry name), its format
     * (e.g. "%.2f"), its unit (e.g. "rpm", for the stream writer) and the method that returns its value. The method is
     * called on the sampling thread with the logger locked, so it must not block or allocate memory.
     */
    public static class Column
    {
        public final String name;
        public final String format;
        public final String unit;
        public final DoubleSupplier source;

        /**
         * Constructor: Creates an instance of the object.
         *
         * @param name specifies the column name.
         * @param format specifies the value format, e.g. "%.2f".
         * @param unit specifies the value unit, e.g. "rpm", null if none.
         * @param source specifies the method that returns the value.
         */
        public Column(String name, String format, String unit, DoubleSupplier source)
        {
            this.name = name;
            this.format = format;
            this.unit = unit;
            this.source = source;
        }   //Column

        /**
         * Constructor: Creates an instance of the object without a unit.
         *
         * @param name specifies the column name.
         * @param format specifies the value format, e.g. "%.2f".
         * @param source specifies the method that returns the value.
         */
        public Column(String name, String format, DoubleSupplier source)
        {
            this(name, format, null, source);
        }   //Column
    }   //class Column

    // Auto-record dumps to the trace log up to this many samples, to a CSV file above it. The trace log also goes to
    // the platform's console log, which may drop lines when many are written at once.
    public static final int DEF_MAX_TRACE_SAMPLES = 300;

    public final TrcDbgTrace tracer = new TrcDbgTrace();

    private final String instanceName;
    private final TrcTaskMgr.TaskType taskType;
    private final long taskInterval;
    private final double[] timestamps;
    private final double[][] samples;
    private final TrcTaskMgr.TaskObject samplingTaskObj;
    private final Object lock = new Object();
    // Provider of the sample fields: columnSource for named columns, or the caller's SampleSource.
    private SampleSource source = null;
    // True while the sampling task is registered and recording (from start until stop or stopTime).
    private volatile boolean active = false;
    // Time (TrcTimer.getCurrentTime) at which the sampling task stops itself, null to keep sampling until stop().
    private Double stopTime = null;
    // Index of the next sample to be written.
    private int head = 0;
    // Number of valid samples in the buffer.
    private int count = 0;
    // Named columns, null if the caller provides a SampleSource.
    private Column[] columns = null;
    private String traceFormat = null;
    private String csvHeader = null;
    private String csvFormat = null;
    private final SampleSource columnSource = this::sampleColumns;
    // Auto-record.
    private TrcTaskMgr.TaskObject autoRecordTaskObj = null;
    private BooleanSupplier autoTrigger = null;
    private double autoTailTime = 0.0;
    private int maxTraceSamples = DEF_MAX_TRACE_SAMPLES;
    // True from the start of an auto-record recording until its dump thread is started.
    private boolean recordingPending = false;
    // True while the dump thread is reading the buffer; auto-record doesn't start a new recording until it's done.
    private volatile boolean dumping = false;
    // Battery voltage at the start of the auto-record recording, shown in the dump header.
    private Double recordStartVoltage = null;
    // Streaming: the writer that gets every sample as it is taken, null if not streaming. Changed under the lock.
    private TrcDataLogWriter streamWriter = null;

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
     * Constructor: Creates an instance of the object with named columns. The logger samples the column suppliers
     * itself, and builds the trace log and CSV formats from the columns.
     *
     * @param instanceName specifies the instance name, also used in the CSV file name of auto-record.
     * @param bufferSize specifies the maximum number of samples in the ring buffer.
     * @param taskType specifies the task type that takes the samples (see the other constructor).
     * @param taskInterval specifies the sampling interval in msec for STANDALONE_TASK.
     * @param columns specifies the columns.
     */
    public TrcBufferLogger(
        String instanceName, int bufferSize, TrcTaskMgr.TaskType taskType, long taskInterval, Column... columns)
    {
        this(instanceName, bufferSize, columns.length, taskType, taskInterval);
        StringBuilder trace = new StringBuilder();
        StringBuilder header = new StringBuilder("time");
        StringBuilder csv = new StringBuilder();

        for (int i = 0; i < columns.length; i++)
        {
            trace.append(i > 0? ", ": "").append(columns[i].name).append('=').append(columns[i].format);
            header.append(',').append(columns[i].name);
            csv.append(i > 0? ",": "").append(columns[i].format);
        }
        this.columns = columns.clone();
        this.traceFormat = trace.toString();
        this.csvHeader = header.toString();
        this.csvFormat = csv.toString();
    }   //TrcBufferLogger

    /**
     * Constructor: Creates an instance of the object with named columns. It samples on the IO thread (INPUT_TASK),
     * once per IO loop after the inputs are refreshed.
     *
     * @param instanceName specifies the instance name, also used in the CSV file name of auto-record.
     * @param bufferSize specifies the maximum number of samples in the ring buffer.
     * @param columns specifies the columns.
     */
    public TrcBufferLogger(String instanceName, int bufferSize, Column... columns)
    {
        this(instanceName, bufferSize, TrcTaskMgr.TaskType.INPUT_TASK, 0, columns);
    }   //TrcBufferLogger

    /**
     * This method creates a logger with named columns whose buffer holds the given duration of samples. The buffer
     * size is computed from the sampling interval: the IO loop interval for INPUT_TASK, taskInterval for
     * STANDALONE_TASK. If the loop runs slower than its interval, the buffer covers more time.
     *
     * @param instanceName specifies the instance name, also used in the CSV file name of auto-record.
     * @param bufferTime specifies how many seconds of samples the buffer holds. Longer recordings keep the most recent
     *        samples.
     * @param taskType specifies the task type that takes the samples (INPUT_TASK or STANDALONE_TASK).
     * @param taskInterval specifies the sampling interval in msec for STANDALONE_TASK, must be greater than zero (a
     *        tight loop has no fixed interval, so use a constructor with a buffer size instead).
     * @param columns specifies the columns.
     * @return the created logger.
     */
    public static TrcBufferLogger createByDuration(
        String instanceName, double bufferTime, TrcTaskMgr.TaskType taskType, long taskInterval, Column... columns)
    {
        long intervalMs = taskType == TrcTaskMgr.TaskType.INPUT_TASK? TrcTaskMgr.IO_INTERVAL_MS: taskInterval;

        if (bufferTime <= 0.0 || intervalMs <= 0)
        {
            throw new IllegalArgumentException(
                instanceName + ": bufferTime and the sampling interval must be greater than zero.");
        }

        int bufferSize = (int) Math.ceil(bufferTime*1000.0/intervalMs);
        return new TrcBufferLogger(instanceName, bufferSize, taskType, taskInterval, columns);
    }   //createByDuration

    /**
     * This method creates a logger with named columns that samples on the IO thread (INPUT_TASK) and whose buffer
     * holds the given duration of samples, computed from the IO loop interval.
     *
     * @param instanceName specifies the instance name, also used in the CSV file name of auto-record.
     * @param bufferTime specifies how many seconds of samples the buffer holds. Longer recordings keep the most recent
     *        samples.
     * @param columns specifies the columns.
     * @return the created logger.
     */
    public static TrcBufferLogger createByDuration(String instanceName, double bufferTime, Column... columns)
    {
        return createByDuration(instanceName, bufferTime, TrcTaskMgr.TaskType.INPUT_TASK, 0, columns);
    }   //createByDuration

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
    // Recording: start, stop and the sampling task.
    //

    /**
     * This method clears the buffer and starts sampling the named columns. If the logger is already active, it is
     * restarted.
     */
    public void start()
    {
        checkColumns();
        start(columnSource);
    }   //start

    /**
     * This method throws if the logger was not created with named columns.
     */
    private void checkColumns()
    {
        if (columns == null)
        {
            throw new IllegalStateException(instanceName + ": logger was not created with named columns.");
        }
    }   //checkColumns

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
                // Restart: stop the current recording, its samples are discarded below.
                stopSampling();
            }

            // Empty the ring buffer and cancel any pending stopAfter, then register the sampling task.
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

                // Record the sample in the slot at head. Once the buffer is full, this overwrites the oldest sample.
                timestamps[head] = currTime;
                source.sample(samples[head]);
                if (streamWriter != null)
                {
                    // The writer copies the values (append must not block), so the slot can be reused later.
                    streamWriter.append(currTime, samples[head]);
                }
                head = (head + 1)%timestamps.length;
                if (count < timestamps.length)
                {
                    count++;
                }

                // stopAfter (or the auto-record tail) ends the recording with this sample once its time is reached.
                if (stopTime != null && currTime >= stopTime)
                {
                    stopSampling();
                }
            }
        }
    }   //samplingTask

    /**
     * This method fills in a sample from the named columns.
     *
     * @param fields specifies the array to fill in.
     */
    private void sampleColumns(double[] fields)
    {
        for (int i = 0; i < columns.length; i++)
        {
            fields[i] = columns[i].source.getAsDouble();
        }
    }   //sampleColumns

    //
    // Reading the samples: getters, trace log dump and CSV file.
    //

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
     *        field order, e.g. "revs=%.3f, rpm=%.0f".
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
     * This method dumps all the samples to the trace log in the format of the named columns.
     *
     * @param tracer specifies the tracer to log to.
     */
    public void dump(TrcDbgTrace tracer)
    {
        checkColumns();
        dump(tracer, traceFormat);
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
     * This method dumps all the samples to a CSV file with the header and format of the named columns.
     *
     * @param filePath specifies the CSV file path.
     * @return true if the file was written, false otherwise.
     */
    public boolean dumpCsv(String filePath)
    {
        checkColumns();
        return dumpCsv(filePath, csvHeader, csvFormat);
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

    //
    // Auto-record: record while a trigger is true, then dump the recording.
    //

    /**
     * This method turns on auto-record: the logger records the named columns while the trigger is true, keeps
     * recording for tailTime after it turns false (turning true again during the tail continues the same recording),
     * then dumps the recording on a background thread: to the trace log if it has at most the max trace samples,
     * otherwise to a CSV file in the trace log folder, with a line in the trace log naming the file. The trigger is
     * checked once per IO loop.
     *
     * @param trigger specifies the method that returns true while recording is wanted, null to turn auto-record off.
     * @param tailTime specifies how long to keep recording after the trigger turns false, in seconds.
     */
    public void setAutoRecord(BooleanSupplier trigger, double tailTime)
    {
        checkColumns();
        if (autoRecordTaskObj == null)
        {
            autoRecordTaskObj = TrcTaskMgr.createTask(instanceName + ".autoRecordTask", this::autoRecordTask);
        }

        autoTrigger = trigger;
        autoTailTime = tailTime;
        if (trigger != null)
        {
            autoRecordTaskObj.registerTask(TrcTaskMgr.TaskType.INPUT_TASK);
        }
        else
        {
            autoRecordTaskObj.unregisterTask();
        }
    }   //setAutoRecord

    /**
     * This method sets the maximum number of samples auto-record dumps to the trace log; longer recordings go to a
     * CSV file.
     *
     * @param maxTraceSamples specifies the maximum number of samples dumped to the trace log.
     */
    public void setMaxTraceSamples(int maxTraceSamples)
    {
        this.maxTraceSamples = maxTraceSamples;
    }   //setMaxTraceSamples

    /**
     * This method is called once per IO loop while auto-record is on to start, extend, stop and dump recordings.
     *
     * @param taskType specifies the type of task being run.
     * @param runMode specifies the competition mode that is running.
     * @param slowPeriodicLoop specifies true if it is running the slow periodic loop on the main robot thread,
     *        false otherwise.
     */
    private void autoRecordTask(TrcTaskMgr.TaskType taskType, TrcRobot.RunMode runMode, boolean slowPeriodicLoop)
    {
        BooleanSupplier trigger = autoTrigger;

        // One pass of the auto-record cycle (see the class Javadoc). Exactly one of the branches below applies:
        // trigger true (start or continue), trigger false while active (tail), or not active with a recording
        // pending (dump).
        if (trigger != null)
        {
            if (trigger.getAsBoolean())
            {
                if (!active)
                {
                    // Trigger is true but logging is not active. It means we need to start logging.
                    // Don't restart while the previous recording is being dumped, the dump holds the buffer.
                    if (!dumping)
                    {
                        recordStartVoltage = TrcRobot.getBatteryVoltage();
                        start(columnSource);
                        recordingPending = true;
                    }
                }
                else
                {
                    // Triggered again during the tail: continue the same recording.
                    synchronized (lock)
                    {
                        stopTime = null;
                    }
                }
            }
            else if (active)
            {
                // Trigger is false but logging is still active. It means we are recording the tail.
                synchronized (lock)
                {
                    // Set the end of the tail only once, when the trigger first turns false. The sampling task stops
                    // the logger when it is reached.
                    if (stopTime == null)
                    {
                        stopTime = TrcTimer.getCurrentTime() + autoTailTime;
                    }
                }
            }
            else if (recordingPending && !dumping)
            {
                // The tail ended and the sampling task stopped the logger: dump the recording on its own thread
                // (writing a file or many trace lines takes too long for the IO loop).
                recordingPending = false;
                dumping = true;
                new Thread(this::autoDump, instanceName + ".dump").start();
            }
        }
    }   //autoRecordTask

    /**
     * This method dumps an auto-record recording. It runs on its own thread.
     */
    private void autoDump()
    {
        try
        {
            int sampleCount = getSampleCount();
            Double endVoltage = TrcRobot.getBatteryVoltage();
            String header = String.format(
                Locale.US, "%s: %d samples, battery=%s->%s V", instanceName, sampleCount,
                recordStartVoltage != null? String.format(Locale.US, "%.2f", recordStartVoltage): "n/a",
                endVoltage != null? String.format(Locale.US, "%.2f", endVoltage): "n/a");

            if (sampleCount <= maxTraceSamples)
            {
                tracer.traceInfo(instanceName, header + ", samples follow.");
                dump(tracer);
            }
            else
            {
                String traceLogName = TrcDbgTrace.getTraceLogName();

                if (traceLogName == null)
                {
                    tracer.traceWarn(instanceName, header + ", not saved: no trace log is open.");
                }
                else
                {
                    String filePath =
                        new File(traceLogName).getParent() + File.separator + TrcTimer.getEpochTimeString() + "_" +
                        instanceName + ".csv";

                    if (dumpCsv(filePath))
                    {
                        tracer.traceInfo(instanceName, header + ", written to " + filePath);
                    }
                    else
                    {
                        tracer.traceWarn(instanceName, header + ", failed to write " + filePath);
                    }
                }
            }
        }
        finally
        {
            dumping = false;
        }
    }   //autoDump

    //
    // Streaming: send every sample to a data log writer as it is taken.
    //

    /**
     * This method sets the stream writer: from now on every sample also goes to the writer as it is taken. It begins
     * the writer with the named columns, and closes the previous writer if any.
     *
     * @param writer specifies the stream writer, null to stop streaming.
     */
    public void setStreamWriter(TrcDataLogWriter writer)
    {
        TrcDataLogWriter prevWriter;

        checkColumns();
        if (writer != null)
        {
            String[] names = new String[columns.length];
            String[] units = new String[columns.length];

            for (int i = 0; i < columns.length; i++)
            {
                names[i] = columns[i].name;
                units[i] = columns[i].unit;
            }
            // Begin the writer before it can get samples. Beginning may open a file, so it's done without the lock.
            writer.begin(names, units);
        }

        // Swap the writers under the lock, so the sampling task sees either the old writer or the new one, never a
        // writer that has been closed.
        synchronized (lock)
        {
            prevWriter = streamWriter;
            streamWriter = writer;
        }

        if (prevWriter != null)
        {
            // Closing may block until its data is written, so it's done without the lock.
            prevWriter.close();
        }
    }   //setStreamWriter

    /**
     * This method starts recording the named columns continuously into a wpilog file in the trace log folder, named
     * "<current time>_<instance name>.wpilog". If the logger is already active, it is restarted.
     *
     * @return true if streaming started, false if no trace log is open (then nothing is started).
     */
    public boolean startStreaming()
    {
        TrcWpiLogWriter writer = TrcWpiLogWriter.createNextToTraceLog(instanceName);
        boolean started = false;

        checkColumns();
        if (writer == null)
        {
            tracer.traceWarn(instanceName, "Streaming not started: no trace log is open.");
        }
        else
        {
            setStreamWriter(writer);
            start();
            tracer.traceInfo(instanceName, "Streaming to " + writer.getFilePath());
            started = true;
        }

        return started;
    }   //startStreaming

    /**
     * This method stops sampling and closes the stream writer, which writes out the data not written yet (it may
     * block until then). Call it before the program ends, e.g. when the competition mode stops, or the last flush
     * period of data is lost.
     */
    public void stopStreaming()
    {
        stop();
        setStreamWriter(null);
    }   //stopStreaming

}   //class TrcBufferLogger
