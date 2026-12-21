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
import java.io.FileOutputStream;
import java.io.IOException;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.StandardCharsets;

import trclib.timer.TrcTimer;

/**
 * This class implements a data log writer that writes a WPILib data log file (.wpilog), which WPILib's tools and
 * AdvantageScope can open and graph. It is plain Java with no WPILib dependency, so it works on any platform.
 * <p>
 * Each column becomes a "double" entry named "<logName>/<column name>", with its unit (if any) in the entry metadata
 * as {"unit":"<unit>"}. An extra entry "<logName>/modeTime" records, for each sample, the competition mode elapsed
 * time that the trace log prints, so a moment in the graph can be matched to the trace log lines. Record timestamps
 * are in microseconds from the time the log began, so they always increase.
 * </p><p>
 * append only encodes the records into a memory buffer (no file I/O, no memory allocation unless the buffer has to
 * grow); a writer thread writes the buffer to the file every flush period. If the program crashes, at most the last
 * flush period of data is lost.
 * </p>
 */
public class TrcWpiLogWriter implements TrcDataLogWriter
{
    public static final double DEF_FLUSH_PERIOD = 0.25;     // in seconds
    public static final String FILE_EXTENSION = ".wpilog";
    private static final int DEF_BUFFER_SIZE = 64*1024;
    // File header: magic string, format version 1.0 (minor byte first), then the extra header length and string.
    private static final byte[] MAGIC = "WPILOG".getBytes(StandardCharsets.US_ASCII);
    private static final short VERSION = 0x0100;
    // Record header byte: lengths minus one of the entry ID (bits 0-1), payload size (bits 2-3) and timestamp
    // (bits 4-6). This writer always uses a 4-byte entry ID, a 4-byte payload size and an 8-byte timestamp.
    private static final byte RECORD_HEADER = (byte) 0x7f;
    private static final int RECORD_HEADER_SIZE = 1 + 4 + 4 + 8;
    private static final int DOUBLE_RECORD_SIZE = RECORD_HEADER_SIZE + 8;
    private static final int CONTROL_ENTRY_ID = 0;
    private static final byte CONTROL_START = 0;
    private static final String TYPE_DOUBLE = "double";

    public final TrcDbgTrace tracer = new TrcDbgTrace();

    private final String instanceName;
    private final String filePath;
    private final String logName;
    private final long flushPeriodMs;
    private final Object lock = new Object();
    // Records waiting to be written, filled by append. The writer thread swaps it with writeBuffer.
    private ByteBuffer pendingBuffer = createBuffer(DEF_BUFFER_SIZE);
    // Records being written by the writer thread, only used by it.
    private ByteBuffer writeBuffer = createBuffer(DEF_BUFFER_SIZE);
    private FileOutputStream out = null;
    private Thread writerThread = null;
    private boolean begun = false;
    private boolean closed = false;
    private int numColumns = 0;
    private double startTime = 0.0;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param instanceName specifies the instance name.
     * @param filePath specifies the path of the log file to create.
     * @param logName specifies the log name, the prefix of the entry names.
     * @param flushPeriod specifies how often the writer thread writes to the file, in seconds.
     */
    public TrcWpiLogWriter(String instanceName, String filePath, String logName, double flushPeriod)
    {
        if (flushPeriod <= 0.0)
        {
            throw new IllegalArgumentException(instanceName + ": flushPeriod must be greater than zero.");
        }

        this.instanceName = instanceName;
        this.filePath = filePath;
        this.logName = logName;
        this.flushPeriodMs = Math.max(1L, Math.round(flushPeriod*1000.0));
    }   //TrcWpiLogWriter

    /**
     * Constructor: Creates an instance of the object with the default flush period.
     *
     * @param instanceName specifies the instance name.
     * @param filePath specifies the path of the log file to create.
     * @param logName specifies the log name, the prefix of the entry names.
     */
    public TrcWpiLogWriter(String instanceName, String filePath, String logName)
    {
        this(instanceName, filePath, logName, DEF_FLUSH_PERIOD);
    }   //TrcWpiLogWriter

    /**
     * This method creates a writer for a log file in the trace log folder, named "<current time>_<logName>.wpilog".
     *
     * @param logName specifies the log name, used in the file name and as the prefix of the entry names.
     * @return the created writer, null if no trace log is open.
     */
    public static TrcWpiLogWriter createNextToTraceLog(String logName)
    {
        String traceLogName = TrcDbgTrace.getTraceLogName();
        TrcWpiLogWriter writer = null;

        if (traceLogName != null)
        {
            String filePath =
                new File(traceLogName).getParent() + File.separator + TrcTimer.getEpochTimeString() + "_" +
                logName + FILE_EXTENSION;
            writer = new TrcWpiLogWriter(logName + ".wpilog", filePath, logName);
        }

        return writer;
    }   //createNextToTraceLog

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
     * This method returns the path of the log file.
     *
     * @return log file path.
     */
    public String getFilePath()
    {
        return filePath;
    }   //getFilePath

    //
    // Implements TrcDataLogWriter interface.
    //

    /**
     * This method creates the log file, writes the file header and starts an entry for each column and for the mode
     * time, then starts the writer thread. If the file can't be created, it logs a warning and the writer drops all
     * data.
     *
     * @param names specifies the column names.
     * @param units specifies the column units, an element is null if the column has no unit.
     */
    @Override
    public void begin(String[] names, String[] units)
    {
        synchronized (lock)
        {
            if (begun)
            {
                throw new IllegalStateException(instanceName + ": begin was already called.");
            }
            begun = true;

            try
            {
                out = new FileOutputStream(filePath);
            }
            catch (IOException e)
            {
                tracer.traceWarn(instanceName, "Failed to create %s (%s), data is not logged.", filePath, e);
                closed = true;
                return;
            }

            numColumns = names.length;
            startTime = TrcTimer.getCurrentTime();
            byte[] extraHeader = (
                "TRC " + logName + ", start time " + TrcTimer.getEpochTimeString()).getBytes(StandardCharsets.UTF_8);
            ensureCapacity(MAGIC.length + 2 + 4 + extraHeader.length);
            pendingBuffer.put(MAGIC);
            pendingBuffer.putShort(VERSION);
            pendingBuffer.putInt(extraHeader.length);
            pendingBuffer.put(extraHeader);
            // Entry IDs: columns are 1 to numColumns, the mode time is numColumns + 1.
            for (int i = 0; i < numColumns; i++)
            {
                putStartRecord(
                    i + 1, logName + "/" + names[i], units != null && units[i] != null? unitMetadata(units[i]): "");
            }
            putStartRecord(numColumns + 1, logName + "/modeTime", unitMetadata("s"));

            writerThread = new Thread(this::writerTask, instanceName + ".writer");
            writerThread.start();
        }
    }   //begin

    /**
     * This method appends a sample: one record per column plus the mode time record. It only encodes the records
     * into a memory buffer.
     *
     * @param timestamp specifies the sample time in seconds (TrcTimer.getCurrentTime()).
     * @param values specifies the column values, in column order.
     */
    @Override
    public void append(double timestamp, double[] values)
    {
        synchronized (lock)
        {
            if (begun && !closed)
            {
                long micros = Math.max(0L, Math.round((timestamp - startTime)*1.0e6));

                ensureCapacity((numColumns + 1)*DOUBLE_RECORD_SIZE);
                for (int i = 0; i < numColumns; i++)
                {
                    putDoubleRecord(i + 1, micros, values[i]);
                }
                putDoubleRecord(numColumns + 1, micros, TrcTimer.getModeElapsedTime(timestamp));
            }
        }
    }   //append

    /**
     * This method writes out the data not written yet, stops the writer thread and closes the file. It blocks until
     * the last data is written.
     */
    @Override
    public void close()
    {
        Thread thread;

        synchronized (lock)
        {
            if (closed)
            {
                return;
            }
            closed = true;
            thread = writerThread;
            lock.notifyAll();
        }

        if (thread != null)
        {
            try
            {
                thread.join();
            }
            catch (InterruptedException e)
            {
                Thread.currentThread().interrupt();
            }
        }
    }   //close

    //
    // Record encoding.
    //

    /**
     * This method creates a little-endian byte buffer (the wpilog byte order).
     *
     * @param size specifies the buffer size in bytes.
     * @return the created buffer.
     */
    private static ByteBuffer createBuffer(int size)
    {
        return ByteBuffer.allocate(size).order(ByteOrder.LITTLE_ENDIAN);
    }   //createBuffer

    /**
     * This method returns the metadata of an entry with a unit.
     *
     * @param unit specifies the unit.
     * @return the metadata string.
     */
    private static String unitMetadata(String unit)
    {
        return "{\"unit\":\"" + unit.replace("\\", "\\\\").replace("\"", "\\\"") + "\"}";
    }   //unitMetadata

    /**
     * This method makes sure the pending buffer has room for the specified number of bytes, growing it if needed. It
     * must be called with the lock held.
     *
     * @param size specifies the number of bytes to make room for.
     */
    private void ensureCapacity(int size)
    {
        if (pendingBuffer.remaining() < size)
        {
            ByteBuffer newBuffer = createBuffer(Math.max(pendingBuffer.capacity()*2, pendingBuffer.position() + size));
            pendingBuffer.flip();
            newBuffer.put(pendingBuffer);
            pendingBuffer = newBuffer;
        }
    }   //ensureCapacity

    /**
     * This method writes a record header. It must be called with the lock held and room in the buffer.
     *
     * @param entryId specifies the entry ID.
     * @param payloadSize specifies the payload size in bytes.
     * @param micros specifies the timestamp in microseconds.
     */
    private void putRecordHeader(int entryId, int payloadSize, long micros)
    {
        pendingBuffer.put(RECORD_HEADER);
        pendingBuffer.putInt(entryId);
        pendingBuffer.putInt(payloadSize);
        pendingBuffer.putLong(micros);
    }   //putRecordHeader

    /**
     * This method writes a "double" data record. It must be called with the lock held and room in the buffer.
     *
     * @param entryId specifies the entry ID.
     * @param micros specifies the timestamp in microseconds.
     * @param value specifies the value.
     */
    private void putDoubleRecord(int entryId, long micros, double value)
    {
        putRecordHeader(entryId, 8, micros);
        pendingBuffer.putDouble(value);
    }   //putDoubleRecord

    /**
     * This method writes a control record that starts a "double" entry, at timestamp 0. It must be called with the
     * lock held.
     *
     * @param entryId specifies the entry ID.
     * @param name specifies the entry name.
     * @param metadata specifies the entry metadata, empty if none.
     */
    private void putStartRecord(int entryId, String name, String metadata)
    {
        byte[] nameBytes = name.getBytes(StandardCharsets.UTF_8);
        byte[] typeBytes = TYPE_DOUBLE.getBytes(StandardCharsets.UTF_8);
        byte[] metadataBytes = metadata.getBytes(StandardCharsets.UTF_8);
        int payloadSize = 1 + 4 + 4 + nameBytes.length + 4 + typeBytes.length + 4 + metadataBytes.length;

        ensureCapacity(RECORD_HEADER_SIZE + payloadSize);
        putRecordHeader(CONTROL_ENTRY_ID, payloadSize, 0L);
        pendingBuffer.put(CONTROL_START);
        pendingBuffer.putInt(entryId);
        pendingBuffer.putInt(nameBytes.length);
        pendingBuffer.put(nameBytes);
        pendingBuffer.putInt(typeBytes.length);
        pendingBuffer.put(typeBytes);
        pendingBuffer.putInt(metadataBytes.length);
        pendingBuffer.put(metadataBytes);
    }   //putStartRecord

    //
    // Writer thread.
    //

    /**
     * This method runs on the writer thread: every flush period it takes the pending records and writes them to the
     * file, until the writer is closed, then writes the rest and closes the file.
     */
    private void writerTask()
    {
        boolean done = false;
        boolean writeFailed = false;

        while (!done)
        {
            synchronized (lock)
            {
                if (!closed)
                {
                    try
                    {
                        lock.wait(flushPeriodMs);
                    }
                    catch (InterruptedException e)
                    {
                        closed = true;
                    }
                }
                // Take the pending records: the empty write buffer becomes the pending buffer.
                ByteBuffer records = pendingBuffer;
                pendingBuffer = writeBuffer;
                writeBuffer = records;
                done = closed;
            }

            if (writeBuffer.position() > 0 && !writeFailed)
            {
                try
                {
                    out.write(writeBuffer.array(), 0, writeBuffer.position());
                    out.flush();
                }
                catch (IOException e)
                {
                    tracer.traceWarn(instanceName, "Failed to write %s (%s), data is no longer logged.", filePath, e);
                    writeFailed = true;
                }
            }
            writeBuffer.clear();
        }

        try
        {
            out.close();
        }
        catch (IOException e)
        {
            tracer.traceWarn(instanceName, "Failed to close %s (%s).", filePath, e);
        }
    }   //writerTask

}   //class TrcWpiLogWriter
