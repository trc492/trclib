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

import java.io.FileOutputStream;
import java.io.IOException;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.StandardCharsets;
import java.util.HashSet;

/**
 * This class implements a writer of WPILib data log files (.wpilog), which WPILib's tools and AdvantageScope can open
 * and graph. It is plain Java with no WPILib dependency, so it works on any platform. TrcDataLog uses it for the data
 * log of each robot mode.
 * <p>
 * Life cycle:
 * <ul>
 * <li>open: creates the file, writes the file header and starts the writer thread.</li>
 * <li>startEntry: starts an entry (name, type, metadata) and returns its ID. Entries can be started at any time:
 *     the wpilog format allows a start record anywhere in the file. addStructSchema logs the schema of a struct type
 *     once per file, before the first entry of that type.</li>
 * <li>appendDouble/appendBoolean/appendString/appendDoubles: append a value of an entry with its timestamp. They only
 *     encode the record into a memory buffer (no file I/O, no memory allocation unless the buffer has to grow), so
 *     they can be called from any thread, including time critical ones.</li>
 * <li>The writer thread writes the buffered records to the file every flush period. If the program crashes, at most
 *     the last flush period of data is lost.</li>
 * <li>close: wakes the writer thread, which writes out the rest and closes the file. Appending after close has no
 *     effect.</li>
 * </ul>
 * Timestamps are in microseconds and must not be negative (the wpilog format stores them unsigned).
 * </p>
 */
public class TrcWpiLogWriter
{
    public static final double DEF_FLUSH_PERIOD = 0.25;     // in seconds
    public static final String FILE_EXTENSION = ".wpilog";
    // Entry types (WPILib data log type strings).
    public static final String TYPE_DOUBLE = "double";
    public static final String TYPE_BOOLEAN = "boolean";
    public static final String TYPE_STRING = "string";
    public static final String TYPE_DOUBLE_ARRAY = "double[]";
    public static final String TYPE_STRUCT_PREFIX = "struct:";
    private static final String TYPE_STRUCT_SCHEMA = "structschema";
    private static final String SCHEMA_ENTRY_PREFIX = "/.schema/";
    private static final int DEF_BUFFER_SIZE = 64*1024;
    // File header: magic string, format version 1.0 (minor byte first), then the extra header length and string.
    private static final byte[] MAGIC = "WPILOG".getBytes(StandardCharsets.US_ASCII);
    private static final short VERSION = 0x0100;
    // Record header byte: lengths minus one of the entry ID (bits 0-1), payload size (bits 2-3) and timestamp
    // (bits 4-6). This writer always uses a 4-byte entry ID, a 4-byte payload size and an 8-byte timestamp.
    private static final byte RECORD_HEADER = (byte) 0x7f;
    private static final int RECORD_HEADER_SIZE = Byte.BYTES + Integer.BYTES + Integer.BYTES + Long.BYTES;
    private static final int CONTROL_ENTRY_ID = 0;
    private static final byte CONTROL_START = 0;

    /**
     * This enum specifies the writer state. It only moves forward: NEW -> OPEN -> CLOSED, or NEW -> CLOSED if open
     * fails or close is called first. A closed writer can't be opened again.
     */
    private enum State
    {
        // Created, open not called yet: nothing can be written.
        NEW,
        // File created and writer thread running: entries and values are written.
        OPEN,
        // Closed (or the file couldn't be created): nothing more is written.
        CLOSED
    }   //enum State

    public final TrcDbgTrace tracer = new TrcDbgTrace();

    private final String instanceName;
    private final String filePath;
    private final long flushPeriodMs;
    private final Object lock = new Object();
    // Records waiting to be written, filled by the append methods. The writer thread swaps it with writeBuffer.
    private ByteBuffer pendingBuffer = createBuffer(DEF_BUFFER_SIZE);
    // Records being written by the writer thread, only used by it.
    private ByteBuffer writeBuffer = createBuffer(DEF_BUFFER_SIZE);
    // Struct types whose schema is already in the file.
    private final HashSet<String> structSchemas = new HashSet<>();
    private FileOutputStream out = null;
    private Thread writerThread = null;
    private State state = State.NEW;
    // ID of the last entry started; entry 0 is the control entry, so data entries start at 1.
    private int lastEntryId = 0;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param instanceName specifies the instance name.
     * @param filePath specifies the path of the log file to create.
     * @param flushPeriod specifies how often the writer thread writes to the file, in seconds.
     */
    public TrcWpiLogWriter(String instanceName, String filePath, double flushPeriod)
    {
        if (flushPeriod <= 0.0)
        {
            throw new IllegalArgumentException(instanceName + ": flushPeriod must be greater than zero.");
        }

        this.instanceName = instanceName;
        this.filePath = filePath;
        this.flushPeriodMs = Math.max(1L, Math.round(flushPeriod*1000.0));
    }   //TrcWpiLogWriter

    /**
     * Constructor: Creates an instance of the object with the default flush period.
     *
     * @param instanceName specifies the instance name.
     * @param filePath specifies the path of the log file to create.
     */
    public TrcWpiLogWriter(String instanceName, String filePath)
    {
        this(instanceName, filePath, DEF_FLUSH_PERIOD);
    }   //TrcWpiLogWriter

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

    /**
     * This method creates the log file, writes the file header and starts the writer thread. It can be called only
     * once, on a new writer.
     *
     * @param extraHeader specifies the extra header string of the file (free text, e.g. what the log is).
     * @return true if the file was created, false if it failed (a warning is logged and the writer drops all data).
     */
    public boolean open(String extraHeader)
    {
        synchronized (lock)
        {
            if (state != State.NEW)
            {
                throw new IllegalStateException(instanceName + ": open was already called or the writer is closed.");
            }

            try
            {
                out = new FileOutputStream(filePath);
            }
            catch (IOException e)
            {
                tracer.traceWarn(instanceName, "Failed to create %s (%s), data is not logged.", filePath, e);
                state = State.CLOSED;
                return false;
            }
            state = State.OPEN;

            // The file header goes first in the buffer, so the writer thread writes it before any record.
            byte[] headerBytes = extraHeader.getBytes(StandardCharsets.UTF_8);
            ensureCapacity(MAGIC.length + Short.BYTES + Integer.BYTES + headerBytes.length);
            pendingBuffer.put(MAGIC);
            pendingBuffer.putShort(VERSION);
            pendingBuffer.putInt(headerBytes.length);
            pendingBuffer.put(headerBytes);

            writerThread = new Thread(this::writerTask, instanceName + ".writer");
            writerThread.start();
            return true;
        }
    }   //open

    /**
     * This method checks if the writer is open, i.e. it was opened successfully and is not closed yet (OPEN state).
     *
     * @return true if the writer is open, false otherwise.
     */
    public boolean isOpen()
    {
        synchronized (lock)
        {
            return state == State.OPEN;
        }
    }   //isOpen

    /**
     * This method starts an entry: it gives it the next entry ID and writes its start record.
     *
     * @param name specifies the entry name, e.g. "Intake/current".
     * @param type specifies the entry type, e.g. TYPE_DOUBLE or TYPE_STRUCT_PREFIX + "Pose2d".
     * @param metadata specifies the entry metadata, e.g. {"unit":"A"}, empty if none.
     * @param micros specifies the timestamp of the start record in microseconds.
     * @return the entry ID, 0 if the writer is not open (appending to entry 0 does nothing).
     */
    public int startEntry(String name, String type, String metadata, long micros)
    {
        synchronized (lock)
        {
            int entryId = 0;

            if (state == State.OPEN)
            {
                entryId = ++lastEntryId;
                putStartRecord(entryId, name, type, metadata, micros);
            }

            return entryId;
        }
    }   //startEntry

    /**
     * This method logs the schema of a struct type in the file, once: an entry "/.schema/struct:<typeName>" of type
     * "structschema" with the schema text as its only value (WPILib's struct format, e.g. "double x;double y"). The
     * schemas of the struct types it uses must be added first. It does nothing if the schema is already in the file.
     *
     * @param typeName specifies the struct type name, e.g. "Translation2d".
     * @param schema specifies the struct schema.
     * @param micros specifies the timestamp of the records in microseconds.
     */
    public void addStructSchema(String typeName, String schema, long micros)
    {
        synchronized (lock)
        {
            if (state == State.OPEN && structSchemas.add(typeName))
            {
                int entryId = startEntry(
                    SCHEMA_ENTRY_PREFIX + TYPE_STRUCT_PREFIX + typeName, TYPE_STRUCT_SCHEMA, "", micros);
                byte[] schemaBytes = schema.getBytes(StandardCharsets.UTF_8);

                ensureCapacity(RECORD_HEADER_SIZE + schemaBytes.length);
                putRecordHeader(entryId, schemaBytes.length, micros);
                pendingBuffer.put(schemaBytes);
            }
        }
    }   //addStructSchema

    /**
     * This method appends a value of a "double" entry.
     *
     * @param entryId specifies the entry ID (from startEntry).
     * @param micros specifies the timestamp in microseconds.
     * @param value specifies the value.
     */
    public void appendDouble(int entryId, long micros, double value)
    {
        synchronized (lock)
        {
            if (entryId > 0 && state == State.OPEN)
            {
                ensureCapacity(RECORD_HEADER_SIZE + Double.BYTES);
                putRecordHeader(entryId, Double.BYTES, micros);
                pendingBuffer.putDouble(value);
            }
        }
    }   //appendDouble

    /**
     * This method appends a value of a "boolean" entry.
     *
     * @param entryId specifies the entry ID (from startEntry).
     * @param micros specifies the timestamp in microseconds.
     * @param value specifies the value.
     */
    public void appendBoolean(int entryId, long micros, boolean value)
    {
        synchronized (lock)
        {
            if (entryId > 0 && state == State.OPEN)
            {
                ensureCapacity(RECORD_HEADER_SIZE + Byte.BYTES);
                putRecordHeader(entryId, Byte.BYTES, micros);
                pendingBuffer.put((byte) (value? 1: 0));
            }
        }
    }   //appendBoolean

    /**
     * This method appends a value of a "string" entry.
     *
     * @param entryId specifies the entry ID (from startEntry).
     * @param micros specifies the timestamp in microseconds.
     * @param value specifies the value.
     */
    public void appendString(int entryId, long micros, String value)
    {
        byte[] valueBytes = value.getBytes(StandardCharsets.UTF_8);

        synchronized (lock)
        {
            if (entryId > 0 && state == State.OPEN)
            {
                ensureCapacity(RECORD_HEADER_SIZE + valueBytes.length);
                putRecordHeader(entryId, valueBytes.length, micros);
                pendingBuffer.put(valueBytes);
            }
        }
    }   //appendString

    /**
     * This method appends a value made of doubles: a "double[]" entry, or a struct entry whose fields are all
     * doubles (e.g. Pose2d: translation x, y, rotation value), which is encoded the same way.
     *
     * @param entryId specifies the entry ID (from startEntry).
     * @param micros specifies the timestamp in microseconds.
     * @param values specifies the array holding the doubles.
     * @param count specifies how many doubles of the array to write, from the first one.
     */
    public void appendDoubles(int entryId, long micros, double[] values, int count)
    {
        synchronized (lock)
        {
            if (entryId > 0 && state == State.OPEN)
            {
                ensureCapacity(RECORD_HEADER_SIZE + count*Double.BYTES);
                putRecordHeader(entryId, count*Double.BYTES, micros);
                for (int i = 0; i < count; i++)
                {
                    pendingBuffer.putDouble(values[i]);
                }
            }
        }
    }   //appendDoubles

    /**
     * This method closes the writer: the writer thread writes out the data not written yet and closes the file. It
     * blocks until the last data is written.
     */
    public void close()
    {
        Thread thread;

        synchronized (lock)
        {
            if (state == State.CLOSED)
            {
                return;
            }
            // From NEW (never opened) there is no file or writer thread: the writer just becomes unusable.
            state = State.CLOSED;
            thread = writerThread;
            // Wake the writer thread up from its flush period wait, so it writes the rest right away.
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
     * This method writes a control record that starts an entry. It must be called with the lock held.
     *
     * @param entryId specifies the entry ID.
     * @param name specifies the entry name.
     * @param type specifies the entry type.
     * @param metadata specifies the entry metadata, empty if none.
     * @param micros specifies the timestamp in microseconds.
     */
    private void putStartRecord(int entryId, String name, String type, String metadata, long micros)
    {
        byte[] nameBytes = name.getBytes(StandardCharsets.UTF_8);
        byte[] typeBytes = type.getBytes(StandardCharsets.UTF_8);
        byte[] metadataBytes = metadata.getBytes(StandardCharsets.UTF_8);
        // Payload: control type, entry ID, then name, type and metadata, each as a length and its bytes.
        int payloadSize =
            Byte.BYTES + Integer.BYTES + Integer.BYTES + nameBytes.length + Integer.BYTES + typeBytes.length +
            Integer.BYTES + metadataBytes.length;

        ensureCapacity(RECORD_HEADER_SIZE + payloadSize);
        putRecordHeader(CONTROL_ENTRY_ID, payloadSize, micros);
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
     * file, until the writer is closed, then writes the rest and closes the file. The records are swapped out under
     * the lock and written without it, so the append methods never wait for the file.
     */
    private void writerTask()
    {
        boolean done = false;
        boolean writeFailed = false;

        while (!done)
        {
            synchronized (lock)
            {
                if (state != State.CLOSED)
                {
                    try
                    {
                        lock.wait(flushPeriodMs);
                    }
                    catch (InterruptedException e)
                    {
                        state = State.CLOSED;
                    }
                }
                // Take the pending records: the empty write buffer becomes the pending buffer.
                ByteBuffer records = pendingBuffer;
                pendingBuffer = writeBuffer;
                writeBuffer = records;
                done = state == State.CLOSED;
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
