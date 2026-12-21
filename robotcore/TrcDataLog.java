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

import trclib.dataprocessor.TrcUtil;
import trclib.pathdrive.TrcPose2D;
import trclib.pathdrive.TrcPose3D;
import trclib.timer.TrcTimer;

/**
 * This class implements the data log: numbers of the robot (subsystem state, sensor values, poses) logged with their
 * time into a WPILib data log file (.wpilog), one file per robot mode next to the trace log, for graphing in
 * AdvantageScope or WPILib's DataLogTool. It follows WPILib's DataLogManager and typed log entries. The trace log
 * records what the code decided (text), the data log records the numbers.
 * <p>
 * Life cycle:
 * <ul>
 * <li>Code that logs creates its entries once, e.g. as fields of a subsystem: new TrcDataLog.DoubleEntry(
 *     "Intake/current", "A"). Entries can be created at any time, also before a file is open.</li>
 * <li>open: at the start of a robot mode the robot code opens the data log file next to the trace log
 *     ("<date/time>[!<fileName>].wpilog").</li>
 * <li>append: each entry's append caches the value as its last value and, while a file is open, writes it with its
 *     time. The first append after a file is opened also starts the entry in that file (writes its name, type and
 *     unit). Appending only encodes into a memory buffer; the file is written by the writer's own thread.</li>
 * <li>getLastValue: returns the last appended value, also when no file is open, so the Dashboard can display the
 *     logged values without reading the hardware again.</li>
 * <li>markModeStart: the platform library marks the start of the robot mode (e.g. the match start) like it does for
 *     the trace log, so both files are renamed with the same date-time stamp.</li>
 * <li>close: at the end of the robot mode the robot code closes the file, which writes out the rest, and renames it
 *     like the trace log: "<mode start date/time>!<fileName>.wpilog".</li>
 * </ul>
 * Record timestamps are the TrcTimer platform time base in microseconds (TrcTimer.getNanoTime()/1000), the same clock
 * and unit as WPILib's data log on FRC, so they match TrcTimer.getCurrentTime() everywhere.
 * </p>
 */
public class TrcDataLog
{
    private static final String moduleName = TrcDataLog.class.getSimpleName();
    private static final TrcDbgTrace staticTracer = new TrcDbgTrace();
    // Writer of the open data log file, null if no file is open. Entries read it on every append.
    private static volatile TrcWpiLogWriter writer = null;
    // Pose struct entries convert trclib's inches to WPILib's meters.
    // Epoch time in msec of the start of the robot mode, null if not marked (see markModeStart).
    private static Long modeStartEpochTime = null;

    /**
     * This method opens the data log file for the robot mode. The file goes in the specified folder, named with the
     * date-time stamp and the specified file name: "<date/time>[!<fileName>].wpilog".
     *
     * @param folderPath specifies the folder path, usually the trace log folder.
     * @param fileName specifies the file name without date-time stamp and extension, null if none.
     * @return true if the file was opened, false if a data log is already open or the file couldn't be created.
     */
    public static boolean open(String folderPath, String fileName)
    {
        synchronized (TrcDataLog.class)
        {
            if (writer != null)
            {
                staticTracer.traceErr(moduleName, "Data log is already open: " + writer.getFilePath());
                return false;
            }

            File folder = new File(folderPath);
            if (!folder.exists())
            {
                folder.mkdirs();
            }

            String filePath =
                folderPath + File.separator + TrcTimer.getEpochTimeString() + (fileName != null? "!" + fileName: "") +
                TrcWpiLogWriter.FILE_EXTENSION;
            TrcWpiLogWriter newWriter = new TrcWpiLogWriter(moduleName, filePath);
            boolean success = newWriter.open("TRC data log, start time " + TrcTimer.getEpochTimeString());

            if (success)
            {
                // From now on, entries write their values into this file.
                modeStartEpochTime = null;
                writer = newWriter;
            }

            return success;
        }
    }   //open

    /**
     * This method marks the start of the robot mode (e.g. the start of Autonomous), like TrcDbgTrace.markModeStart
     * does for the trace log, so the file renamed at close carries the mode start time. It does nothing if no data
     * log is open.
     */
    public static void markModeStart()
    {
        synchronized (TrcDataLog.class)
        {
            if (writer != null)
            {
                modeStartEpochTime = TrcTimer.getEpochTimeMillis();
            }
        }
    }   //markModeStart

    /**
     * This method closes the data log file and optionally renames it like the trace log:
     * "<date/time>!<fileName>.wpilog", with the date-time stamp of the mode start (see markModeStart), or of when the
     * file was opened if no mode start was marked. It blocks until the last data is written. Entries keep caching
     * their last values. It does nothing if no data log is open.
     *
     * @param fileName specifies the file name without date-time stamp and extension to rename the file to, null if
     *        no renaming.
     */
    public static void close(String fileName)
    {
        TrcWpiLogWriter closingWriter;
        Long modeStartTime;

        synchronized (TrcDataLog.class)
        {
            // Detach the writer first, so entries stop writing to it; an append already holding it is ignored once
            // it is closed.
            closingWriter = writer;
            modeStartTime = modeStartEpochTime;
            writer = null;
            modeStartEpochTime = null;
        }

        if (closingWriter != null)
        {
            closingWriter.close();
            if (fileName != null)
            {
                File file = new File(closingWriter.getFilePath());
                File newFile = new File(
                    file.getParent(),
                    TrcDbgTrace.getRenamedLogName(file.getName(), modeStartTime, fileName) +
                    TrcWpiLogWriter.FILE_EXTENSION);

                if (!file.renameTo(newFile))
                {
                    staticTracer.traceWarn(moduleName, "Failed to rename %s to %s.", file, newFile);
                }
            }
        }
    }   //close

    /**
     * This method checks if a data log file is open.
     *
     * @return true if a data log file is open, false otherwise.
     */
    public static boolean isOpen()
    {
        return writer != null;
    }   //isOpen

    /**
     * This method returns the path of the open data log file.
     *
     * @return data log file path, null if no file is open.
     */
    public static String getFilePath()
    {
        TrcWpiLogWriter currWriter = writer;
        return currWriter != null? currWriter.getFilePath(): null;
    }   //getFilePath

    /**
     * This method returns the current time in microseconds on the platform time base, the timestamp of a value
     * appended without one.
     *
     * @return current time in microseconds.
     */
    private static long nowMicros()
    {
        // The wpilog format stores timestamps unsigned: a platform clock below zero is logged as 0.
        return Math.max(0L, TrcTimer.getNanoTime()/1000);
    }   //nowMicros

    /**
     * This method converts a time in seconds on the platform time base (TrcTimer.getCurrentTime()) to a record
     * timestamp in microseconds.
     *
     * @param timestamp specifies the time in seconds.
     * @return timestamp in microseconds.
     */
    private static long toMicros(double timestamp)
    {
        return Math.max(0L, Math.round(timestamp*1.0e6));
    }   //toMicros

    /**
     * This method returns the metadata of an entry with a unit, {"unit":"<unit>"}, which AdvantageScope uses to label
     * its axes.
     *
     * @param unit specifies the unit, null if none.
     * @return the metadata string, empty if no unit.
     */
    private static String unitMetadata(String unit)
    {
        return unit == null? "": "{\"unit\":\"" + unit.replace("\\", "\\\\").replace("\"", "\\\"") + "\"}";
    }   //unitMetadata

    //
    // Entries.
    //

    /**
     * This class is the base of the entries: it starts the entry in the open data log file on its first append there.
     */
    public abstract static class Entry
    {
        private final String name;
        private final String type;
        private final String metadata;
        // File the entry was last started in and its ID there. A new file (next robot mode) starts it again.
        private TrcWpiLogWriter entryWriter = null;
        private int entryId = 0;

        /**
         * Constructor: Creates an instance of the object.
         *
         * @param name specifies the entry name, e.g. "Intake/current".
         * @param type specifies the entry type (WPILib type string, e.g. "double").
         * @param metadata specifies the entry metadata, empty if none.
         */
        protected Entry(String name, String type, String metadata)
        {
            this.name = name;
            this.type = type;
            this.metadata = metadata;
        }   //Entry

        /**
         * This method returns the entry name.
         *
         * @return entry name.
         */
        @Override
        public String toString()
        {
            return name;
        }   //toString

        /**
         * This method returns the ID of the entry in the given file, starting the entry there first if this is its
         * first value in that file.
         *
         * @param fileWriter specifies the writer of the open data log file.
         * @param micros specifies the timestamp of the start record in microseconds.
         * @return the entry ID in the file.
         */
        protected synchronized int getEntryId(TrcWpiLogWriter fileWriter, long micros)
        {
            if (entryWriter != fileWriter)
            {
                // A struct type needs its schema in the file before the first entry of that type.
                addSchemas(fileWriter, micros);
                entryId = fileWriter.startEntry(name, type, metadata, micros);
                entryWriter = fileWriter;
            }

            return entryId;
        }   //getEntryId

        /**
         * This method adds the struct schemas the entry type needs to the file. Struct entries override it.
         *
         * @param fileWriter specifies the writer of the open data log file.
         * @param micros specifies the timestamp of the schema records in microseconds.
         */
        protected void addSchemas(TrcWpiLogWriter fileWriter, long micros)
        {
        }   //addSchemas

    }   //class Entry

    /**
     * This class implements a "double" entry, with a unit.
     */
    public static class DoubleEntry extends Entry
    {
        private volatile double lastValue = Double.NaN;
        private volatile boolean hasLastValue = false;

        /**
         * Constructor: Creates an instance of the object.
         *
         * @param name specifies the entry name, e.g. "Intake/current".
         * @param unit specifies the unit, e.g. "A", null if none.
         */
        public DoubleEntry(String name, String unit)
        {
            super(name, TrcWpiLogWriter.TYPE_DOUBLE, unitMetadata(unit));
        }   //DoubleEntry

        /**
         * This method appends a value with the specified time.
         *
         * @param value specifies the value.
         * @param timestamp specifies the time of the value in seconds (TrcTimer.getCurrentTime() time base).
         */
        public void append(double value, double timestamp)
        {
            appendMicros(value, toMicros(timestamp));
        }   //append

        /**
         * This method appends a value at the current time.
         *
         * @param value specifies the value.
         */
        public void append(double value)
        {
            appendMicros(value, nowMicros());
        }   //append

        /**
         * This method caches the value and, if a data log file is open, writes it.
         *
         * @param value specifies the value.
         * @param micros specifies the timestamp in microseconds.
         */
        private void appendMicros(double value, long micros)
        {
            TrcWpiLogWriter fileWriter = writer;

            lastValue = value;
            hasLastValue = true;
            if (fileWriter != null)
            {
                fileWriter.appendDouble(getEntryId(fileWriter, micros), micros, value);
            }
        }   //appendMicros

        /**
         * This method returns the last appended value.
         *
         * @return last value, NaN if none yet.
         */
        public double getLastValue()
        {
            return lastValue;
        }   //getLastValue

        /**
         * This method checks if a value was appended.
         *
         * @return true if a value was appended, false otherwise.
         */
        public boolean hasLastValue()
        {
            return hasLastValue;
        }   //hasLastValue

    }   //class DoubleEntry

    /**
     * This class implements a "boolean" entry.
     */
    public static class BooleanEntry extends Entry
    {
        private volatile boolean lastValue = false;
        private volatile boolean hasLastValue = false;

        /**
         * Constructor: Creates an instance of the object.
         *
         * @param name specifies the entry name, e.g. "Intake/hasGamePiece".
         */
        public BooleanEntry(String name)
        {
            super(name, TrcWpiLogWriter.TYPE_BOOLEAN, "");
        }   //BooleanEntry

        /**
         * This method appends a value at the current time, caches it and, if a data log file is open, writes it.
         *
         * @param value specifies the value.
         */
        public void append(boolean value)
        {
            TrcWpiLogWriter fileWriter = writer;
            long micros = nowMicros();

            lastValue = value;
            hasLastValue = true;
            if (fileWriter != null)
            {
                fileWriter.appendBoolean(getEntryId(fileWriter, micros), micros, value);
            }
        }   //append

        /**
         * This method returns the last appended value.
         *
         * @return last value, false if none yet.
         */
        public boolean getLastValue()
        {
            return lastValue;
        }   //getLastValue

        /**
         * This method checks if a value was appended.
         *
         * @return true if a value was appended, false otherwise.
         */
        public boolean hasLastValue()
        {
            return hasLastValue;
        }   //hasLastValue

    }   //class BooleanEntry

    /**
     * This class implements a "string" entry, e.g. for state machine states or event messages.
     */
    public static class StringEntry extends Entry
    {
        private volatile String lastValue = null;

        /**
         * Constructor: Creates an instance of the object.
         *
         * @param name specifies the entry name, e.g. "Shooter/state".
         */
        public StringEntry(String name)
        {
            super(name, TrcWpiLogWriter.TYPE_STRING, "");
        }   //StringEntry

        /**
         * This method appends a value at the current time, caches it and, if a data log file is open, writes it.
         *
         * @param value specifies the value, must not be null.
         */
        public void append(String value)
        {
            TrcWpiLogWriter fileWriter = writer;
            long micros = nowMicros();

            lastValue = value;
            if (fileWriter != null)
            {
                fileWriter.appendString(getEntryId(fileWriter, micros), micros, value);
            }
        }   //append

        /**
         * This method returns the last appended value.
         *
         * @return last value, null if none yet.
         */
        public String getLastValue()
        {
            return lastValue;
        }   //getLastValue

        /**
         * This method checks if a value was appended.
         *
         * @return true if a value was appended, false otherwise.
         */
        public boolean hasLastValue()
        {
            return lastValue != null;
        }   //hasLastValue

    }   //class StringEntry

    /**
     * This class implements a "double[]" entry, with a unit, e.g. for the powers of all the drive motors.
     */
    public static class DoubleArrayEntry extends Entry
    {
        // Copy of the last value, reused (reallocated only when the length changes). Guarded by this entry's lock.
        private double[] lastValue = null;

        /**
         * Constructor: Creates an instance of the object.
         *
         * @param name specifies the entry name, e.g. "DriveBase/wheelPowers".
         * @param unit specifies the unit of the elements, null if none.
         */
        public DoubleArrayEntry(String name, String unit)
        {
            super(name, TrcWpiLogWriter.TYPE_DOUBLE_ARRAY, unitMetadata(unit));
        }   //DoubleArrayEntry

        /**
         * This method appends a value at the current time, caches a copy of it and, if a data log file is open,
         * writes it.
         *
         * @param values specifies the value.
         */
        public synchronized void append(double[] values)
        {
            TrcWpiLogWriter fileWriter = writer;
            long micros = nowMicros();

            if (lastValue == null || lastValue.length != values.length)
            {
                lastValue = new double[values.length];
            }
            System.arraycopy(values, 0, lastValue, 0, values.length);
            if (fileWriter != null)
            {
                fileWriter.appendDoubles(getEntryId(fileWriter, micros), micros, values, values.length);
            }
        }   //append

        /**
         * This method returns a copy of the last appended value.
         *
         * @return copy of the last value, null if none yet.
         */
        public synchronized double[] getLastValue()
        {
            return lastValue != null? lastValue.clone(): null;
        }   //getLastValue

        /**
         * This method checks if a value was appended.
         *
         * @return true if a value was appended, false otherwise.
         */
        public synchronized boolean hasLastValue()
        {
            return lastValue != null;
        }   //hasLastValue

    }   //class DoubleArrayEntry

    /**
     * This class implements a WPILib "struct:Pose2d" entry, which AdvantageScope shows on its field views. WPILib
     * structs are in meters and radians: append converts the pose from inches and degrees. Choose AdvantageScope's
     * "Center/Red (Systemcore)" coordinate system (origin at the field center, +X away from the red wall), the frame
     * trclib uses.
     */
    public static class Pose2dEntry extends Entry
    {
        // Last value (inches/degrees) and the struct payload (meters/radians), reused. Guarded by this entry's lock.
        private final TrcPose2D lastValue = new TrcPose2D();
        private final double[] payload = new double[3];
        private boolean hasLastValue = false;

        /**
         * Constructor: Creates an instance of the object.
         *
         * @param name specifies the entry name, e.g. "DriveBase/pose".
         */
        public Pose2dEntry(String name)
        {
            super(name, TrcWpiLogWriter.TYPE_STRUCT_PREFIX + "Pose2d", "");
        }   //Pose2dEntry

        /**
         * This method appends a pose with the specified time.
         *
         * @param pose specifies the pose (x and y in inches, angle in degrees).
         * @param timestamp specifies the time of the pose in seconds (TrcTimer.getCurrentTime() time base).
         */
        public void append(TrcPose2D pose, double timestamp)
        {
            appendMicros(pose, toMicros(timestamp));
        }   //append

        /**
         * This method appends a pose at the current time.
         *
         * @param pose specifies the pose (x and y in inches, angle in degrees).
         */
        public void append(TrcPose2D pose)
        {
            appendMicros(pose, nowMicros());
        }   //append

        /**
         * This method caches a copy of the pose and, if a data log file is open, writes it.
         *
         * @param pose specifies the pose (x and y in inches, angle in degrees).
         * @param micros specifies the timestamp in microseconds.
         */
        private synchronized void appendMicros(TrcPose2D pose, long micros)
        {
            TrcWpiLogWriter fileWriter = writer;

            lastValue.setAs(pose);
            hasLastValue = true;
            if (fileWriter != null)
            {
                // Pose2d struct: Translation2d (x, y), then Rotation2d (value).
                payload[0] = pose.x*TrcUtil.METERS_PER_INCH;
                payload[1] = pose.y*TrcUtil.METERS_PER_INCH;
                payload[2] = Math.toRadians(pose.angle);
                fileWriter.appendDoubles(getEntryId(fileWriter, micros), micros, payload, payload.length);
            }
        }   //append

        /**
         * This method returns a copy of the last appended pose.
         *
         * @return copy of the last pose (inches/degrees), null if none yet.
         */
        public synchronized TrcPose2D getLastValue()
        {
            return hasLastValue? lastValue.clone(): null;
        }   //getLastValue

        /**
         * This method checks if a pose was appended.
         *
         * @return true if a pose was appended, false otherwise.
         */
        public synchronized boolean hasLastValue()
        {
            return hasLastValue;
        }   //hasLastValue

        /**
         * This method adds the schemas of Pose2d and the struct types it uses.
         *
         * @param fileWriter specifies the writer of the open data log file.
         * @param micros specifies the timestamp of the schema records in microseconds.
         */
        @Override
        protected void addSchemas(TrcWpiLogWriter fileWriter, long micros)
        {
            fileWriter.addStructSchema("Translation2d", "double x;double y", micros);
            fileWriter.addStructSchema("Rotation2d", "double value", micros);
            fileWriter.addStructSchema("Pose2d", "Translation2d translation;Rotation2d rotation", micros);
        }   //addSchemas

    }   //class Pose2dEntry

    /**
     * This class implements a WPILib "struct:Pose3d" entry, which AdvantageScope shows on its 3D field view (e.g. a
     * camera or game element pose). WPILib structs are in meters and radians and Pose3d stores its rotation as a
     * quaternion: append converts the pose from inches and roll/pitch/yaw in degrees.
     */
    public static class Pose3dEntry extends Entry
    {
        // Last value (inches/degrees) and the struct payload (meters, quaternion), reused. Guarded by this entry's
        // lock.
        private final TrcPose3D lastValue = new TrcPose3D();
        private final double[] payload = new double[7];
        private boolean hasLastValue = false;

        /**
         * Constructor: Creates an instance of the object.
         *
         * @param name specifies the entry name, e.g. "Vision/cameraPose".
         */
        public Pose3dEntry(String name)
        {
            super(name, TrcWpiLogWriter.TYPE_STRUCT_PREFIX + "Pose3d", "");
        }   //Pose3dEntry

        /**
         * This method appends a pose with the specified time.
         *
         * @param pose specifies the pose (x, y and z in inches, roll, pitch and yaw in degrees, WPILib order and
         *        signs).
         * @param timestamp specifies the time of the pose in seconds (TrcTimer.getCurrentTime() time base).
         */
        public void append(TrcPose3D pose, double timestamp)
        {
            appendMicros(pose, toMicros(timestamp));
        }   //append

        /**
         * This method appends a pose at the current time.
         *
         * @param pose specifies the pose (x, y and z in inches, roll, pitch and yaw in degrees, WPILib order and
         *        signs).
         */
        public void append(TrcPose3D pose)
        {
            appendMicros(pose, nowMicros());
        }   //append

        /**
         * This method caches a copy of the pose and, if a data log file is open, writes it.
         *
         * @param pose specifies the pose (inches and degrees).
         * @param micros specifies the timestamp in microseconds.
         */
        private synchronized void appendMicros(TrcPose3D pose, long micros)
        {
            TrcWpiLogWriter fileWriter = writer;

            lastValue.setAs(pose);
            hasLastValue = true;
            if (fileWriter != null)
            {
                // Rotation3d(roll, pitch, yaw) as a quaternion: yaw about Z, then pitch about the new Y, then roll
                // about the new X (the same rotation as WPILib's Rotation3d constructor).
                double halfRoll = Math.toRadians(pose.roll)/2.0;
                double halfPitch = Math.toRadians(pose.pitch)/2.0;
                double halfYaw = Math.toRadians(pose.yaw)/2.0;
                double cr = Math.cos(halfRoll), sr = Math.sin(halfRoll);
                double cp = Math.cos(halfPitch), sp = Math.sin(halfPitch);
                double cy = Math.cos(halfYaw), sy = Math.sin(halfYaw);
                // Pose3d struct: Translation3d (x, y, z), then Rotation3d (Quaternion w, x, y, z).
                payload[0] = pose.x*TrcUtil.METERS_PER_INCH;
                payload[1] = pose.y*TrcUtil.METERS_PER_INCH;
                payload[2] = pose.z*TrcUtil.METERS_PER_INCH;
                payload[3] = cr*cp*cy + sr*sp*sy;
                payload[4] = sr*cp*cy - cr*sp*sy;
                payload[5] = cr*sp*cy + sr*cp*sy;
                payload[6] = cr*cp*sy - sr*sp*cy;
                fileWriter.appendDoubles(getEntryId(fileWriter, micros), micros, payload, payload.length);
            }
        }   //append

        /**
         * This method returns a copy of the last appended pose.
         *
         * @return copy of the last pose (inches/degrees), null if none yet.
         */
        public synchronized TrcPose3D getLastValue()
        {
            return hasLastValue? lastValue.clone(): null;
        }   //getLastValue

        /**
         * This method checks if a pose was appended.
         *
         * @return true if a pose was appended, false otherwise.
         */
        public synchronized boolean hasLastValue()
        {
            return hasLastValue;
        }   //hasLastValue

        /**
         * This method adds the schemas of Pose3d and the struct types it uses.
         *
         * @param fileWriter specifies the writer of the open data log file.
         * @param micros specifies the timestamp of the schema records in microseconds.
         */
        @Override
        protected void addSchemas(TrcWpiLogWriter fileWriter, long micros)
        {
            fileWriter.addStructSchema("Translation3d", "double x;double y;double z", micros);
            fileWriter.addStructSchema("Quaternion", "double w;double x;double y;double z", micros);
            fileWriter.addStructSchema("Rotation3d", "Quaternion q", micros);
            fileWriter.addStructSchema("Pose3d", "Translation3d translation;Rotation3d rotation", micros);
        }   //addSchemas

    }   //class Pose3dEntry

}   //class TrcDataLog
