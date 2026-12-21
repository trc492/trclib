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

/**
 * This interface is implemented by a data log writer that streams samples of numeric columns to storage as they are
 * taken, e.g. a wpilog file. TrcBufferLogger calls it from its sampling task with the logger locked, so append must
 * not block: an implementation queues the data and writes it on its own thread.
 */
public interface TrcDataLogWriter
{
    /**
     * This method starts the log. It is called once, before the first sample.
     *
     * @param names specifies the column names.
     * @param units specifies the column units, an element is null if the column has no unit.
     */
    void begin(String[] names, String[] units);

    /**
     * This method appends a sample. It must not block. The caller reuses the values array, so the writer must copy
     * what it keeps.
     *
     * @param timestamp specifies the sample time in seconds (TrcTimer.getCurrentTime()).
     * @param values specifies the column values, in column order.
     */
    void append(double timestamp, double[] values);

    /**
     * This method writes out the data not written yet and closes the log. It may block until the data is written.
     * Appending after close has no effect.
     */
    void close();

}   //interface TrcDataLogWriter
