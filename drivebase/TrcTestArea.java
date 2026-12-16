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

import java.util.Locale;

import trclib.dataprocessor.TrcUtil;

/**
 * This class works out how a drive test fits in a clear test area on the floor, so only the area has to be measured.
 * The robot starts with its back against one end of the area (e.g. a wall), centered on the width, facing down the
 * length (the longer side). Tests run straight down the length and back. The layout gives:
 * <ul>
 *   <li>startOffset: how far the robot first drives forward so it can turn in place without its corners crossing
 *       the end of the area (0 for tests that don't turn in place).</li>
 *   <li>runDistance: how far the robot may travel down the length from there, keeping its leading edge (its side,
 *       for a strafe) COAST_MARGIN inside the far end for coasting.</li>
 *   <li>lateralLimit: how far the robot center may get to the side of the line before its side leaves the area.</li>
 * </ul>
 * Robot length is front to back; nothing assumes it is longer than the width.
 */
public class TrcTestArea
{
    // Clearance kept around the robot's corners when it turns in place, room kept in front of the robot for coasting
    // at the end of a run (also how far past a turnaround point TrcTestAreaDrive lets the robot get), the shortest
    // useful run, and the smallest sideways room for tests that don't turn in place (a steering sweep moves the robot a
    // few inches to each side of the line).
    public static final double TURN_MARGIN          = 2.0;      //in inches
    public static final double COAST_MARGIN         = 6.0;      //in inches
    public static final double MIN_RUN_DISTANCE     = 24.0;     //in inches
    public static final double MIN_LATERAL_LIMIT    = 6.0;      //in inches

    public final double startOffset;
    public final double runDistance;
    public final double lateralLimit;
    // Null if the test fits in the area, otherwise the reason it doesn't.
    public final String error;

    /**
     * Constructor: Creates an instance of the object and works out the layout.
     *
     * @param areaLength specifies the length of the clear area in inches (the direction the robot drives).
     * @param areaWidth specifies the width of the clear area in inches.
     * @param robotLength specifies the robot length (front to back) in inches.
     * @param robotWidth specifies the robot width in inches.
     * @param turnsInPlace specifies true if the test turns the robot in place at the start position.
     * @param strafes specifies true if the test also strafes down the length (the robot's side leads).
     */
    public TrcTestArea(
        double areaLength, double areaWidth, double robotLength, double robotWidth, boolean turnsInPlace,
        boolean strafes)
    {
        double halfLength = robotLength/2.0;
        double halfWidth = robotWidth/2.0;
        // Radius the robot's corners sweep when it turns in place.
        double turnRadius = TrcUtil.magnitude(halfLength, halfWidth) + TURN_MARGIN;
        double leadingEdge = strafes? Math.max(halfLength, halfWidth): halfLength;
        String err = null;

        startOffset = turnsInPlace? turnRadius - halfLength: 0.0;
        runDistance = areaLength - (halfLength + startOffset) - leadingEdge - COAST_MARGIN;
        lateralLimit = areaWidth/2.0 - (turnsInPlace? turnRadius: halfWidth);

        if (areaLength <= 0.0 || areaWidth <= 0.0)
        {
            err = "set the test area length and width (the clear area in inches)";
        }
        else if (areaLength < areaWidth)
        {
            err = "the test area length must be the longer side";
        }
        else if (lateralLimit < (turnsInPlace? 0.0: MIN_LATERAL_LIMIT))
        {
            err = String.format(
                Locale.US, "the test area width must be at least %.0f in",
                areaWidth - 2.0*lateralLimit + (turnsInPlace? 0.0: 2.0*MIN_LATERAL_LIMIT));
        }
        else if (runDistance < MIN_RUN_DISTANCE)
        {
            err = String.format(
                Locale.US, "the test area length must be at least %.0f in",
                areaLength - runDistance + MIN_RUN_DISTANCE);
        }
        error = err;
    }   //TrcTestArea

    /**
     * This method returns the layout in string form.
     *
     * @return layout in string form.
     */
    @Override
    public String toString()
    {
        return String.format(
            Locale.US, "startOffset=%.1f, runDistance=%.1f, lateralLimit=%.1f, error=%s",
            startOffset, runDistance, lateralLimit, error);
    }   //toString

}   //class TrcTestArea
