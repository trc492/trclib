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

import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.util.UnitConversions;

import trclib.pathdrive.TrcPose2d;

/**
 * This class provides the dimensions and the AprilTag poses of the selected field. By default, the poses are in the
 * WPILib field frame: the origin is the field center, +X points toward the blue alliance wall, +Y points left when
 * facing +X, and a positive heading is counterclockwise.
 */
public class TrcField
{
    private static volatile Field field = Fields.DEFAULT_FIELD.loadField();

    /**
     * This method selects the field. It must be called before anything uses the field dimensions or the AprilTag
     * poses. If it is not called, the field is WPILib's default field, which changes with the WPILib release. The
     * new field has the WPILib field frame, so an origin set earlier must be set again.
     *
     * @param newField specifies the field to use.
     */
    public static void setField(Fields newField)
    {
        field = newField.loadField();
    }   //setField

    /**
     * This method returns the WPILib field object, which has the field dimensions and the AprilTag layout.
     *
     * @return field object.
     */
    public static Field getField()
    {
        return field;
    }   //getField

    /**
     * This method returns the Field Pose3d of the specified AprilTag ID.
     *
     * @param aprilTagId specifies the AprilTag ID to get its field pose.
     * @return field Pose3d of the specified AprilTag, null if the field has no such tag.
     */
    public static Pose3d getAprilTagFieldPose3d(int aprilTagId)
    {
        return field.getTagPose(aprilTagId).orElse(null);
    }   //getAprilTagFieldPose3d

    /**
     * This method returns the Field TrcPose2d pose of the specified AprilTag ID.
     *
     * @param aprilTagId specifies the AprilTag ID to get its field pose.
     * @return field pose of the specified AprilTag, null if the field has no such tag.
     */
    public static TrcPose2d getAprilTagFieldPose(int aprilTagId)
    {
        Pose3d aprilTagPose3d = getAprilTagFieldPose3d(aprilTagId);
        return aprilTagPose3d != null? TrcPose2d.fromPose2d(aprilTagPose3d.toPose2d()): null;
    }   //getAprilTagFieldPose

    /**
     * This method returns the field length in inches.
     *
     * @return field length.
     */
    public static double getFieldLength()
    {
        return UnitConversions.metersToInches(field.getFieldLength());
    }   //getFieldLength

    /**
     * This method returns the field width in inches.
     *
     * @return field width.
     */
    public static double getFieldWidth()
    {
        return UnitConversions.metersToInches(field.getFieldWidth());
    }   //getFieldWidth

}   //class TrcField
