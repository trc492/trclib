/*
 * Copyright (c) 2023 Titan Robotics Club (http://www.titanrobotics.com)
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

package trclib.pathdrive;

import org.apache.commons.math3.geometry.euclidean.threed.Rotation;
import org.apache.commons.math3.geometry.euclidean.threed.RotationConvention;
import org.apache.commons.math3.geometry.euclidean.threed.RotationOrder;
import org.apache.commons.math3.geometry.euclidean.threed.Vector3D;
import org.apache.commons.math3.linear.RealVector;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.util.UnitConversions;

import java.io.BufferedReader;
import java.io.FileReader;
import java.io.IOException;
import java.io.InputStream;
import java.io.InputStreamReader;
import java.io.Reader;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Objects;

import trclib.dataprocessor.TrcUtil;

/**
 * This class implements a 3D pose object that represents the positional and orientation state of an object.
 *
 * <p>It follows the WPILib convention (positions in inches, angles in degrees):
 * <ul>
 * <li>X forward, Y left, Z up</li>
 * <li>Roll: rotation about the X axis</li>
 * <li>Pitch: rotation about the Y axis (positive tilts the X axis down)</li>
 * <li>Yaw: rotation about the Z axis, counter-clockwise positive</li>
 * <li>Rotation order as WPILib Rotation3d: roll about X, then pitch about Y, then yaw about Z, all about the fixed
 *     axes</li>
 * </ul>
 */
public class TrcPose3d
{
    public double x;
    public double y;
    public double z;
    public double roll;  // Rotation around X-axis.
    public double pitch; // Rotation around Y-axis.
    public double yaw;   // Rotation around Z-axis, counter-clockwise positive.

    /**
     * Constructor: Create an instance of the object.
     *
     * @param x specifies the x component of the pose.
     * @param y specifies the y component of the pose.
     * @param z specifies the z component of the pose.
     * @param roll specifies the roll angle (rotation about the X axis) in degrees.
     * @param pitch specifies the pitch angle (rotation about the Y axis) in degrees.
     * @param yaw specifies the yaw angle (rotation about the Z axis) in degrees.
     */
    public TrcPose3d(double x, double y, double z, double roll, double pitch, double yaw)
    {
        this.x = x;
        this.y = y;
        this.z = z;
        this.roll = roll;
        this.pitch = pitch;
        this.yaw = yaw;
    }   //TrcPose3d

    /**
     * Constructor: Create an instance of the object.
     *
     * @param data specifies an array with 6 elements: x, y, z, roll, pitch, and yaw.
     */
    public TrcPose3d(double[] data)
    {
        this(data[0], data[1], data[2], data[3], data[4], data[5]);
    }   //TrcPose3d

    /**
     * Constructor: Create an instance of the object.
     *
     * @param x specifies the x component of the pose.
     * @param y specifies the y component of the pose.
     * @param z specifies the z component of the pose.
     */
    public TrcPose3d(double x, double y, double z)
    {
        this(x, y, z, 0.0, 0.0, 0.0);
    }   //TrcPose3d

    /**
     * Constructor: Create an instance of the object.
     */
    public TrcPose3d()
    {
        this(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
    }   //TrcPose3d

    @Override
    public String toString()
    {
        return "(x=" + x + ",y=" + y + ",z=" + z +
               ",roll=" + roll + ",pitch=" + pitch + ",yaw=" + yaw + ")";
    }   //toString

    /**
     * This method creates TRC 3D poses from a CSV file.
     *
     * @param path specifies resource stream name or CSV file path.
     * @param loadFromResources specifies true if path is a resource stream name,
     *                          false if it is a CSV file path.
     * @return array of TrcPose3d poses.
     */
    public static TrcPose3d[] loadPosesFromCsv(String path, boolean loadFromResources)
    {
        if (!path.toLowerCase(Locale.ROOT).endsWith(".csv"))
        {
            throw new IllegalArgumentException(path + " is not a csv file!");
        }

        try (BufferedReader reader = new BufferedReader(openCsvReader(path, loadFromResources)))
        {
            List<TrcPose3d> poseList = new ArrayList<>();

            // Skip the header.
            reader.readLine();

            String line;
            while ((line = reader.readLine()) != null)
            {
                if (line.isEmpty())
                {
                    continue;
                }

                String[] tokens = line.split(",");

                if (tokens.length != 6)
                {
                    throw new IllegalArgumentException("There must be 6 columns in the csv file!");
                }

                double x = Double.parseDouble(tokens[0].trim());
                double y = Double.parseDouble(tokens[1].trim());
                double z = Double.parseDouble(tokens[2].trim());
                double roll = Double.parseDouble(tokens[3].trim());
                double pitch = Double.parseDouble(tokens[4].trim());
                double yaw = Double.parseDouble(tokens[5].trim());

                poseList.add(new TrcPose3d(x, y, z, roll, pitch, yaw));
            }

            return poseList.toArray(new TrcPose3d[0]);
        }
        catch (IOException e)
        {
            throw new RuntimeException(e);
        }
    }   //loadPosesFromCsv

    /**
     * Opens a CSV reader from either a file or an attached resource.
     */
    private static Reader openCsvReader(String path, boolean loadFromResources)
        throws IOException
    {
        if (loadFromResources)
        {
            InputStream inputStream =
                Objects.requireNonNull(TrcPose3d.class.getClassLoader()).getResourceAsStream(path);

            if (inputStream == null)
            {
                throw new IOException("Resource not found: " + path);
            }

            return new InputStreamReader(inputStream);
        }

        return new FileReader(path);
    }   //openCsvReader

    /**
     * This method compares this pose with the specified pose for equality.
     *
     * @param o specifies the object to compare with this pose.
     * @return true if equal, false otherwise.
     */
    @Override
    public boolean equals(Object o)
    {
        if (this == o)
        {
            return true;
        }

        if (o == null || getClass() != o.getClass())
        {
            return false;
        }

        TrcPose3d pose = (TrcPose3d) o;

        return Double.compare(pose.x, x) == 0 &&
               Double.compare(pose.y, y) == 0 &&
               Double.compare(pose.z, z) == 0 &&
               Double.compare(pose.roll, roll) == 0 &&
               Double.compare(pose.pitch, pitch) == 0 &&
               Double.compare(pose.yaw, yaw) == 0;
    }   //equals

    /**
     * This method returns the hash code of the values in this pose.
     *
     * @return pose hash code.
     */
    @Override
    public int hashCode()
    {
        return Objects.hash(x, y, z, roll, pitch, yaw);
    }   //hashCode

    /**
     * This method creates and returns a copy of this pose.
     *
     * @return a copy of this pose.
     */
    @Override
    public TrcPose3d clone()
    {
        return new TrcPose3d(this.x, this.y, this.z, this.roll, this.pitch, this.yaw);
    }   //clone

    /**
     * This method sets this pose to be the same as the given pose.
     *
     * @param pose specifies the pose to copy.
     */
    public void setAs(TrcPose3d pose)
    {
        this.x = pose.x;
        this.y = pose.y;
        this.z = pose.z;
        this.roll = pose.roll;
        this.pitch = pose.pitch;
        this.yaw = pose.yaw;
    }   //setAs

    /**
     * This method converts a WPILib Pose3d to a TrcPose3d. Both use the same axes and rotation order, only the units
     * are different.
     *
     * @param pose specifies the WPILib pose in meters.
     * @return converted pose in inches and degrees.
     */
    public static TrcPose3d fromPose3d(Pose3d pose)
    {
        Rotation3d rotation = pose.getRotation();

        return new TrcPose3d(
            UnitConversions.metersToInches(pose.getX()),
            UnitConversions.metersToInches(pose.getY()),
            UnitConversions.metersToInches(pose.getZ()),
            UnitConversions.radiansToDegrees(rotation.getX()),
            UnitConversions.radiansToDegrees(rotation.getY()),
            UnitConversions.radiansToDegrees(rotation.getZ()));
    }   //fromPose3d

    /**
     * This method converts the pose to a WPILib Pose3d. Both use the same axes and rotation order, only the units are
     * different.
     *
     * @return converted WPILib pose in meters.
     */
    public Pose3d toPose3d()
    {
        return new Pose3d(
            UnitConversions.inchesToMeters(x), UnitConversions.inchesToMeters(y), UnitConversions.inchesToMeters(z),
            Rotation3d.fromDegrees(roll, pitch, yaw));
    }   //toPose3d

    /**
     * This method converts the pose to a TrcPose2d.
     *
     * @return converted TrcPose2d.
     */
    public TrcPose2d toTrcPose2d()
    {
        return new TrcPose2d(x, y, yaw);
    }   //toTrcPose2d

    /**
     * This method returns the positional vector of this pose.
     *
     * @return positional vector.
     */
    public RealVector toPosVector()
    {
        return TrcUtil.createVector(x, y, z);
    }   //toPosVector

    /**
     * This method returns the distance to the specified pose.
     *
     * @param pose specifies the pose to calculate the distance to.
     * @return distance to specified pose.
     */
    public double distanceTo(TrcPose3d pose)
    {
        return toPosVector().getDistance(pose.toPosVector());
    }   //distanceTo

    //
    // Linear Vector Arithmetic Methods.
    //

    /**
     * Performs component-wise positional addition. The orientation of this pose
     * is retained.
     *
     * @param pose specifies the pose to add.
     * @return resulting pose.
     */
    public TrcPose3d add(TrcPose3d pose)
    {
        return new TrcPose3d(this.x + pose.x, this.y + pose.y, this.z + pose.z, this.roll, this.pitch, this.yaw);
    }   //add

    /**
     * Performs component-wise positional subtraction. The orientation of this pose
     * is retained.
     *
     * @param pose specifies the pose to subtract.
     * @return resulting pose.
     */
    public TrcPose3d subtract(TrcPose3d pose)
    {
        return new TrcPose3d(this.x - pose.x, this.y - pose.y, this.z - pose.z, this.roll, this.pitch, this.yaw);
    }   //subtract

    /**
     * Negates the positional components of this pose. The orientation is retained.
     *
     * @return resulting pose.
     */
    public TrcPose3d negate()
    {
        return new TrcPose3d(-this.x, -this.y, -this.z, this.roll, this.pitch, this.yaw);
    }   //negate

    /**
     * Scales the positional components of this pose. The orientation is retained.
     *
     * @param factor specifies the scale factor.
     * @return resulting pose.
     */
    public TrcPose3d scale(double factor)
    {
        return new TrcPose3d(this.x * factor, this.y * factor, this.z * factor, this.roll, this.pitch, this.yaw);
    }   //scale

    //
    // Rigid Body Coordinate Frame Transformations
    //

    /**
     * Translates this pose by an offset expressed in its local coordinate frame.
     *
     * @param xOffset specifies the local X offset.
     * @param yOffset specifies the local Y offset.
     * @param zOffset specifies the local Z offset.
     * @return resulting pose.
     */
    public TrcPose3d translatePose(double xOffset, double yOffset, double zOffset)
    {
        TrcPose3d offsetPose = new TrcPose3d(xOffset, yOffset, zOffset);
        TrcPose3d rotatedOffset = offsetPose.rotate(this.roll, this.pitch, this.yaw);

        return add(rotatedOffset);
    }   //translatePose

    /**
     * This method rotates this pose's positional coordinate around the world origin.
     * The pose's orientation is unchanged.
     *
     * @param roll specifies the rotation angle around the X-axis in degrees.
     * @param pitch specifies the rotation angle around the Y-axis in degrees.
     * @param yaw specifies the counter-clockwise rotation angle around the Z-axis in degrees.
     * @return a new pose with the rotated positional coordinate and unchanged orientation.
     */
    public TrcPose3d rotate(double roll, double pitch, double yaw)
    {
        Rotation rotation = getRotation(roll, pitch, yaw);
        Vector3D position = new Vector3D(x, y, z);
        Vector3D rotatedPosition = rotation.applyTo(position);

        return new TrcPose3d(
            rotatedPosition.getX(), rotatedPosition.getY(), rotatedPosition.getZ(), this.roll, this.pitch, this.yaw);
    }   //rotate

    /**
     * This method rotates this pose around the world origin. Both the positional
     * coordinate and the pose's orientation are rotated by the same amount.
     *
     * @param roll specifies the rotation angle around the X-axis in degrees.
     * @param pitch specifies the rotation angle around the Y-axis in degrees.
     * @param yaw specifies the counter-clockwise rotation angle around the Z-axis in degrees.
     * @return a new pose with the rotated positional coordinate and orientation.
     */
    public TrcPose3d rotatePose(double roll, double pitch, double yaw)
    {
        Rotation rotation = getRotation(roll, pitch, yaw);
        Vector3D position = new Vector3D(x, y, z);
        Vector3D rotatedPosition = rotation.applyTo(position);
        TrcPose3d rotatedPose = new TrcPose3d(
            rotatedPosition.getX(), rotatedPosition.getY(), rotatedPosition.getZ());

        rotatedPose.setOrientation(rotation.applyTo(getRotation()));

        return rotatedPose;
    }   //rotatePose

    /**
     * Adds a pose expressed in this pose's local coordinate frame and returns
     * the resulting global pose.
     *
     * @param relativePose specifies the relative pose.
     * @return resulting global pose.
     */
    public TrcPose3d addRelativePose(TrcPose3d relativePose)
    {
        TrcPose3d rotatedRelativePose = relativePose.rotate(this.roll, this.pitch, this.yaw);
        TrcPose3d finalPose = add(rotatedRelativePose);
        Rotation currentRotation = getRotation();
        Rotation relativeRotation = relativePose.getRotation();
        /*
         * R_final = R_current * R_relative.
         *
         * With Apache Commons Math VECTOR_OPERATOR semantics,
         * currentRotation.applyTo(relativeRotation) represents the
         * composition currentRotation o relativeRotation.
         */
        Rotation compoundedRotation = currentRotation.applyTo(relativeRotation);
        finalPose.setOrientation(compoundedRotation);

        return finalPose;
    }   //addRelativePose

    /**
     * Returns this pose expressed in the coordinate frame of the specified
     * reference pose.
     *
     * @param pose specifies the reference pose.
     * @param transformAngle specifies whether orientation should also be transformed.
     * @return this pose expressed relative to the reference pose.
     */
    public TrcPose3d relativeTo(TrcPose3d pose, boolean transformAngle)
    {
        double deltaX = x - pose.x;
        double deltaY = y - pose.y;
        double deltaZ = z - pose.z;
        Rotation referenceInverse = pose.getRotation().revert();
        Vector3D delta = new Vector3D(deltaX, deltaY, deltaZ);
        Vector3D local = referenceInverse.applyTo(delta);
        TrcPose3d relativePose = new TrcPose3d(local.getX(), local.getY(), local.getZ());

        if (transformAngle)
        {
            /*
             * R_relative = R_reference^-1 * R_this.
             *
             * With Apache Commons Math VECTOR_OPERATOR semantics,
             * referenceInverse.applyTo(getRotation()) represents the
             * composition referenceInverse o thisRotation.
             */
            Rotation relativeRotation = referenceInverse.applyTo(getRotation());
            relativePose.setOrientation(relativeRotation);
        }
        else
        {
            relativePose.roll = roll;
            relativePose.pitch = pitch;
            relativePose.yaw = yaw;
        }

        return relativePose;
    }   //relativeTo

    /**
     * This method returns this pose expressed relative to the specified reference pose,
     * including transformation of its orientation.
     *
     * @param pose specifies the reference pose.
     * @return this pose expressed in the reference pose's coordinate frame.
     */
    public TrcPose3d relativeTo(TrcPose3d pose)
    {
        return relativeTo(pose, true);
    }   //relativeTo

    /**
     * Returns the rigid-body inverse of this pose.
     *
     * @return inverted pose.
     */
    public TrcPose3d inverse()
    {
        Rotation inverseRotation = getRotation().revert();
        Vector3D position = new Vector3D(x, y, z);
        Vector3D inversePosition = inverseRotation.applyTo(position).negate();
        TrcPose3d inversePose = new TrcPose3d(inversePosition.getX(), inversePosition.getY(), inversePosition.getZ());
        inversePose.setOrientation(inverseRotation);

        return inversePose;
    }   //inverse

    /**
     * Converts this pose's roll, pitch and yaw to an Apache Commons Math rotation.
     *
     * @return the corresponding Apache rotation.
     */
    private Rotation getRotation()
    {
        return getRotation(roll, pitch, yaw);
    }   //getRotation

    /**
     * Creates an Apache rotation from the specified roll, pitch and yaw angles.
     *
     * <p>The angles are extrinsic XYZ rotations (WPILib Rotation3d). With Apache Commons Math VECTOR_OPERATOR
     * semantics, the equivalent Cardan representation is ZYX with the angles supplied in reverse order.</p>
     *
     * @param roll specifies the rotation angle around the X-axis in degrees.
     * @param pitch specifies the rotation angle around the Y-axis in degrees.
     * @param yaw specifies the counter-clockwise rotation angle around the Z-axis in degrees.
     * @return the corresponding Apache rotation.
     */
    private static Rotation getRotation(double roll, double pitch, double yaw)
    {
        return new Rotation(
            RotationOrder.ZYX,
            RotationConvention.VECTOR_OPERATOR,
            Math.toRadians(yaw),
            Math.toRadians(pitch),
            Math.toRadians(roll));
    }   //getRotation

    /**
     * Extracts roll, pitch and yaw from an Apache Commons Math rotation.
     *
     * @param rotation specifies the Apache rotation.
     */
    private void setOrientation(Rotation rotation)
    {
        double[] angles = rotation.getAngles(RotationOrder.ZYX, RotationConvention.VECTOR_OPERATOR);

        roll = Math.toDegrees(angles[2]);
        pitch = Math.toDegrees(angles[1]);
        yaw = Math.toDegrees(angles[0]);
    }   //setOrientation
}   //class TrcPose3d
