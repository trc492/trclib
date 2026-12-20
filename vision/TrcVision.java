/*
 * Copyright (c) 2025 Titan Robotics Club (http://www.titanrobotics.com)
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

package trclib.vision;

import org.opencv.core.Point;
import org.opencv.core.Rect;

import java.util.Arrays;
import java.util.Locale;

import trclib.dataprocessor.TrcUtil;
import trclib.pathdrive.TrcPose2D;
import trclib.pathdrive.TrcPose3D;
import trclib.robotcore.TrcDbgTrace;

/**
 * This class contains platform independent Vision information.
 */
public class TrcVision
{
    private static final String moduleName = TrcVision.class.getSimpleName();
    // Pitch and roll tolerance for TargetInfo.isPoseSolutionValid.
    public static final double DEF_POSE_SOLUTION_TOLERANCE = 10.0;  // in degrees

    /**
     * This class contains the Camera Lens info used by OpenCV SolvePnP.
     */
    public static class LensInfo
    {
        public double fx;
        public double fy;
        public double cx;
        public double cy;
        public double[] distCoeffs;

        /**
         * This method sets the camera lens focal length and principal point.
         *
         * @param fx specifies the focal length in x.
         * @param fy specifies the focal length in y.
         * @param cx specifies the principal point in x.
         * @param cy specifies the principal point in y.
         * @return this object for chaining.
         */
        public LensInfo setLensProperties(double fx, double fy, double cx, double cy)
        {
            this.fx = fx;
            this.fy = fy;
            this.cx = cx;
            this.cy = cy;
            return this;
        }   //setLensProperties

        /**
         * This method sets the camera lens distortion coefficients.
         *
         * @param distCoeffs specifies an array containing the lens distortion coefficients.
         * @return this object for chaining.
         */
        public LensInfo setDistortionCoefficents(double... distCoeffs)
        {
            this.distCoeffs = distCoeffs;
            return this;
        }   //setDistortionCoefficients

        @Override
        public String toString()
        {
            return "(fx=" + fx + ",fy=" + fy + ",cx=" + cx + ",cy=" + cy +
                ",distCoeffs=" + Arrays.toString(distCoeffs) + ")";
        }   //toString
    }   //class LensInfo

    /**
     * This class contains camera information.
     */
    public static class CameraInfo
    {
        public String camName = null;
        public int camImageWidth = 0, camImageHeight = 0;
        public Double camHFov = null, camVFov = null;
        public LensInfo lensInfo = null;
        public TrcPose3D camPose = null;
        public TrcHomographyMapper.Rectangle cameraRect = null;
        public TrcHomographyMapper.Rectangle worldRect = null;

        /**
         * This method sets the basic camera info.
         *
         * @param name specifies the name of the camera.
         * @param imageWidth specifies the camera horizontal resolution in pixels.
         * @param imageHeight specifies the camera vertical resolution in pixels.
         * @return this object for chaining.
         */
        public CameraInfo setCameraInfo(String name, int imageWidth, int imageHeight)
        {
            this.camName = name;
            this.camImageWidth = imageWidth;
            this.camImageHeight = imageHeight;
            return this;
        }   //setCameraInfo

        /**
         * This method sets the camera's Field Of View.
         *
         * @param hFov specifies the horizontal field of view in degreees.
         * @param vFov specifies the vertical field of view in degrees.
         * @return this object for chaining.
         */
        public CameraInfo setCameraFOV(double hFov, double vFov)
        {
            this.camHFov = hFov;
            this.camVFov = vFov;
            return this;
        }   //setCameraFOV

        /**
         * This method sets the camera lens properties for SolvePnP.
         *
         * @param lensInfo specifies the camera lens properties.
         * @return this object for chaining.
         */
        public CameraInfo setLensProperties(LensInfo lensInfo)
        {
            this.lensInfo = lensInfo;
            return this;
        }   //setLensProperties

        /**
         * This method sets the camera lens properties for SolvePnP.
         *
         * @param fx specifies the focal length in x.
         * @param fy specifies the focal length in y.
         * @param cx specifies the principal point in x.
         * @param cy specifies the principal point in y.
         * @param distCoeffs specifies an array containing the lens distortion coefficients.
         * @return this object for chaining.
         */
        public CameraInfo setLensProperties(double fx, double fy, double cx, double cy, double[] distCoeffs)
        {
            setLensProperties(
                new LensInfo().setLensProperties(fx, fy, cx, cy).setDistortionCoefficents(distCoeffs));
            return this;
        }   //setLensProperties

        /**
         * This method sets the camera location relative to robot center on the ground.
         *
         * @param xOffset specifies the X offset from robot center in inches (positive forward).
         * @param yOffset specifies the Y offset from robot center in inches (positive left).
         * @param zOffset specifies the Z offset from the ground in inches (positive up).
         * @param roll specifies roll angle from vertical in degrees (positive left wing up).
         * @param pitch specifies pitch angle from horizontal in degrees (positive down, as WPILib).
         * @param yaw specifies yaw angle from robot forward in degrees (positive counter-clockwise).
         * @return this object for chaining.
         */
        public CameraInfo setCameraPose(
            double xOffset, double yOffset, double zOffset, double roll, double pitch, double yaw)
        {
            this.camPose = new TrcPose3D(xOffset, yOffset, zOffset, roll, pitch, yaw);
            return this;
        }   //setCameraPose

        public CameraInfo setHomographyParams(
            TrcHomographyMapper.Rectangle cameraRect, TrcHomographyMapper.Rectangle worldRect)
        {
            this.cameraRect = cameraRect;
            this.worldRect = worldRect;
            return this;
        }   //setHomographyParams
    }   //class CameraInfo

    public interface TargetKnownWidth
    {
        /**
         * This method is called to get the target's real world width so that vision can accurately calculate the
         * target position from the camera.
         *
         * @param targetType specifies the detected target type.
         * @return target real world width in inches, null if not supported or unknown.
         */
        Double getRealWorldWidth(Object targetType);
    }   //interface TargetKnownWidth

    public interface TargetGroundOffset
    {
        /**
         * This method is called to get the target offset from ground so that vision can accurately calculate the
         * target position from the camera.
         *
         * @param targetType specifies the detected target type.
         * @return target ground offset in inches.
         */
        double getOffset(Object targetType);
    }   //interface TargetGroundOffset

    public interface AprilTagFieldPose
    {
        /**
         * This method is called by AprilTag detection to get the AprilTag field pose for calculating robot pose.
         *
         * @param targetInfo specifies the TargetInfo for the provider to examine AprilTag info to determine which
         *                   AprilTag field pose to return.
         * @return appropriate AprilTag field pose.
         */
        TrcPose3D getFieldPose(TargetInfo targetInfo);
    }   //interface AprilTagFieldPose

    /**
     * This interface provides a method for filtering false positive objects in the detected target list.
     */
    public interface FilterTarget
    {
        /**
         * This method is called to validate the given target as valid for filtering.
         *
         * @param target specifies the target to be validated.
         * @param context specifies the context object passed back to the caller.
         * @return true if the target is valid, false otherwise.
         */
        boolean validateTarget(TargetInfo target, Object context);
    }   //interface FilterTarget

    /**
     * This class encapsulates common vision detected target info. This class is intended to be extended by specific
     * vision detection that may provide additional vision target info.
     */
    public static abstract class TargetInfo
    {
        //
        // Abstract methods provided by subclass.
        //

        /**
         * This method returns the robot field pose on the ground.
         *
         * @return robot field pose.
         */
        public abstract TrcPose2D getRobotPose();

        /**
         * This method returns the projected 2D pose on the ground of the detected target relative to the camera. The
         * pose angle is the target's own orientation where the detection gives one (e.g. AprilTag, solvePnP), 0
         * otherwise. For the direction to the target, use getTargetBearing.
         *
         * @return pose of the detected target relative to camera, null if not supported.
         */
        public abstract TrcPose2D getTargetPose();

        /**
         * This method returns the target's real world ground distance from the camera.
         *
         * @return target real world ground distance, null if not supported.
         */
        public abstract Double getTargetDistance();

        /**
         * This method returns the bearing of the detected target from the camera, counter-clockwise positive (a
         * target to the left is positive).
         *
         * @return target bearing in degrees, null if the target pose is not supported.
         */
        public Double getTargetBearing()
        {
            TrcPose2D targetPose = getTargetPose();
            return targetPose != null? Math.toDegrees(Math.atan2(targetPose.y, targetPose.x)): null;
        }   //getTargetBearing

        /**
         * This method returns the target's real world width.
         *
         * @return target real world width, null if not supported.
         */
        public abstract Double getTargetWidth();

        /**
         * This method returns the normalized area percent of the detected target.
         *
         * @return normalized area percent of the detected target (0.0 to 1.0), null if not supported.
         */
        public abstract Double getNormalizedTargetArea();

        /**
         * This method returns the pixel rect of the detected target.
         *
         * @return pixel rect of the detected target, null if not supported.
         */
        public abstract Rect getPixelRect();

        /**
         * This method returns the pixel width of the detected target. This may be different from pixel rect width.
         * If the target is rotated, this will give you a more accurate width.
         *
         * @return target pixel width, null if not supported.
         */
        public abstract Double getPixelWidth();

        /**
         * This method returns the pixel height of the detected target. This may be different from pixel rect height.
         * If the target is rotated, this will give you a more accurate height.
         *
         * @return target pixel height, null if not supported.
         */
        public abstract Double getPixelHeight();

        /**
         * This method returns the target's rotated rectangle angle.
         *
         * @return rotated rectangle angle, null if not supported.
         */
        public abstract Double getRotatedRectAngle();

        /**
         * This method returns the rotated rect vertices of the detected target.
         *
         * @return rotated rect vertices, null if not supported.
         */
        public abstract Point[] getRotatedRectVertices();

        /**
         * This method returns the age of the frame of this detection: the time since the frame was captured. Each
         * vision provider computes it on its own clock, so users don't need to know the provider's time base (e.g.
         * for latency correction in TrcVisionLocalizer).
         *
         * @return frame age in seconds.
         */
        public abstract double getFrameAge();

        //
        // Detected target info.
        //

        public final String label;
        protected final CameraInfo cameraInfo;
        protected final AprilTagFieldPose aprilTagFieldPoseCallback;
        protected TrcPose2D robotPose = null;
        protected TrcPose3D targetPose3d = null;
        protected TrcPose2D targetPose2d = null;
        protected Double targetDistance = null;
        protected Double targetWidth = null;
        protected Double normalizedTargetArea = null;
        protected Rect pixelRect = null;
        protected Double pixelWidth = null;
        protected Double pixelHeight = null;
        protected Double rotatedRectAngle = null;
        protected Point[] rotatedRectVertices = null;

        /**
         * Constructor: Creates an instance of the object.
         *
         * @param label specifies the target label.
         * @param cameraInfo specifies camera information.
         * @param aprilTagFieldPoseCallback specifies the method to call to get the AprilTag field pose for calculating
         *                                  robot pose, can be null if not provided.
         */
        public TargetInfo(String label, CameraInfo cameraInfo, AprilTagFieldPose aprilTagFieldPoseCallback)
        {
            this.label = label;
            this.cameraInfo = cameraInfo;
            this.aprilTagFieldPoseCallback = aprilTagFieldPoseCallback;
        }   //TargetInfo

        /**
         * This method returns the string form of the target info.
         *
         * @return string form of the target info.
         */
        @Override
        public String toString()
        {
            return String.format(
                Locale.US,
                "label=%s,robotPose=%s,targetPose3d=%s,target(dist=%.1f,width=%.1f,area=%.3f)" +
                ",pixelRect=%s(w=%.0f,h=%.0f),rotatedRectAngle=%.1f",
                label, getRobotPose(), getTargetPose3d(), getTargetDistance(), getTargetWidth(),
                getNormalizedTargetArea(), getPixelRect(), getPixelWidth(), getPixelHeight(), getRotatedRectAngle());
        }   //toString

        /**
         * This method returns the projected 3D pose on the ground of the detected target relative to the robot center.
         *
         * @return pose of the detected target relative to camera, null if not supported.
         */
        public TrcPose3D getTargetPose3d()
        {
            if (targetPose3d == null)
            {
                // getTargetPose will calculate targetPose3d if appropriate.
                getTargetPose();
            }

            return targetPose3d;
        }   //getTargetPose3d

        /**
         * This method checks if the pose solution of an AprilTag detection is plausible: its measured pitch and roll
         * must be within the tolerance of the AprilTag field pose given by the field pose callback (the robot is
         * level on the field). It rejects the mirror image solutions of the AprilTag pose ambiguity, which can put
         * the robot far off. Good solutions are typically within a few degrees. The field pose must have the AprilTag
         * pitch and roll in the same convention as getTargetPose3d. It applies to AprilTag detections of any vision
         * provider; other targets have no field pose callback and usually no 3D pose.
         *
         * @param angleTolerance specifies the pitch and roll tolerance in degrees.
         * @return true if the pose solution is plausible or there is no field pose to check against, false if it is
         *         not plausible or there is no 3D pose.
         */
        public boolean isPoseSolutionValid(double angleTolerance)
        {
            TrcPose3D measuredPose = getTargetPose3d();
            TrcPose3D fieldPose =
                aprilTagFieldPoseCallback != null? aprilTagFieldPoseCallback.getFieldPose(this): null;

            return measuredPose != null &&
                   (fieldPose == null ||
                    Math.abs(TrcUtil.normalizeAngle(measuredPose.pitch - fieldPose.pitch)) <= angleTolerance &&
                    Math.abs(TrcUtil.normalizeAngle(measuredPose.roll - fieldPose.roll)) <= angleTolerance);
        }   //isPoseSolutionValid

        /**
         * This method checks if the pose solution of the detection is plausible with the default tolerance
         * DEF_POSE_SOLUTION_TOLERANCE. See isPoseSolutionValid(double).
         *
         * @return true if the pose solution is plausible or there is no field pose to check against, false if it is
         *         not plausible or there is no 3D pose.
         */
        public boolean isPoseSolutionValid()
        {
            return isPoseSolutionValid(DEF_POSE_SOLUTION_TOLERANCE);
        }   //isPoseSolutionValid

        /**
         * This method is called to compute robot pose with the given target field pose.
         *
         * @param targetFieldPose specifies 3D field pose of the target.
         * @return calculated robot pose.
         */
        protected TrcPose2D getRobotPoseByTargetFieldPose(TrcPose3D targetFieldPose)
        {
            TrcPose2D pose = null;
            TrcPose3D targetPoseRobotSpace = getTargetPose3d();

            if (targetPoseRobotSpace != null)
            {
                // targetPoseRobotSpace is already on the floor, convert it to TrcPose2D.
                TrcPose2D targetPoseRobotSpace2d = targetPoseRobotSpace.toTrcPose2D();
                // targetFieldPose is also on the floor, convert it to TrcPose2D.
                TrcPose2D targetFieldPose2d = targetFieldPose.toTrcPose2D();
                // Apply 2D vector math to calculate the robot pose.
                pose = targetFieldPose2d.addRelativePose(targetPoseRobotSpace2d.inverse());
                TrcDbgTrace.globalTraceDebug(
                    moduleName, "targetFieldPose/2d=%s/%s, targetPoseRobotSpace/2d=%s/%s, robotPose=%s",
                    targetFieldPose, targetFieldPose2d, targetPoseRobotSpace, targetPoseRobotSpace2d, pose);
            }

            return pose;
        }   //getRobotPoseByTargetFieldPose

        /**
         * This method calculates the detected target pose by determining the pixel to real world scale using the
         * known width of the detected target.
         *
         * @param knownWidth specifies the known width of the target in real world unit.
         * @return calculated target pose.
         */
        protected TrcPose2D getTargetPoseByKnownWidth(double knownWidth)
        {
            if (pixelRect == null)
            {
                getPixelRect();
            }

            if (pixelRect != null)
            {
                // Angular tracking using calibrated intrinsics (cx, cy, fx, fy)
                double targetXPixel = (pixelRect.x + pixelRect.width / 2.0) - cameraInfo.lensInfo.cx;
                // A target right of the image center is clockwise from the camera axis: negative bearing.
                double bearingRad = -Math.atan(targetXPixel / cameraInfo.lensInfo.fx);
                // pixelWidth / xFocalLength = knownWidth / distance
                // => distance = knownWidth * xFocalLength / pixelWidth
                targetDistance = (knownWidth * cameraInfo.lensInfo.fx) / pixelRect.width;
                // The target orientation is unknown.
                targetPose2d = new TrcPose2D(
                    targetDistance * Math.cos(bearingRad),
                    targetDistance * Math.sin(bearingRad),
                    0.0);
            }

            return targetPose2d;
        }   //getTargetPoseByKnownWidth

        /**
         * This method calculates the detected target pose using Homography.
         *
         * @param homographyMapper specifies the homographyMapper to use.
         * @param targetGroundOffset specifies ground offset of the target, zero if target is on the ground.
         * @return calculated target pose.
         */
        protected TrcPose2D getTargetPoseByHomography(TrcHomographyMapper homographyMapper, double targetGroundOffset)
        {
            if (pixelRect == null)
            {
                pixelRect = getPixelRect();
            }

            if (pixelRect != null)
            {
                Point bottomLeft = homographyMapper.mapPoint(new Point(pixelRect.x, pixelRect.y + pixelRect.height));
                Point bottomRight = homographyMapper.mapPoint(
                    new Point(pixelRect.x + pixelRect.width, pixelRect.y + pixelRect.height));
                // Assuming mid-bottom edge of rect is touching the ground.
                double xDistanceFromCamera = (bottomLeft.x + bottomRight.x)/2.0;
                double yDistanceFromCamera = (bottomLeft.y + bottomRight.y)/2.0;
                double bearingRad = Math.atan2(yDistanceFromCamera, xDistanceFromCamera);
                targetDistance = TrcUtil.magnitude(xDistanceFromCamera, yDistanceFromCamera);
                if (targetGroundOffset > 0.0)
                {
                    // If target is elevated off the ground, the target distance would be further than it actually is.
                    // Therefore, we need to calculate the distance adjustment to be subtracted from the Homography
                    // reported distance. Imagine the camera is the sun casting a shadow on the target to the ground.
                    // The distance betwen the shadow and the target's ground location is the distance adjustment.
                    //
                    //  cameraHeight / homographyDistance = targetGroundOffset / adjustment
                    //  adjustment = targetGroundOffset * homographyDistance / cameraHeight
                    double adjustment =
                        targetGroundOffset*targetDistance/cameraInfo.camPose.z;
                    xDistanceFromCamera -= adjustment * Math.cos(bearingRad);
                    yDistanceFromCamera -= adjustment * Math.sin(bearingRad);
                    targetDistance -= adjustment;
                }
                // The target orientation is unknown.
                targetPose2d = new TrcPose2D(xDistanceFromCamera, yDistanceFromCamera, 0.0);
                targetWidth = TrcUtil.magnitude(bottomRight.x - bottomLeft.x, bottomRight.y - bottomLeft.y);
            }

            return targetPose2d;
        }   //getTargetPoseByHomography

        /**
         * This method calculates the detected target pose by applying geometry on target pixel position and
         * camera FOVs.
         *
         * @param targetGroundOffset specifies the ground offset of the detected target.
         * @return calculated target pose.
         */
        protected TrcPose2D getTargetPoseByPixelPosition(double targetGroundOffset)
        {
            if (pixelRect == null)
            {
                getPixelRect();
            }

            if (pixelRect != null)
            {
                // Other pipelines only have 2D info (less accurate and potentially sensitive to error).
                // This method is very inaccurate when the target is at about the same height as the camera.
                // Any error in the camPitch angle will be amplified. It can also potentially give a divide-by-zero
                // error if the object is at the exact same height as the camera (i.e. camPitch+targetElevator==0).
                // Camera pitch is positive down (WPILib), the elevation below is positive up.
                double camPitchRad = -Math.toRadians(cameraInfo.camPose.pitch);
                double targetXPixel = pixelRect.x + pixelRect.width/2.0 - cameraInfo.lensInfo.cx;
                double targetYPixel = cameraInfo.lensInfo.cy - (pixelRect.y + pixelRect.height/2.0);
                // A target right of the image center is clockwise from the camera axis: negative bearing.
                double targetBearingRad   = -Math.atan(targetXPixel / cameraInfo.lensInfo.fx);
                double targetElevationRad = Math.atan(targetYPixel / cameraInfo.lensInfo.fy);
                double targetBearingDeg = Math.toDegrees(targetBearingRad);
                double targetPitchFromGroundRad = camPitchRad + targetElevationRad;

                targetDistance = Math.abs(targetPitchFromGroundRad) < 1e-4?
                    Double.MAX_VALUE: (targetGroundOffset - cameraInfo.camPose.z)/Math.tan(targetPitchFromGroundRad);
                // The target orientation is unknown.
                targetPose2d = new TrcPose2D(
                    targetDistance * Math.cos(targetBearingRad),
                    targetDistance * Math.sin(targetBearingRad),
                    0.0);
                TrcDbgTrace.globalTraceDebug(
                    "TargetInfo",
                    "groundOffset=%.1f, cameraZ=%.1f, camPitch=%.1f, targetElevation=%.1f, targetDepth=%.1f, " +
                        "targetBearing=%.1f, targetPose2d=%s",
                    targetGroundOffset, cameraInfo.camPose.z, cameraInfo.camPose.pitch,
                    Math.toDegrees(targetElevationRad), targetDistance, targetBearingDeg, targetPose2d);
            }

            return targetPose2d;
        }   //getTargetPoseByPixelPosition

    }   //class TargetInfo

}   //class TrcVision
