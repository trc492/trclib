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

package trclib.simulation;

import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StructArrayPublisher;

import java.util.ArrayList;
import java.util.function.DoubleSupplier;

import trclib.robotcore.TrcDbgTrace;

/**
 * This class publishes where the moving parts of the simulated robot are, so a 3D view (e.g. AdvantageScope) can move
 * them on its robot model. The season's code adds the parts in the order that the robot model has them, each with its
 * pivot and the motor that moves it, and calls TrcSimulator.setRobotModel. TrcRobot then publishes them in every loop
 * of the simulation.
 * <p>
 * All positions and directions are relative to the robot: X is forward, Y is left and Z is up, measured from the
 * center of the robot on the floor.
 */
public class TrcSimRobotModel
{
    private static final String moduleName = TrcSimRobotModel.class.getSimpleName();
    private static final String COMPONENTS_TOPIC = "/TrcSimulation/Components";
    private static final double INCHES_TO_METERS = 0.0254;

    // Directions for the axis of a rotation or the direction of a slide.
    public static final Translation3d FORWARD = new Translation3d(1.0, 0.0, 0.0);
    public static final Translation3d LEFT = new Translation3d(0.0, 1.0, 0.0);
    public static final Translation3d UP = new Translation3d(0.0, 0.0, 1.0);

    /**
     * This class describes a moving part of the robot. A part that has no rotation and no slide doesn't move, except
     * with the part that carries it.
     */
    public static class Part
    {
        private final Translation3d pivot;
        private Translation3d rotationAxis = null;
        private DoubleSupplier rotationAngle = null;
        private Translation3d slideDirection = null;
        private DoubleSupplier slideDistance = null;
        private Part carrier = null;

        /**
         * Constructor: Creates an instance of the object.
         *
         * @param x specifies the X position of the pivot in meters.
         * @param y specifies the Y position of the pivot in meters.
         * @param z specifies the Z position of the pivot in meters. For a robot model of AdvantageScope, the pivot is
         *        the zeroedPosition of the component in its config.json with the opposite signs.
         */
        public Part(double x, double y, double z)
        {
            this.pivot = new Translation3d(x, y, z);
        }   //Part

        /**
         * This method makes a motor turn the part. The angle of the part is the position of the motor's mechanism
         * multiplied by scale plus offset.
         *
         * @param axis specifies the axis through the pivot. A positive angle turns counter-clockwise when the axis
         *        points at the viewer.
         * @param motorName specifies the name of the motor.
         * @param scale specifies the degrees that the part turns per position unit of the mechanism, negative if it
         *        turns the other way.
         * @param offset specifies the angle in degrees when the position is 0. The angle is 0 the way the part is
         *        drawn in the robot model.
         * @return this object for chaining.
         */
        public Part setRotation(Translation3d axis, String motorName, double scale, double offset)
        {
            return setRotation(axis, createMotorSupplier(motorName, scale, offset));
        }   //setRotation

        /**
         * This method makes the part turn. Use it for a part whose angle isn't just the position of a motor.
         *
         * @param axis specifies the axis through the pivot. A positive angle turns counter-clockwise when the axis
         *        points at the viewer.
         * @param angle specifies the method to call to get the angle in degrees. It is 0 the way the part is drawn in
         *        the robot model. It may be called more than once per loop.
         * @return this object for chaining.
         */
        public Part setRotation(Translation3d axis, DoubleSupplier angle)
        {
            this.rotationAxis = axis;
            this.rotationAngle = angle;
            return this;
        }   //setRotation

        /**
         * This method makes a motor slide the part. The distance is the position of the motor's mechanism multiplied
         * by scale plus offset.
         *
         * @param direction specifies the direction.
         * @param motorName specifies the name of the motor.
         * @param scale specifies the inches that the part slides per position unit of the mechanism, negative if it
         *        slides the other way.
         * @param offset specifies the distance in inches when the position is 0. The distance is 0 the way the part is
         *        drawn in the robot model.
         * @return this object for chaining.
         */
        public Part setSlide(Translation3d direction, String motorName, double scale, double offset)
        {
            return setSlide(direction, createMotorSupplier(motorName, scale, offset));
        }   //setSlide

        /**
         * This method makes the part slide. Use it for a part whose distance isn't just the position of a motor.
         *
         * @param direction specifies the direction.
         * @param distance specifies the method to call to get the distance in inches. It is 0 the way the part is
         *        drawn in the robot model. It may be called more than once per loop.
         * @return this object for chaining.
         */
        public Part setSlide(Translation3d direction, DoubleSupplier distance)
        {
            this.slideDirection = direction;
            this.slideDistance = distance;
            return this;
        }   //setSlide

        /**
         * This method puts the part on another part that carries it around (e.g. a tilt on a turret).
         *
         * @param carrier specifies the part that carries this one.
         * @return this object for chaining.
         */
        public Part setCarrier(Part carrier)
        {
            this.carrier = carrier;
            return this;
        }   //setCarrier

        /**
         * This method calculates where the part is.
         *
         * @return pose of the pivot relative to the robot in meters.
         */
        private Pose3d getPose()
        {
            Translation3d position = pivot;
            Rotation3d rotation = new Rotation3d();

            if (slideDirection != null)
            {
                position = position.plus(slideDirection.times(slideDistance.getAsDouble()*INCHES_TO_METERS));
            }

            if (rotationAxis != null)
            {
                rotation = new Rotation3d(rotationAxis.toVector(), Math.toRadians(rotationAngle.getAsDouble()));
            }

            if (carrier != null)
            {
                Pose3d carrierPose = carrier.getPose();
                Rotation3d carrierRotation = carrierPose.getRotation();
                position = carrierPose.getTranslation().plus(
                    position.minus(carrier.pivot).rotateBy(carrierRotation));
                rotation = rotation.rotateBy(carrierRotation);
            }

            return new Pose3d(position, rotation);
        }   //getPose
    }   //class Part

    private final ArrayList<Part> parts = new ArrayList<>();
    private StructArrayPublisher<Pose3d> publisher = null;

    /**
     * This method adds a part. Add them in the order of the components in the robot model.
     *
     * @param part specifies the part.
     * @return this object for chaining.
     */
    public TrcSimRobotModel addPart(Part part)
    {
        parts.add(part);
        return this;
    }   //addPart

    /**
     * This method publishes where all parts are. TrcRobot calls it in every loop of the simulation.
     */
    public void publish()
    {
        if (publisher == null)
        {
            publisher = NetworkTableInstance.getDefault()
                .getStructArrayTopic(COMPONENTS_TOPIC, Pose3d.struct).publish();
        }

        Pose3d[] poses = new Pose3d[parts.size()];
        for (int i = 0; i < poses.length; i++)
        {
            poses[i] = parts.get(i).getPose();
        }
        publisher.set(poses);
    }   //publish

    /**
     * This method creates a method that calculates a value from the true position of the mechanism that a motor moves.
     * The motor doesn't need to exist yet. If it has no mechanism, its position is 0 and a warning is logged.
     *
     * @param motorName specifies the name of the motor.
     * @param scale specifies the factor for the position.
     * @param offset specifies the value to add.
     * @return created method.
     */
    private static DoubleSupplier createMotorSupplier(String motorName, double scale, double offset)
    {
        return new DoubleSupplier()
        {
            private TrcSimMechanism mechanism = null;
            private boolean warned = false;

            @Override
            public double getAsDouble()
            {
                if (mechanism == null)
                {
                    mechanism = TrcSimulator.getMechanism(motorName);
                    if (mechanism == null && !warned)
                    {
                        warned = true;
                        TrcDbgTrace.getGlobalTracer().traceWarn(
                            moduleName, "Motor " + motorName + " has no mechanism, so its part doesn't move.");
                    }
                }

                return (mechanism != null? mechanism.getPosition(): 0.0)*scale + offset;
            }   //getAsDouble
        };
    }   //createMotorSupplier

}   //class TrcSimRobotModel
