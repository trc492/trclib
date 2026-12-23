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

package trclib.controller;

/**
 * This class implements a trapezoid motion profile for one axis: from a start position and velocity it accelerates
 * up to the maximum velocity, cruises, then decelerates to stop at the end position. A move too short to reach the
 * maximum velocity has a triangle profile. The profile gives the position, velocity and acceleration set points at a
 * time since its start, for a PID controller to follow (position set point) with FeedForward (velocity and
 * acceleration set points), like WPILib's TrapezoidProfile.
 * <p>
 * Limits: acceleration (speeding up) and deceleration (slowing down) can differ (asymmetric trapezoid), and the
 * negative direction (decreasing position) can have its own maximum velocity, acceleration and deceleration
 * (setNegativeDirectionLimits, e.g. an elevator or arm allowed to move faster down than up). Each phase uses the limits
 * of the direction it moves in.
 * </p>
 * <p>
 * Life cycle: construct with the limits, call start() with the start state and the end position whenever a move
 * starts (or the target changes in the middle of a move: start from the current set points so the motion stays
 * smooth), then call getPosition/getVelocity/getAcceleration with the time since start() on every control loop until
 * isFinished(). It has no clock of its own and allocates nothing after construction.
 * </p>
 * <p>
 * A start velocity away from the end position first decelerates to a stop, then the profile turns around. A start
 * velocity toward the end position too fast to stop before it decelerates to a stop past the end position, then comes
 * back. A start velocity above the maximum velocity of its direction is clipped to it.
 * </p>
 */
public class TrcTrapezoidProfile
{
    // A profile has at most 4 phases of constant acceleration: stop (moving away or too fast), accelerate, cruise,
    // decelerate. Phase i starts at phaseStartTime[i] with phaseStartPos[i] and phaseStartVel[i].
    private static final int MAX_PHASES = 4;

    private final double posMaxVelocity, posMaxAcceleration, posMaxDeceleration;
    private double negMaxVelocity, negMaxAcceleration, negMaxDeceleration;
    private final double[] phaseStartTime = new double[MAX_PHASES];
    private final double[] phaseStartPos = new double[MAX_PHASES];
    private final double[] phaseStartVel = new double[MAX_PHASES];
    private final double[] phaseAccel = new double[MAX_PHASES];
    private int numPhases = 0;
    private double totalTime = 0.0;
    private double endPos = 0.0;

    /**
     * Constructor: Creates an instance of the object with the same limits in both directions.
     *
     * @param maxVelocity specifies the maximum velocity in position units per second.
     * @param maxAcceleration specifies the maximum acceleration (speeding up) in position units per second squared.
     * @param maxDeceleration specifies the maximum deceleration (slowing down) in position units per second squared.
     * @throws IllegalArgumentException if a limit is not greater than 0.
     */
    public TrcTrapezoidProfile(double maxVelocity, double maxAcceleration, double maxDeceleration)
    {
        checkLimits(maxVelocity, maxAcceleration, maxDeceleration);
        posMaxVelocity = negMaxVelocity = maxVelocity;
        posMaxAcceleration = negMaxAcceleration = maxAcceleration;
        posMaxDeceleration = negMaxDeceleration = maxDeceleration;
    }   //TrcTrapezoidProfile

    /**
     * Constructor: Creates an instance of the object with the same limits in both directions and the deceleration
     * equal to the acceleration (symmetric trapezoid).
     *
     * @param maxVelocity specifies the maximum velocity in position units per second.
     * @param maxAcceleration specifies the maximum acceleration and deceleration in position units per second
     *        squared.
     * @throws IllegalArgumentException if a limit is not greater than 0.
     */
    public TrcTrapezoidProfile(double maxVelocity, double maxAcceleration)
    {
        this(maxVelocity, maxAcceleration, maxAcceleration);
    }   //TrcTrapezoidProfile

    /**
     * This method checks the limits.
     *
     * @param maxVelocity specifies the maximum velocity.
     * @param maxAcceleration specifies the maximum acceleration.
     * @param maxDeceleration specifies the maximum deceleration.
     * @throws IllegalArgumentException if a limit is not greater than 0.
     */
    private static void checkLimits(double maxVelocity, double maxAcceleration, double maxDeceleration)
    {
        if (maxVelocity <= 0.0 || maxAcceleration <= 0.0 || maxDeceleration <= 0.0)
        {
            throw new IllegalArgumentException("Motion profile limits must be greater than 0.");
        }
    }   //checkLimits

    /**
     * This method sets the limits of the negative direction (decreasing position); the constructor's limits then
     * apply to the positive direction only. Applies from the next start().
     *
     * @param maxVelocity specifies the maximum velocity in position units per second.
     * @param maxAcceleration specifies the maximum acceleration (speeding up) in position units per second squared.
     * @param maxDeceleration specifies the maximum deceleration (slowing down) in position units per second squared.
     * @return this object for chaining.
     * @throws IllegalArgumentException if a limit is not greater than 0.
     */
    public TrcTrapezoidProfile setNegativeDirectionLimits(
        double maxVelocity, double maxAcceleration, double maxDeceleration)
    {
        checkLimits(maxVelocity, maxAcceleration, maxDeceleration);
        negMaxVelocity = maxVelocity;
        negMaxAcceleration = maxAcceleration;
        negMaxDeceleration = maxDeceleration;
        return this;
    }   //setNegativeDirectionLimits

    /**
     * This method returns the limits and the current profile in string form.
     *
     * @return profile info in string form.
     */
    @Override
    public String toString()
    {
        StringBuilder sb = new StringBuilder();

        sb.append("(pos=").append(posMaxVelocity).append('/').append(posMaxAcceleration).append('/')
          .append(posMaxDeceleration)
          .append(",neg=").append(negMaxVelocity).append('/').append(negMaxAcceleration).append('/')
          .append(negMaxDeceleration)
          .append(",end=").append(endPos)
          .append(",totalTime=").append(totalTime)
          .append(",phases=[");
        for (int i = 0; i < numPhases; i++)
        {
            sb.append(i > 0? ",": "")
              .append("(t=").append(phaseStartTime[i])
              .append(",p=").append(phaseStartPos[i])
              .append(",v=").append(phaseStartVel[i])
              .append(",a=").append(phaseAccel[i]).append(')');
        }
        sb.append("])");

        return sb.toString();
    }   //toString

    /**
     * This method starts a new profile.
     *
     * @param startPos specifies the start position.
     * @param startVel specifies the start velocity in position units per second (0 from rest).
     * @param endPos specifies the end position.
     */
    public void start(double startPos, double startVel, double endPos)
    {
        double pos = startPos;
        double vel = startVel > 0.0? Math.min(startVel, posMaxVelocity): Math.max(startVel, -negMaxVelocity);
        double time = 0.0;
        double direction = Math.signum(endPos - pos);

        this.endPos = endPos;
        numPhases = 0;

        if (vel != 0.0 && (vel*direction <= 0.0 || vel*vel/(2.0*getDeceleration(vel)) > Math.abs(endPos - pos)))
        {
            // Moving away from the end (or already at it), or toward it too fast to stop before it: decelerate to a
            // stop first, with the deceleration of the direction it moves in. The rest of the profile starts from
            // rest there.
            double decel = getDeceleration(vel);
            double stopTime = Math.abs(vel)/decel;

            addPhase(time, pos, vel, -Math.signum(vel)*decel);
            pos += vel*stopTime/2.0;
            time += stopTime;
            vel = 0.0;
            direction = Math.signum(endPos - pos);
        }

        if (direction != 0.0)
        {
            // At rest, or moving toward the end slowly enough to stop before it: accelerate, cruise, decelerate, with
            // the limits of the direction of the move.
            double maxVel = direction > 0.0? posMaxVelocity: negMaxVelocity;
            double accel = direction > 0.0? posMaxAcceleration: negMaxAcceleration;
            double decel = direction > 0.0? posMaxDeceleration: negMaxDeceleration;
            double distance = Math.abs(endPos - pos);
            double speed = Math.abs(vel);
            // Peak speed of the triangle profile: the acceleration distance (peak^2 - speed^2)/(2*accel) plus the
            // deceleration distance peak^2/(2*decel) covers the distance. Never below speed (it can stop in time).
            double peakSpeed = Math.min(
                maxVel, Math.sqrt((2.0*accel*decel*distance + decel*speed*speed)/(accel + decel)));
            double accelTime = Math.max(0.0, (peakSpeed - speed)/accel);
            double accelDistance = (speed + peakSpeed)*accelTime/2.0;
            double decelDistance = peakSpeed*peakSpeed/(2.0*decel);
            double cruiseDistance = Math.max(0.0, distance - accelDistance - decelDistance);

            if (accelTime > 0.0)
            {
                addPhase(time, pos, vel, direction*accel);
                time += accelTime;
                pos += direction*accelDistance;
            }

            if (cruiseDistance > 0.0)
            {
                addPhase(time, pos, direction*peakSpeed, 0.0);
                time += cruiseDistance/peakSpeed;
            }

            if (peakSpeed > 0.0)
            {
                // Measured back from the end, so the profile lands on the end position exactly.
                addPhase(time, endPos - direction*decelDistance, direction*peakSpeed, -direction*decel);
                time += peakSpeed/decel;
            }
        }
        totalTime = time;
    }   //start

    /**
     * This method returns the deceleration limit for slowing down from a velocity.
     *
     * @param vel specifies the velocity (its sign gives the direction of motion).
     * @return deceleration limit of that direction.
     */
    private double getDeceleration(double vel)
    {
        return vel > 0.0? posMaxDeceleration: negMaxDeceleration;
    }   //getDeceleration

    /**
     * This method appends a phase of constant acceleration to the profile.
     *
     * @param startTime specifies the start time of the phase in seconds since start.
     * @param startPos specifies the position at the start of the phase.
     * @param startVel specifies the velocity at the start of the phase.
     * @param accel specifies the acceleration of the phase.
     */
    private void addPhase(double startTime, double startPos, double startVel, double accel)
    {
        phaseStartTime[numPhases] = startTime;
        phaseStartPos[numPhases] = startPos;
        phaseStartVel[numPhases] = startVel;
        phaseAccel[numPhases] = accel;
        numPhases++;
    }   //addPhase

    /**
     * This method returns the total time of the profile.
     *
     * @return time from start to end in seconds.
     */
    public double getTotalTime()
    {
        return totalTime;
    }   //getTotalTime

    /**
     * This method checks if the profile has finished.
     *
     * @param time specifies the time since start in seconds.
     * @return true if the profile has reached the end position, false otherwise.
     */
    public boolean isFinished(double time)
    {
        return time >= totalTime;
    }   //isFinished

    /**
     * This method returns the phase at a time.
     *
     * @param time specifies the time since start in seconds (before the end of the profile).
     * @return phase index.
     */
    private int getPhase(double time)
    {
        int phase = 0;

        while (phase + 1 < numPhases && time >= phaseStartTime[phase + 1])
        {
            phase++;
        }

        return phase;
    }   //getPhase

    /**
     * This method returns the position set point.
     *
     * @param time specifies the time since start in seconds.
     * @return position set point.
     */
    public double getPosition(double time)
    {
        double pos;

        if (time >= totalTime)
        {
            pos = endPos;
        }
        else
        {
            int phase = getPhase(time);
            double dt = Math.max(0.0, time - phaseStartTime[phase]);
            pos = phaseStartPos[phase] + (phaseStartVel[phase] + phaseAccel[phase]*dt/2.0)*dt;
        }

        return pos;
    }   //getPosition

    /**
     * This method returns the velocity set point.
     *
     * @param time specifies the time since start in seconds.
     * @return velocity set point in position units per second.
     */
    public double getVelocity(double time)
    {
        double vel;

        if (time >= totalTime)
        {
            vel = 0.0;
        }
        else
        {
            int phase = getPhase(time);
            vel = phaseStartVel[phase] + phaseAccel[phase]*Math.max(0.0, time - phaseStartTime[phase]);
        }

        return vel;
    }   //getVelocity

    /**
     * This method returns the acceleration set point.
     *
     * @param time specifies the time since start in seconds.
     * @return acceleration set point in position units per second squared.
     */
    public double getAcceleration(double time)
    {
        return time >= totalTime? 0.0: phaseAccel[getPhase(time)];
    }   //getAcceleration

}   //class TrcTrapezoidProfile
