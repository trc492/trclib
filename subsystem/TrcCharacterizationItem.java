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

package trclib.subsystem;

import trclib.command.CmdMechanismCharacterization;
import trclib.command.CmdMechanismCharacterization.MechanismType;
import trclib.controller.TrcMotorModel;
import trclib.controller.TrcPidController;
import trclib.driverio.TrcDashboard;
import trclib.motor.TrcMotor;
import trclib.robotcore.TrcDbgTrace;

/**
 * This class implements a tune item that measures the gains of a mechanism (see CmdMechanismCharacterization). THE
 * MECHANISM MOVES BY ITSELF while it runs. When it ends with a usable result, it loads the tune item of the motor (the
 * manual one) and replaces the gains on the Dashboard with the measured ones, so GoToTarget tries them. They are for
 * the PID control the tune item uses: for the one of the motor controller, they are converted to its units.
 * <p>
 * A subsystem creates it with TrcSubsystem.addCharacterization, and TrcSubsystem does the rest.
 * </p>
 */
class TrcCharacterizationItem
{
    /**
     * This class is the characterization command that loads the result when it is done.
     */
    private class Characterization extends CmdMechanismCharacterization
    {
        /**
         * Constructor: Creates an instance of the object.
         */
        private Characterization()
        {
            super(tuneItemName, motor);
        }   //Characterization

        /**
         * This method is called when the characterization is completed or canceled.
         *
         * @param completed specifies true if it completed, false if it was canceled.
         */
        @Override
        protected void stopCommand(boolean completed)
        {
            super.stopCommand(completed);
            if (!completed)
            {
                tracer.traceInfo(tuneItemName, ">>>>> Stopped, nothing changed.");
            }
            else if (!hasUsableResult())
            {
                tracer.traceWarn(tuneItemName, "No usable result (poor fit, see above), nothing changed.");
            }
            else
            {
                loadResult();
            }
        }   //stopCommand

    }   //class Characterization

    final TrcSubsystem<?, ?> subsystem;
    final String tuneItemName;
    private final String manualItemName;
    private final TrcMotor motor;
    private final CmdMechanismCharacterization.Params params;
    private final TrcDashboard dashboard = TrcDashboard.getInstance();
    private final TrcDbgTrace tracer = new TrcDbgTrace();
    // Created when the item is loaded: it has a big sample buffer that a robot in a match doesn't need.
    private Characterization characterization = null;
    // True if there is a status or a result to show.
    private boolean started = false;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param subsystem specifies the subsystem the mechanism belongs to.
     * @param tuneItemName specifies the name of the tune item.
     * @param manualItemName specifies the name of the tune item that gets the measured gains.
     * @param motor specifies the motor of the mechanism (the one its followers follow, if any).
     * @param params specifies the characterization parameters.
     */
    TrcCharacterizationItem(
        TrcSubsystem<?, ?> subsystem, String tuneItemName, String manualItemName, TrcMotor motor,
        CmdMechanismCharacterization.Params params)
    {
        this.subsystem = subsystem;
        this.tuneItemName = tuneItemName;
        this.manualItemName = manualItemName;
        this.motor = motor;
        this.params = params;
    }   //TrcCharacterizationItem

    /**
     * This method gets the characterization ready to start.
     */
    void load()
    {
        if (!isActive())
        {
            if (characterization == null)
            {
                characterization = new Characterization();
                characterization.setParams(params);
            }
            started = false;
        }
    }   //load

    /**
     * This method starts the characterization if it isn't running. The item must be loaded.
     */
    void start()
    {
        if (!isActive())
        {
            tracer.traceInfo(tuneItemName, ">>>>> Started.");
            characterization.start();
            started = true;
        }
    }   //start

    /**
     * This method stops the characterization if it is running. Nothing is changed.
     */
    void stop()
    {
        if (characterization != null)
        {
            characterization.cancel();
        }
    }   //stop

    /**
     * This method checks if the characterization is running.
     *
     * @return true if it is running, false otherwise.
     */
    boolean isActive()
    {
        return characterization != null && characterization.isActive();
    }   //isActive

    /**
     * This method shows on the Dashboard what is going to happen, the progress or the result.
     *
     * @param lineNum specifies the first Dashboard line to use.
     * @return next available Dashboard line.
     */
    int displayStatus(int lineNum)
    {
        if (started)
        {
            lineNum = characterization.displayStatus(lineNum);
        }
        else if (params.hasTravelRange())
        {
            dashboard.displayPrintf(
                lineNum++, "%s: GoToTarget moves it by itself between %.1f and %.1f. Any button stops it.",
                tuneItemName, params.lowerPos, params.upperPos);
        }
        else
        {
            dashboard.displayPrintf(
                lineNum++, "%s: GoToTarget spins it both ways by itself, up to full speed. Any button stops it.",
                tuneItemName);
        }

        return lineNum;
    }   //displayStatus

    /**
     * This method loads the manual tune item and replaces its gains with the measured ones. The tolerance and the
     * target stay as they are.
     */
    private void loadResult()
    {
        TrcMotorModel.Fit fit = characterization.getFit();
        TrcMotorModel.PositionGains positionGains = characterization.getPositionGains();
        TrcMotorModel.ProfileLimits profileLimits = characterization.getProfileLimits();
        TrcPidController.PidCoefficients pidCoeffs =
            params.mechanismType == MechanismType.Velocity?
                new TrcPidController.PidCoefficients(characterization.getVelocityKp(), 0.0, 0.0):
                new TrcPidController.PidCoefficients(positionGains.kP, 0.0, positionGains.kD);
        TrcMotor.PidParams motorGains = null;

        TrcSubsystem.loadTuneParams(manualItemName);
        dashboard.putString(TrcSubsystem.DBKEY_TUNE_ITEM_NAME, manualItemName);

        boolean useSoftwarePid = dashboard.getBoolean(TrcSubsystem.DBKEY_TUNE_SOFTWARE_PID, false);
        if (!useSoftwarePid)
        {
            // Gains in power units are for a motor whose power is a command, its controller doesn't work in volts.
            motorGains =
                params.powerModel?
                    null: motor.convertToMotorGains(pidCoeffs, fit.getFFCoefficients());
            if (motorGains == null)
            {
                tracer.traceWarn(
                    tuneItemName, "Can't convert the gains for the motor controller, use software PID control.");
                useSoftwarePid = true;
            }
        }

        if (useSoftwarePid)
        {
            TrcSubsystem.putTuneGains(pidCoeffs, fit.getFFCoefficients(), !params.powerModel);
            if (profileLimits != null)
            {
                TrcSubsystem.putTuneProfile(profileLimits);
            }
        }
        else
        {
            TrcSubsystem.putTuneGains(motorGains.pidCoeffs, motorGains.ffCoeffs, false);
        }

        if (params.hasGravity())
        {
            dashboard.putNumber(TrcSubsystem.DBKEY_TUNE_GRAVITY, fit.kG);
        }
        dashboard.putBoolean(TrcSubsystem.DBKEY_TUNE_SOFTWARE_PID, useSoftwarePid);
        tracer.traceInfo(
            tuneItemName,
            ">>>>> Loaded into %s: softwarePid=%s, pidCoeffs=%s, ffCoeffs=%s. Measured: %s, gains in %s=%s, profile=%s",
            manualItemName, useSoftwarePid, motorGains != null? motorGains.pidCoeffs: pidCoeffs,
            motorGains != null? motorGains.ffCoeffs: fit.getFFCoefficients(), fit, params.powerModel? "power": "volts",
            pidCoeffs, profileLimits);
    }   //loadResult

}   //class TrcCharacterizationItem
