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

package trclib.driverio;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.EnumMap;
import java.util.EnumSet;
import java.util.LinkedHashMap;
import java.util.Map;
import java.util.function.Consumer;

import trclib.driverio.TrcGamepad.AnalogType;
import trclib.driverio.TrcGamepad.ButtonType;
import trclib.subsystem.TrcSubsystem;

/**
 * This class connects the buttons and the sticks of a gamepad to the actions of the subsystems. It is created by
 * TrcGamepad.createProfile.
 * <p>
 * Buttons: a button action is a value of the ButtonAction enum of a subsystem, which also tells what subsystem it is
 * for. If the robot doesn't have the subsystem, the registration is skipped. A button can have two actions, one while
 * the AltFunc button is held (setAltFuncButton) and one while it isn't. Several actions can be registered with a
 * button, all of them run.
 * <ul>
 * <li>registerButtonAction runs the action once when the button is pressed (e.g. ToggleIntake).</li>
 * <li>registerHoldAction runs it with true when the button is pressed and with false when it is released (e.g.
 * SetIntake). The release always ends the action that was started, even if AltFunc changed in between.</li>
 * <li>registerButtonHandler runs a method when the button is pressed, for what isn't the action of a subsystem.</li>
 * </ul>
 * Sticks: registerAnalogControl sends the values of one or more analog controls to an analog action of a subsystem on
 * every slow loop. Like a button, it can have two actions, one while AltFunc is held and one while it isn't (e.g.
 * moving an elevator with and without position limits). When AltFunc changes, the action that loses the controls gets
 * zeros.
 * <p>
 * In a profile that is a copy of another one, the first registration with a button replaces what was copied for it,
 * the next ones add to it. Registering null makes the button do nothing.
 */
public class TrcGamepadProfile
{
    /**
     * This interface is called for every button event before the actions of the button.
     */
    public interface AnyButtonHandler
    {
        /**
         * This method is called when any button is pressed or released.
         *
         * @param button specifies the button.
         * @param pressed specifies true if the button is pressed, false if it is released.
         * @return true to not start the actions of the button, false to go on with them. Releasing a button always ends
         *         the action it started.
         */
        boolean buttonEvent(ButtonType button, boolean pressed);

    }   //interface AnyButtonHandler

    /**
     * This class contains what a button does.
     *
     * @param name specifies the name for the trace log.
     * @param handler specifies the method to call with true when the button is pressed and with false when it is
     *        released.
     */
    private record ButtonTarget(String name, Consumer<Boolean> handler)
    {
    }   //record ButtonTarget

    /**
     * This class contains one registration of a button.
     */
    private static class ButtonBinding
    {
        final ButtonTarget normalTarget;
        final ButtonTarget altTarget;
        final boolean hold;
        // What has to be ended when the button is released.
        ButtonTarget heldTarget = null;

        /**
         * Constructor: Creates an instance of the object.
         *
         * @param normalTarget specifies what the button does without AltFunc, can be null.
         * @param altTarget specifies what the button does with AltFunc, can be null.
         * @param hold specifies true to also call the target when the button is released.
         */
        ButtonBinding(ButtonTarget normalTarget, ButtonTarget altTarget, boolean hold)
        {
            this.normalTarget = normalTarget;
            this.altTarget = altTarget;
            this.hold = hold;
        }   //ButtonBinding

        /**
         * This method ends what was started when the button was pressed.
         */
        void release()
        {
            if (heldTarget != null)
            {
                ButtonTarget target = heldTarget;

                heldTarget = null;
                target.handler.accept(false);
            }
        }   //release

        /**
         * This method returns the binding in string form.
         *
         * @return binding in string form.
         */
        @Override
        public String toString()
        {
            String normalName = normalTarget != null? normalTarget.name: "none";
            String altName = altTarget != null? altTarget.name: "none";

            return (normalName.equals(altName)? normalName: normalName + " (AltFunc: " + altName + ")") +
                   (hold? " while held": "");
        }   //toString

    }   //class ButtonBinding

    /**
     * This class contains the analog controls of an analog action, and if it uses them with or without AltFunc or both.
     */
    private static class AnalogBinding
    {
        final TrcSubsystem<?, ?> subsystem;
        final Enum<?> action;
        final AnalogType[] controls;
        final boolean withoutAltFunc;
        final boolean withAltFunc;
        final double[] inputs;
        // True if the action has got the controls since it was last stopped.
        boolean active = false;

        /**
         * Constructor: Creates an instance of the object.
         *
         * @param subsystem specifies the subsystem of the action.
         * @param action specifies the analog action.
         * @param withoutAltFunc specifies true if the action uses the controls while AltFunc isn't held.
         * @param withAltFunc specifies true if the action uses the controls while AltFunc is held.
         * @param controls specifies the analog controls in the order of the action's inputs.
         */
        AnalogBinding(
            TrcSubsystem<?, ?> subsystem, Enum<?> action, boolean withoutAltFunc, boolean withAltFunc,
            AnalogType[] controls)
        {
            this.subsystem = subsystem;
            this.action = action;
            this.withoutAltFunc = withoutAltFunc;
            this.withAltFunc = withAltFunc;
            this.controls = controls;
            this.inputs = new double[controls.length];
        }   //AnalogBinding

        /**
         * This method checks if the action uses the controls.
         *
         * @param altFunc specifies true if AltFunc is held, false otherwise.
         * @return true if the action uses the controls, false otherwise.
         */
        boolean isSelected(boolean altFunc)
        {
            return altFunc? withAltFunc: withoutAltFunc;
        }   //isSelected

        /**
         * This method sends zeros to the action if it was using the controls, because nothing would stop it any more.
         */
        void release()
        {
            if (active)
            {
                active = false;
                Arrays.fill(inputs, 0.0);
                subsystem.performAnalogAction(action, inputs);
            }
        }   //release

    }   //class AnalogBinding

    private final TrcGamepad gamepad;
    private final String id;
    private final EnumMap<ButtonType, ArrayList<ButtonBinding>> buttonBindings = new EnumMap<>(ButtonType.class);
    // Buttons that still have what was copied from another profile.
    private final EnumSet<ButtonType> copiedButtons = EnumSet.noneOf(ButtonType.class);
    private final LinkedHashMap<Enum<?>, AnalogBinding> analogBindings = new LinkedHashMap<>();
    private ButtonType altFuncButton = null;
    private int exponent = 2;
    private AnyButtonHandler anyButtonHandler = null;
    private Runnable startHandler = null;
    private boolean altFunc = false;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param gamepad specifies the gamepad the profile is for.
     * @param id specifies the profile ID.
     * @param profileToCopy specifies the profile to copy, null to create an empty profile.
     */
    TrcGamepadProfile(TrcGamepad gamepad, String id, TrcGamepadProfile profileToCopy)
    {
        this.gamepad = gamepad;
        this.id = id;
        if (profileToCopy != null)
        {
            for (Map.Entry<ButtonType, ArrayList<ButtonBinding>> entry: profileToCopy.buttonBindings.entrySet())
            {
                ArrayList<ButtonBinding> bindings = new ArrayList<>();
                for (ButtonBinding binding: entry.getValue())
                {
                    bindings.add(new ButtonBinding(binding.normalTarget, binding.altTarget, binding.hold));
                }
                buttonBindings.put(entry.getKey(), bindings);
                copiedButtons.add(entry.getKey());
            }

            for (AnalogBinding binding: profileToCopy.analogBindings.values())
            {
                analogBindings.put(
                    binding.action,
                    new AnalogBinding(
                        binding.subsystem, binding.action, binding.withoutAltFunc, binding.withAltFunc,
                        binding.controls));
            }
            altFuncButton = profileToCopy.altFuncButton;
            exponent = profileToCopy.exponent;
            anyButtonHandler = profileToCopy.anyButtonHandler;
            startHandler = profileToCopy.startHandler;
        }
    }   //TrcGamepadProfile

    /**
     * This method returns the profile ID.
     *
     * @return profile ID.
     */
    @Override
    public String toString()
    {
        return id;
    }   //toString

    /**
     * This method sets the button that selects the second action of the other buttons and the analog controls while it
     * is held.
     *
     * @param button specifies the AltFunc button, null for none.
     * @return this object for chaining.
     */
    public TrcGamepadProfile setAltFuncButton(ButtonType button)
    {
        this.altFuncButton = button;
        return this;
    }   //setAltFuncButton

    /**
     * This method checks if the AltFunc button is held.
     *
     * @return true if the AltFunc button is held, false otherwise.
     */
    public boolean isAltFuncPressed()
    {
        return altFunc;
    }   //isAltFuncPressed

    /**
     * This method sets the exponent the values of all analog controls are raised to, for finer control at low values.
     *
     * @param exponent specifies the exponent, 1 for linear.
     * @return this object for chaining.
     */
    public TrcGamepadProfile setExponent(int exponent)
    {
        this.exponent = exponent;
        return this;
    }   //setExponent

    /**
     * This method sets a handler that runs every time the profile starts to control the robot: when the controls are
     * enabled, or when it is selected while they are enabled.
     *
     * @param handler specifies the handler, null for none.
     * @return this object for chaining.
     */
    public TrcGamepadProfile setStartHandler(Runnable handler)
    {
        this.startHandler = handler;
        return this;
    }   //setStartHandler

    /**
     * This method sets a handler that gets every button event first and can keep the button from starting its actions,
     * e.g. any button stops the robot while it is driving by itself in a test.
     *
     * @param handler specifies the handler, null for none.
     * @return this object for chaining.
     */
    public TrcGamepadProfile setAnyButtonHandler(AnyButtonHandler handler)
    {
        this.anyButtonHandler = handler;
        return this;
    }   //setAnyButtonHandler

    /**
     * This method registers the actions to run once when the button is pressed.
     *
     * @param button specifies the button.
     * @param normalAction specifies the button action without AltFunc, null for none.
     * @param altAction specifies the button action with AltFunc, null for none.
     * @return this object for chaining.
     */
    public TrcGamepadProfile registerButtonAction(ButtonType button, Enum<?> normalAction, Enum<?> altAction)
    {
        return addButtonBinding(button, createButtonTarget(normalAction), createButtonTarget(altAction), false);
    }   //registerButtonAction

    /**
     * This method registers the action to run once when the button is pressed, with or without AltFunc.
     *
     * @param button specifies the button.
     * @param action specifies the button action, null for none.
     * @return this object for chaining.
     */
    public TrcGamepadProfile registerButtonAction(ButtonType button, Enum<?> action)
    {
        return registerButtonAction(button, action, action);
    }   //registerButtonAction

    /**
     * This method registers the actions to start when the button is pressed and to end when it is released.
     *
     * @param button specifies the button.
     * @param normalAction specifies the button action without AltFunc, null for none.
     * @param altAction specifies the button action with AltFunc, null for none.
     * @return this object for chaining.
     */
    public TrcGamepadProfile registerHoldAction(ButtonType button, Enum<?> normalAction, Enum<?> altAction)
    {
        return addButtonBinding(button, createButtonTarget(normalAction), createButtonTarget(altAction), true);
    }   //registerHoldAction

    /**
     * This method registers the action to start when the button is pressed and to end when it is released, with or
     * without AltFunc.
     *
     * @param button specifies the button.
     * @param action specifies the button action, null for none.
     * @return this object for chaining.
     */
    public TrcGamepadProfile registerHoldAction(ButtonType button, Enum<?> action)
    {
        return registerHoldAction(button, action, action);
    }   //registerHoldAction

    /**
     * This method registers the handlers to run when the button is pressed.
     *
     * @param button specifies the button.
     * @param normalHandler specifies the handler without AltFunc, null for none.
     * @param altHandler specifies the handler with AltFunc, null for none.
     * @return this object for chaining.
     */
    public TrcGamepadProfile registerButtonHandler(ButtonType button, Runnable normalHandler, Runnable altHandler)
    {
        return addButtonBinding(
            button,
            normalHandler != null? new ButtonTarget("handler", pressed -> normalHandler.run()): null,
            altHandler != null? new ButtonTarget("handler", pressed -> altHandler.run()): null,
            false);
    }   //registerButtonHandler

    /**
     * This method registers the handler to run when the button is pressed, with or without AltFunc.
     *
     * @param button specifies the button.
     * @param handler specifies the handler, null for none.
     * @return this object for chaining.
     */
    public TrcGamepadProfile registerButtonHandler(ButtonType button, Runnable handler)
    {
        return registerButtonHandler(button, handler, handler);
    }   //registerButtonHandler

    /**
     * This method registers the analog controls of two analog actions, one without and one with AltFunc. It replaces
     * the controls registered before for each of the actions.
     *
     * @param normalAction specifies the analog action without AltFunc, null for none.
     * @param altAction specifies the analog action with AltFunc, null for none.
     * @param controls specifies the analog controls in the order of the inputs of both actions, none to remove the
     *        actions from the profile.
     * @return this object for chaining.
     */
    public TrcGamepadProfile registerAnalogControl(Enum<?> normalAction, Enum<?> altAction, AnalogType... controls)
    {
        if (normalAction == altAction)
        {
            addAnalogBinding(normalAction, true, true, controls);
        }
        else
        {
            addAnalogBinding(normalAction, true, false, controls);
            addAnalogBinding(altAction, false, true, controls);
        }

        return this;
    }   //registerAnalogControl

    /**
     * This method registers the analog controls of an analog action, with or without AltFunc. It replaces the ones
     * registered before for the same action.
     *
     * @param action specifies the analog action.
     * @param controls specifies the analog controls in the order of the action's inputs, none to remove the action from
     *        the profile.
     * @return this object for chaining.
     */
    public TrcGamepadProfile registerAnalogControl(Enum<?> action, AnalogType... controls)
    {
        if (controls.length > 0 && controls[0] == null)
        {
            // Java takes a null altAction for the first control because AnalogType is an enum too.
            return registerAnalogControl(action, (Enum<?>) null, Arrays.copyOfRange(controls, 1, controls.length));
        }

        return registerAnalogControl(action, action, controls);
    }   //registerAnalogControl

    /**
     * This method adds an analog action to the profile, or removes it if it has no controls.
     *
     * @param action specifies the analog action, can be null.
     * @param withoutAltFunc specifies true if the action uses the controls while AltFunc isn't held.
     * @param withAltFunc specifies true if the action uses the controls while AltFunc is held.
     * @param controls specifies the analog controls in the order of the action's inputs.
     */
    private void addAnalogBinding(
        Enum<?> action, boolean withoutAltFunc, boolean withAltFunc, AnalogType[] controls)
    {
        if (action != null)
        {
            TrcSubsystem<?, ?> subsystem = TrcSubsystem.getSubsystemOfAnalogAction(action);

            if (subsystem == null)
            {
                traceSkippedAction(action);
            }
            else
            {
                AnalogBinding prevBinding =
                    controls.length == 0?
                        analogBindings.remove(action):
                        analogBindings.put(
                            action, new AnalogBinding(subsystem, action, withoutAltFunc, withAltFunc, controls));

                if (prevBinding != null)
                {
                    prevBinding.release();
                }
            }
        }
    }   //addAnalogBinding

    /**
     * This method creates the object that runs the button action of a subsystem.
     *
     * @param action specifies the button action, can be null.
     * @return created object, null if there is no action or the robot doesn't have the subsystem.
     */
    private ButtonTarget createButtonTarget(Enum<?> action)
    {
        ButtonTarget target = null;

        if (action != null)
        {
            TrcSubsystem<?, ?> subsystem = TrcSubsystem.getSubsystemOfButtonAction(action);

            if (subsystem != null)
            {
                target = new ButtonTarget(
                    subsystem + "." + action, pressed -> subsystem.performButtonAction(action, pressed));
            }
            else
            {
                traceSkippedAction(action);
            }
        }

        return target;
    }   //createButtonTarget

    /**
     * This method traces that an action was not registered because the robot doesn't have its subsystem.
     *
     * @param action specifies the action.
     */
    private void traceSkippedAction(Enum<?> action)
    {
        gamepad.tracer.traceInfo(
            gamepad + "." + id, "Skipped " + action.getDeclaringClass().getName() + "." + action +
            ", the robot doesn't have this subsystem.");
    }   //traceSkippedAction

    /**
     * This method adds a registration to a button.
     *
     * @param button specifies the button.
     * @param normalTarget specifies what the button does without AltFunc, null for nothing.
     * @param altTarget specifies what the button does with AltFunc, null for nothing.
     * @param hold specifies true to also call the target when the button is released.
     * @return this object for chaining.
     */
    private TrcGamepadProfile addButtonBinding(
        ButtonType button, ButtonTarget normalTarget, ButtonTarget altTarget, boolean hold)
    {
        ArrayList<ButtonBinding> bindings = buttonBindings.computeIfAbsent(button, key -> new ArrayList<>());

        if (copiedButtons.remove(button))
        {
            bindings.forEach(ButtonBinding::release);
            bindings.clear();
        }

        if (normalTarget != null || altTarget != null)
        {
            bindings.add(new ButtonBinding(normalTarget, altTarget, hold));
        }

        return this;
    }   //addButtonBinding

    /**
     * This method is called when the profile starts to control the robot.
     */
    void start()
    {
        gamepad.setExponent(exponent);
        // AltFunc may already be held.
        altFunc = altFuncButton != null && (gamepad.getButtons() & altFuncButton.mask) != 0;
        gamepad.tracer.traceInfo(gamepad.toString(), "Start profile " + id + ".");
        if (startHandler != null)
        {
            startHandler.run();
        }
    }   //start

    /**
     * This method is called when the profile stops controlling the robot. It ends the actions of buttons that are still
     * held and sends zeros to the analog actions, because nothing would stop them any more.
     */
    void stop()
    {
        for (ArrayList<ButtonBinding> bindings: buttonBindings.values())
        {
            bindings.forEach(ButtonBinding::release);
        }

        analogBindings.values().forEach(AnalogBinding::release);
        altFunc = false;
    }   //stop

    /**
     * This method is called when a button is pressed or released.
     *
     * @param button specifies the button.
     * @param pressed specifies true if the button is pressed, false if it is released.
     */
    void buttonEvent(ButtonType button, boolean pressed)
    {
        if (button == altFuncButton)
        {
            altFunc = pressed;
            // The actions that get the controls now start in the next slow loop, after these have been stopped.
            for (AnalogBinding binding: analogBindings.values())
            {
                if (!binding.isSelected(altFunc))
                {
                    binding.release();
                }
            }
        }

        boolean blocked = anyButtonHandler != null && anyButtonHandler.buttonEvent(button, pressed);
        ArrayList<ButtonBinding> bindings = buttonBindings.get(button);

        if (bindings != null)
        {
            for (int i = 0; i < bindings.size(); i++)
            {
                ButtonBinding binding = bindings.get(i);

                if (!pressed)
                {
                    binding.release();
                }
                // An action may have selected another profile or disabled the controls, don't start any more then.
                else if (!blocked && gamepad.isProfileActive(this))
                {
                    ButtonTarget target = altFunc? binding.altTarget: binding.normalTarget;

                    if (target != null)
                    {
                        gamepad.tracer.traceInfo(gamepad + "." + id, ">>>>> " + button + ": " + target.name);
                        binding.heldTarget = binding.hold? target: null;
                        target.handler.accept(true);
                    }
                }
            }
        }
    }   //buttonEvent

    /**
     * This method reads the analog controls and sends them to the subsystems.
     */
    void updateAnalogControls()
    {
        for (AnalogBinding binding: analogBindings.values())
        {
            if (binding.isSelected(altFunc))
            {
                for (int i = 0; i < binding.controls.length; i++)
                {
                    binding.inputs[i] = gamepad.getAnalogValue(binding.controls[i], true);
                }
                binding.active = true;
                binding.subsystem.performAnalogAction(binding.action, binding.inputs);
            }
        }
    }   //updateAnalogControls

    /**
     * This method prints what every button and analog control does to the trace log. It prints many lines, so call it
     * when the profile is chosen, not when a robot mode starts.
     */
    public void traceProfile()
    {
        String prefix = gamepad + "." + id;

        gamepad.tracer.traceInfo(prefix, "Profile " + id + ": AltFunc=" + altFuncButton + ", exponent=" + exponent);
        for (Map.Entry<ButtonType, ArrayList<ButtonBinding>> entry: buttonBindings.entrySet())
        {
            if (!entry.getValue().isEmpty())
            {
                gamepad.tracer.traceInfo(prefix, "    " + entry.getKey() + ": " + entry.getValue());
            }
        }

        for (AnalogBinding binding: analogBindings.values())
        {
            gamepad.tracer.traceInfo(
                prefix, "    " + Arrays.toString(binding.controls) + ": " + binding.subsystem + "." + binding.action +
                (binding.withoutAltFunc && binding.withAltFunc? "":
                 binding.withAltFunc? " with AltFunc": " without AltFunc"));
        }
    }   //traceProfile

}   //class TrcGamepadProfile
