/*
 * Copyright (c) 2019 Titan Robotics Club (http://www.titanrobotics.com)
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

import java.util.HashMap;
import java.util.concurrent.atomic.AtomicBoolean;

/**
 * This class implements the Exclusive Ownership Manager. The Exclusive Ownership Manager is a singleton. Only one
 * instance will be created. To get the instance of Ownership manager, one must call the static method getInstance().
 * It provides methods for owners to acquire exclusive ownership of a subsystem so nobody else can access it while
 * the owner is controlling the subsystem. This avoid other components from interfering with an operation in progress.
 * Once the operation is completed, the owner should call the release method to release ownership.
 */
public class TrcOwnershipMgr
{
    private static final String moduleName = TrcOwnershipMgr.class.getSimpleName();
    private final static TrcOwnershipMgr instance = new TrcOwnershipMgr();
    private final HashMap<TrcExclusiveSubsystem, String> ownershipMap;
    // The operations that acquired the ownership on behalf of their owners and release it at their end.
    private final HashMap<TrcExclusiveSubsystem, OperationEvent> operationMap;

    /**
     * This class implements the event of an operation that acquired the ownership on behalf of its owner. Signaling or
     * canceling it releases the ownership right away, then it does the same to the completion event of the owner.
     */
    private static class OperationEvent extends TrcEvent
    {
        private final TrcExclusiveSubsystem subsystem;
        private final TrcEvent completionEvent;
        private final AtomicBoolean ended = new AtomicBoolean(false);

        /**
         * Constructor: Creates an instance of the object.
         *
         * @param subsystem specifies the subsystem that the operation controls.
         * @param completionEvent specifies the event to signal when the operation has ended, can be null if not
         *        provided.
         */
        OperationEvent(TrcExclusiveSubsystem subsystem, TrcEvent completionEvent)
        {
            super(subsystem + ".releaseOwnership");
            this.subsystem = subsystem;
            this.completionEvent = completionEvent;
        }   //OperationEvent

        /**
         * This method is called when the operation is completed.
         */
        @Override
        public void signal()
        {
            super.signal();
            end();
        }   //signal

        /**
         * This method is called when the operation is canceled.
         */
        @Override
        public void cancel()
        {
            super.cancel();
            end();
        }   //cancel

        /**
         * This method releases the ownership, if the operation still has it, and notifies the owner.
         */
        private void end()
        {
            if (!ended.getAndSet(true))
            {
                instance.endOperation(this);
                if (completionEvent != null)
                {
                    if (isSignaled())
                    {
                        completionEvent.signal();
                    }
                    else
                    {
                        completionEvent.cancel();
                    }
                }
            }
        }   //end

        /**
         * This method is called when a new operation has taken over the ownership. The owner is told that this one is
         * canceled, except if the new operation uses the same completion event.
         *
         * @param newCompletionEvent specifies the completion event of the new operation, can be null if not provided.
         */
        private void replaced(TrcEvent newCompletionEvent)
        {
            if (completionEvent != null && completionEvent == newCompletionEvent)
            {
                ended.set(true);
            }
            cancel();
        }   //replaced

    }   //class OperationEvent

    /**
     * This method is called to get the instance of the Ownership manager.
     *
     * @return instance of the ownership manager.
     */
    public static TrcOwnershipMgr getInstance()
    {
        return instance;
    }   //getInstance

    /**
     * Constructor: Create an instance of the object and initialize it.
     */
    private TrcOwnershipMgr()
    {
        ownershipMap = new HashMap<>();
        operationMap = new HashMap<>();
    }   //TrcOwnershipManager

    /**
     * This method returns the current owner of the subsystem.
     *
     * @return owner ID string, null if the subsystem has no owner.
     */
    public synchronized String getOwner(TrcExclusiveSubsystem subsystem)
    {
        return ownershipMap.get(subsystem);
    }   //getOwner

    /**
     * This method checks if the caller has exclusive ownership of the subsystem. For backward compatibility with
     * older code that's not aware of subsystem exclusive ownership, the owner parameter can be null. If the
     * subsystem has no owner currently and the caller is not aware of exclusive ownership, the caller is considered
     * to have acquired ownership. This means the caller is allowed to proceed with controlling the subsystem but if
     * a new caller comes in and acquires the ownership of the subsystem while an operation is in progress, the
     * operation will be interrupted and preempted by the new caller's operation. Therefore, callers unaware of
     * exclusive ownership can start an operation on the subsystem but their operations are not guaranteed exclusive
     * ownership.
     *
     * @param owner specifies the ID string of the caller, can be null if caller is unaware of exclusive ownership.
     * @return true if caller has exclusive ownership of the subsystem, false otherwise.
     */
    public synchronized boolean hasOwnership(String owner, TrcExclusiveSubsystem subsystem)
    {
        String currOwner = getOwner(subsystem);

        return currOwner == null && owner == null || currOwner != null && currOwner.equals(owner);
    }   //hasOwnership

    /**
     * This method checks if the caller has exclusive ownership of the subsystem. If not, it logs an error in the
     * trace log and dump the call stack. It logs an error only if the caller is aware of exclusive ownership and
     * and the it doesn't currently own the subsystem. If the caller is unaware of exclusive ownership and the
     * subsystem is owned by somebody else, it will just return false and not log an error. This is to ensure
     * older code that's unaware of exclusive ownership will not hit an unexpected error and will just fail quietly.
     *
     * @param owner specifies the ID string of the caller, can be null if caller is unaware of exclusive ownership.
     * @param subsystem specifies the subsystem to be checked of its ownership.`
     * @return true if the caller currently owns the subsystem, false otherwise.
     */
    public synchronized boolean validateOwnership(String owner, TrcExclusiveSubsystem subsystem)
    {
        boolean success = hasOwnership(owner, subsystem);

        if (!success && owner != null)
        {
            TrcDbgTrace.globalTraceErr(
                moduleName,
                owner + " does not have exclusive ownership of the subsystem " + subsystem +
                " (owner=" + getOwner(subsystem) + ").");
            TrcDbgTrace.printThreadStack();
        }

        return success;
    }   //validateOnwership

    /**
     * This method acquires exclusive ownership of the subsystem if it's not already owned by somebody else. If an
     * operation acquired it on behalf of this owner, the operation doesn't release it at its end anymore.
     *
     * @param owner specifies the ID string of the caller requesting ownership.
     * @param subsystem specifies the subsystem to acquire its ownership.
     * @return true if successfully acquired ownership, false otherwise.
     */
    public synchronized boolean acquireOwnership(String owner, TrcExclusiveSubsystem subsystem)
    {
        boolean success = false;
        String currOwner = ownershipMap.get(subsystem);

        if (currOwner == null)
        {
            ownershipMap.put(subsystem, owner);
            success = true;
        }
        else if (currOwner.equals(owner))
        {
            operationMap.remove(subsystem);
            success = true;
        }

        return success;
    }   //acquireOwnership

    /**
     * This method releases exclusive ownership of the subsystem if the caller is indeed the owner.
     *
     * @param owner specifies the ID string of the caller releasing ownership.
     * @param subsystem specifies the subsystem to release its ownership.
     * @return true if successfully releasing ownership, false otherwise.
     */
    public synchronized boolean releaseOwnership(String owner, TrcExclusiveSubsystem subsystem)
    {
        // Only release the subsystem if this is called by the owner
        if (owner != null && owner.equals(ownershipMap.get(subsystem)))
        {
            ownershipMap.remove(subsystem);
            operationMap.remove(subsystem);
            return true;
        }
        return false;
    }   //releaseOwnership

    /**
     * This method releases exclusive ownership of the subsystem regardless who owns it. If an operation acquired it on
     * behalf of its owner, the event of the operation is canceled.
     *
     * @param subsystem specifies the subsystem to release its ownership.
     * @return true if successfully releasing ownership, false if no owner.
     */
    public synchronized boolean cancelOwnership(TrcExclusiveSubsystem subsystem)
    {
        boolean success = ownershipMap.remove(subsystem) != null;
        OperationEvent operationEvent = operationMap.remove(subsystem);

        if (operationEvent != null)
        {
            operationEvent.cancel();
        }

        return success;
    }   //cancelOwnership

    /**
     * This method acquires the ownership of the subsystem for an operation on behalf of its owner. If a previous
     * operation did this for the same owner and is still running, the new one takes over the ownership.
     *
     * @param owner specifies the ID string of the caller that started the operation.
     * @param subsystem specifies the subsystem to acquire its ownership.
     * @param completionEvent specifies the event to signal when the operation has ended, can be null if not provided.
     * @param takeOver specifies true to take over the ownership from a previous operation, false otherwise.
     * @return event that the operation must signal or cancel at its end, null if the ownership was not acquired: the
     *         owner has acquired it by itself or somebody else has it.
     */
    synchronized TrcEvent acquireOwnershipForOperation(
        String owner, TrcExclusiveSubsystem subsystem, TrcEvent completionEvent, boolean takeOver)
    {
        OperationEvent operationEvent = null;
        OperationEvent prevOperationEvent = operationMap.get(subsystem);
        String currOwner = ownershipMap.get(subsystem);

        if (currOwner == null || takeOver && prevOperationEvent != null && currOwner.equals(owner))
        {
            operationEvent = new OperationEvent(subsystem, completionEvent);
            ownershipMap.put(subsystem, owner);
            operationMap.put(subsystem, operationEvent);
            if (prevOperationEvent != null)
            {
                prevOperationEvent.replaced(completionEvent);
            }
        }

        return operationEvent;
    }   //acquireOwnershipForOperation

    /**
     * This method releases the ownership that an operation acquired on behalf of its owner, if it still has it.
     *
     * @param operationEvent specifies the event of the operation that has ended.
     */
    private synchronized void endOperation(OperationEvent operationEvent)
    {
        if (operationMap.get(operationEvent.subsystem) == operationEvent)
        {
            operationMap.remove(operationEvent.subsystem);
            ownershipMap.remove(operationEvent.subsystem);
        }
    }   //endOperation

}   //class TrcOwnershipMgr
