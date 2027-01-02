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

/**
 * This interface defines methods for the subsystems to implement exclusive ownership support. A subsystem can be
 * accessed by multiple callers unaware of each other. Exclusive ownership can be acquired before access will be
 * granted. This will prevent other callers from interfering an in-progress operation by a different caller.
 */
public interface TrcExclusiveSubsystem
{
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
    default boolean hasOwnership(String owner)
    {
        return TrcOwnershipMgr.getInstance().hasOwnership(owner, this);
    }   //hasOwnership

    /**
     * This method returns the current owner of this subsystem.
     *
     * @return current owner, null if no owner.
     */
    default String getCurrentOwner()
    {
        return TrcOwnershipMgr.getInstance().getOwner(this);
    }   //getCurrentOwner

    /**
     * This method checks if the caller has exclusive ownership of the subsystem. If not, it throws an exception.
     * It throws an exception only if the caller is aware of exclusive ownership and the it doesn't currently own
     * the subsystem. If the caller is unaware of exclusive ownership and the subsystem is owned by somebody else,
     * it will just return false and not throw an exception. This is to ensure older code that's unaware of exclusive
     * ownership will not hit an unexpected exception and will just fail quietly.
     *
     * @param owner specifies the ID string of the caller, can be null if caller is unaware of exclusive ownership.
     * @return true if the caller currently owns the subsystem, false otherwise.
     * @throws IllegalStateException if caller is not the owner of the subsystem.
     */
    default boolean validateOwnership(String owner)
    {
        return TrcOwnershipMgr.getInstance().validateOwnership(owner, this);
    }   //validateOnwership

    /**
     * This method acquires exclusive ownership of the subsystem if it's not already owned by somebody else.
     *
     * @param owner specifies the ID string of the caller requesting ownership.
     * @return true if successfully acquired ownership, false otherwise.
     */
    default boolean acquireExclusiveAccess(String owner)
    {
        return TrcOwnershipMgr.getInstance().acquireOwnership(owner, this);
    }   //acquireExclusiveAccess

    /**
     * This method release exclusive ownership of the subsystem if the caller is indeed the owner.
     *
     * @param owner specifies the ID string of the caller releasing ownership.
     * @return true if successfully releasing ownership, false otherwise.
     */
    default boolean releaseExclusiveAccess(String owner)
    {
        return TrcOwnershipMgr.getInstance().releaseOwnership(owner, this);
    }   //releaseExclusiveAccess

    /**
     * This method release exclusive ownership of the subsystem regardless who owns it.
     *
     * @return true if successfully releasing ownership, false if no owner.
     */
    default boolean cancelExclusiveAccess()
    {
        return TrcOwnershipMgr.getInstance().cancelOwnership(this);
    }   //cancelExclusiveAccess

    /**
     * This method acquires exclusive access to the subsystem for an operation on behalf of its owner, if the owner did
     * not acquire it by itself. The operation must signal or cancel the returned event at its end, instead of the
     * completion event of the owner. This releases the exclusive access first and then signals or cancels the
     * completion event.
     * <p>
     * If the owner starts another operation while one that did this is still running, the new operation takes over the
     * exclusive access. The completion event of the old one is canceled, except if both use the same event.
     *
     * @param owner specifies the owner who wishes to acquire exclusive access, can be null if not requiring
     *        exclusive access in which case this call is a no-op.
     * @param completionEvent specifies the original event that will be signaled when the operation is completed, can
     *        be null if not provided.
     * @param takeOver specifies true if the operation has an end. Specifies false if it doesn't (e.g. running a motor
     *        with constant power): it doesn't take over the exclusive access from the operation it replaces, because
     *        nothing would release it.
     * @param msgTracer specifies the tracer to log that the exclusive access was acquired, can be null if not provided.
     * @return event that the operation must signal or cancel at its end, null if the exclusive access was not
     *         acquired. In this case, the operation uses the original completion event.
     */
    default TrcEvent acquireOwnership(
        String owner, TrcEvent completionEvent, boolean takeOver, TrcDbgTrace msgTracer)
    {
        TrcEvent releaseOwnershipEvent = null;

        if (owner != null)
        {
            boolean takingOver = hasOwnership(owner);

            releaseOwnershipEvent = TrcOwnershipMgr.getInstance().acquireOwnershipForOperation(
                owner, this, completionEvent, takeOver);
            if (releaseOwnershipEvent != null && !takingOver && msgTracer != null)
            {
                msgTracer.traceInfo(this.toString(), "Acquired ownership on behalf of " + owner);
            }
        }

        return releaseOwnershipEvent;
    }   //acquireOwnership

    /**
     * This method acquires exclusive access to the subsystem for an operation that has an end, on behalf of its owner
     * (see acquireOwnership with takeOver).
     *
     * @param owner specifies the owner who wishes to acquire exclusive access, can be null if not requiring
     *        exclusive access in which case this call is a no-op.
     * @param completionEvent specifies the original event that will be signaled when the operation is completed, can
     *        be null if not provided.
     * @param msgTracer specifies the tracer to log that the exclusive access was acquired, can be null if not provided.
     * @return event that the operation must signal or cancel at its end, null if the exclusive access was not
     *         acquired. In this case, the operation uses the original completion event.
     */
    default TrcEvent acquireOwnership(String owner, TrcEvent completionEvent, TrcDbgTrace msgTracer)
    {
        return acquireOwnership(owner, completionEvent, true, msgTracer);
    }   //acquireOwnership

}   //interface TrcExclusiveSubsystem
