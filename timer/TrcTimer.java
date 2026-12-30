/*
 * Copyright (c) 2015 Titan Robotics Club (http://www.titanrobotics.com)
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

package trclib.timer;

import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.Locale;
import java.util.function.LongSupplier;

import org.wpilib.simulation.SimHooks;

import trclib.robotcore.TrcDbgTrace;
import trclib.robotcore.TrcEvent;
import trclib.robotcore.TrcWatchdogMgr;
import trclib.simulation.TrcSimAlarm;

/**
 * This class implements a timer that will signal an event or make a notification callback when the time has expired.
 * This is useful for doing delays in autonomous, for example.
 */
public class TrcTimer
{
    private static final String moduleName = TrcTimer.class.getSimpleName();
    public static final String DEF_TIME_STRING_FORMAT = "yyyyMMdd@HHmmss";
    public static final TrcDbgTrace staticTracer = new TrcDbgTrace();
    // Expired time of a timer that is not set. Times on the platform time base can have any value, 0 included.
    private static final long NOT_SET = Long.MIN_VALUE;

    /**
     * This class encapsulates the state of a timer that must be updated atomically. Therefore, every update must
     * hold its synchronized lock. The fields are volatile so single fields can be read without the lock.
     */
    private static class State
    {
        volatile long expiredTimeInMsec = NOT_SET;
        volatile boolean expired = false;
        volatile boolean canceled = false;
        volatile TrcEvent notifyEvent = null;

        @Override
        public String toString()
        {
            return "(expiredTimeMS=" + expiredTimeInMsec +
                   ",expired=" + expired +
                   ",canceled=" + canceled +
                   ",event=" + notifyEvent + ")";
        }   //toString

    }   //class State

    private final State state = new State();
    public final TrcDbgTrace tracer;
    private final String instanceName;

    /**
     * Constructor: Creates an instance of the timer with the given name.
     *
     * @param instanceName specifies the name to identify this instance of the timer.
     */
    public TrcTimer(String instanceName)
    {
        this.tracer = new TrcDbgTrace();
        this.instanceName = instanceName;
    }   //TrcTimer

    /**
     * This method returns the instance name and the timer state.
     *
     * @return instance name and its state.
     */
    @Override
    public String toString()
    {
        return instanceName + "=" + state;
    }   //toString

    /**
     * This method sets the expired time relative to the current time. When the time expires, it will signal the
     * event if provided. It will also do the notification callback if provided.
     *
     * @param time specifies the expire time in seconds relative to the current time.
     * @param event specifies the event to signal when time has expired.
     * @param callback specifies the callback to call when time has expired.
     * @param callbackContext specifies the object to pass back for the callback, can be null if not provided.
     * @throws IllegalArgumentException if both event and callback are null.
     */
    public void set(double time, TrcEvent event, TrcEvent.Callback callback, Object callbackContext)
    {
        if (event == null && callback == null)
        {
            throw new IllegalArgumentException("Either event or callback must not be null.");
        }

        if (event != null)
        {
            event.clear();
        }

        synchronized (state)
        {
            //
            // In case the timer is still active, cancel it first.
            // If we are re-arming an active timer, don't notify the event about the cancel.
            //
            cancel(false);
            state.expiredTimeInMsec = TrcTimer.getCurrentTimeMillis() + (long)(time*1000);
            state.expired = false;
            state.canceled = false;
            // Notification callback requires an event. If the caller did not provide one, create one ourselves.
            state.notifyEvent = event != null? event: new TrcEvent(instanceName + ".callbackEvent");
            if (callback != null)
            {
                state.notifyEvent.setCallback(callback, callbackContext);
            }
        }
        addTimer(this);
        tracer.traceDebug(
            instanceName,
            "timer=" + this +
            ", time=" + time +
            ", event=" + event +
            ", callback=" + (callback != null) +
            ", context=" + (callbackContext != null));
    }   //set

    /**
     * This method sets the expired time relative to the current time. When the time expires, it will signal the
     * given event.
     *
     * @param time specifies the expire time in seconds relative to the current time.
     * @param event specifies the event to signal when time has expired.
     */
    public void set(double time, TrcEvent event)
    {
        set(time, event, null, null);
    }   //set

    /**
     * This method sets the expired time relative to the current time. When the time expires, it will do the
     * notification callback.
     *
     * @param time specifies the expire time in seconds relative to the current time.
     * @param callback specifies the callback when time has expired.
     * @param callbackContext specifies the object to pass back for the callback, can be null if not provided.
     */
    public void set(double time, TrcEvent.Callback callback, Object callbackContext)
    {
        set(time, null, callback, callbackContext);
    }   //set

    /**
     * This method sets the expired time relative to the current time. When the time expires, it will do the
     * notification callback.
     *
     * @param time specifies the expired time in seconds relative to the current time.
     * @param callback specifies the callback when time has expired.
     */
    public void set(double time, TrcEvent.Callback callback)
    {
        set(time, null, callback, null);
    }   //set

    /**
     * This method cancels the timer if it's set but has not expired. If the timer is canceled, the event is signaled.
     *
     * @param doNotify specifies true to notify the timer owner of the cancellation, false if called internally to
     *                 re-arm the previous non-expired timer.
     */
    private void cancel(boolean doNotify)
    {
        TrcEvent event;

        synchronized (state)
        {
            if (isActive())
            {
                state.expiredTimeInMsec = NOT_SET;
                state.expired = false;
                state.canceled = true;
                event = state.notifyEvent;
                state.notifyEvent = null;
            }
            else
            {
                // Canceling a non-active timer is a no-op.
                event = null;
            }
        }
        removeTimer(this);

        if (doNotify && event != null)
        {
            // If there is a notification callback, it will be done automatically by the event.
            event.cancel();
        }
        tracer.traceDebug(instanceName, "state=" + state + ", doNotify=" + doNotify);
    }   //cancel

    /**
     * This method cancels the timer if it's set but has not expired. If the timer is canceled, the event is signaled.
     */
    public void cancel()
    {
        cancel(true);
    }   //cancel

    /**
     * This method returns the expired time in msec on the platform time base (getCurrentTimeMillis). If the timer is
     * not set, it returns NOT_SET.
     *
     * @return expired timestamp in msec.
     */
    private long getExpiredTimeInMsec()
    {
        return state.expiredTimeInMsec;
    }   //getExpiredTimeInMsec

    /**
     * This method checks if the timer has expired.
     *
     * @return true if the timer has expired, false otherwise.
     */
    public boolean hasExpired()
    {
        return state.expired;
    }   //hasExpired

    /**
     * This method checks if the timer was canceled.
     *
     * @return true if the timer was canceled, false otherwise.
     */
    public boolean isCanceled()
    {
        return state.canceled;
    }   //isCanceled

    /**
     * This method checks if the timer is active (i.e. running, not expired and not canceled).
     *
     * @return true if the timer is active, false otherwise.
     */
    public boolean isActive()
    {
        boolean active;

        synchronized (state)
        {
            active = state.expiredTimeInMsec != NOT_SET && !state.expired && !state.canceled;
        }

        return active;
    }   //isActive

    /**
     * This method is called by the timer thread when the timer has expired.
     *
     * @param expiredTimeInMsec specifies the expired time that the timer thread found expired. If the timer has been
     *        re-armed since, its expired time differs and this call is ignored: the re-armed timer is still in the
     *        timer list.
     */
    private void setExpired(long expiredTimeInMsec)
    {
        TrcEvent event;

        synchronized (state)
        {
            if (!state.canceled && state.expiredTimeInMsec == expiredTimeInMsec)
            {
                state.expiredTimeInMsec = NOT_SET;
                state.expired = true;
                state.canceled = false;
                event = state.notifyEvent;
                state.notifyEvent = null;
            }
            else
            {
                // Timer was canceled (event would have been notified already) or re-armed.
                event = null;
            }
        }
        // If there is a notification callback, it will be done automatically by the event.
        if (event != null)
        {
            event.signal();
        }
        tracer.traceDebug(instanceName, "Timer has expired (state=" + state + ").");
    }   //setExpired

    //
    // Timer Management: It is a singleton. Therefore, everything here are static.
    //

    private static volatile LongSupplier platformNanoTime = System::nanoTime;
    private static volatile double modeStartTime = getCurrentTime();
    private static final ArrayList<TrcTimer> timerList = new ArrayList<>();
    private static Thread timerThread = null;
    private static volatile boolean shuttingDown = false;
    // Simulation only (see setSimulatedTime).
    private static volatile boolean simulatedTime = false;
    // The alarm the timer thread waits for, null if it waits in real time. Guarded by timerList.
    private static TrcSimAlarm timerAlarm = null;
    // The alarms of the periodic threads of the library, null for other threads.
    private static final ThreadLocal<TrcSimAlarm> threadAlarm = new ThreadLocal<>();

    /**
     * This method sets the platform time source that all of TrcTimer's times are based on: getNanoTime,
     * getCurrentTime, getCurrentTimeMillis, the mode elapsed time, timers and sleep. It must be a monotonic clock in
     * nanoseconds, e.g. WPILib RobotController.getFPGATime()*1000. The default is System.nanoTime. Call it once when
     * the robot program starts, before any timer is set, because changing the source moves all times.
     *
     * @param nanoTimeSource specifies the platform time source in nanoseconds, null for the default
     *        (System.nanoTime).
     */
    public static void setPlatformTimeSource(LongSupplier nanoTimeSource)
    {
        platformNanoTime = nanoTimeSource != null? nanoTimeSource: System::nanoTime;
        modeStartTime = getCurrentTime();
    }   //setPlatformTimeSource

    /**
     * This method makes the threads of the library wait in the simulated time of WPILib instead of in real time. So
     * they follow when the simulated time is paused or stepped (SimHooks), also faster than real time. Call it once in
     * a simulated robot program, before any thread is started or any timer is set. A real robot always waits in real
     * time.
     */
    public static void setSimulatedTime()
    {
        simulatedTime = true;
    }   //setSimulatedTime

    /**
     * This method is called at the start of a competition mode to set the mode start timestamp so that
     * getModeElapsedTime can calculate the mode elapsed time.
     */
    public static void recordModeStartTime()
    {
        modeStartTime = getCurrentTime();
    }   //recordModeStartTime

    /**
     * This method returns the competition mode elapsed time by subtracting mode start time from the current time.
     * If this method is called before the competition mode is started, the elapsed time since TrcTimer was loaded
     * (or since the platform time source was set) is returned instead.
     *
     * @return mode elapsed time in seconds.
     */
    public static double getModeElapsedTime()
    {
        return getCurrentTime() - modeStartTime;
    }   //getModeElapsedTime

    /**
     * This method returns the elapsed time in seconds of the specified time from the competition mode start time.
     *
     * @param time specifies the time in seconds (from getCurrentTime) to compute the elapsed time from the mode start
     *        time.
     * @return elapsed time in seconds from last mode start time.
     */
    public static double getModeElapsedTime(double time)
    {
        return time - modeStartTime;
    }   //getModeElapsedTime

    /**
     * This method returns the current time in nanoseconds on the platform time base (see setPlatformTimeSource): a
     * monotonic clock with an arbitrary origin, not epoch time. On FTC it is System.nanoTime, which the FTC SDK's
     * frame timestamps also use.
     *
     * @return current time in nanoseconds.
     */
    public static long getNanoTime()
    {
        return platformNanoTime.getAsLong();
    }   //getNanoTime

    /**
     * This method returns the current time in seconds on the platform time base (see getNanoTime). All timing
     * (timers, elapsed times, timestamps) uses this time base. It is not epoch time: for the date and time of day,
     * use getEpochTimeMillis or getEpochTimeString.
     *
     * @return current time in seconds.
     */
    public static double getCurrentTime()
    {
        return getNanoTime()/1.0e9;
    }   //getCurrentTime

    /**
     * This method returns the current time in msec on the platform time base (see getNanoTime). It is not epoch
     * time: for the date and time of day, use getEpochTimeMillis.
     *
     * @return current time in msec.
     */
    public static long getCurrentTimeMillis()
    {
        return getNanoTime()/1000000;
    }   //getCurrentTimeMillis

    /**
     * This method returns the current epoch time (wall clock) in msec. Use it only for the date and time of day
     * (e.g. log file names), never for timing: the system clock can be set or adjusted while the program runs.
     *
     * @return current epoch time in msec.
     */
    public static long getEpochTimeMillis()
    {
        return System.currentTimeMillis();
    }   //getEpochTimeMillis

    /**
     * This method returns the current epoch time (wall clock) as a string with the specified format.
     *
     * @param format specifies the time stamp format.
     * @return current epoch time string with the specified format.
     */
    public static String getEpochTimeString(String format)
    {
        return getEpochTimeString(getEpochTimeMillis(), format);
    }   //getEpochTimeString

    /**
     * This method returns the current epoch time (wall clock) as a string with the default format.
     *
     * @return current epoch time string with the default format.
     */
    public static String getEpochTimeString()
    {
        return getEpochTimeString(DEF_TIME_STRING_FORMAT);
    }   //getEpochTimeString

    /**
     * This method returns the given epoch time as a string with the specified format.
     *
     * @param epochMillis specifies the epoch time in msec (e.g. from getEpochTimeMillis).
     * @param format specifies the time stamp format.
     * @return epoch time string with the specified format.
     */
    public static String getEpochTimeString(long epochMillis, String format)
    {
        SimpleDateFormat dateFormat = new SimpleDateFormat(format, Locale.US);
        return dateFormat.format(new Date(epochMillis));
    }   //getEpochTimeString

    /**
     * This method returns the given epoch time as a string with the default format.
     *
     * @param epochMillis specifies the epoch time in msec (e.g. from getEpochTimeMillis).
     * @return epoch time string with the default format.
     */
    public static String getEpochTimeString(long epochMillis)
    {
        return getEpochTimeString(epochMillis, DEF_TIME_STRING_FORMAT);
    }   //getEpochTimeString

    /**
     * This method puts the current thread to sleep for the given time in msec. It handles InterruptException where
     * it recalculates the remaining time and calls sleep again repeatedly until the specified sleep time has past.
     * In a simulation whose time is paused, the simulated time moves on by the sleep time.
     *
     * @param milliTime specifies sleep time in msec.
     */
    public static void sleep(long milliTime)
    {
        long wakeupTime = getCurrentTimeMillis() + milliTime;

        if (simulatedTime && threadAlarm.get() == null && SimHooks.isTimingPaused())
        {
            // Somebody may be stepping the time and waiting for this thread (e.g. the main robot thread), so nobody
            // else moves the time on.
            SimHooks.stepTimingAsync(milliTime/1000.0);
            return;
        }

        while (milliTime > 0)
        {
            try
            {
                sleepThread(milliTime);
                break;
            }
            catch (InterruptedException e)
            {
                milliTime = wakeupTime - getCurrentTimeMillis();
            }
        }
    }   //sleep

    /**
     * This method puts the current thread to sleep like Thread.sleep, but in simulated time if the thread is a periodic
     * thread of the library in a simulation (see startThread).
     *
     * @param milliTime specifies sleep time in msec.
     * @throws InterruptedException if the thread was interrupted.
     */
    public static void sleepThread(long milliTime) throws InterruptedException
    {
        TrcSimAlarm alarm = threadAlarm.get();

        if (alarm != null)
        {
            alarm.set(getNanoTime() + milliTime*1000000L, true);
            alarm.await();
        }
        else
        {
            Thread.sleep(milliTime);
        }
    }   //sleepThread

    /**
     * This method lets other threads run, for a thread that runs in a tight loop. In simulated time, it sleeps for a
     * msec, or the time could move on without the thread seeing it.
     *
     * @throws InterruptedException if the thread was interrupted.
     */
    public static void yieldThread() throws InterruptedException
    {
        if (threadAlarm.get() != null)
        {
            sleepThread(1);
        }
        else
        {
            Thread.yield();
        }
    }   //yieldThread

    /**
     * This method is called by a periodic thread of the library when it starts. It must call endThread when it ends.
     *
     * @param threadName specifies the name of the thread.
     */
    public static void startThread(String threadName)
    {
        if (simulatedTime)
        {
            threadAlarm.set(new TrcSimAlarm(threadName));
        }
    }   //startThread

    /**
     * This method is called by a periodic thread of the library when it ends, also because of an exception.
     */
    public static void endThread()
    {
        TrcSimAlarm alarm = threadAlarm.get();

        if (alarm != null)
        {
            alarm.close();
            threadAlarm.remove();
        }
    }   //endThread

    /**
     * This method adds the timer to the timer list in the order of expiration and wakes up the timer thread so it
     * recomputes how long to wait. If the timer is already in the list (re-armed), it is moved to its new position.
     *
     * @param timer specifies the timer to be added to the list.
     */
    private static void addTimer(TrcTimer timer)
    {
        long expiredTimeInMsec = timer.getExpiredTimeInMsec();

        synchronized (timerList)
        {
            timerList.remove(timer);
            // Default to end of list in case this timer is the last in the list or the only one in the list.
            int position = timerList.size();

            for (int i = 0; i < timerList.size(); i++)
            {
                if (expiredTimeInMsec < timerList.get(i).getExpiredTimeInMsec())
                {
                    position = i;
                    break;
                }
            }

            staticTracer.traceDebug(moduleName, "Adding timer " + timer + " to queue position " + position + ".");
            timerList.add(position, timer);
            // The new timer may expire sooner than the one the timer thread is waiting for: wake it up.
            timerList.notifyAll();
            setTimerAlarm(false);

            if (timerThread == null)
            {
                if (simulatedTime)
                {
                    timerAlarm = new TrcSimAlarm(moduleName);
                }
                // Timer thread does not exist, let's create one and start it.
                timerThread = new Thread(TrcTimer::timerTask, moduleName);
                timerThread.start();
            }
        }
    }   //addTimer

    /**
     * This method removes a timer from the list and wakes up the timer thread so it recomputes how long to wait.
     *
     * @param timer specifies the timer to be removed.
     */
    private static void removeTimer(TrcTimer timer)
    {
        // Only do this if we are not shutting down. If we are shutting down, thread cleanup will take care of
        // the timer list.
        if (!shuttingDown)
        {
            synchronized (timerList)
            {
                boolean success = timerList.remove(timer);
                timerList.notifyAll();
                setTimerAlarm(false);
                staticTracer.traceDebug(moduleName, "Removing timer " + timer + " in the list=" + success);
            }
        }
        else
        {
            staticTracer.traceDebug(moduleName, "Shutdown in progress, not removing timer " + timer + ".");
        }
    }   //removeTimer

    /**
     * This method sets the alarm of the timer thread to the first timer in the list. It does nothing if the thread
     * waits in real time. The caller must hold the lock of the timer list.
     *
     * @param acknowledge specifies true if the timer thread calls it, false otherwise.
     */
    private static void setTimerAlarm(boolean acknowledge)
    {
        if (timerAlarm != null)
        {
            if (timerList.isEmpty())
            {
                timerAlarm.cancel(acknowledge);
            }
            else
            {
                timerAlarm.set(timerList.get(0).getExpiredTimeInMsec()*1000000L, acknowledge);
            }
        }
    }   //setTimerAlarm

    /**
     * This method is called by the TrcTaskMgr to shut down the timer thread when it is exiting.
     */
    public static void shutdown()
    {
        synchronized (timerList)
        {
            if (timerThread != null)
            {
                shuttingDown = true;
                timerList.notifyAll();
                if (timerAlarm != null)
                {
                    timerAlarm.close();
                }
            }
        }
    }   //shutdown

    /**
     * This method runs by the timer thread to wait for the next timer in the list and signal the timer object when
     * it expires. All pending timers stay in the time ordered list. The thread waits on the list lock until the first
     * one expires; adding or removing a timer wakes it up to recompute the wait, so no timer can be lost when several
     * are set or canceled in a burst.
     */
    private static void timerTask()
    {
        staticTracer.traceDebug(moduleName, "Timer Thread is starting...");
        TrcWatchdogMgr.Watchdog timerThreadWatchdog = TrcWatchdogMgr.registerWatchdog(moduleName);

        while (true)
        {
            TrcTimer expiredTimer = null;
            long expiredTimeInMsec = 0;
            TrcSimAlarm alarm = null;

            // Sending heartbeat will also unpause the watchdog if it was paused.
            timerThreadWatchdog.sendHeartBeat();
            try
            {
                synchronized (timerList)
                {
                    if (shuttingDown)
                    {
                        staticTracer.traceDebug(moduleName, "Terminating Timer thread.");
                        break;
                    }

                    if (timerAlarm != null &&
                        (timerList.isEmpty() ||
                         timerList.get(0).getExpiredTimeInMsec() > TrcTimer.getCurrentTimeMillis()))
                    {
                        // In simulated time, wait for the alarm instead, but without holding the lock.
                        setTimerAlarm(true);
                        alarm = timerAlarm;
                    }
                    else if (timerList.isEmpty())
                    {
                        staticTracer.traceDebug(moduleName, "Waiting for timer ...");
                        // We need to pause the watchdog before we wait because we can't send heartbeat while waiting.
                        timerThreadWatchdog.pauseWatch();
                        timerList.wait();
                        timerThreadWatchdog.resumeWatch();
                    }
                    else
                    {
                        TrcTimer firstTimer = timerList.get(0);
                        long waitTimeInMsec = firstTimer.getExpiredTimeInMsec() - TrcTimer.getCurrentTimeMillis();

                        if (waitTimeInMsec > 0)
                        {
                            // Wait for the first timer to expire, or for a timer to be added or removed.
                            timerThreadWatchdog.pauseWatch();
                            timerList.wait(waitTimeInMsec);
                            timerThreadWatchdog.resumeWatch();
                        }
                        else
                        {
                            // The first timer has expired, take it out of the list and signal it outside the lock.
                            timerList.remove(0);
                            expiredTimer = firstTimer;
                            expiredTimeInMsec = firstTimer.getExpiredTimeInMsec();
                        }
                    }
                }

                if (alarm != null)
                {
                    timerThreadWatchdog.pauseWatch();
                    alarm.await();
                    timerThreadWatchdog.resumeWatch();
                }
            }
            catch (InterruptedException e)
            {
                // Nobody interrupts the timer thread on purpose. Loop around and check the list again.
                timerThreadWatchdog.resumeWatch();
                staticTracer.traceDebug(moduleName, "Timer thread interrupted.");
            }

            if (expiredTimer != null)
            {
                staticTracer.traceDebug(moduleName, "Timer " + expiredTimer + " expired.");
                expiredTimer.setExpired(expiredTimeInMsec);
            }
        }
        //
        // The thread is terminating, cancel all pending timers before exiting. Cancel them outside the list lock
        // because a cancel notification may set another timer.
        //
        ArrayList<TrcTimer> pendingTimers;
        synchronized (timerList)
        {
            pendingTimers = new ArrayList<>(timerList);
            timerList.clear();
        }

        staticTracer.traceDebug(moduleName, "Terminating: canceling " + pendingTimers.size() + " timers.");
        for (TrcTimer timer: pendingTimers)
        {
            staticTracer.traceDebug(moduleName, "Canceling " + timer);
            timer.cancel();
        }
        staticTracer.traceDebug(moduleName, "Timer thread is terminated.");
        //
        // The thread is now terminated. Destroy this instance so we will recreate the thread the next time around.
        //
        timerThreadWatchdog.unregister();
        synchronized (timerList)
        {
            timerThread = null;
            timerAlarm = null;
            shuttingDown = false;
        }
    }   //timerTask

}   //class TrcTimer
