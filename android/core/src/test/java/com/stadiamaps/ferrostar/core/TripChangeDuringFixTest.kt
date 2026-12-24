package com.stadiamaps.ferrostar.core

import android.util.Log
import com.stadiamaps.ferrostar.core.service.ForegroundServiceManager
import io.mockk.every
import io.mockk.mockk
import io.mockk.mockkStatic
import io.mockk.unmockkStatic
import java.time.Instant
import java.util.Date
import java.util.UUID
import java.util.concurrent.Callable
import java.util.concurrent.CopyOnWriteArrayList
import java.util.concurrent.CountDownLatch
import java.util.concurrent.Executor
import java.util.concurrent.Executors
import java.util.concurrent.FutureTask
import java.util.concurrent.TimeUnit
import kotlinx.coroutines.flow.MutableStateFlow
import org.junit.After
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Test
import uniffi.ferrostar.BoundingBox
import uniffi.ferrostar.CourseFiltering
import uniffi.ferrostar.GeographicCoordinate
import uniffi.ferrostar.Heading
import uniffi.ferrostar.NavState
import uniffi.ferrostar.NavigationControllerConfig
import uniffi.ferrostar.NavigationSession
import uniffi.ferrostar.NoHandle
import uniffi.ferrostar.Route
import uniffi.ferrostar.RouteDeviation
import uniffi.ferrostar.RouteDeviationTracking
import uniffi.ferrostar.RouteStep
import uniffi.ferrostar.SpokenInstruction
import uniffi.ferrostar.StepAdvanceCondition
import uniffi.ferrostar.TripProgress
import uniffi.ferrostar.TripState
import uniffi.ferrostar.TripSummary
import uniffi.ferrostar.UserLocation
import uniffi.ferrostar.WaypointAdvanceMode

/**
 * The trip changes while a fix is being worked out: the route is replaced, a step is left, the trip
 * is stopped, or another one is started. What was worked out from the trip before must not come
 * back over the change.
 *
 * Each test holds the fix inside its session call on the core's own executor, makes the change on
 * the test's thread (as an app does on its main thread), and lets the fix finish. A change that
 * waited for the fix would run into [SECONDS].
 *
 * The core is the real one. Only its Rust session is a fake ([FakeSession]).
 */
class TripChangeDuringFixTest {

  private val old = route("old", 3)
  private val new = route("new", 4)
  private val newer = route("newer", 5)
  private val oldSession = FakeSession(old)
  private val newSession = FakeSession(new)
  private val newerSession = FakeSession(newer)

  private val gps = Gps()
  private val service = Service()
  private val voice = Voice()
  private val worker = Executors.newSingleThreadExecutor()
  private lateinit var core: FerrostarCore

  @Before
  fun setUp() {
    mockkStatic(Log::class)
    every { Log.d(any(), any()) } returns 0
    every { Log.e(any(), any()) } returns 0

    val sessions = mockk<FerrostarSessionBuilder>()
    every { sessions.build(any(), any()) } answers
        {
          when (firstArg<Route>()) {
            old -> oldSession
            new -> newSession
            else -> newerSession
          }
        }
    val condition = StepAdvanceCondition(NoHandle)
    core =
        FerrostarCore(
            routeProvider = RouteProvider.CustomProvider(mockk()),
            httpClient = mockk(),
            locationProvider = gps,
            foregroundServiceManager = service,
            navigationControllerConfig =
                NavigationControllerConfig(
                    WaypointAdvanceMode.WaypointWithinRange(100.0),
                    condition,
                    condition,
                    RouteDeviationTracking.None,
                    CourseFiltering.SNAP_TO_ROUTE),
            sessionBuilder = sessions)
    core.spokenInstructionObserver = voice

    gps.lastLocation = fix(0)
    core.startNavigation(old)
    ride(fix(1))
    assertGuides(old, stepsLeft = 3, at = fix(1))
  }

  @After
  fun tearDown() {
    worker.shutdownNow()
    unmockkStatic(Log::class)
  }

  // The route is replaced.

  /** The rider left the route: each fix reads off route, and the app answers with a new route. */
  @Test
  fun aRecalculatedRouteIsNotUndoneByTheFixInFlight() {
    var readings = 0
    core.deviationHandler = RouteDeviationHandler { _, _, _ ->
      readings++
      CorrectiveAction.DoNothing
    }
    oldSession.deviation = RouteDeviation.OffRoute(80.0)
    ride(fix(2))
    assertEquals(1, readings)

    val held = holdFix(oldSession, fix(3))
    core.replaceRoute(new)
    assertGuides(new, stepsLeft = 4, at = fix(3))
    held.finish()

    assertGuides(new, stepsLeft = 4, at = fix(3))
    assertEquals("the old route is not read off route again", 1, readings)
    ride(fix(4))
    assertGuides(new, stepsLeft = 4, at = fix(4))
  }

  /** The rider is still on the old route, so nothing would ever correct it: they ride into it. */
  @Test
  fun aRerouteAroundAReportIsNotUndoneByTheFixInFlight() {
    val held = holdFix(oldSession, fix(2))
    core.replaceRoute(new)
    held.finish()

    assertGuides(new, stepsLeft = 4, at = fix(2))
    val oldFixes = oldSession.fixes.size
    ride(fix(3))
    assertGuides(new, stepsLeft = 4, at = fix(3))
    assertEquals("nothing goes to the old route any more", oldFixes, oldSession.fixes.size)
  }

  /** The rider picks another route: the app stops the trip and starts the other. */
  @Test
  fun aRouteTheRiderChangesToIsNotUndoneByTheFixInFlight() {
    val held = holdFix(oldSession, fix(2))
    core.stopNavigation(stopLocationUpdates = false)
    core.startNavigation(new)
    held.finish()

    assertGuides(new, stepsLeft = 4, at = fix(2))
    ride(fix(3))
    assertGuides(new, stepsLeft = 4, at = fix(3))
  }

  // No fix is lost.

  /** The new route is worked out from fix 2, and fix 3 comes meanwhile. */
  @Test
  fun aFixInFlightNewerThanTheNewTripCountsForIt() {
    gps.lastLocation = fix(2)
    lateinit var held: Held
    newSession.whileStarting = { held = holdFix(oldSession, fix(3)) }
    core.replaceRoute(new)
    assertGuides(new, stepsLeft = 4, at = fix(2))
    held.finish()

    assertGuides(new, stepsLeft = 4, at = fix(3))
    assertEquals("once", listOf(fix(3)), newSession.fixes)
  }

  /** As above, but fix 3 is done, for the old route, before the new one takes over. */
  @Test
  fun aFixTheOldTripTookMeanwhileCountsForTheNewOne() {
    gps.lastLocation = fix(2)
    newSession.whileStarting = {
      ride(fix(3))
      assertGuides(old, stepsLeft = 3, at = fix(3))
    }
    core.replaceRoute(new)
    drain()

    assertGuides(new, stepsLeft = 4, at = fix(3))
    assertEquals("once", listOf(fix(3)), newSession.fixes)
  }

  /** The new trip started from the very fix in flight, or a newer one: it is not given it again. */
  @Test
  fun aFixTheNewTripStartedFromIsNotWorkedOutAgain() {
    val held = holdFix(oldSession, fix(2))
    core.replaceRoute(new)
    held.finish()

    assertEquals(emptyList<UserLocation>(), newSession.fixes)
  }

  // A step is left (past a U-turn the app asks for it).

  @Test
  fun aStepLeftIsNotUndoneByTheFixInFlight() {
    val held = holdFix(oldSession, fix(2))
    core.advanceToNextStep()
    assertGuides(old, stepsLeft = 2, at = fix(1))
    held.finish()

    assertGuides(old, stepsLeft = 2, at = fix(2))
  }

  /** The step left was the old route's: the new one keeps its first. */
  @Test
  fun aStepOfTheOldRouteIsNotLeftOnTheNewOne() {
    val held = hold(oldSession)
    gps.run { core.advanceToNextStep() }
    held.awaitInFlight()
    core.replaceRoute(new)
    held.finish()

    assertGuides(new, stepsLeft = 4, at = fix(1))
    assertEquals(0, newSession.stepsLeftByRequest)
  }

  // The trip is stopped.

  @Test
  fun aStoppedTripStaysStopped() {
    val held = holdFix(oldSession, fix(2))
    core.stopNavigation()
    assertStopped()
    val told = service.states.size
    val said = voice.said.size
    held.finish()

    assertStopped()
    assertEquals("the notification hears nothing more", told, service.states.size)
    assertEquals("nor is anything said", said, voice.said.size)
  }

  /** The rider stops while a new route is being worked out on another thread. */
  @Test
  fun aStopWhileARouteIsBeingReplacedIsFinal() {
    val held = hold(newSession)
    val took = worker.submit(Callable<Any> { core.replaceRoute(new) })
    held.awaitInFlight()
    core.stopNavigation()
    held.finish()

    val answer = took.get(SECONDS, TimeUnit.SECONDS)
    assertStopped()
    assertEquals("it did not take", false, answer)
    assertTrue("the new session is freed", newSession.destroyed)
    assertEquals("nor does a stopped trip take one", false, core.replaceRoute(new) as Any)
    assertStopped()
  }

  @Test
  fun aStopWhileATripIsBeingStartedIsFinal() {
    core.stopNavigation()
    val held = hold(newSession)
    val took = worker.submit(Callable<Any> { core.startNavigation(new) })
    held.awaitInFlight()
    core.stopNavigation()
    held.finish()

    val answer = took.get(SECONDS, TimeUnit.SECONDS)
    assertStopped()
    assertEquals("it did not take", false, answer)
    assertTrue("no location is asked for", gps.idle)
  }

  /**
   * The app looked whether the trip was still wanted, and then the stop came, before the core was
   * asked. Nothing starts, and a trip started since is left alone.
   */
  @Test
  fun aStopTheCallerHasNotSeenIsFinal() {
    val seen = core.stopCount
    elsewhere { core.stopNavigation() }
    assertFalse(core.startNavigation(new, stopsSeen = seen))
    assertStopped()
    assertFalse("nor does its service", service.up)
    assertTrue("nobody listens", gps.idle)

    assertTrue(core.startNavigation(newer))
    assertFalse(core.replaceRoute(new, stopsSeen = seen))
    assertFalse(core.startNavigation(new, stopsSeen = seen))
    assertGuides(newer, stepsLeft = 5, at = fix(1))
  }

  /**
   * A start ends the trip before it. A stop in that very moment is not taken for the start's own.
   */
  @Test
  fun aStopWhileAStartEndsTheTripBeforeIsFinal() {
    service.whileStopping = { elsewhere { core.stopNavigation() } }
    assertFalse(core.startNavigation(new))
    assertStopped()
    assertFalse("no service without a trip", service.up)
    assertTrue("nobody listens", gps.idle)
  }

  /** The trip is in place and about to listen for fixes: the stop had no listener to take off. */
  @Test
  fun aStopWhileAStartRegistersForFixesIsFinal() {
    gps.whileAdding = { elsewhere { core.stopNavigation() } }
    assertFalse(core.startNavigation(new))
    assertStopped()
    assertFalse("no service without a trip", service.up)
    assertTrue("nobody listens", gps.idle)
  }

  /** The same, and the next trip runs already: it keeps its fixes. */
  @Test
  fun aNewerTripKeepsItsFixesWhenAnOlderStartWasStopped() {
    gps.whileAdding = {
      elsewhere {
        core.stopNavigation()
        assertTrue(core.startNavigation(newer))
      }
    }
    assertFalse(core.startNavigation(new))
    assertTrue(core.isNavigatingOn(newer))
    ride(fix(2))
    assertGuides(newer, stepsLeft = 5, at = fix(2))
    assertTrue(service.up)
  }

  // Two changes at once: the newest one counts.

  @Test
  fun theNewestOfTwoNewRoutesCounts() {
    newSession.whileStarting = { elsewhere { assertTrue(core.replaceRoute(newer)) } }
    assertFalse(core.replaceRoute(new))
    assertTrue(core.isNavigatingOn(newer))
    assertFalse(core.isNavigatingOn(new))
    assertTrue("the older one is let go", newSession.destroyed)
    assertGuides(newer, stepsLeft = 5, at = fix(1))
  }

  @Test
  fun theNewestOfTwoStartsCounts() {
    newSession.whileStarting = { elsewhere { assertTrue(core.startNavigation(newer)) } }
    assertFalse(core.startNavigation(new))
    assertGuides(newer, stepsLeft = 5, at = fix(1))
    ride(fix(2))
    assertGuides(newer, stepsLeft = 5, at = fix(2))
    assertTrue(service.up)
  }

  // What is said and shown.

  /** The service is the notification and, in an app, the maneuver voice. */
  @Test
  fun aNewRouteHandsNothingOfTheOldOneToTheService() {
    ride(fix(2))
    service.states.clear()
    assertTrue(core.replaceRoute(new))
    drain()
    ride(fix(3))
    ride(fix(4))
    assertFalse(service.states.any { it.routeGeometry == old.geometry })
    assertTrue("the new route's come", service.states.any { it.routeGeometry == new.geometry })
  }

  /** The fix is the old trip's state already, and what follows from it is under way. */
  @Test
  fun anInstructionOfTheOldRouteIsNotSaidAfterTheNewOne() {
    core.deviationHandler = RouteDeviationHandler { _, _, _ ->
      elsewhere { assertTrue(core.replaceRoute(new)) }
      CorrectiveAction.DoNothing
    }
    oldSession.deviation = RouteDeviation.OffRoute(80.0)
    voice.said.clear()
    ride(fix(2))
    assertGuides(new, stepsLeft = 4, at = fix(2))
    assertEquals(emptyList<String>(), voice.said.filter { it.startsWith("old") })
  }

  // A certain step is left.

  @Test
  fun aStepIsLeftOnlyFromTheOneAskedFor() {
    assertTrue(core.replaceRoute(new))
    core.advanceToNextStep(from = old.steps.first())
    assertGuides(new, stepsLeft = 4, at = fix(1))
    core.advanceToNextStep(from = new.steps.first())
    assertGuides(new, stepsLeft = 3, at = fix(1))
  }

  // The test's hands.

  /** Does [change] on another thread, and waits for it. */
  private fun elsewhere(change: () -> Unit) {
    worker.submit(Runnable(change)).get(SECONDS, TimeUnit.SECONDS)
  }

  private fun assertGuides(route: Route, stepsLeft: Int, at: UserLocation) {
    val state = core.state.value
    val trip = state.tripState as TripState.Navigating
    assertEquals(route.steps.takeLast(stepsLeft), trip.remainingSteps)
    assertEquals(route.geometry, state.routeGeometry)
    assertEquals(at, trip.userLocation)
  }

  private fun assertStopped() {
    assertFalse(core.state.value.isNavigating())
    assertEquals(NavigationState(), core.state.value)
  }

  /** Hands [fix] to the core and waits until it, and what it left behind, is done. */
  private fun ride(fix: UserLocation) {
    gps.send(fix)
    drain()
  }

  /** Waits until everything the core's executor has been given so far is done. */
  private fun drain() {
    val done = FutureTask {}
    gps.run(done)
    done.get(SECONDS, TimeUnit.SECONDS)
  }

  private fun holdFix(session: FakeSession, fix: UserLocation): Held =
      hold(session).also {
        gps.send(fix)
        it.awaitInFlight()
      }

  private fun hold(session: FakeSession) = Held().also { session.held = it }

  /** A session call held in flight. */
  private inner class Held {
    private val inFlight = CountDownLatch(1)
    private val release = CountDownLatch(1)

    fun onSessionCall() {
      inFlight.countDown()
      check(release.await(2 * SECONDS, TimeUnit.SECONDS)) { "never released" }
    }

    fun awaitInFlight() =
        assertTrue("in flight", inFlight.await(SECONDS, TimeUnit.SECONDS))

    fun finish() {
      release.countDown()
      drain()
    }
  }

  /** Fixes come on the executor the core registered, one after the other, as an app sends them. */
  private class Gps : LocationProvider {
    @Volatile override var lastLocation: UserLocation? = null
    override val lastHeading: Heading? = null
    private val listeners = LinkedHashMap<LocationUpdateListener, Executor>()
    private lateinit var executor: Executor
    /** Once, right before a listener is there. */
    @Volatile var whileAdding: (() -> Unit)? = null
    val idle: Boolean
      @Synchronized get() = listeners.isEmpty()

    override fun addListener(listener: LocationUpdateListener, executor: Executor) {
      whileAdding?.let {
        whileAdding = null
        it()
      }
      synchronized(this) {
        listeners[listener] = executor
        this.executor = executor
      }
    }

    @Synchronized
    override fun removeListener(listener: LocationUpdateListener) {
      listeners.remove(listener)
    }

    @Synchronized
    fun send(fix: UserLocation) {
      lastLocation = fix
      listeners.forEach { (listener, executor) ->
        executor.execute { listener.onLocationUpdated(fix) }
      }
    }

    /** Also with nobody listening: the core's thread is still there after a stop. */
    @Synchronized fun run(block: Runnable) = executor.execute(block)
  }

  private class Service : ForegroundServiceManager {
    val states = CopyOnWriteArrayList<NavigationState>()
    @Volatile var up = false
    /** Once, while it is being stopped. */
    @Volatile var whileStopping: (() -> Unit)? = null

    override fun startService(stopNavigation: () -> Unit) {
      up = true
    }

    override fun stopService() {
      up = false
      whileStopping?.let {
        whileStopping = null
        it()
      }
    }

    override fun onNavigationStateUpdated(state: NavigationState) {
      states += state
    }
  }

  private class Voice : SpokenInstructionObserver {
    val said = CopyOnWriteArrayList<String>()
    override val muteState = MutableStateFlow(false)

    override fun onSpokenInstructionTrigger(spokenInstruction: SpokenInstruction) {
      said += spokenInstruction.text
    }

    override fun stopAndClearQueue() = Unit

    override fun setMuted(isMuted: Boolean) = Unit
  }

  /**
   * The Rust session's replies (`common/ferrostar/src/navigation_controller/mod.rs`) for a rider
   * who stays on one step: `get_initial_state` starts on the first step, `update_user_location`
   * keeps the steps of the state it is given and moves the rider, `advance_to_next_step` drops the
   * first step and keeps the rider. Each fix has an instruction of its own to say.
   */
  private class FakeSession(private val route: Route) : NavigationSession(NoHandle) {
    @Volatile var held: Held? = null
    @Volatile var whileStarting: () -> Unit = {}
    @Volatile var deviation: RouteDeviation = RouteDeviation.NoDeviation
    @Volatile var destroyed = false
    @Volatile var stepsLeftByRequest = 0
    val fixes = CopyOnWriteArrayList<UserLocation>()

    override fun getInitialState(location: UserLocation): NavState {
      whileStarting()
      waitIfHeld()
      return navigating(route.steps, location)
    }

    override fun updateUserLocation(location: UserLocation, state: NavState): NavState {
      waitIfHeld()
      fixes += location
      return navigating((state.tripState as TripState.Navigating).remainingSteps, location)
    }

    override fun advanceToNextStep(state: NavState): NavState {
      waitIfHeld()
      stepsLeftByRequest++
      val trip = state.tripState as TripState.Navigating
      return navigating(trip.remainingSteps.drop(1), trip.userLocation)
    }

    override fun route() = route

    override fun destroy() {
      destroyed = true
    }

    private fun waitIfHeld() {
      held?.let {
        held = null
        it.onSessionCall()
      }
    }

    private fun navigating(steps: List<RouteStep>, at: UserLocation) =
        NavState(
            TripState.Navigating(
                currentStepGeometryIndex = null,
                userLocation = at,
                snappedUserLocation = at,
                remainingSteps = steps,
                remainingWaypoints = emptyList(),
                progress = TripProgress(100.0, 100.0 * steps.size, 10.0 * steps.size),
                summary = TripSummary(0.0, 0.0, Date(0), null),
                deviation = deviation,
                visualInstruction = null,
                spokenInstruction =
                    SpokenInstruction(
                        "${steps.first().roadName} ${at.timestamp}", null, 100.0, uuid(at)),
                annotationJson = null),
            StepAdvanceCondition(NoHandle))

    private fun uuid(at: UserLocation) =
        UUID.nameUUIDFromBytes("${route.steps.first().roadName} ${at.timestamp}".toByteArray())
  }

  private companion object {
    const val SECONDS = 5L

    fun fix(second: Long) =
        UserLocation(
            GeographicCoordinate(59.0 + second * 0.0001, 18.0),
            5.0,
            null,
            Instant.ofEpochSecond(1_000_000 + second),
            null,
            null,
            null)

    fun route(name: String, steps: Int): Route {
      val points = (0..steps).map { GeographicCoordinate(59.0 + it * 0.001, 18.0) }
      return Route(
          geometry = points,
          bbox = BoundingBox(points.first(), points.last()),
          distance = 100.0 * steps,
          waypoints = emptyList(),
          steps =
              (0 until steps).map {
                RouteStep(
                    geometry = listOf(points[it], points[it + 1]),
                    distance = 100.0,
                    duration = 10.0,
                    roadName = "$name $it",
                    exits = emptyList(),
                    instruction = "",
                    visualInstructions = emptyList(),
                    spokenInstructions = emptyList(),
                    annotations = null,
                    incidents = emptyList(),
                    drivingSide = null,
                    roundaboutExitNumber = null)
              })
    }
  }
}
