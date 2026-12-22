package com.stadiamaps.ferrostar.core

import androidx.annotation.VisibleForTesting
import com.stadiamaps.ferrostar.core.http.HttpClientProvider
import com.stadiamaps.ferrostar.core.service.ForegroundServiceManager
import java.time.Instant
import java.util.concurrent.ConcurrentHashMap
import java.util.concurrent.Executors
import kotlin.time.Duration
import kotlin.time.Duration.Companion.seconds
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.flow.update
import kotlinx.coroutines.launch
import uniffi.ferrostar.GeographicCoordinate
import uniffi.ferrostar.Heading
import uniffi.ferrostar.NavState
import uniffi.ferrostar.NavigationControllerConfig
import uniffi.ferrostar.NavigationSession
import uniffi.ferrostar.Route
import uniffi.ferrostar.RouteAdapter
import uniffi.ferrostar.RouteDeviation
import uniffi.ferrostar.TripState
import uniffi.ferrostar.UserLocation
import uniffi.ferrostar.Uuid
import uniffi.ferrostar.Waypoint
import uniffi.ferrostar.WellKnownRouteProvider

/** Represents the complete state of the navigation session provided by FerrostarCore-RS. */
data class NavigationState(
    /** The raw trip state from the core. */
    val tripState: TripState = TripState.Idle(null),
    val routeGeometry: List<GeographicCoordinate> = emptyList(),
    /** Indicates when the core is calculating a new route (ex: due to the user being off route). */
    val isCalculatingNewRoute: Boolean = false
) {
  companion object
}

fun NavigationState.isNavigating(): Boolean =
    when (tripState) {
      is TripState.Complete,
      is TripState.Idle -> false

      is TripState.Navigating -> true
    }

/**
 * This is the entrypoint for end users of Ferrostar on Android, and is responsible for "driving"
 * the navigation with location updates and other events.
 *
 * The usual flow is for callers to configure an instance of the core reuse the instance for as long
 * as it makes sense (necessarily somewhat app-specific). You can first call [getRoutes] to fetch a
 * list of possible routes asynchronously. After selecting a suitable route (either interactively by
 * the user or programmatically), call [startNavigation] to start a session.
 *
 * NOTE: It is the responsibility of the caller to ensure that the location manager is authorized to
 * access the user's location.
 */
class FerrostarCore(
    val routeProvider: RouteProvider,
    val httpClient: HttpClientProvider,
    val locationProvider: LocationProvider,
    val foregroundServiceManager: ForegroundServiceManager? = null,
    navigationControllerConfig: NavigationControllerConfig,
    val sessionBuilder: FerrostarSessionBuilder =
        FerrostarSessionBuilder(navigationControllerConfig),
) : LocationUpdateListener {
  companion object {
    private const val TAG = "FerrostarCore"
  }

  /**
   * The minimum duration to wait before initiating another route recalculation.
   *
   * This matters in the case that a user is off route, the framework calculates a new route, and
   * the user is determined to still be off the new route. This adds a minimum delay (default 5
   * seconds).
   */
  var minimumTimeBeforeRecalculation: Duration = 5.seconds

  /**
   * The minimum distance (in meters) the user must move before performing another route
   * recalculation.
   *
   * This ensures that, while the user remains off the route, we don't keep triggering useless
   * recalculations.
   */
  var minimumMovementBeforeRecalculation = 50.0

  /**
   * Controls what happens when the user deviates from the route.
   *
   * The default behavior (when this property is `null`) is to fetch new routes automatically. These
   * will be passed to the [alternativeRouteProcessor] or, if none is specified, navigation will
   * automatically proceed according to the first route.
   */
  var deviationHandler: RouteDeviationHandler? = null

  /**
   * Handles alternative routes as they are loaded.
   *
   * The default behavior (when this property is `null`) is to automatically reroute the user when
   * an alternative route arrives due to the user being off course. In all other cases, no action
   * will be taken unless an [AlternativeRouteProcessor] is provided.
   */
  var alternativeRouteProcessor: AlternativeRouteProcessor? = null

  /**
   * Handles spoken instructions as they are triggered throughout navigation.
   *
   * The default behavior (when this property is `null`) is to do nothing. The bundled
   * [AndroidTtsObserver] can be easily configured though for an implementation with sensible
   * defaults. You will probably want to set the locale to match that of your directions.
   *
   * Note that [FerrostarCore] ensures that observers will not see the same instruction twice in the
   * course of a navigation session (that is, the period from [startNavigation] to
   * [stopNavigation]).
   */
  var spokenInstructionObserver: SpokenInstructionObserver? = null

  // Maintains a set of utterance IDs which have been seen previously.
  // This helps us maintain the guarantee that the observer won't see the same one twice.
  // Fixes add to it on the executor's thread, and a new route or a stop clears it from another.
  private val _queuedUtteranceIds: MutableSet<Uuid> = ConcurrentHashMap.newKeySet()

  var isCalculatingNewRoute: Boolean = false
    private set

  private val _executor = Executors.newSingleThreadScheduledExecutor()
  private val _scope = CoroutineScope(Dispatchers.IO)

  // Guards which trip runs and where it is: the five properties below are read and written together
  // under it.
  //
  // Each fix is worked out on _executor, while the trip is started, replaced, advanced and stopped
  // from any thread. That takes a while (the whole remaining route crosses the FFI), so the result
  // is used only if the trip is still what it was worked out from. Otherwise a fix in flight would
  // write the old route's trip over the new one, and bring a stopped trip back.
  //
  // Held for those reads and writes alone: never while the core works, while an observer is called
  // or while _state is set (its collectors may run in place). So nobody waits here for a fix being
  // worked out, and nothing can deadlock on it.
  private val _tripLock = Any()
  private var _navigationSession: NavigationSession? = null
  private val _navState: MutableStateFlow<NavState?> = MutableStateFlow(null)
  // The fix the trip's state was worked out from. Null when the trip started without one.
  private var _tripFix: UserLocation? = null
  // Goes up at every change of the trip: a start, a replaced route, a new state, a stop.
  private var _tripVersion = 0L
  // Goes up at every stop: a stop may come while a start or a replaced route is being worked out.
  private var _stops = 0L

  private var _state: MutableStateFlow<NavigationState> = MutableStateFlow(NavigationState())
  private var _routeRequestInFlight = false
  // The last timestamp at which we triggered a recalculation,
  // measured via System.nanoTime().
  private var _lastAutomaticRecalculation: Long? = null
  private var _lastLocation: UserLocation? = null

  // The last location from which we triggered a recalculation
  private var _lastRecalculationLocation: UserLocation? = null

  private var _config: NavigationControllerConfig = navigationControllerConfig

  /**
   * The current state of the navigation session. This can be used in a custom ViewModel or
   * elsewhere. If using the default behavior, use the DefaultNavigationViewModel by injection or as
   * provided by startNavigation().
   */
  var state: StateFlow<NavigationState> = _state.asStateFlow()

  constructor(
      wellKnownRouteProvider: WellKnownRouteProvider,
      httpClient: HttpClientProvider,
      locationProvider: LocationProvider,
      navigationControllerConfig: NavigationControllerConfig,
      foregroundServiceManager: ForegroundServiceManager? = null,
  ) : this(
      RouteProvider.RouteAdapter(RouteAdapter.fromWellKnownRouteProvider(wellKnownRouteProvider)),
      httpClient,
      locationProvider,
      foregroundServiceManager,
      navigationControllerConfig)

  constructor(
      routeAdapter: RouteAdapter,
      httpClient: HttpClientProvider,
      locationProvider: LocationProvider,
      navigationControllerConfig: NavigationControllerConfig,
      foregroundServiceManager: ForegroundServiceManager? = null,
  ) : this(
      RouteProvider.RouteAdapter(routeAdapter),
      httpClient,
      locationProvider,
      foregroundServiceManager,
      navigationControllerConfig)

  constructor(
      customRouteProvider: CustomRouteProvider,
      httpClient: HttpClientProvider,
      locationProvider: LocationProvider,
      navigationControllerConfig: NavigationControllerConfig,
      foregroundServiceManager: ForegroundServiceManager? = null,
  ) : this(
      RouteProvider.CustomProvider(customRouteProvider),
      httpClient,
      locationProvider,
      foregroundServiceManager,
      navigationControllerConfig)

  suspend fun getRoutes(initialLocation: UserLocation, waypoints: List<Waypoint>): List<Route> =
      try {
        _routeRequestInFlight = true

        when (routeProvider) {
          is RouteProvider.CustomProvider ->
              routeProvider.provider.getRoutes(initialLocation, waypoints)

          is RouteProvider.RouteAdapter -> {
            val routeRequest = routeProvider.adapter.generateRequest(initialLocation, waypoints)

            val res = httpClient.call(routeRequest)
            val bodyBytes = res.bodyBytes()
            if (!res.isSuccessful) {
              throw InvalidStatusCodeException(res.code)
            } else if (bodyBytes == null) {
              throw NoResponseBodyException()
            }

            routeProvider.adapter.parseResponse(bodyBytes)
          }
        }
      } finally {
        _routeRequestInFlight = false
      }

  /**
   * Starts a navigation session with the given parameters (erasing any previous state).
   *
   * Once you have a location fix and a desired route, invoke this method. It will automatically
   * subscribe to location provider updates. Returns a view model which is tied to the navigation
   * session. You can observe this in either your own or one of the provided navigation compose
   * views.
   *
   * WARNING: If you want to reuse the existing view model, ex: when getting a new route after going
   * off course, use [replaceRoute] instead! Otherwise, you will miss out on updates as the old view
   * model is "orphaned"!
   *
   * @param route the route to navigate.
   * @param config change the configuration in the core before staring navigation. This was
   *   originally provided on init, but you can set a new value for future sessions.
   * @return true when the trip runs. False when [stopNavigation] was called (on another thread)
   *   while it was being worked out: nothing runs then.
   * @throws UserLocationUnknown if the location provider has no last known location.
   */
  @Throws(UserLocationUnknown::class)
  fun startNavigation(route: Route, config: NavigationControllerConfig? = null): Boolean {
    stopNavigation()
    val stops = stopCount()

    // Start the foreground notification service
    foregroundServiceManager?.startService(this::stopNavigation)

    // Apply the new config if provided, otherwise use the original.
    _config = config ?: _config

    val navigationSession = sessionBuilder.build(route, config)

    val fix = locationProvider.lastLocation
    val startingLocation =
        fix ?: UserLocation(route.geometry.first(), 0.0, null, Instant.now(), null, null, null)

    val initialNavState = navigationSession.getInitialState(startingLocation)

    // Diagnostic logging for get_initial_state step matching
    val tripState = initialNavState.tripState
    if (tripState is TripState.Navigating) {
      val totalSteps = route.steps.size
      val remainingSteps = tripState.remainingSteps.size
      val skippedSteps = totalSteps - remainingSteps
      val deviation = tripState.deviation
      val deviationDist =
          if (deviation is RouteDeviation.OffRoute) deviation.deviationFromRouteLine else 0.0
      val accuracy = startingLocation.horizontalAccuracy
      val distToNext = tripState.progress.distanceToNextManeuver
      android.util.Log.d(
          TAG,
          "[getInitialState] totalSteps=$totalSteps, remaining=$remainingSteps, " +
              "skipped=$skippedSteps, accuracy=${"%.1f".format(accuracy)}m")
      android.util.Log.d(
          TAG,
          "[getInitialState] deviation=$deviation, " +
              "dist=${"%.2f".format(deviationDist)}m, " +
              "distToNext=${"%.1f".format(distToNext)}m")
      android.util.Log.d(
          TAG,
          "[getInitialState] loc=(${"%.6f".format(startingLocation.coordinates.lat)}, " +
              "${"%.6f".format(startingLocation.coordinates.lng)})")
      tripState.remainingSteps.firstOrNull()?.let { step ->
        val geom = step.geometry
        if (geom.isNotEmpty()) {
          val f = geom.first()
          val l = geom.last()
          android.util.Log.d(
              TAG,
              "[getInitialState] step0: pts=${geom.size}, " +
                  "start=(${"%.6f".format(f.lat)}, ${"%.6f".format(f.lng)}), " +
                  "end=(${"%.6f".format(l.lat)}, ${"%.6f".format(l.lng)})")
        }
      }
    }

    if (!putInPlace(navigationSession, initialNavState, fix, stops)) return false
    handleStateUpdate(initialNavState, startingLocation)
    publishNewTrip(navigationSession, route)

    locationProvider.addListener(this, _executor)
    return true
  }

  /**
   * Resumes a previously started navigation session from the last known state.
   *
   * Important! This feature is experimental and may exhibit unexpected behavior. Please report any
   * issues you encounter to help us improve it.
   *
   * @throws NoCachedSession if there is no cached session to resume from.
   * @throws UserLocationUnknown if the location provider has no last known location.
   */
  fun resumeNavigation() {
    stopNavigation()
    val stops = stopCount()

    // Start the foreground notification service
    foregroundServiceManager?.startService(this::stopNavigation)

    val (navigationSession, route, navState) = sessionBuilder.buildResumedSession()

    val startingLocation =
        locationProvider.lastLocation
            ?: UserLocation(route.geometry.first(), 0.0, null, Instant.now(), null, null, null)

    if (!putInPlace(navigationSession, navState, null, stops)) return
    handleStateUpdate(navState, startingLocation)
    publishNewTrip(navigationSession, route)

    locationProvider.addListener(this, _executor)
  }

  /**
   * Replace the currently running route with a new one.
   *
   * This allows you to reuse the existing view model. Do not call this method unless you are
   * already navigating.
   *
   * The trip goes on along the old route until the new one is worked out. From then on nothing
   * worked out from the old route is used, and the newest fix counts for the new one.
   *
   * @param route the route to navigate.
   * @param config change the configuration in the core before staring navigation. This was
   *   originally provided on init, but you can set a new value for future sessions.
   * @return true when the trip runs on [route]. False when no trip runs, also when [stopNavigation]
   *   was called (on another thread) while [route] was being worked out: it stays stopped.
   */
  fun replaceRoute(route: Route, config: NavigationControllerConfig? = null): Boolean {
    val stops =
        synchronized(_tripLock) {
          if (_navigationSession == null) return false
          _stops
        }

    // Apply the new config if provided, otherwise use the original.
    _config = config ?: _config

    val navigationSession = sessionBuilder.build(route, config)

    val fix = locationProvider.lastLocation
    val startingLocation =
        fix ?: UserLocation(route.geometry.first(), 0.0, null, Instant.now(), null, null, null)

    val newState = navigationSession.getInitialState(startingLocation)

    if (!putInPlace(navigationSession, newState, fix, stops)) return false

    _queuedUtteranceIds.clear()
    spokenInstructionObserver?.stopAndClearQueue()
    handleStateUpdate(newState, startingLocation)
    publishNewTrip(navigationSession, route)

    // A fix that came meanwhile went to the old route's trip, or is still in flight for it.
    _executor.execute { catchUp() }
    return true
  }

  fun advanceToNextStep() {
    val location = _lastLocation ?: return
    val asked = currentTrip() ?: return

    var trip = asked
    while (true) {
      val newState = trip.session.advanceToNextStep(state = trip.state)
      if (publishIfUnchanged(trip, newState, trip.fix, location)) return

      // A fix came first: the step is left from there. Not when that fix has left it already, and
      // never a step of another route.
      trip =
          currentTrip()?.takeIf {
            it.session === asked.session && it.remainingSteps == asked.remainingSteps
          } ?: return
    }
  }

  fun stopNavigation(stopLocationUpdates: Boolean = true) {
    foregroundServiceManager?.stopService()
    if (stopLocationUpdates) {
      locationProvider.removeListener(this)
    }
    val stopped =
        synchronized(_tripLock) {
          _tripVersion++
          _stops++
          _navigationSession.also { _navigationSession = null }
        }
    stopped?.destroy()
    _state.update { current -> if (currentTrip() == null) NavigationState() else current }
    _queuedUtteranceIds.clear()
    spokenInstructionObserver?.stopAndClearQueue()
    _lastRecalculationLocation = null
  }

  /** The running trip, read as one. */
  private class Trip(
      val session: NavigationSession,
      val state: NavState,
      val fix: UserLocation?,
      val version: Long
  ) {
    val remainingSteps: Int?
      get() = (state.tripState as? TripState.Navigating)?.remainingSteps?.size
  }

  /** The trip as it is now. Null when none runs. */
  private fun currentTrip(): Trip? =
      synchronized(_tripLock) {
        val session = _navigationSession
        val state = _navState.value
        if (session != null && state != null) Trip(session, state, _tripFix, _tripVersion) else null
      }

  private fun stopCount(): Long = synchronized(_tripLock) { _stops }

  /**
   * Makes [session] the running trip, unless a stop came since [stops] was read. Returns whether it
   * runs.
   */
  private fun putInPlace(
      session: NavigationSession,
      state: NavState,
      fix: UserLocation?,
      stops: Long
  ): Boolean {
    val runs =
        synchronized(_tripLock) {
          if (_stops == stops) {
            _navigationSession = session
            _navState.value = state
            _tripFix = fix
            _tripVersion++
            true
          } else {
            false
          }
        }
    if (!runs) session.destroy()
    return runs
  }

  /** Publishes the trip [putInPlace] put in place, with what a fix may have made of it since. */
  private fun publishNewTrip(session: NavigationSession, route: Route) {
    _state.update { current ->
      val trip = currentTrip()
      if (trip?.session === session) NavigationState(trip.state.tripState, route.geometry, false)
      else current
    }
  }

  /**
   * Makes [newState], worked out from [trip], the trip's state, reacts to it and publishes it.
   *
   * False, and nothing done, when the trip is not [trip] any more: it was stopped, its route was
   * replaced, or another state came first.
   */
  private fun publishIfUnchanged(
      trip: Trip,
      newState: NavState,
      fix: UserLocation?,
      location: UserLocation
  ): Boolean {
    val version =
        synchronized(_tripLock) {
          if (_tripVersion != trip.version) return false
          _navState.value = newState
          _tripFix = fix
          ++_tripVersion
        }
    handleStateUpdate(newState, location)

    // Unless something newer came while reacting: that publishes itself.
    _state.update { current ->
      if (synchronized(_tripLock) { _tripVersion == version }) {
        NavigationState(newState.tripState, current.routeGeometry, isCalculatingNewRoute)
      } else {
        current
      }
    }
    return true
  }

  /**
   * Internal method to react to state updates.
   *
   * This is where reactions are triggered in response to a state change (ex: initiating
   * recalculation as the user goes off route).
   */
  private fun handleStateUpdate(newState: NavState, location: UserLocation) {
    val tripState = newState.tripState
    if (tripState is TripState.Navigating) {
      if (tripState.deviation is RouteDeviation.OffRoute) {
        if (!_routeRequestInFlight && // We can't have a request in flight already
            hasWaitedMinimumRecalculationDelay(
                _lastAutomaticRecalculation, minimumTimeBeforeRecalculation) &&
            hasUserMovedSignificantlySinceLastRecalc(location)) {
          val action =
              deviationHandler?.correctiveActionForDeviation(
                  this, tripState.deviation.deviationFromRouteLine, tripState.remainingWaypoints)
                  ?: CorrectiveAction.GetNewRoutes(tripState.remainingWaypoints)
          when (action) {
            is CorrectiveAction.DoNothing -> {
              // Do nothing
            }

            is CorrectiveAction.GetNewRoutes -> {
              isCalculatingNewRoute = true
              _lastRecalculationLocation = location
              _scope.launch {
                try {
                  val routes = getRoutes(location, action.waypoints)
                  val config = _config
                  val processor = alternativeRouteProcessor
                  val state = _state.value
                  // Make sure we are still navigating and the new route is still relevant
                  if (state.tripState is TripState.Navigating &&
                      state.tripState.deviation is RouteDeviation.OffRoute) {
                    if (processor != null) {
                      processor.loadedAlternativeRoutes(this@FerrostarCore, routes)
                    } else if (routes.isNotEmpty()) {
                      // Default behavior when there is no user-defined behavior:
                      // accept the first route, as this is what most users want when they go off
                      // route.
                      replaceRoute(routes.first(), config)
                    }
                  }
                } catch (e: Throwable) {
                  android.util.Log.e(TAG, "Failed to recalculate route: $e")
                } finally {
                  _lastAutomaticRecalculation = System.nanoTime()
                  isCalculatingNewRoute = false
                }
              }
            }
          }
        }
      }

      if (tripState.spokenInstruction != null) {
        if (_queuedUtteranceIds.add(tripState.spokenInstruction.utteranceId)) {
          spokenInstructionObserver?.onSpokenInstructionTrigger(tripState.spokenInstruction)
        }
      }
    }

    // Update the notification manager (this propagates the state to the notification)
    foregroundServiceManager?.onNavigationStateUpdated(_state.value)
  }

  /**
   * Has the user moved enough since the time we recalculated the route?
   *
   * This predicate avoids rapid recomputation when the route is unlikely to change.
   */
  private fun hasUserMovedSignificantlySinceLastRecalc(location: UserLocation): Boolean {
    return _lastRecalculationLocation?.let {
      it.toAndroidLocation().distanceTo(location.toAndroidLocation()) >
          minimumMovementBeforeRecalculation
    } ?: true // Default to true if no prior automatic recalculation
  }

  override fun onLocationUpdated(location: UserLocation) {
    _lastLocation = location
    updateTrip(location)
  }

  private fun updateTrip(location: UserLocation) {
    var trip = currentTrip() ?: return
    while (true) {
      val newState = trip.session.updateUserLocation(location = location, state = trip.state)
      if (publishIfUnchanged(trip, newState, location, location)) return

      // The trip was advanced meanwhile: the fix is worked out again from there. After a new route
      // catchUp sees to it.
      val session = trip.session
      trip = currentTrip()?.takeIf { it.session === session } ?: return
    }
  }

  /** On the executor, after a route was replaced: the newest fix, if the new trip has not seen it. */
  private fun catchUp() {
    val location = _lastLocation ?: return
    val trip = currentTrip() ?: return
    if (trip.fix == null || location.timestamp > trip.fix.timestamp) updateTrip(location)
  }

  override fun onHeadingUpdated(heading: Heading) {
    // TODO: Publish new heading to flow
  }
}

/**
 * Has enough time elapsed since the last automatic recalculation?
 *
 * This ensures a minimum cool down before fetching a new route.
 */
@VisibleForTesting
internal fun hasWaitedMinimumRecalculationDelay(
    lastAutomaticRecalculation: Long?,
    minimumCooldown: Duration
): Boolean {
  return lastAutomaticRecalculation?.let {
    System.nanoTime() - it > minimumCooldown.inWholeNanoseconds
  } ?: true // Default to true if no prior automatic recalculation
}
