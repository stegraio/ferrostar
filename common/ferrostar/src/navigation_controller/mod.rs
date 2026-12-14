//! The navigation state machine.

pub mod models;
pub mod step_advance;
pub mod waypoint_advance;

#[cfg(test)]
pub(crate) mod test_helpers;

#[cfg(feature = "wasm-bindgen")]
use crate::navigation_controller::models::{
    SerializableNavState, SerializableNavigationControllerConfig,
};
use crate::{
    algorithms::{
        advance_step, apply_snapped_course, calculate_trip_progress,
        index_of_closest_segment_origin, snap_user_location_to_line,
    },
    deviation_detection::RouteDeviation,
    models::{Route, RouteStep, UserLocation, Waypoint},
    navigation_controller::{
        models::TripSummary,
        step_advance::StepAdvanceResult,
        waypoint_advance::{WaypointAdvanceChecker, WaypointAdvanceResult, WaypointCheckEvent},
    },
    navigation_session::{NavigationObserver, NavigationSession, recording::NavigationRecorder},
};
use chrono::Utc;
use geo::geometry::{Coord, LineString};
use geo::{Distance, Haversine, Length};
use models::{NavState, NavigationControllerConfig, StepAdvanceStatus, TripState};
use std::clone::Clone;
use std::sync::Arc;
#[cfg(feature = "wasm-bindgen")]
use wasm_bindgen::{JsValue, prelude::wasm_bindgen};

/// Core interface for navigation functionalities.
///
/// This trait defines the essential operations for a navigation state manager.
/// This lets us build additional layers (e.g. event logging)
/// around [`NavigationController`] in a composable manner.
#[cfg_attr(feature = "uniffi", uniffi::export)]
pub trait Navigator: Send + Sync {
    fn route(&self) -> Route;
    fn get_initial_state(&self, location: UserLocation) -> NavState;
    fn advance_to_next_step(&self, state: NavState) -> NavState;
    fn update_user_location(&self, location: UserLocation, state: NavState) -> NavState;
}

/// Creates a new navigation controller for the given route and configuration.
///
/// It returns an Arc-wrapped trait object implementing `Navigator`.
/// If `should_record` is true, it creates a controller with event recording enabled.
#[cfg_attr(feature = "uniffi", uniffi::export)]
pub fn create_navigator(
    route: Route,
    config: NavigationControllerConfig,
    should_record: bool,
) -> Arc<dyn Navigator> {
    let observers: Vec<Arc<dyn NavigationObserver>> = if should_record {
        vec![Arc::new(NavigationRecorder::new(
            route.clone(),
            config.clone(),
        ))]
    } else {
        vec![]
    };

    // Creates a normal navigation controller.
    Arc::new(NavigationSession::new(
        Arc::new(NavigationController::new(route, config)),
        observers,
    ))
}

/// Manages the navigation lifecycle through a route,
/// returning an updated state given inputs like user location.
///
/// Notes for implementing a new platform:
/// - A controller is bound to a single route; if you want recalculation, create a new instance.
/// - This is a pure type (no interior mutability), so a core function of your platform code is responsibly managing mutable state.
#[cfg_attr(feature = "uniffi", derive(uniffi::Object))]
pub struct NavigationController {
    route: Route,
    config: NavigationControllerConfig,
}

#[cfg_attr(feature = "uniffi", uniffi::export)]
impl NavigationController {
    #[cfg_attr(feature = "uniffi", uniffi::constructor)]
    /// Create a navigation controller for a route and configuration.
    pub fn new(route: Route, config: NavigationControllerConfig) -> Self {
        Self { route, config }
    }
}

impl Navigator for NavigationController {
    /// The route associated with this controller.
    fn route(&self) -> Route {
        self.route.clone()
    }

    /// Returns initial trip state as if the user had just started the route with no progress.
    fn get_initial_state(&self, location: UserLocation) -> NavState {
        let mut remaining_steps = self.route.steps.clone();

        // Find the step to start navigation from, instead of always the very
        // beginning. Selection prefers the EARLIEST plausible step, with a
        // heading tie-break, over the globally closest one: on
        // self-overlapping routes (out-and-back legs, U-turn bridges) the
        // outbound and return legs are both within GPS noise of the user, and
        // strictly-closest seeded whichever leg was marginally nearer —
        // sometimes the anti-parallel one, putting the very first emission
        // off-route by heading.
        //
        // Among steps within `INITIAL_STEP_SLACK_M` of the minimum deviation:
        // take the earliest whose bearing aligns with the user's course (when
        // the course is trustworthy), otherwise the earliest.
        //
        // No absolute distance threshold on the jump itself: the caller
        // already verified the user is near the route, and gating on a
        // per-step distance caused fallback to step 0 when the user was
        // between steps (e.g. mid-turn), leading to immediate 300m+
        // deviation. The accuracy gate remains to avoid jumping on bad GPS.
        const INITIAL_STEP_SLACK_M: f64 = 25.0;
        const INITIAL_STEP_MIN_SPEED_MPS: f64 = 2.0;
        const INITIAL_STEP_MAX_HEADING_DELTA_DEG: f64 = 100.0;
        // When starting navigation near the actual beginning of the route
        // (matching the 50 m phone / 100 m CarPlay & Android Auto "Go" radius),
        // prefer the earliest steps near the start so a round trip or a route
        // whose later leg passes near the start never jumps straight to the
        // return leg or "Arrival".
        const START_OF_ROUTE_PROXIMITY_M: f64 = 100.0;
        const HEADING_TIEBREAK_MAX_DEVIATION_M: f64 = 50.0;
        const DEGENERATE_STEP_LEN_M: f64 = 1e-6;

        let user_point: geo::Point = location.into();
        let route_start = remaining_steps
            .first()
            .and_then(|step| step.geometry.first())
            .map(|c| geo::Point::from(*c));
        let dist_to_route_start = route_start.map(|s| Haversine.distance(user_point, s));
        let near_route_start =
            dist_to_route_start.is_some_and(|d| d <= START_OF_ROUTE_PROXIMITY_M);
        let has_degenerate_arrival = remaining_steps.len() > 1
            && remaining_steps
                .last()
                .is_some_and(|s| Haversine.length(&s.get_linestring()) < DEGENERATE_STEP_LEN_M);

        let mut cum_start_m = 0.0;
        // (step_idx, deviation_m, cumulative_start_m, ends_near_route_start)
        let mut step_candidates: Vec<(usize, f64, f64, bool)> = Vec::with_capacity(remaining_steps.len());
        for (idx, step) in remaining_steps.iter().enumerate() {
            let ls = step.get_linestring();
            let geom_len = Haversine.length(&ls);
            let step_start_m = cum_start_m;
            cum_start_m += if step.distance > 0.0 { step.distance } else { geom_len };

            // Never seed initial navigation directly onto the trailing zero-length
            // OSRM arrive step when earlier road steps exist.
            if has_degenerate_arrival && idx == remaining_steps.len() - 1 {
                continue;
            }
            let ends_near_start = route_start.is_some_and(|start_pt| {
                ls.coords()
                    .last()
                    .is_some_and(|c| Haversine.distance(geo::Point::from(*c), start_pt) <= START_OF_ROUTE_PROXIMITY_M)
            });
            if let Some(deviation) = crate::algorithms::deviation_from_line(&user_point, &ls) {
                step_candidates.push((idx, deviation, step_start_m, ends_near_start));
            }
        }

        // When the user starts near the route's actual beginning, restrict
        // candidate seeding to steps starting near the beginning of the route
        // (and exclude a final approach step returning to the start on short
        // loops). Mid-route starts (> 100 m from route start) search all steps.
        let last_non_arrival_idx = if has_degenerate_arrival {
            remaining_steps.len().saturating_sub(2)
        } else {
            remaining_steps.len().saturating_sub(1)
        };
        let active_candidates: Vec<(usize, f64)> = if let Some(d_start) = dist_to_route_start {
            if d_start <= START_OF_ROUTE_PROXIMITY_M {
                let start_window_m = d_start + INITIAL_STEP_SLACK_M;
                let early: Vec<(usize, f64)> = step_candidates
                    .iter()
                    .filter(|&&(idx, _, start_m, ends_near_start)| {
                        start_m <= start_window_m
                            && !(idx > 0 && idx == last_non_arrival_idx && ends_near_start)
                    })
                    .map(|&(idx, d, _, _)| (idx, d))
                    .collect();
                if early.iter().any(|&(_, d)| d <= START_OF_ROUTE_PROXIMITY_M) {
                    early
                } else {
                    step_candidates.iter().map(|&(idx, d, _, _)| (idx, d)).collect()
                }
            } else {
                step_candidates.iter().map(|&(idx, d, _, _)| (idx, d)).collect()
            }
        } else {
            step_candidates.iter().map(|&(idx, d, _, _)| (idx, d)).collect()
        };

        let closest_step_idx: Option<usize> = if let Some(min_deviation) = active_candidates
            .iter()
            .map(|(_, d)| *d)
            .fold(None, |acc: Option<f64>, d| {
                Some(acc.map_or(d, |m: f64| m.min(d)))
            }) {
            let plausible: Vec<usize> = active_candidates
                .iter()
                .filter(|(_, d)| *d <= min_deviation + INITIAL_STEP_SLACK_M)
                .map(|(idx, _)| *idx)
                .collect();

            let course_is_trustworthy = location.course_over_ground.is_some()
                && location.speed.map(|s| s.value).unwrap_or(0.0) >= INITIAL_STEP_MIN_SPEED_MPS
                && min_deviation <= HEADING_TIEBREAK_MAX_DEVIATION_M;

            let heading_aligned_idx = if course_is_trustworthy {
                let heading = location.course_over_ground.unwrap().degrees as f64;
                plausible
                    .iter()
                    .find(|idx| {
                        crate::algorithms::nearest_segment_bearing_deg(
                            &user_point,
                            &remaining_steps[**idx].get_linestring(),
                        )
                        .is_some_and(|bearing| {
                            let delta = ((heading - bearing + 540.0) % 360.0 - 180.0).abs();
                            delta <= INITIAL_STEP_MAX_HEADING_DELTA_DEG
                        })
                    })
                    .copied()
            } else {
                None
            };

            heading_aligned_idx.or_else(|| plausible.first().copied())
        } else {
            None
        };

        if location.horizontal_accuracy <= 20.0 {
            if let Some(idx) = closest_step_idx {
                if idx > 0 && idx < remaining_steps.len() {
                    remaining_steps.drain(0..idx);
                }
            }
        }

        // Proactive step advancement: if the user is near the end of the
        // selected step, advance past it now.  This prevents the "speed-run"
        // recursion in update_user_location from chaining through multiple
        // steps on the very first location update and landing on a step whose
        // geometry is far from the user (causing an immediate deviation).
        //
        // We use 20m, slightly above the 15m DistanceToEndOfStep threshold
        // used during navigation, so we always pre-advance past steps that
        // would immediately trigger step-advance in update_user_location.
        const NEAR_END_THRESHOLD: f64 = 20.0;
        while remaining_steps.len() > 1 {
            // Never proactively drain straight into a trailing zero-length
            // arrive step when starting near the route's actual start.
            if near_route_start
                && remaining_steps.len() == 2
                && Haversine.length(&remaining_steps[1].get_linestring()) < DEGENERATE_STEP_LEN_M
            {
                break;
            }
            let step_linestring = remaining_steps[0].get_linestring();
            // Do not drain a loop step whose start is also under the user
            // (e.g. a single-step / bird-mode round trip where start == end).
            let step_len = Haversine.length(&step_linestring);
            let near_step_start = step_linestring
                .coords()
                .next()
                .is_some_and(|c| Haversine.distance(geo::Point::from(*c), user_point) <= NEAR_END_THRESHOLD);
            if step_len > 2.0 * NEAR_END_THRESHOLD && near_step_start {
                break;
            }
            if crate::algorithms::is_within_threshold_to_end_of_linestring(
                &user_point,
                &step_linestring,
                NEAR_END_THRESHOLD,
            ) {
                remaining_steps.drain(0..1);
            } else {
                break;
            }
        }

        let initial_summary = TripSummary {
            distance_traveled: 0.0,
            snapped_distance_traveled: 0.0,
            started_at: Utc::now(),
            ended_at: None,
        };

        let Some(current_route_step) = remaining_steps.first() else {
            // Bail early; if we don't have any steps, this is a useless route
            return NavState::complete(location, initial_summary);
        };

        let current_step_linestring = current_route_step.get_linestring();
        let nearby_linestring = Self::build_nearby_linestring(&remaining_steps, 4);
        let (_, snapped_user_location) = self.snap_user_to_line(location, &nearby_linestring);
        let current_step_snapped_user_location =
            snap_user_location_to_line(location, &current_step_linestring);
        let current_step_geometry_index = index_of_closest_segment_origin(
            current_step_snapped_user_location,
            &current_step_linestring,
        );

        let progress = calculate_trip_progress(
            &current_step_snapped_user_location.into(),
            &current_step_linestring,
            &remaining_steps,
        );

        let visual_instruction = current_route_step
            .get_active_visual_instruction(progress.distance_to_next_maneuver)
            .cloned();
        let spoken_instruction = current_route_step
            .get_current_spoken_instruction(progress.distance_to_next_maneuver)
            .cloned();

        let annotation_json = current_step_geometry_index
            .and_then(|index| current_route_step.get_annotation_at_current_index(index));

        let initial_trip_state = TripState::Navigating {
            current_step_geometry_index,
            user_location: location,
            snapped_user_location,
            remaining_steps,
            // Skip the first waypoint, as it is the current one
            remaining_waypoints: self.route.waypoints.iter().skip(1).cloned().collect(),
            progress,
            summary: initial_summary,
            deviation: RouteDeviation::NoDeviation,
            visual_instruction,
            spoken_instruction,
            annotation_json,
        };

        let deviation = self
            .config
            .route_deviation_tracking
            .check_route_deviation(&self.route, &initial_trip_state);

        let trip_state = if let TripState::Navigating {
            current_step_geometry_index,
            user_location,
            snapped_user_location,
            remaining_steps,
            remaining_waypoints,
            progress,
            summary,
            visual_instruction,
            spoken_instruction,
            annotation_json,
            ..
        } = initial_trip_state
        {
            TripState::Navigating {
                current_step_geometry_index,
                user_location,
                snapped_user_location,
                remaining_steps,
                remaining_waypoints,
                progress,
                summary,
                deviation, // Use the newly calculated deviation
                visual_instruction,
                spoken_instruction,
                annotation_json,
            }
        } else {
            unreachable!("initial_trip_state should always be Navigating variant")
        };

        let next_advance = Arc::clone(&self.config.step_advance_condition);
        NavState::new(trip_state, next_advance)
    }

    /// Advances navigation to the next step (or finishes the route).
    ///
    /// Depending on the advancement strategy, this may be automatic.
    /// For other cases, it is desirable to advance to the next step manually (ex: walking in an
    /// urban tunnel). We leave this decision to the app developer and provide this as a convenience.
    ///
    /// This method takes the intermediate state (e.g., from `update_user_location`) and advances if necessary,
    /// and does not handle anything like snapping.
    fn advance_to_next_step(&self, state: NavState) -> NavState {
        match state.trip_state() {
            TripState::Navigating {
                user_location,
                ref remaining_steps,
                ref remaining_waypoints,
                deviation,
                summary,
                ..
            } => {
                let update = advance_step(remaining_steps);
                match update {
                    StepAdvanceStatus::Advanced { step: current_step } => {
                        // Trim the remaining waypoints if needed.
                        let waypoints_result = self.get_new_waypoints(
                            &state.trip_state(),
                            WaypointCheckEvent::StepAdvanced(current_step.clone()),
                        );
                        let remaining_waypoints = match waypoints_result {
                            WaypointAdvanceResult::Unchanged => remaining_waypoints.clone(),
                            WaypointAdvanceResult::Changed(new_waypoints) => new_waypoints,
                        };

                        // Apply the updates
                        let mut remaining_steps = remaining_steps.clone();
                        remaining_steps.remove(0);

                        // Create a new trip state with the updated current_step
                        // and remaining_steps
                        let trip_state = self.create_intermediate_trip_state(
                            state.trip_state(),
                            user_location,
                            current_step,
                            remaining_steps,
                            remaining_waypoints,
                            deviation,
                        );

                        NavState::new(trip_state, state.step_advance_condition())
                    }
                    StepAdvanceStatus::EndOfRoute => NavState::complete(user_location, summary),
                }
            }
            // Pass through
            TripState::Idle { .. } | TripState::Complete { .. } => state.clone(),
        }
    }

    /// Updates the user's current location and updates the navigation state accordingly.
    ///
    /// # Panics
    ///
    /// If there is no current step ([`TripState::Navigating`] has an empty `remainingSteps` value),
    /// this function will panic.
    fn update_user_location(&self, location: UserLocation, state: NavState) -> NavState {
        match state.trip_state() {
            TripState::Navigating {
                remaining_steps,
                ref remaining_waypoints,
                summary,
                ..
            } => {
                // Remaining steps is empty, the route is finished.
                let Some(current_step) = remaining_steps.first().cloned() else {
                    return NavState::complete(location, summary);
                };

                // Trim the remaining waypoints if needed.
                let waypoints_result = self
                    .get_new_waypoints(&state.trip_state(), WaypointCheckEvent::LocationUpdated);
                let remaining_waypoints = match waypoints_result {
                    WaypointAdvanceResult::Unchanged => remaining_waypoints.clone(),
                    WaypointAdvanceResult::Changed(new_waypoints) => new_waypoints,
                };

                let is_arriving = remaining_steps.len() <= 2;
                // Guard a single-step loop (e.g. a 2-step bird-mode round trip where
                // step 0 starts and ends at the origin): before the rider has moved
                // along the loop, `DistanceToEndOfStepCondition` would otherwise see
                // 0 m to the loop's endpoint and jump straight to Arrival on tick 1.
                let at_start_of_loop_step = is_arriving
                    && remaining_steps.len() == 2
                    && summary.distance_traveled < 20.0
                    && {
                        let ls = current_step.get_linestring();
                        let len = Haversine.length(&ls);
                        let user_pt: geo::Point = location.into();
                        len > 40.0
                            && ls.coords().next().is_some_and(|c| {
                                Haversine.distance(geo::Point::from(*c), user_pt) <= 20.0
                            })
                    };

                // Build the intermediate state for THIS location first
                // (carrying the previous deviation as a placeholder), then
                // evaluate deviation against it — so the verdict reflects the
                // fix being processed, not the previous one. The old order
                // checked deviation against the incoming (previous) state,
                // lagging every transition by one tick: the first update
                // after leaving the route still reported NoDeviation, and the
                // first update after rejoining still reported OffRoute. The
                // step-advance gate below (`calculate_while_off_route`) reads
                // the same value, so it lagged identically.
                let previous_deviation = state
                    .trip_state()
                    .deviation()
                    .unwrap_or(RouteDeviation::NoDeviation);
                let intermediate_trip_state = self.create_intermediate_trip_state(
                    state.trip_state(),
                    location,
                    current_step,
                    remaining_steps,
                    remaining_waypoints,
                    previous_deviation,
                );

                let deviation = self
                    .config
                    .route_deviation_tracking
                    .check_route_deviation(&self.route, &intermediate_trip_state);
                let intermediate_trip_state = intermediate_trip_state.with_deviation(deviation);

                // Get the step advance condition result.
                let step_advance_result = if at_start_of_loop_step {
                    StepAdvanceResult::continue_with_state(state.step_advance_condition())
                } else if is_arriving {
                    self.config
                        .arrival_step_advance_condition
                        .should_advance_step(intermediate_trip_state.clone())
                } else {
                    state
                        .step_advance_condition()
                        .should_advance_step(intermediate_trip_state.clone())
                };

                let should_advance = step_advance_result.should_advance();
                let intermediate_nav_state =
                    NavState::new(intermediate_trip_state, step_advance_result.next_iteration);

                if should_advance {
                    // Advance to the next step
                    let updated_state = self.advance_to_next_step(intermediate_nav_state.clone());

                    return if is_arriving {
                        updated_state
                    } else {
                        // Guard: before recursing ("speed run"), check if the user is
                        // actually near the NEW step's polyline.  If they're farther
                        // than the deviation threshold, the advance was wrong (e.g.
                        // DistanceFromStepCondition fired because the user is >15 m
                        // perpendicular to the current step, but the next step is an
                        // offramp 300 m away).  In that case, reject the advance and
                        // stay on the current step.
                        if let Some(max_dev) = self
                            .config
                            .route_deviation_tracking
                            .max_deviation_distance()
                        {
                            if let Some(new_step) = updated_state.trip_state().current_step() {
                                let new_step_ls = new_step.get_linestring();
                                let user_point = geo::Point::from(location);
                                if let Some(dist) = crate::algorithms::deviation_from_line(
                                    &user_point,
                                    &new_step_ls,
                                ) {
                                    if dist > max_dev {
                                        crate::debug_eprintln!(
                                            "[NavController] speed-run BLOCKED: user is {:.1}m from new step polyline (threshold {:.1}m), staying on current step",
                                            dist,
                                            max_dev
                                        );
                                        return intermediate_nav_state;
                                    }
                                }
                            }
                        }
                        // User is close enough to the new step — recurse.
                        self.update_user_location(location, updated_state)
                    };
                }

                intermediate_nav_state
            }
            // Pass through
            TripState::Idle { .. } | TripState::Complete { .. } => state.clone(),
        }
    }
}

// Shared functionality for the navigation controller that is not exported by `UniFFI`.
impl NavigationController {
    /// Create an intermediate trip state with updated values,
    /// but does _not_ advance to the next step or handle arrival.
    ///
    /// Parameters:
    /// - `trip_state`: The existing/last trip state.
    /// - `location`: The user's current location.
    /// - `current_step`: The current route step.
    /// - `remaining_steps`: The remaining route steps.
    /// - `remaining_waypoints`: The remaining waypoints.
    ///
    /// Returns:
    /// - `TripState`: The intermediate trip state.
    fn create_intermediate_trip_state(
        &self,
        trip_state: TripState,
        current_user_location: UserLocation,
        current_step: RouteStep,
        remaining_steps: Vec<RouteStep>,
        remaining_waypoints: Vec<Waypoint>,
        deviation: RouteDeviation,
    ) -> TripState {
        match trip_state {
            TripState::Navigating {
                user_location: previous_user_location,
                snapped_user_location: previous_snapped_user_location,
                summary: previous_summary,
                ..
            } => {
                let current_step_linestring = current_step.get_linestring();
                let nearby_linestring = Self::build_nearby_linestring(&remaining_steps, 4);

                // Keep the displayed puck and snapped course aligned to a short forward route
                // window, while step-relative data stays anchored to the current step geometry.
                let (_, snapped_user_location) =
                    self.snap_user_to_line(current_user_location, &nearby_linestring);
                let current_step_snapped_user_location =
                    snap_user_location_to_line(current_user_location, &current_step_linestring);
                let current_step_geometry_index = index_of_closest_segment_origin(
                    current_step_snapped_user_location,
                    &current_step_linestring,
                );

                // Update trip summary with accumulated distance
                let updated_summary = previous_summary.update(
                    &previous_user_location,
                    &current_user_location,
                    &previous_snapped_user_location,
                    &snapped_user_location,
                );

                let progress = calculate_trip_progress(
                    &current_step_snapped_user_location.into(),
                    &current_step_linestring,
                    &remaining_steps,
                );

                let visual_instruction = current_step
                    .get_active_visual_instruction(progress.distance_to_next_maneuver)
                    .cloned();
                let spoken_instruction = current_step
                    .get_current_spoken_instruction(progress.distance_to_next_maneuver)
                    .cloned();
                let annotation_json = current_step_geometry_index
                    .and_then(|index| current_step.get_annotation_at_current_index(index));

                TripState::Navigating {
                    current_step_geometry_index,
                    user_location: current_user_location,
                    snapped_user_location,
                    remaining_steps,
                    remaining_waypoints,
                    progress,
                    summary: updated_summary,
                    deviation,
                    visual_instruction,
                    spoken_instruction,
                    annotation_json,
                }
            }
            // Pass through
            TripState::Idle { .. } | TripState::Complete { .. } => trip_state,
        }
    }

    /// Snaps the user's location to the route line and updates the user's course if necessary.
    ///
    /// This bundles all work related to snapping the user's location to the route line and is not intended to be exported.
    ///
    /// Returns the index of the closest segment origin to the snapped user location as well as the snapped user location.
    fn snap_user_to_line(
        &self,
        location: UserLocation,
        line: &LineString,
    ) -> (Option<u64>, UserLocation) {
        // Snap the user's latitude and longitude to the line.
        let snapped_user_location = snap_user_location_to_line(location, line);

        // Get the index of the closest segment origin to the snapped user location.
        let current_step_geometry_index =
            index_of_closest_segment_origin(snapped_user_location, line);

        // Snap the user's course to the line if the configuration specifies it.
        let snapped_with_course: UserLocation = match &self.config.snapped_location_course_filtering
        {
            models::CourseFiltering::SnapToRoute => {
                apply_snapped_course(snapped_user_location, current_step_geometry_index, line)
            }
            models::CourseFiltering::Raw => snapped_user_location,
        };

        (current_step_geometry_index, snapped_with_course)
    }

    /// Builds a LineString from the first `max_steps` remaining steps.
    ///
    /// A short forward-looking window keeps the puck moving smoothly across
    /// step boundaries without scanning or snapping against the full route.
    fn build_nearby_linestring(remaining_steps: &[RouteStep], max_steps: usize) -> LineString {
        let mut coords: Vec<Coord> = Vec::new();
        let steps_to_use = remaining_steps.len().min(max_steps);

        for step in &remaining_steps[..steps_to_use] {
            let step_linestring = step.get_linestring();
            for (index, coord) in step_linestring.coords().enumerate() {
                if index == 0 {
                    if let Some(last_coord) = coords.last() {
                        if *last_coord == *coord {
                            continue;
                        }
                    }
                }

                coords.push(*coord);
            }
        }

        LineString::new(coords)
    }

    /// Process waypoint advance
    fn get_new_waypoints(
        &self,
        state: &TripState,
        event: WaypointCheckEvent,
    ) -> WaypointAdvanceResult {
        let checker = WaypointAdvanceChecker {
            mode: self.config.waypoint_advance,
        };
        checker.get_new_waypoints(state, event)
    }
}

/// JavaScript wrapper for `NavigationController`.
/// This wrapper is required because `NavigationController` cannot be directly converted to a JavaScript object
/// and requires serialization/deserialization of its methods' inputs and outputs.
#[cfg(feature = "wasm-bindgen")]
#[wasm_bindgen(js_name = NavigationController)]
pub struct JsNavigationController(Arc<dyn Navigator>);

#[cfg(feature = "wasm-bindgen")]
#[wasm_bindgen(js_class = NavigationController)]
impl JsNavigationController {
    #[wasm_bindgen(constructor)]
    pub fn new(
        route: JsValue,
        config: JsValue,
        should_record: JsValue,
    ) -> Result<JsNavigationController, JsValue> {
        let route: Route = serde_wasm_bindgen::from_value(route)?;
        let config: SerializableNavigationControllerConfig =
            serde_wasm_bindgen::from_value(config)?;
        let should_record: bool = serde_wasm_bindgen::from_value(should_record)?;

        Ok(JsNavigationController(create_navigator(
            route,
            config.into(),
            should_record,
        )))
    }

    #[wasm_bindgen(js_name = getInitialState)]
    pub fn get_initial_state(&self, location: JsValue) -> Result<JsValue, JsValue> {
        let location: UserLocation = serde_wasm_bindgen::from_value(location)?;
        let nav_state = self.0.get_initial_state(location);
        let result: SerializableNavState = nav_state.into();

        serde_wasm_bindgen::to_value(&result).map_err(|e| JsValue::from_str(&format!("{:?}", e)))
    }

    #[wasm_bindgen(js_name = advanceToNextStep)]
    pub fn advance_to_next_step(&self, state: JsValue) -> Result<JsValue, JsValue> {
        let state: SerializableNavState = serde_wasm_bindgen::from_value(state)?;
        let new_state = self.0.advance_to_next_step(state.into());

        serde_wasm_bindgen::to_value(&SerializableNavState::from(new_state))
            .map_err(|e| JsValue::from_str(&format!("{:?}", e)))
    }

    #[wasm_bindgen(js_name = updateUserLocation)]
    pub fn update_user_location(
        &self,
        location: JsValue,
        state: JsValue,
    ) -> Result<JsValue, JsValue> {
        let location: UserLocation = serde_wasm_bindgen::from_value(location)?;
        let state: SerializableNavState = serde_wasm_bindgen::from_value(state)?;
        let new_state = self.0.update_user_location(location, state.into());

        serde_wasm_bindgen::to_value(&SerializableNavState::from(new_state))
            .map_err(|e| JsValue::from_str(&format!("{:?}", e)))
    }
}

#[cfg(test)]
mod tests {
    use super::step_advance::StepAdvanceCondition;
    use super::*;
    use crate::deviation_detection::RouteDeviation;
    use crate::navigation_controller::step_advance::conditions::{
        DistanceEntryAndExitCondition, DistanceToEndOfStepCondition,
    };
    use crate::navigation_controller::test_helpers::{
        get_test_navigation_controller_config, nav_controller_insta_settings,
    };
    use crate::routing_adapters::osrm::models::OsrmWaypointProperties;
    use crate::simulation::{
        LocationBias, advance_location_simulation, location_simulation_from_route,
    };
    use crate::test_utils::{TestRoute, redact_properties};
    use std::sync::Arc;

    fn test_full_route_state_snapshot(
        route: Route,
        step_advance_condition: Arc<dyn StepAdvanceCondition>,
        should_record: bool,
    ) -> (Arc<dyn Navigator>, Vec<NavState>) {
        let mut simulation_state =
            location_simulation_from_route(&route, Some(10.0), LocationBias::None)
                .expect("Unable to create simulation");

        let controller = create_navigator(
            route,
            get_test_navigation_controller_config(step_advance_condition),
            should_record,
        );

        let mut state = controller.get_initial_state(simulation_state.current_location);
        let mut states = vec![state.clone()];
        loop {
            let new_simulation_state = advance_location_simulation(&simulation_state);
            let new_state =
                controller.update_user_location(new_simulation_state.current_location, state);

            match new_state.trip_state() {
                TripState::Idle { .. } => {}
                TripState::Navigating {
                    current_step_geometry_index,
                    ref remaining_steps,
                    ref deviation,
                    ..
                } => {
                    if let Some(index) = current_step_geometry_index {
                        let geom_length = remaining_steps[0].geometry.len() as u64;
                        // Regression test that the geometry index is valid
                        assert!(
                            index < geom_length,
                            "index = {index}, geom_length = {geom_length}"
                        );
                    }

                    // Regression test that we are never marked as off the route.
                    // We used to encounter this with relative step advance on self-intersecting
                    // routes, for example.
                    assert_eq!(deviation, &RouteDeviation::NoDeviation);
                }
                TripState::Complete { .. } => {
                    states.push(new_state);
                    break;
                }
            }

            simulation_state = new_simulation_state;
            state = new_state.clone();
            states.push(new_state);
        }

        (controller, states)
    }

    // Full simulations for several routes with different settings

    #[test]
    fn test_extended_exact_distance() {
        nav_controller_insta_settings().bind(|| {
            let (_, states) = test_full_route_state_snapshot(
                TestRoute::ValhallaExtended.first_route(),
                Arc::new(DistanceToEndOfStepCondition {
                    distance: 0,
                    minimum_horizontal_accuracy: 0,
                }),
                false,
            );
            insta::assert_yaml_snapshot!(states
                .into_iter()
                .map(|state| state.trip_state())
                .collect::<Vec<_>>(), {
                    ".**.remaining_waypoints[].properties" => insta::dynamic_redaction(redact_properties::<OsrmWaypointProperties>),
                });
        });
    }

    #[test]
    fn test_extended_relative_linestring() {
        nav_controller_insta_settings().bind(|| {
            let (_, states) = test_full_route_state_snapshot(
                TestRoute::ValhallaExtended.first_route(),
                Arc::new(DistanceEntryAndExitCondition::exact()),
                false,
            );
            insta::assert_yaml_snapshot!(states
                .into_iter()
                .map(|state| state.trip_state())
                .collect::<Vec<_>>(), {
                    ".**.remaining_waypoints[].properties" => insta::dynamic_redaction(redact_properties::<OsrmWaypointProperties>),
                });
        });
    }

    #[test]
    fn test_self_intersecting_exact_distance() {
        nav_controller_insta_settings().bind(|| {
            let (_, states) = test_full_route_state_snapshot(
                TestRoute::ValhallaSelfIntersecting.first_route(),
                Arc::new(DistanceToEndOfStepCondition {
                    distance: 0,
                    minimum_horizontal_accuracy: 0,
                }),
                false,
            );
            insta::assert_yaml_snapshot!(states
                .into_iter()
                .map(|state| state.trip_state())
                .collect::<Vec<_>>(), {
                    ".**.remaining_waypoints[].properties" => insta::dynamic_redaction(redact_properties::<OsrmWaypointProperties>),
                });
        });
    }

    #[test]
    fn test_self_intersecting_relative_linestring() {
        nav_controller_insta_settings().bind(|| {
            let (_, states) = test_full_route_state_snapshot(
                TestRoute::ValhallaSelfIntersecting.first_route(),
                Arc::new(DistanceEntryAndExitCondition::exact()),
                false,
            );
            insta::assert_yaml_snapshot!(states
                .into_iter()
                .map(|state| state.trip_state())
                .collect::<Vec<_>>(), {
                    ".**.remaining_waypoints[].properties" => insta::dynamic_redaction(redact_properties::<OsrmWaypointProperties>),
                });
        });
    }

    #[test]
    fn test_self_intersecting_relative_linestring_min_line_distance() {
        nav_controller_insta_settings().bind(|| {
            let (_, states) = test_full_route_state_snapshot(
                TestRoute::ValhallaSelfIntersecting.first_route(),
                Arc::new(DistanceToEndOfStepCondition {
                    distance: 0,
                    minimum_horizontal_accuracy: 0,
                }),
                false,
            );
            insta::assert_yaml_snapshot!(states
                .into_iter()
                .map(|state| state.trip_state())
                .collect::<Vec<_>>(), {
                    ".**.remaining_waypoints[].properties" => insta::dynamic_redaction(redact_properties::<OsrmWaypointProperties>),
                });
        });
    }

    #[test]
    fn test_roundabout_exact_distance() {
        nav_controller_insta_settings().bind(|| {
            let (_, states) = test_full_route_state_snapshot(
                TestRoute::ValhallaWithRoundabouts.first_route(),
                Arc::new(DistanceToEndOfStepCondition {
                    distance: 0,
                    minimum_horizontal_accuracy: 0,
                }),
                false,
            );
            insta::assert_yaml_snapshot!(states
                .into_iter()
                .map(|state| state.trip_state())
                .collect::<Vec<_>>(), {
                    ".**.remaining_waypoints[].properties" => insta::dynamic_redaction(redact_properties::<OsrmWaypointProperties>),
                });
        });
    }

    // ── Deviation timing + initial-step seeding regressions ─────────────

    use crate::deviation_detection::RouteDeviationTracking;
    use crate::models::{CourseOverGround, GeographicCoordinate, Speed};
    use crate::navigation_controller::models::{CourseFiltering, WaypointAdvanceMode};
    use crate::navigation_controller::test_helpers::{gen_dummy_route_step, gen_route_from_steps};
    use std::time::SystemTime;

    fn test_location(
        lng: f64,
        lat: f64,
        course_deg: Option<u16>,
        speed_mps: Option<f64>,
    ) -> UserLocation {
        UserLocation {
            coordinates: GeographicCoordinate { lng, lat },
            horizontal_accuracy: 5.0,
            course_over_ground: course_deg.map(|degrees| CourseOverGround {
                degrees,
                accuracy: None,
            }),
            timestamp: SystemTime::now(),
            speed: speed_mps.map(|value| Speed {
                value,
                accuracy: None,
            }),
            altitude: None,
            vertical_accuracy: None,
        }
    }

    fn simple_config(tracking: RouteDeviationTracking) -> NavigationControllerConfig {
        NavigationControllerConfig {
            waypoint_advance: WaypointAdvanceMode::WaypointWithinRange(100.0),
            route_deviation_tracking: tracking,
            snapped_location_course_filtering: CourseFiltering::Raw,
            step_advance_condition: Arc::new(DistanceToEndOfStepCondition {
                distance: 15,
                minimum_horizontal_accuracy: 25,
            }),
            arrival_step_advance_condition: Arc::new(DistanceToEndOfStepCondition {
                distance: 15,
                minimum_horizontal_accuracy: 25,
            }),
        }
    }

    /// The deviation on each emitted state must reflect the location update
    /// being processed, not the previous one. The old evaluation order lagged
    /// every transition by one tick in both directions.
    #[test]
    fn deviation_reflects_current_fix_not_previous() {
        let step = gen_dummy_route_step(0.0, 0.0, 0.02, 0.0);
        let route = gen_route_from_steps(vec![step]);
        let controller = NavigationController::new(
            route,
            simple_config(RouteDeviationTracking::StaticThreshold {
                minimum_horizontal_accuracy: 50,
                max_acceptable_deviation: 50.0,
            }),
        );

        let state = controller.get_initial_state(test_location(0.001, 0.0, None, None));
        assert_eq!(
            state.trip_state().deviation(),
            Some(RouteDeviation::NoDeviation)
        );

        // ~220 m north of the line: the VERY FIRST update off the route must
        // already report OffRoute.
        let off_state =
            controller.update_user_location(test_location(0.0012, 0.002, None, None), state);
        match off_state.trip_state().deviation() {
            Some(RouteDeviation::OffRoute {
                deviation_from_route_line,
            }) => {
                assert!(
                    deviation_from_route_line > 50.0,
                    "expected a real distance, got {deviation_from_route_line:.1}"
                );
            }
            other => panic!("expected OffRoute on the first off-route fix, got {other:?}"),
        }

        // Back on the line: the very first update after rejoining must
        // already report NoDeviation.
        let back_state =
            controller.update_user_location(test_location(0.0014, 0.0, None, None), off_state);
        assert_eq!(
            back_state.trip_state().deviation(),
            Some(RouteDeviation::NoDeviation)
        );
    }

    /// Starting (or swapping a route in place) between the anti-parallel legs
    /// of an out-and-back must seed onto the leg matching the user's travel
    /// direction — not whichever leg is marginally closer.
    #[test]
    fn initial_state_seeding_is_direction_aware_on_overlapping_legs() {
        let step_out = gen_dummy_route_step(0.0, 0.0, 0.01, 0.0);
        let step_back = gen_dummy_route_step(0.01, 0.00018, 0.0, 0.00018);
        let route = gen_route_from_steps(vec![step_out, step_back]);
        let controller =
            NavigationController::new(route, simple_config(RouteDeviationTracking::None));

        let remaining_count = |state: &NavState| match state.trip_state() {
            TripState::Navigating {
                remaining_steps, ..
            } => remaining_steps.len(),
            other => panic!("expected Navigating, got {other:?}"),
        };

        // Heading west between the legs → the westbound return leg.
        let west =
            controller.get_initial_state(test_location(0.005, 0.00009, Some(270), Some(10.0)));
        assert_eq!(
            remaining_count(&west),
            1,
            "westbound course should seed the return leg"
        );

        // Heading east → the eastbound outbound leg (both steps remain).
        let east =
            controller.get_initial_state(test_location(0.005, 0.00009, Some(90), Some(10.0)));
        assert_eq!(
            remaining_count(&east),
            2,
            "eastbound course should seed the outbound leg"
        );

        // No trustworthy course → the earliest plausible leg.
        let unknown = controller.get_initial_state(test_location(0.005, 0.00009, None, None));
        assert_eq!(
            remaining_count(&unknown),
            2,
            "no course should fall back to the earliest leg"
        );
    }

    #[test]
    fn nearest_segment_bearing_ignores_degenerate_zero_length_arrive_step() {
        let dest = Coord { x: 0.0, y: 0.0 };
        let arrive_line = LineString::new(vec![dest, dest]);
        assert_eq!(
            crate::algorithms::nearest_segment_bearing_deg(&geo::Point::from(dest), &arrive_line),
            None,
            "zero-length arrive segment must not report phantom 0.0° North bearing"
        );
    }

    #[test]
    fn round_trip_start_always_seeds_step_zero_not_arrival() {
        // Rectangular ~4 km round trip starting & ending at (0.0, 0.0), plus
        // OSRM's degenerate zero-length final arrive step at (0.0, 0.0).
        // Step 0 departs South (180°), step 1 goes East, step 2 goes North,
        // step 3 returns West to (0.0, 0.0), step 4 is degenerate arrive [0,0 -> 0,0].
        let step0 = gen_dummy_route_step(0.0, 0.0, 0.0, -0.01);
        let step1 = gen_dummy_route_step(0.0, -0.01, 0.01, -0.01);
        let step2 = gen_dummy_route_step(0.01, -0.01, 0.01, 0.0);
        let step3_return = gen_dummy_route_step(0.01, 0.0, 0.0, 0.0);
        let step4_arrive = gen_dummy_route_step(0.0, 0.0, 0.0, 0.0);
        let route = gen_route_from_steps(vec![step0, step1, step2, step3_return, step4_arrive]);
        let controller =
            NavigationController::new(route, simple_config(RouteDeviationTracking::None));

        let remaining_count = |state: &NavState| match state.trip_state() {
            TripState::Navigating {
                remaining_steps, ..
            } => remaining_steps.len(),
            other => panic!("expected Navigating, got {other:?}"),
        };

        // 1. Stationary right at start.
        let at_start = controller.get_initial_state(test_location(0.0, 0.0, None, None));
        assert_eq!(remaining_count(&at_start), 5, "stationary at start -> step 0");

        // 2. Stationary 35 m East along the return leg (only ~0 m from step3_return,
        //    ~35 m from step0 — outside the 25 m slack!). Must STILL pick step 0.
        let on_return_side =
            controller.get_initial_state(test_location(0.00032, 0.0, None, None));
        assert_eq!(
            remaining_count(&on_return_side),
            5,
            "35 m from start on return leg -> must still seed step 0, not Arrival"
        );

        // 3. Moving West (270°, matching return leg!) at 5 m/s near start.
        let moving_return_heading =
            controller.get_initial_state(test_location(0.00005, 0.0, Some(270), Some(5.0)));
        assert_eq!(
            remaining_count(&moving_return_heading),
            5,
            "moving along return heading near start -> must still seed step 0"
        );

        // 4. Moving North (0°, opposite step 0's South bearing, matching old phantom
        //    0° bearing on degenerate arrive step!) at 5 m/s at start.
        let moving_north =
            controller.get_initial_state(test_location(0.0, 0.0, Some(0), Some(5.0)));
        assert_eq!(
            remaining_count(&moving_north),
            5,
            "moving North at start must never seed degenerate arrive step"
        );

        // 5. Mid-route join (at midpoint of step 2, >1 km from start) still seeds step 2.
        let mid_route =
            controller.get_initial_state(test_location(0.01, -0.005, Some(0), Some(10.0)));
        assert_eq!(
            remaining_count(&mid_route),
            3,
            "mid-route start far from route origin should still seed step 2"
        );
    }

    #[test]
    fn route_passing_near_start_seeds_step_zero_when_starting_at_origin() {
        // Step 0 departs North from (0, 0); step 2 passes right over (0.00025, 0) (~28 m
        // east of origin) heading East; step 3 continues far away.
        let step0 = gen_dummy_route_step(0.0, 0.0, 0.0, 0.01);
        let step1 = gen_dummy_route_step(0.0, 0.01, 0.00025, 0.0);
        let step2_nearby = gen_dummy_route_step(0.00025, 0.0, 0.01, 0.0);
        let step3_arrive = gen_dummy_route_step(0.01, 0.0, 0.01, 0.0);
        let route = gen_route_from_steps(vec![step0, step1, step2_nearby, step3_arrive]);
        let controller =
            NavigationController::new(route, simple_config(RouteDeviationTracking::None));

        // User is 30 m east of start (closer to step2_nearby than step0) and moving East.
        let state =
            controller.get_initial_state(test_location(0.00027, 0.0, Some(90), Some(4.0)));
        match state.trip_state() {
            TripState::Navigating {
                remaining_steps, ..
            } => assert_eq!(
                remaining_steps.len(),
                4,
                "starting near route origin must pick step 0, not a later crossing leg"
            ),
            other => panic!("expected Navigating, got {other:?}"),
        }
    }

    #[test]
    fn single_step_loop_does_not_proactively_drain_into_arrival() {
        // Single loop step starting and ending at (0, 0), followed by degenerate arrive.
        let mut loop_step = gen_dummy_route_step(0.0, 0.0, 0.0, 0.0);
        loop_step.geometry = vec![
            GeographicCoordinate { lng: 0.0, lat: 0.0 },
            GeographicCoordinate { lng: 0.0, lat: 0.01 },
            GeographicCoordinate { lng: 0.01, lat: 0.01 },
            GeographicCoordinate { lng: 0.0, lat: 0.0 },
        ];
        loop_step.distance = 3500.0;
        let arrive = gen_dummy_route_step(0.0, 0.0, 0.0, 0.0);
        let route = gen_route_from_steps(vec![loop_step, arrive]);
        let controller =
            NavigationController::new(route, simple_config(RouteDeviationTracking::None));

        let state = controller.get_initial_state(test_location(0.0, 0.0, None, None));
        match state.trip_state() {
            TripState::Navigating {
                remaining_steps, ..
            } => assert_eq!(
                remaining_steps.len(),
                2,
                "single-step loop at start must stay on step 0, not drain to Arrival"
            ),
            other => panic!("expected Navigating, got {other:?}"),
        }

        // Android immediately replays the starting fix into update_user_location:
        // must still stay on step 0 rather than immediately advancing to Arrival.
        let after_first_fix =
            controller.update_user_location(test_location(0.0, 0.0, None, None), state);
        match after_first_fix.trip_state() {
            TripState::Navigating {
                remaining_steps, ..
            } => assert_eq!(
                remaining_steps.len(),
                2,
                "first location replay at start of single-step loop must not advance to Arrival"
            ),
            other => panic!("expected Navigating, got {other:?}"),
        }
    }
}
