import CoreLocation
import XCTest
@testable import FerrostarCore

/// A long stop (a ferry line, a queue in a tunnel) must not end the position updates of a running trip.
final class CoreLocationProviderTests: XCTestCase {
    /// Counts the calls instead of asking the system for positions. Everything else is the real manager.
    private final class CountingLocationManager: CLLocationManager {
        private(set) var starts = 0
        private(set) var stops = 0

        /// On unless the app turns it off, as in an app on a phone. Kept here: in a test bundle, which has no
        /// `location`
        /// background mode, the real manager starts with it off and stays off.
        private var pauses = true
        override var pausesLocationUpdatesAutomatically: Bool {
            get { pauses }
            set { pauses = newValue }
        }

        override func startUpdatingLocation() { starts += 1 }
        override func stopUpdatingLocation() { stops += 1 }
        override func startUpdatingHeading() {}
        override func stopUpdatingHeading() {}
        override func requestLocation() {}
        override func requestWhenInUseAuthorization() {}
    }

    private func provider(_ manager: CountingLocationManager) -> CoreLocationProvider {
        // Background updates need the app's `location` background mode, which a test bundle does not have.
        CoreLocationProvider(
            locationManager: manager,
            activityType: .automotiveNavigation,
            allowBackgroundLocationUpdates: false
        )
    }

    func testIOSIsToldNeverToPauseTheUpdates() {
        let manager = CountingLocationManager()
        XCTAssertTrue(manager.pausesLocationUpdatesAutomatically, "what iOS does unless told")

        let provider = provider(manager)

        XCTAssertEqual(provider.activityType, .automotiveNavigation)
        XCTAssertFalse(manager.pausesLocationUpdatesAutomatically)
    }

    func testAPauseWhileATripRunsStartsTheUpdatesAgain() {
        let manager = CountingLocationManager()
        let provider = provider(manager)
        provider.startUpdating()
        XCTAssertEqual(manager.starts, 1)

        manager.delegate?.locationManagerDidPauseLocationUpdates?(manager)

        XCTAssertEqual(manager.starts, 2)
    }

    func testAPauseAfterTheTripStartsNothing() {
        let manager = CountingLocationManager()
        let provider = provider(manager)
        provider.startUpdating()
        provider.stopUpdating()
        XCTAssertEqual(manager.stops, 1)

        manager.delegate?.locationManagerDidPauseLocationUpdates?(manager)

        XCTAssertEqual(manager.starts, 1)
    }
}
