//! Time abstraction: deterministic in simulation, hardware-backed elsewhere.
//!
//! ECUs constantly depend on timing (timeouts, heartbeats, transmit periods).
//! Going through the [`Clock`] trait lets the *same* application logic run on
//! deterministic simulated time under Embrig SIL and on a timer peripheral on
//! hardware:
//!
//! ```text
//! if clock.now() - last_heartbeat > TIMEOUT { enter_safe_state(); }
//! ```
//!
//! All clocks express time as a [`Duration`] since an arbitrary epoch;
//! applications should only ever compare differences.

use std::time::{Duration, Instant};

/// Source of current time for an [`EcuApp`](crate::EcuApp).
pub trait Clock {
    /// Current time.
    fn now(&self) -> Duration;
}

/// An externally driven clock: deterministic, for simulation and unit tests.
///
/// The owner sets the time ([`set`](ManualClock::set)) or advances it
/// ([`advance`](ManualClock::advance)) before each application tick. Under
/// Embrig SIL, [`SilNode`](crate::SilNode) does exactly that with the
/// simulation's integer-microsecond clock.
#[derive(Debug, Clone)]
pub struct ManualClock {
    now: Duration,
}

impl ManualClock {
    /// Create a clock stopped at zero.
    pub fn new() -> Self {
        Self {
            now: Duration::ZERO,
        }
    }

    /// Jump to an absolute time.
    pub fn set(&mut self, now: Duration) {
        self.now = now;
    }

    /// Advance by a relative amount.
    pub fn advance(&mut self, delta: Duration) {
        self.now += delta;
    }
}

impl Default for ManualClock {
    fn default() -> Self {
        Self::new()
    }
}

impl Clock for ManualClock {
    fn now(&self) -> Duration {
        self.now
    }
}

/// Real wall-clock time since construction — for host/hardware builds.
///
/// Never deterministic, so never used by SIL runs; provided so the same
/// application binary shape works outside simulation.
#[derive(Debug, Clone)]
pub struct MonotonicClock {
    start: Instant,
}

impl MonotonicClock {
    /// Create a clock whose epoch is now.
    pub fn new() -> Self {
        Self {
            start: Instant::now(),
        }
    }
}

impl Default for MonotonicClock {
    fn default() -> Self {
        Self::new()
    }
}

impl Clock for MonotonicClock {
    fn now(&self) -> Duration {
        self.start.elapsed()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn manual_clock_tracks_set_and_advance() {
        let mut clock = ManualClock::new();
        assert_eq!(clock.now(), Duration::ZERO);
        clock.set(Duration::from_millis(100));
        assert_eq!(clock.now(), Duration::from_millis(100));
        clock.advance(Duration::from_millis(50));
        assert_eq!(clock.now(), Duration::from_millis(150));
    }

    #[test]
    fn monotonic_clock_measures_elapsed_time() {
        let clock = MonotonicClock::new();
        std::thread::sleep(Duration::from_millis(2));
        assert!(clock.now() >= Duration::from_millis(2));
    }
}
