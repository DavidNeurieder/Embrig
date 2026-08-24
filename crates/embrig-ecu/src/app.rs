//! The application-loop lifecycle.
//!
//! There is no scheduler here — scheduling semantics (RTOS tasks, interrupts,
//! priorities) get complicated fast and belong to the platform. Instead an
//! application is a plain object the platform ticks:
//!
//! ```text
//! loop {
//!     app.tick();   // platform decides when: sim step, RTOS task, main loop…
//! }
//! ```
//!
//! Inside `tick` the application pulls its inputs from its own [`CanBus`],
//! reads time from its own [`Clock`] and pushes its outputs back onto the
//! bus. That is the whole contract.

use crate::can::CanBus;
use crate::clock::Clock;

/// An ECU application that a platform can run.
///
/// Implementations keep all state in `self` and do all I/O through the bus
/// and clock they own. Keeping both behind accessor methods lets generic
/// platforms ([`SilNode`](crate::SilNode)) drive the application without
/// knowing anything about its domain.
///
/// Applications must be `Send` because Embrig may run nodes on its
/// simulation/SIL worker threads.
pub trait EcuApp: Send {
    /// The bus implementation this application runs against.
    type Bus: CanBus;
    /// The clock implementation this application runs against.
    type Clock: Clock;

    /// Access the application's bus.
    fn bus(&mut self) -> &mut Self::Bus;

    /// Access the application's clock.
    fn clock(&mut self) -> &mut Self::Clock;

    /// Run one application cycle: receive inputs, advance state, emit outputs.
    fn tick(&mut self);
}
