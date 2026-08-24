//! Bridge from an [`EcuApp`] to Embrig's [`NetEcu`] simulation/SIL interface.
//!
//! [`SilNode`] is the entire "Embrig ECU adapter" from the layering diagram:
//! it feeds frames received on the virtual bus into the application's
//! [`QueuedBus`], drives the application's [`ManualClock`] with simulation
//! time, calls `tick`, and drains whatever the application transmitted back
//! onto the virtual bus. The application itself stays platform-agnostic.

use std::time::Duration;

use embrig_core::frame::CanFrame;
use embrig_core::time::Timestamp;
use embrig_core::NetEcu;

use crate::app::EcuApp;
use crate::can::QueuedBus;
use crate::clock::ManualClock;

/// Runs an [`EcuApp`] as an Embrig node (simulation attach or SIL registry).
///
/// The adapter is specialized to the queued shim pieces: it feeds frames
/// received on the virtual bus into the application's [`QueuedBus`], drives
/// its [`ManualClock`] with simulation time, calls `tick`, and drains what
/// the application transmitted back onto the virtual bus. Hardware adapters
/// would substitute their own bus/clock implementations; the application
/// stays untouched.
///
/// Frames delivered between two updates are queued and consumed by the next
/// tick; arrival time is therefore the tick's simulation time, which matches
/// how the deterministic simulator delivers messages anyway.
///
/// Test stimulus hooks (`set_signal`/`set_field`) inherit their rejecting
/// defaults: firmware is code, not config.
pub struct SilNode<A: EcuApp> {
    name: String,
    app: A,
}

impl<A: EcuApp> SilNode<A> {
    /// Wrap an application under `name`.
    pub fn new(name: impl Into<String>, app: A) -> Self {
        Self {
            name: name.into(),
            app,
        }
    }
}

impl<A> NetEcu<CanFrame> for SilNode<A>
where
    A: EcuApp<Bus = QueuedBus, Clock = ManualClock>,
{
    fn name(&self) -> &str {
        &self.name
    }

    fn on_message(&mut self, frame: &CanFrame, _time: Timestamp) {
        self.app.bus().push_incoming(frame.clone());
    }

    fn update(&mut self, time: Timestamp, out: &mut Vec<CanFrame>) {
        self.app.clock().set(Duration::from_micros(time));
        self.app.tick();
        out.extend(self.app.bus().drain_sent());
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::can::{CanBus, QueuedBus};
    use crate::clock::{Clock, ManualClock};

    /// Minimal echo application: on each tick, re-emits every received frame
    /// with its payload incremented, at most once per 10 ms.
    struct EchoApp {
        bus: QueuedBus,
        clock: ManualClock,
        next_tx_us: u64,
    }

    impl EchoApp {
        fn new() -> Self {
            Self {
                bus: QueuedBus::new(),
                clock: ManualClock::new(),
                next_tx_us: 0,
            }
        }
    }

    impl EcuApp for EchoApp {
        type Bus = QueuedBus;
        type Clock = ManualClock;

        fn bus(&mut self) -> &mut QueuedBus {
            &mut self.bus
        }

        fn clock(&mut self) -> &mut ManualClock {
            &mut self.clock
        }

        fn tick(&mut self) {
            let now = self.clock.now().as_micros() as u64;
            let mut replies = Vec::new();
            while let Some(frame) = self.bus.receive() {
                let mut data = frame.data.clone();
                data[0] += 1;
                replies.push((frame.id, data));
            }
            if now >= self.next_tx_us {
                for (id, data) in replies {
                    let _ = self.bus.send(CanFrame::new(id, data).unwrap());
                }
                self.next_tx_us = now + 10_000;
            }
        }
    }

    #[test]
    fn bridges_frames_time_and_transmissions() {
        let mut node = SilNode::new("echo", EchoApp::new());
        assert_eq!(node.name(), "echo");

        // Delivered frames queue up; nothing is emitted before a tick.
        node.on_message(&CanFrame::new(0x100, vec![1]).unwrap(), 0);
        let mut out = Vec::new();
        node.update(0, &mut out);
        assert_eq!(out.len(), 1);
        assert_eq!(out[0].id, 0x100);
        assert_eq!(out[0].data[0], 2);

        // Within the echo period no further transmission happens.
        let mut out = Vec::new();
        node.update(5_000, &mut out);
        assert!(out.is_empty());

        // After the period the app ticks again — with updated clock time.
        let mut out = Vec::new();
        node.on_message(&CanFrame::new(0x200, vec![7]).unwrap(), 10_000);
        node.update(10_000, &mut out);
        assert_eq!(out.len(), 1);
        assert_eq!(out[0].data[0], 8);

        // set_signal stays rejected for firmware nodes.
        assert!(node
            .set_signal(0x100, "x", embrig_core::SignalValue::Num(1.0))
            .is_err());
    }
}
