//! The CAN abstraction: the most important seam between application and
//! platform.
//!
//! Applications depend on the [`CanBus`] *trait*; platforms provide
//! implementations. Embrig's simulated bus (via [`QueuedBus`] +
//! [`SilNode`](crate::SilNode)) is one implementation, a Linux SocketCAN
//! driver or an MCU CAN peripheral would be others. That is what keeps the
//! SIL story credible: Embrig is one platform supported by the abstraction,
//! not the abstraction itself.

use std::collections::VecDeque;
use std::fmt;

use embrig_core::frame::CanFrame;

/// Error returned when a frame cannot be placed on the bus.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum BusError {
    /// The payload exceeds the 8-byte classic-CAN limit.
    ///
    /// Reserved mainly for hardware adapters; queued implementations always
    /// carry whatever [`CanFrame`] already accepted.
    DataTooLong(usize),
}

impl fmt::Display for BusError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            BusError::DataTooLong(len) => {
                write!(f, "CAN payload too long: {len} bytes (max 8)")
            }
        }
    }
}

impl std::error::Error for BusError {}

/// The bus an [`EcuApp`](crate::EcuApp) talks to.
///
/// The application owns one implementation of this trait and uses it for all
/// I/O inside [`tick`](crate::EcuApp::tick):
///
/// ```text
/// while let Some(frame) = bus.receive() { …decode input… }
/// …decide…
/// bus.send(response_frame)?;
/// ```
pub trait CanBus {
    /// Queue a frame for transmission.
    fn send(&mut self, frame: CanFrame) -> Result<(), BusError>;

    /// Pop the oldest received frame, if one is pending.
    fn receive(&mut self) -> Option<CanFrame>;
}

/// A queued in-memory bus: records everything sent, replays what was pushed.
///
/// One type, two jobs:
///
/// * **mock** in application unit tests — `push_incoming` stimulus, call
///   `tick`, inspect `sent()` — with no Embrig runner involved at all;
/// * **shim** under Embrig SIL, where [`SilNode`](crate::SilNode) feeds
///   received virtual-bus frames in through `push_incoming` and drains
///   `drain_sent()` back onto the bus after each tick.
pub struct QueuedBus {
    incoming: VecDeque<CanFrame>,
    sent: Vec<CanFrame>,
}

impl QueuedBus {
    /// Create an empty bus.
    pub fn new() -> Self {
        Self {
            incoming: VecDeque::new(),
            sent: Vec::new(),
        }
    }

    /// Queue a frame for the application to receive on its next tick.
    pub fn push_incoming(&mut self, frame: CanFrame) {
        self.incoming.push_back(frame);
    }

    /// Everything transmitted so far, in transmission order.
    pub fn sent(&self) -> &[CanFrame] {
        &self.sent
    }

    /// Take everything transmitted so far, in transmission order.
    pub fn drain_sent(&mut self) -> Vec<CanFrame> {
        std::mem::take(&mut self.sent)
    }
}

impl Default for QueuedBus {
    fn default() -> Self {
        Self::new()
    }
}

impl CanBus for QueuedBus {
    fn send(&mut self, frame: CanFrame) -> Result<(), BusError> {
        if frame.data.len() > 8 {
            return Err(BusError::DataTooLong(frame.data.len()));
        }
        self.sent.push(frame);
        Ok(())
    }

    fn receive(&mut self) -> Option<CanFrame> {
        self.incoming.pop_front()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frame(id: u32, byte: u8) -> CanFrame {
        CanFrame::new(id, vec![byte]).unwrap()
    }

    #[test]
    fn receives_injected_frames_in_order() {
        let mut bus = QueuedBus::new();
        bus.push_incoming(frame(0x100, 1));
        bus.push_incoming(frame(0x110, 2));
        assert_eq!(bus.receive().unwrap().id, 0x100);
        assert_eq!(bus.receive().unwrap().id, 0x110);
        assert!(bus.receive().is_none());
    }

    #[test]
    fn records_sent_frames_in_order_and_drains() {
        let mut bus = QueuedBus::new();
        bus.send(frame(0x220, 1)).unwrap();
        bus.send(frame(0x220, 0)).unwrap();
        assert_eq!(bus.sent().len(), 2);
        assert_eq!(bus.sent()[0].data[0], 1);

        let drained = bus.drain_sent();
        assert_eq!(drained.len(), 2);
        assert!(bus.sent().is_empty());
        assert!(bus.drain_sent().is_empty());
    }

    #[test]
    fn carries_valid_frames_and_reports_the_error_type() {
        let mut bus = QueuedBus::new();
        assert!(bus.send(frame(0x220, 1)).is_ok());

        // The queued implementation itself cannot produce an oversized
        // payload ([`CanFrame`] enforces the limit), so exercise the error
        // type directly.
        let err = BusError::DataTooLong(9);
        assert_eq!(err.to_string(), "CAN payload too long: 9 bytes (max 8)");
    }
}
