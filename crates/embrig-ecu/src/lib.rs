//! `embrig-ecu` — the ECU-side API.
//!
//! A deliberately small, hardware-independent interface for building the kind
//! of applications Embrig tests: a CAN abstraction, a clock and a plain
//! application-loop lifecycle.
//!
//! # Status
//!
//! This crate is intentionally tiny. It provides the hardware-facing seams an
//! embedded application needs — nothing more. It is **not** meant to grow into
//! an embedded platform or an "ECU framework": scheduling, diagnostics,
//! persistent storage, DBC-generated signal types and the like are all out of
//! scope until a concrete need proves otherwise. Application logic (state
//! machines, control laws) belongs to *your* crate, never to this one.
//!
//! # Layering
//!
//! ```text
//! ┌─────────────────────────────────────┐
//! │          ECU application            │
//! │   control logic / state machines    │
//! └──────────────────┬──────────────────┘
//!                    │  CanBus · Clock · tick()
//!          embrig-ecu (this crate)
//!                    │
//!              ECU platform
//!        ┌────────────┴────────────┐
//!        ▼                         ▼
//!    Embrig SIL                 real MCU
//! ```
//!
//! The platform decides *when* the application runs; the application only
//! implements [`EcuApp::tick`] and pulls inputs / pushes outputs through its
//! own [`CanBus`], reading time from its own [`Clock`]. It neither knows nor
//! cares which platform it is running on.
//!
//! # Testing pyramid
//!
//! ```text
//! Unit tests        → QueuedBus + ManualClock → application correctness
//! Integration tests → Embrig SIL (SilNode)    → application + network
//! HIL               → real CAN adapter        → application + hardware
//! ```
//!
//! [`QueuedBus`] doubles as the mock for the first level (no Embrig runner
//! involved) and as the shim [`SilNode`] uses to bridge an application into
//! the Embrig virtual bus for the second.
//!
//! See `firmware/reference-vcu` in the workspace for a complete — and
//! deliberately minimal — application built on this API.

mod app;
mod can;
mod clock;
mod sil;

pub use app::EcuApp;
pub use can::{BusError, CanBus, QueuedBus};
pub use clock::{Clock, ManualClock, MonotonicClock};
pub use sil::SilNode;
