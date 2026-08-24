//! Software-in-the-loop: run the layered reference VCU (`fw-reference-vcu`)
//! against the Embrig virtual bus, driven by the exact same YAML suites used
//! for the built-in virtual ECUs.
//!
//! ## The embedded code
//!
//! The system under test is [`VcuFirmware`] from the `fw-reference-vcu`
//! crate — a tiny vehicle controller built on `embrig-ecu`, the hardware-
//! independent ECU-side API (`CanBus` + `Clock` + a plain tick loop). The
//! firmware knows nothing about Embrig: it pulls frames from its own bus and
//! pushes `MotorEnable` (0x220) responses, reading deterministic time from
//! its own clock.
//!
//! [`SilNode`] is the entire platform adapter for SIL: it feeds received
//! virtual-bus frames into the firmware's `QueuedBus`, drives its
//! `ManualClock` with simulation time, ticks it each simulation step and
//! drains transmissions back onto the bus. On real hardware only this
//! adapter changes — the application does not.
//!
//! ## The host harness
//!
//! `main` loads `fixtures/vcu_vehicle.yaml` (built-in models for battery,
//! brake, driver, charger and motor; the `vcu` node is `type: sil`) plus the
//! **same** `powertrain.dbc` and YAML suites as the virtual
//! `examples/ev-powertrain` project, binds the `vcu` node through a
//! [`SilRegistry`], and runs the suites with [`sil_run`]. The firmware
//! factory is re-invoked before every test, so state never leaks between
//! tests.
//!
//! ## How to run
//!
//! ```text
//! cargo run --example vcu_sil --package embrig-sil
//! ```
//!
//! → the same results as the virtual ev-powertrain target.

use std::path::Path;

use embrig_core::frame::CanFrame;
use embrig_core::{NetEcu, NetEcuError};
use embrig_ecu::{ManualClock, QueuedBus, SilNode};
use embrig_models::load_vehicle_config;
use embrig_sil::{sil_run, SilRegistry};
use fw_reference_vcu::VcuFirmware;

fn main() -> anyhow::Result<()> {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("examples");
    // Reuse the shared EV powertrain assets — same test, different target.
    let powertrain = root.join("../../../examples/ev-powertrain");

    let (config, _) = load_vehicle_config(&root.join("fixtures/vcu_vehicle.yaml"))?;
    let dbc = powertrain.join("powertrain.dbc");

    let mut registry = SilRegistry::new();
    registry.register(
        "vcu",
        |_name: &str, _budget: u64| -> Result<Box<dyn NetEcu<CanFrame>>, NetEcuError> {
            Ok(Box::new(SilNode::new(
                "vcu",
                VcuFirmware::new(QueuedBus::new(), ManualClock::new()),
            )))
        },
    );

    let suites = embrig_test::collect_suites(&powertrain.join("tests"))?;
    let result = sil_run(&config, &dbc, registry, &suites)?;

    println!("SIL suite: {}", result.file);
    embrig_test::print_suite(&result);
    if result.failed() > 0 {
        std::process::exit(1);
    }
    Ok(())
}
