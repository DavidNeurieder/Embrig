//! Application-level unit tests: `QueuedBus` + `ManualClock`, no Embrig
//! runner involved. This is level 1 of the testing pyramid; the SIL example
//! (`embrig-sil/examples/vcu_sil.rs`) covers level 2 with the same behavior.

use embrig_core::frame::CanFrame;
use embrig_ecu::{EcuApp, ManualClock, QueuedBus};
use fw_reference_vcu::{
    VcuFirmware, ID_BATTERY, ID_BRAKE, ID_CHARGE_STATUS, ID_DRIVER, ID_MOTOR_ENABLE,
};

type Vcu = VcuFirmware<QueuedBus, ManualClock>;

fn battery(voltage_v: f64, state: u8) -> CanFrame {
    let mut data = vec![0u8; 8];
    data[..2].copy_from_slice(&((voltage_v * 10.0) as u16).to_le_bytes());
    data[5] = state;
    CanFrame::new(ID_BATTERY, data).unwrap()
}

fn bit(id: u32, set: bool) -> CanFrame {
    let mut data = vec![0u8; 8];
    data[0] = u8::from(set);
    CanFrame::new(id, data).unwrap()
}

/// `ChargeStatus` with the given raw state (`IDLE=0 CHARGING=1 COMPLETE=2 FAULT=3`).
fn charge_status(state: u8) -> CanFrame {
    let mut data = vec![0u8; 8];
    data[0] = state;
    CanFrame::new(ID_CHARGE_STATUS, data).unwrap()
}

fn nominal_stimulus() -> Vec<CanFrame> {
    vec![
        battery(400.0, 2),    // READY
        bit(ID_BRAKE, false), // released
        bit(ID_DRIVER, true), // wants drive
    ]
}

/// Inject frames, advance time, tick once.
fn step(vcu: &mut Vcu, frames: &[CanFrame], advance_us: u64) {
    for frame in frames {
        vcu.bus().push_incoming(frame.clone());
    }
    vcu.clock()
        .advance(std::time::Duration::from_micros(advance_us));
    vcu.tick();
}

fn last_enable(vcu: &mut Vcu) -> bool {
    let frame = vcu
        .bus()
        .sent()
        .iter()
        .rev()
        .find(|f| f.id == ID_MOTOR_ENABLE)
        .expect("no MotorEnable frame transmitted");
    frame.data[0] & 1 == 1
}

#[test]
fn nominal_conditions_enable_motor() {
    let mut vcu = VcuFirmware::new(QueuedBus::new(), ManualClock::new());
    step(&mut vcu, &nominal_stimulus(), 0);
    assert!(last_enable(&mut vcu));
}

#[test]
fn transmits_periodically_not_on_every_tick() {
    let mut vcu = VcuFirmware::new(QueuedBus::new(), ManualClock::new());
    step(&mut vcu, &nominal_stimulus(), 0);
    assert_eq!(vcu.bus().sent().len(), 1);

    // 49 ms later: still within the 50 ms period — nothing new.
    step(&mut vcu, &[], 49_000);
    assert_eq!(vcu.bus().sent().len(), 1);

    // At the period boundary a fresh frame appears.
    step(&mut vcu, &[], 1_000);
    assert_eq!(vcu.bus().sent().len(), 2);
    assert!(last_enable(&mut vcu));
}

#[test]
fn overvoltage_disables_motor() {
    let mut vcu = VcuFirmware::new(QueuedBus::new(), ManualClock::new());
    step(&mut vcu, &nominal_stimulus(), 0);
    assert!(last_enable(&mut vcu));

    step(&mut vcu, &[battery(460.0, 2)], 50_000);
    assert!(!last_enable(&mut vcu));

    // Recovery restores the enable.
    step(&mut vcu, &[battery(400.0, 2)], 50_000);
    assert!(last_enable(&mut vcu));
}

#[test]
fn voltage_at_the_limit_is_accepted() {
    let mut vcu = VcuFirmware::new(QueuedBus::new(), ManualClock::new());
    step(
        &mut vcu,
        &[
            battery(450.0, 2),
            bit(ID_BRAKE, false),
            bit(ID_DRIVER, true),
        ],
        0,
    );
    assert!(last_enable(&mut vcu));
}

#[test]
fn brake_press_disables_motor() {
    let mut vcu = VcuFirmware::new(QueuedBus::new(), ManualClock::new());
    step(&mut vcu, &nominal_stimulus(), 0);
    assert!(last_enable(&mut vcu));

    step(&mut vcu, &[bit(ID_BRAKE, true)], 50_000);
    assert!(!last_enable(&mut vcu));
}

#[test]
fn charger_fault_disables_motor() {
    let mut vcu = VcuFirmware::new(QueuedBus::new(), ManualClock::new());
    step(&mut vcu, &nominal_stimulus(), 0);
    assert!(last_enable(&mut vcu));

    step(&mut vcu, &[charge_status(3)], 50_000); // FAULT
    assert!(!last_enable(&mut vcu));
}

#[test]
fn silent_battery_times_out_motor() {
    let mut vcu = VcuFirmware::new(QueuedBus::new(), ManualClock::new());
    step(&mut vcu, &nominal_stimulus(), 0);
    assert!(last_enable(&mut vcu));

    // Battery keeps silent; still fresh at +100 ms …
    step(&mut vcu, &[], 100_000);
    assert!(last_enable(&mut vcu));

    // … but stale beyond 300 ms since the last message.
    step(&mut vcu, &[], 201_000);
    assert!(!last_enable(&mut vcu));

    // A fresh battery message re-enables.
    step(&mut vcu, &[battery(400.0, 2)], 50_000);
    assert!(last_enable(&mut vcu));
}

#[test]
fn no_battery_message_keeps_motor_disabled() {
    let mut vcu = VcuFirmware::new(QueuedBus::new(), ManualClock::new());
    step(&mut vcu, &[bit(ID_BRAKE, false), bit(ID_DRIVER, true)], 0);
    assert!(!last_enable(&mut vcu));
}
