//! `fw-reference-vcu` — a tiny reference vehicle controller built on
//! [`embrig_ecu`].
//!
//! # Status
//!
//! This is **reference/demo firmware**: intentionally simple, used to develop
//! examples, validate the ECU-side API and serve as the software-in-the-loop
//! regression target. It is *not* production code and deliberately implements
//! only one safety decision.
//!
//! # Behavior (mirrors the `ev-powertrain` virtual VCU)
//!
//! The fixed wire format — hand-encoded, like a real ECU's compiled-in message
//! map, taken from `examples/ev-powertrain/powertrain.dbc`:
//!
//! | ID | Message | Signals |
//! |----|---------|---------|
//! | 0x100 | BatteryStatus (RX) | `voltage` u16 LE ×0.1 V @byte0, `state` u8 @byte5 |
//! | 0x110 | BrakeStatus (RX) | `brake_pressed` bit0 of byte0 |
//! | 0x120 | DriverRequest (RX) | `drive_enabled` bit0 of byte0 |
//! | 0x210 | ChargeStatus (RX) | `state` u8 @byte0 |
//! | 0x220 | MotorEnable (TX) | `motor_enable` bit0 of byte0, every 50 ms |
//!
//! Raw state values: battery `OFF=0 INIT=1 READY=2 CHARGING=3 FAULT=4`,
//! charger `IDLE=0 CHARGING=1 COMPLETE=2 FAULT=3`.
//!
//! `motor_enable` is true only when:
//!
//! - the battery reported `READY`, with `voltage ≤ 450 V`,
//! - the brake is released and the driver requests drive,
//! - the charger is not in `FAULT`,
//! - a battery message has been seen within the last 300 ms.

use embrig_core::frame::CanFrame;
use embrig_ecu::{CanBus, Clock, EcuApp};

/// `BatteryStatus`.
pub const ID_BATTERY: u32 = 0x100;
/// `BrakeStatus`.
pub const ID_BRAKE: u32 = 0x110;
/// `DriverRequest`.
pub const ID_DRIVER: u32 = 0x120;
/// `ChargeStatus`.
pub const ID_CHARGE_STATUS: u32 = 0x210;
/// `MotorEnable`.
pub const ID_MOTOR_ENABLE: u32 = 0x220;

/// Motor-enable transmit period in µs.
pub const PERIOD_US: u64 = 50_000;
/// A battery older than this (µs) counts as lost.
pub const STALE_US: u64 = 300_000;
/// Highest battery voltage (V) that still allows enabling the motor.
pub const MAX_BATTERY_VOLTAGE_V: f64 = 450.0;

const BATTERY_OFF: u8 = 0;
const BATTERY_INIT: u8 = 1;
const BATTERY_READY: u8 = 2;
const BATTERY_CHARGING: u8 = 3;
const BATTERY_FAULT: u8 = 4;

const CHARGER_IDLE: u8 = 0;
const CHARGER_CHARGING: u8 = 1;
const CHARGER_COMPLETE: u8 = 2;
const CHARGER_FAULT: u8 = 3;

/// Battery operating state (`BatteryStatus.state`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BatteryState {
    Off,
    Init,
    Ready,
    Charging,
    Fault,
}

impl BatteryState {
    fn from_raw(raw: u8) -> Option<Self> {
        match raw {
            BATTERY_OFF => Some(Self::Off),
            BATTERY_INIT => Some(Self::Init),
            BATTERY_READY => Some(Self::Ready),
            BATTERY_CHARGING => Some(Self::Charging),
            BATTERY_FAULT => Some(Self::Fault),
            _ => None,
        }
    }
}

/// Charger operating state (`ChargeStatus.state`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ChargerState {
    Idle,
    Charging,
    Complete,
    Fault,
}

impl ChargerState {
    fn from_raw(raw: u8) -> Option<Self> {
        match raw {
            CHARGER_IDLE => Some(Self::Idle),
            CHARGER_CHARGING => Some(Self::Charging),
            CHARGER_COMPLETE => Some(Self::Complete),
            CHARGER_FAULT => Some(Self::Fault),
            _ => None,
        }
    }
}

/// The vehicle controller application.
///
/// Generic over bus and clock so the same logic runs as a host unit test
/// ([`QueuedBus`](embrig_ecu::QueuedBus) + [`ManualClock`](embrig_ecu::ManualClock)),
/// under Embrig SIL ([`SilNode`](embrig_ecu::SilNode)) or later on hardware.
pub struct VcuFirmware<B: CanBus, C: Clock> {
    bus: B,
    clock: C,
    next_tx_us: u64,
    voltage_v: Option<f64>,
    battery_state: Option<BatteryState>,
    last_battery_us: Option<u64>,
    brake_pressed: Option<bool>,
    drive_enabled: Option<bool>,
    charger_state: Option<ChargerState>,
}

impl<B: CanBus, C: Clock> VcuFirmware<B, C> {
    /// Create the firmware on top of the given platform pieces.
    pub fn new(bus: B, clock: C) -> Self {
        Self {
            bus,
            clock,
            next_tx_us: 0,
            voltage_v: None,
            battery_state: None,
            last_battery_us: None,
            brake_pressed: None,
            drive_enabled: None,
            charger_state: None,
        }
    }

    /// The safety decision: may the motor be enabled right now?
    fn motor_enable(&self, now_us: u64) -> bool {
        let battery_ok = self.battery_state == Some(BatteryState::Ready)
            && self.voltage_v.is_some_and(|v| v <= MAX_BATTERY_VOLTAGE_V)
            && self
                .last_battery_us
                .is_some_and(|t| now_us.saturating_sub(t) <= STALE_US);
        let driver_ok = self.drive_enabled == Some(true) && self.brake_pressed == Some(false);
        battery_ok && driver_ok && self.charger_state != Some(ChargerState::Fault)
    }

    fn on_battery(&mut self, frame: &CanFrame, now_us: u64) {
        if frame.data.len() < 6 {
            return;
        }
        self.voltage_v = Some(frame.u16_le(0) as f64 * 0.1);
        self.battery_state = BatteryState::from_raw(frame.data[5]);
        self.last_battery_us = Some(now_us);
    }
}

impl<B: CanBus + Send, C: Clock + Send> EcuApp for VcuFirmware<B, C> {
    type Bus = B;
    type Clock = C;

    fn bus(&mut self) -> &mut B {
        &mut self.bus
    }

    fn clock(&mut self) -> &mut C {
        &mut self.clock
    }

    fn tick(&mut self) {
        let now_us = self.clock.now().as_micros() as u64;

        while let Some(frame) = self.bus.receive() {
            match frame.id {
                ID_BATTERY => self.on_battery(&frame, now_us),
                ID_BRAKE => {
                    if let Some(bit) = frame.data.first() {
                        self.brake_pressed = Some(bit & 1 == 1);
                    }
                }
                ID_DRIVER => {
                    if let Some(bit) = frame.data.first() {
                        self.drive_enabled = Some(bit & 1 == 1);
                    }
                }
                ID_CHARGE_STATUS => {
                    if let Some(raw) = frame.data.first() {
                        self.charger_state = ChargerState::from_raw(*raw);
                    }
                }
                _ => {}
            }
        }

        if now_us >= self.next_tx_us {
            let enable = self.motor_enable(now_us);
            let mut data = vec![0u8; 8];
            data[0] = u8::from(enable);
            if let Ok(frame) = CanFrame::new(ID_MOTOR_ENABLE, data) {
                let _ = self.bus.send(frame);
            }
            self.next_tx_us = now_us + PERIOD_US;
        }
    }
}
