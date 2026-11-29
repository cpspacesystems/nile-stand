//! Pneumatic/solenoid control over the DSUB controller. This code is tightly linked to the
//! [`drivers::dsub`] module. This module documents which raw pins corrospond to what valves.
//!
//! [`drivers::dsub`]: crate::drivers::dsub

#![cfg(not(feature = "sim"))]

use crate::drivers::dsub;
use nile_common::comms::stream::{
    raw::{Dec, DecHandle, Value},
    server::StreamServer,
};
use std::{collections::HashMap, process::exit};

const TAG: &'static str = "Pneumatics";

pub const FUEL_BACKPRESSURE_VALVE: PneumaticValve = PneumaticValve::ActiveOpen(solenoids::S1_A);
pub const FUEL_VENT_VALVE: PneumaticValve = PneumaticValve::ActiveClosed(solenoids::S2_A);
pub const FUEL_RUN_VALVE: PneumaticValve = PneumaticValve::ActiveOpen(solenoids::S3_A);

pub const OXODIZER_BACKPRESSURE_VALVE: PneumaticValve = PneumaticValve::ActiveOpen(solenoids::S4_A);
pub const OXODIZER_VENT_VALVE: PneumaticValve = PneumaticValve::ActiveClosed(solenoids::S5_A);
pub const OXODIZER_RUN_VALVE: PneumaticValve = PneumaticValve::ActiveOpen(solenoids::S6_A);
pub const OXODIZER_FILL_VALVE: PneumaticValve = PneumaticValve::DoubleAction {
    close: solenoids::S7_A,
    open: solenoids::S7_B,
};

/// Builder for assembling [`dsub::State`]s in a way which is more aware of the working of our
/// pneumatic valves and how they operate in relation to pins on the DSUB controller.
///
/// [`dsub::State`]: dsub::State
pub struct PneumaticState(dsub::State);

impl PneumaticState {
    /// Create a [`PneumaticState`] from a [`dsub::State`].
    ///
    /// [`PneumaticState`]: PneumaticState
    /// [`dsub::State`]: dsub::State
    pub const fn from_dsub(state: dsub::State) -> Self {
        PneumaticState(state)
    }

    /// Open the given [`PneumaticValve`] in the state.
    ///
    /// [`PneumaticValve`]: PneumaticValve
    pub const fn open(self, valve: PneumaticValve) -> Self {
        PneumaticState(match valve {
            PneumaticValve::ActiveOpen(pin) => self.0.set(pin),
            PneumaticValve::ActiveClosed(pin) => self.0.clear(pin),
            PneumaticValve::DoubleAction { close, open } => self.0.clear(close).set(open),
        })
    }

    /// Close the given [`PneumaticValve`] in the state.
    ///
    /// [`PneumaticValve`]: PneumaticValve
    pub const fn close(self, valve: PneumaticValve) -> Self {
        PneumaticState(match valve {
            PneumaticValve::ActiveOpen(pin) => self.0.clear(pin),
            PneumaticValve::ActiveClosed(pin) => self.0.set(pin),
            PneumaticValve::DoubleAction { close, open } => self.0.set(close).clear(open),
        })
    }

    /// Build a [`dsub::State`] from this [`PneumaticState`].
    ///
    /// [`dsub::State`]: dsub::State
    /// [`PneumaticState`]:`PneumaticState
    pub const fn build_dsub(self) -> dsub::State {
        self.0
    }
}

#[allow(unused)]
mod solenoids {
    use crate::drivers::dsub::Pin;

    pub const S1_A: Pin = Pin(1 << 21);
    pub const S1_B: Pin = Pin(1 << 20);
    pub const S2_A: Pin = Pin(1 << 23);
    pub const S2_B: Pin = Pin(1 << 22);
    pub const S3_A: Pin = Pin(1 << 19);
    pub const S3_B: Pin = Pin(1 << 18);
    pub const S4_A: Pin = Pin(1 << 17);
    pub const S4_B: Pin = Pin(1 << 16);
    pub const S5_A: Pin = Pin(1 << 15);
    pub const S5_B: Pin = Pin(1 << 14);
    pub const S6_A: Pin = Pin(1 << 13);
    pub const S6_B: Pin = Pin(1 << 12);
    pub const S7_A: Pin = Pin(1 << 11);
    pub const S7_B: Pin = Pin(1 << 10);
    pub const S8_A: Pin = Pin(1 << 9);
    pub const S8_B: Pin = Pin(1 << 8);
    pub const S9_A: Pin = Pin(1 << 7);
    pub const S9_B: Pin = Pin(1 << 6);
    pub const S10_A: Pin = Pin(1 << 5);
    pub const S10_B: Pin = Pin(1 << 4);
    pub const S11_A: Pin = Pin(1 << 3);
    pub const S11_B: Pin = Pin(1 << 2);
    pub const S12_A: Pin = Pin(1 << 1);
    pub const S12_B: Pin = Pin(1 << 0);
}

/// A particular pneumatic valve, which may be single or double action, controlled by solenoid
/// valves on [`dsub::Pin`].
///
/// [`dsub::Pin`]: dsub::Pin
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum PneumaticValve {
    ActiveOpen(dsub::Pin),
    ActiveClosed(dsub::Pin),
    DoubleAction { close: dsub::Pin, open: dsub::Pin },
}

/// State of a particular [`PneumaticValve`].
///
/// [`PneumaticValve`]: PneumaticValve
#[repr(i32)]
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum ValveState {
    Open = 1,
    Closed = -1,
    Unknown = 0,
}

/// Declare valve states over the given [`StreamServer`]. This function exits on failure.
///
/// [`StreamServer`]: StreamServer
pub fn declare_state(stream: &StreamServer) -> DecHandle {
    let valve_state = Dec::Enumeration(HashMap::from([
        (-1, "Closed".to_string()),
        (0, "Unknown".to_string()),
        (1, "Open".to_string()),
    ]));

    match stream.declare(
        "Valve States".to_string(),
        Dec::Record(vec![
            ("Fuel Backpressure Valve".to_string(), valve_state.clone()),
            ("Fuel Run Valve".to_string(), valve_state.clone()),
            ("Fuel Backpressure Valve".to_string(), valve_state.clone()),
            ("Fuel Run Valve".to_string(), valve_state.clone()),
            ("Fuel Fill Valve".to_string(), valve_state.clone()),
        ]),
    ) {
        Err(e) => {
            nile_common::error!(TAG, "Failed to declare valve states: {}", e);
            exit(1);
        }

        Ok(h) => {
            nile_common::info!(TAG, "Declared valve states for telemetry.");
            h
        }
    }
}

/// Update a declared valve state over a [`StreamServer`] with information from the given
/// [`dsub::State`]. This function does not propogate errors.
///
/// [`dsub::State`]: dsub::State
/// [`StreamServer`]: StreamServer
pub fn update_state(stream: &StreamServer, handle: DecHandle, state: Option<dsub::State>) {
    let res = match state {
        None => stream.update(
            handle,
            Value::Record(vec![
                ValveState::Unknown.into(),
                ValveState::Unknown.into(),
                ValveState::Unknown.into(),
                ValveState::Unknown.into(),
                ValveState::Unknown.into(),
            ]),
        ),

        Some(state) => stream.update(
            handle,
            Value::Record(vec![
                valve_state(state, FUEL_BACKPRESSURE_VALVE).into(),
                valve_state(state, FUEL_RUN_VALVE).into(),
                valve_state(state, OXODIZER_BACKPRESSURE_VALVE).into(),
                valve_state(state, OXODIZER_RUN_VALVE).into(),
                valve_state(state, OXODIZER_FILL_VALVE).into(),
            ]),
        ),
    };

    match res {
        Ok(()) => (),
        Err(e) => {
            nile_common::error!(TAG, "Failed to update valve state: {}", e);
        }
    }
}

/// Interpret a [`dsub::State`] for the [`ValveState`] of the given [`PneumaticValve`].
///
/// [`dsub::State`]: dsub::State
/// [`ValveState`]: ValveState
/// [`PneumaticValve`]: PneumaticValve
pub fn valve_state(state: dsub::State, valve: PneumaticValve) -> ValveState {
    match valve {
        PneumaticValve::ActiveOpen(pin) => {
            if state.is_set(pin) {
                ValveState::Open
            } else {
                ValveState::Closed
            }
        }

        PneumaticValve::ActiveClosed(pin) => {
            if state.is_set(pin) {
                ValveState::Closed
            } else {
                ValveState::Open
            }
        }

        PneumaticValve::DoubleAction { close, open } => {
            let is_closed = state.is_set(close);
            let is_open = state.is_set(open);

            if is_closed && !is_open {
                ValveState::Closed
            } else if !is_closed && is_open {
                ValveState::Open
            } else {
                ValveState::Unknown
            }
        }
    }
}

impl Into<Value> for ValveState {
    fn into(self) -> Value {
        Value::Enumeration(self as i32)
    }
}

#[cfg(test)]
mod tests {
    use crate::{drivers::dsub::State, pneumatics::solenoids};

    #[test]
    fn solenoid_bits() {
        let state = State::all_clear()
            .set(solenoids::S1_A)
            .set(solenoids::S1_B)
            .set(solenoids::S2_A)
            .set(solenoids::S2_B)
            .set(solenoids::S3_A)
            .set(solenoids::S3_B)
            .set(solenoids::S4_A)
            .set(solenoids::S4_B)
            .set(solenoids::S5_A)
            .set(solenoids::S5_B)
            .set(solenoids::S6_A)
            .set(solenoids::S6_B)
            .set(solenoids::S7_A)
            .set(solenoids::S7_B)
            .set(solenoids::S8_A)
            .set(solenoids::S8_B)
            .set(solenoids::S9_A)
            .set(solenoids::S9_B)
            .set(solenoids::S10_A)
            .set(solenoids::S10_B)
            .set(solenoids::S11_A)
            .set(solenoids::S11_B)
            .set(solenoids::S12_A)
            .set(solenoids::S12_B);

        assert_eq!(state.0, 0x00FF_FFFF);

        let direct_state = state.clear(solenoids::S1_A).clear(solenoids::S1_B);
        assert_eq!(direct_state.0, 0x00CF_FFFF);

        let extended_state = State::all_clear().set(solenoids::S1_A).set(solenoids::S1_B);
        assert_eq!(extended_state.0, 0x0030_0000);
    }
}
