//! Pneumatic/solenoid control over the DSUB controller. This code is tightly linked to the
//! [`drivers::dsub`] module.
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

pub const SAFE_STATE: dsub::State = dsub::State::all_clear();

pub const FUEL_BACKPRESSURE_VALVE: PneumaticValve = PneumaticValve::SingleAction(dsub::Pin(0));
pub const FUEL_VENT_VALVE: PneumaticValve = PneumaticValve::SingleAction(dsub::Pin(0));
pub const FUEL_RUN_VALVE: PneumaticValve = PneumaticValve::SingleAction(dsub::Pin(0));

pub const OXODIZER_BACKPRESSURE_VALVE: PneumaticValve = PneumaticValve::SingleAction(dsub::Pin(0));
pub const OXODIZER_VENT_VALVE: PneumaticValve = PneumaticValve::SingleAction(dsub::Pin(0));
pub const OXODIZER_RUN_VALVE: PneumaticValve = PneumaticValve::SingleAction(dsub::Pin(0));
pub const OXODIZER_FILL_VALVE: PneumaticValve = PneumaticValve::DoubleAction {
    close: dsub::Pin(0),
    open: dsub::Pin(0),
};

/// A particular pneumatic valve, which may be single or double action, controlled by solenoid
/// valves on [`dsub::Pin`].
///
/// [`dsub::Pin`]: dsub::Pin
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum PneumaticValve {
    SingleAction(dsub::Pin),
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
        PneumaticValve::SingleAction(pin) => {
            if state.is_set(pin) {
                ValveState::Open
            } else {
                ValveState::Closed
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
