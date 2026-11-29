//! This module contains safety-related code, including the fault system, auto-safe state, and stand
//! state classification. What this module is _not_ is a safeguard against careless operation or
//! similar issues which create unsafe conditions for personel.
//!
//! It is best to think of this module as protecting _equipment_ safety, rather than _personel_
//! safety which can only truely be aided by careful operation, well design test procedures, and a
//! respect for the amount of energy being handled in a system like this one.

#![cfg(not(feature = "sim"))]

use crate::{
    drivers::dsub,
    pneumatics::{self, PneumaticState},
};

pub mod classification;
pub mod faults;
pub mod limits;

/// The usual safe state of the stand. This safe state risks dumping propellants from the stand
/// through vent valves.
pub const SAFE_STATE_NORMAL: dsub::State = PneumaticState::from_dsub(dsub::State::all_clear())
    .open(pneumatics::FUEL_VENT_VALVE)
    .open(pneumatics::OXODIZER_VENT_VALVE)
    .close(pneumatics::FUEL_BACKPRESSURE_VALVE)
    .close(pneumatics::OXODIZER_BACKPRESSURE_VALVE)
    .close(pneumatics::FUEL_RUN_VALVE)
    .close(pneumatics::OXODIZER_RUN_VALVE)
    .close(pneumatics::OXODIZER_FILL_VALVE)
    .build_dsub();

/// The safe state for when we determine the enviornment around the stand to be "hot", i.e. we
/// assume as a precaution that expelling propellants will result in them igniting in some fashion.
pub const SAFE_STATE_HOT: dsub::State = PneumaticState::from_dsub(SAFE_STATE_NORMAL)
    .close(pneumatics::FUEL_VENT_VALVE)
    .close(pneumatics::OXODIZER_VENT_VALVE)
    .build_dsub();

pub const READY_TO_FIRE: dsub::State = PneumaticState::from_dsub(dsub::State::all_clear())
    .close(pneumatics::FUEL_VENT_VALVE)
    .close(pneumatics::OXODIZER_VENT_VALVE)
    .close(pneumatics::FUEL_BACKPRESSURE_VALVE)
    .close(pneumatics::OXODIZER_BACKPRESSURE_VALVE)
    .close(pneumatics::FUEL_RUN_VALVE)
    .close(pneumatics::OXODIZER_RUN_VALVE)
    .close(pneumatics::OXODIZER_FILL_VALVE)
    .build_dsub();
