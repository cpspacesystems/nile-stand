//! System/stand state classification. This module is responsible for deciding what the current
//! fallback auto-safe mode is and for deciding if we are in a safe state and can clear faults.

#![cfg(not(feature = "sim"))]

use crate::{
    drivers::dsub::{self, NileDsubController},
    safety::{self, READY_TO_FIRE, faults},
};
use nile_common::comms::{
    commands::{CommandResponseKind, server::CommandServerError},
    stream::{
        raw::{Dec, DecHandle, Value},
        server::StreamServer,
    },
};
use std::{
    collections::HashMap,
    io,
    process::exit,
    sync::{
        Arc,
        atomic::{self, AtomicBool, AtomicU32},
    },
};

const TAG: &'static str = "Classification";

/// Tracking for the state of the stand as a whole and for classifying that state into different
/// kinds described by [`Classification`].
///
/// This type may be cloned to be shared between threads.
///
/// [`Classification`]: Classification
#[derive(Clone)]
pub struct StandClassification {
    dsub_state: Arc<AtomicU32>,
    fault_record: faults::FaultRecord,

    ignitor_was_lit: Arc<AtomicBool>,
    manually_safed: Arc<AtomicBool>,

    dsub_controller: Arc<NileDsubController>,
}

/// A classification of the stand's state into a few buckets.
#[repr(i32)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Classification {
    /// A fault has been triggered, this will likely restrict the capability of the stand until
    /// resolved.
    FaultTriggered,

    /// Enviornment is "hot", and actions may be restricted to prevent expelling propellants.
    Hot,

    /// Normal state, the default.
    Nominal,

    /// The stand has been manually safed via a command.
    ManuallySafed,

    /// The stand has been configured into a state which is ready to fire from.
    ReadyToFire,
}

impl StandClassification {
    pub fn new(
        fault_record: faults::FaultRecord,
        dsub_controller: Arc<NileDsubController>,
    ) -> io::Result<Self> {
        let res = dsub_controller.state()?;

        if res.kind != dsub::ResponseKind::Ok {
            return Err(io::Error::new(
                io::ErrorKind::Other,
                format!(
                    "Failed to query DSUB state: Response kind was '{:?}'",
                    res.kind
                ),
            ));
        }

        let dsub_state: u32 = res.state.into();

        Ok(Self {
            dsub_state: Arc::new(AtomicU32::from(dsub_state)),
            fault_record,
            ignitor_was_lit: Arc::new(AtomicBool::new(false)),
            manually_safed: Arc::new(AtomicBool::new(false)),
            dsub_controller,
        })
    }

    pub fn classify(&self) -> Classification {
        if self.fault_record.any_triggered() {
            // Faults override any other state
            Classification::FaultTriggered
        } else if self.enviornment_is_hot() {
            // We won't allow further action until the enviornment is considered safe
            Classification::Hot
        } else if self.dsub_state() == READY_TO_FIRE {
            // A specialization of normal which allows for firing
            Classification::ReadyToFire
        } else if self.was_manually_safed() {
            // We have manually safed with a command and have not left that state
            Classification::ManuallySafed
        } else {
            // All other cases are nominal
            Classification::Nominal
        }
    }

    /// Update the current state for making new classifications. A Returns the current
    /// [`dsub::State`] for use after this function call if it was queried successfully.
    ///
    /// This function may trigger faults.
    ///
    /// [`dsub::State`]: dsub::State
    pub fn update(&self) -> Option<dsub::State> {
        match self.dsub_controller.state() {
            Ok(dsub::Response {
                kind: dsub::ResponseKind::Ok,
                state,
            }) => {
                if self.dsub_state() != state {
                    if self.manually_safed.swap(false, atomic::Ordering::Release) {
                        nile_common::info!(TAG, "Manually safed flag clear due to state change.");
                    }
                }

                self.set_dsub_state(state);
                Some(state)
            }

            Err(e) => {
                nile_common::error!(TAG, "Failed to query DSUB state: {}", e);
                self.fault_record.trigger(faults::Fault::StateQuery);
                None
            }

            Ok(dsub::Response { kind, .. }) => {
                nile_common::error!(
                    TAG,
                    "Failed to query DSUB state: Response kind was '{:?}'",
                    kind
                );
                self.fault_record.trigger(faults::Fault::StateQuery);
                None
            }
        }
    }

    /// Perform a system safe. Despite being a command action, this function is placed here as the
    /// only way in which the manual safe flag can be set within the classification system, which
    /// will hopefully prevent missuse.
    pub fn safe_system(&self) -> Result<CommandResponseKind, CommandServerError> {
        let res = self
            .dsub_controller
            .override_set(safety::SAFE_STATE_NORMAL)
            .map_err(|e| CommandServerError::Io(e))?;

        Ok(match res.kind {
            dsub::ResponseKind::Ok => {
                nile_common::info!(TAG, "System manually safed.");
                self.manually_safed.store(true, atomic::Ordering::Release);
                self.fault_record.clear_faults();
                CommandResponseKind::Success
            }

            _ => {
                self.fault_record.trigger(faults::Fault::Controls);

                CommandResponseKind::Other(
                    "DSUB Controller response to `OVERRIDE` was not 'Ok'.".to_string(),
                )
            }
        })
    }

    /// Set that the ignitor has been lit. Unlike [`StandClassification::safe_system`], this
    /// function does not make any attempt to verify that the ignitor has been lit because this
    /// function will set a flag which places more, rather than less, restriction on what the stand
    /// may do.
    pub fn set_ignitor_lit(&self) {
        self.ignitor_was_lit.store(true, atomic::Ordering::Release);
    }

    pub fn fault_record(&self) -> &faults::FaultRecord {
        &self.fault_record
    }

    fn dsub_state(&self) -> dsub::State {
        self.dsub_state.load(atomic::Ordering::Acquire).into()
    }

    fn set_dsub_state(&self, value: dsub::State) {
        self.dsub_state
            .store(value.into(), atomic::Ordering::Release)
    }

    pub fn enviornment_is_hot(&self) -> bool {
        self.ignitor_was_lit.load(atomic::Ordering::Acquire)
    }

    pub fn was_manually_safed(&self) -> bool {
        self.manually_safed.load(atomic::Ordering::Acquire)
    }
}

impl Classification {
    pub fn stream_format() -> (String, Dec) {
        (
            "System State Class".to_owned(),
            Dec::Enumeration(HashMap::from([
                (
                    Classification::FaultTriggered as _,
                    "Fault Triggered".to_owned(),
                ),
                (Classification::Hot as _, "Hot Enviornment".to_owned()),
                (Classification::Nominal as _, "Nominal".to_owned()),
                (
                    Classification::ManuallySafed as _,
                    "Manually Safed".to_owned(),
                ),
                (Classification::ReadyToFire as _, "Ready To Fire".to_owned()),
            ])),
        )
    }

    pub fn stream_value(self) -> Value {
        Value::Enumeration(self as _)
    }
}

pub fn declare_classification_values(stream: &StreamServer) -> [DecHandle; 3] {
    let (class_name, class_format) = Classification::stream_format();
    let boolean_format = Dec::Enumeration(HashMap::from([
        (true.into(), "True".to_string()),
        (false.into(), "False".to_string()),
    ]));

    let res = stream
        .declare(class_name, class_format)
        .and_then(|h| {
            Ok([
                h,
                stream.declare("Ignitor Was Lit".to_string(), boolean_format.clone())?,
            ])
        })
        .and_then(|[h1, h2]| {
            Ok([
                h1,
                h2,
                stream.declare("System Is Manually Safed".to_string(), boolean_format)?,
            ])
        });

    match res {
        Ok(handles) => handles,
        Err(e) => {
            nile_common::critical!(TAG, "Could not declare values for classification: {}", e);
            exit(1)
        }
    }
}

pub fn update_values(
    stream: &StreamServer,
    class: &StandClassification,
    [class_handle, ignitor_handle, safe_handle]: [DecHandle; 3],
) {
    let res = stream
        .update(class_handle, class.classify().stream_value())
        .and_then(|()| {
            stream.update(
                ignitor_handle,
                Value::Enumeration(class.enviornment_is_hot().into()),
            )
        })
        .and_then(|()| {
            stream.update(
                safe_handle,
                Value::Enumeration(class.was_manually_safed().into()),
            )
        });

    match res {
        Ok(()) => (),
        Err(e) => {
            nile_common::error!(TAG, "Failed to update classification values: {}", e);
        }
    }
}
