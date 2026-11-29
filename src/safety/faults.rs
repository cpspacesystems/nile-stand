//! Management for system faults, recording their triggering and publishing states.

use nile_common::comms::stream::{
    raw::{Dec, DecHandle, Value},
    server::StreamServer,
};
use std::{
    collections::HashMap,
    process::exit,
    sync::{
        Arc,
        atomic::{self, AtomicBool},
    },
};

const TAG: &'static str = "Faults";

/// A record of all available faults. This struct is made up of atomic elements and may be cloned
/// for access to shared recourses.
#[derive(Clone)]
pub struct FaultRecord {
    faults: [FaultLatch; Fault::Other as usize + 1],
}

/// The set of faults which may be triggered.
#[repr(usize)]
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Fault {
    /// The console disconnected from the command server. Disconnecting from telemetry alone does
    /// not trigger a fault.
    ConsoleDisconnected = 0,

    /// The channel over which sensor samples are gotten disconnected, this is likely caused by a
    /// crash on the sampling threads.
    SensorChannelDisconnected,

    /// Hit a sensor soft limit.
    SensorSoftLimitHit,

    /// Hit a sensor hard limit.
    SensorHardLimitHit,

    /// Failed to qeury state needed for fault assesment.
    StateQuery,

    /// A controls failure, i.e. failed to execute a command, occured.
    Controls,

    /// A sensor connection failed, produced a nonsensical result, or timed out.
    SensorConnection,

    /// Failed to get the time.
    Timing,

    /// A catch-all for potential other reasons to trigger a fault, and guaranteed to be the last
    /// fault so that it can be used to indicate the number of faults available.
    Other,
}

impl FaultRecord {
    /// Create a new completely untriggered [`FaultRecord`].
    ///
    /// [`FaultRecord`]: FaultRecord
    pub fn new() -> FaultRecord {
        FaultRecord {
            faults: Fault::fault_set().map(|f| FaultLatch::new(f.description())),
        }
    }

    /// Trigger a particular [`Fault`].
    ///
    /// [`Fault`]: Fault
    pub fn trigger(&self, fault: Fault) {
        self.faults[fault as usize].latch();
        nile_common::warning!(TAG, "Triggered {}!", fault.description());
    }

    /// `true` if any [`Fault`] has been triggered.
    ///
    /// [`Fault`]: Fault
    pub fn any_triggered(&self) -> bool {
        self.faults.iter().any(FaultLatch::is_latched)
    }

    /// Clear _all_ faults. This function should only ever be called on a manual safe of the system.
    pub fn clear_faults(&self) {
        for fault in self.faults.iter() {
            fault.unlatch();
        }

        nile_common::info!(TAG, "Cleared all faults.");
    }
}

impl Fault {
    /// A complete set of all available [`Fault`]s.
    ///
    /// [`Fault`]: Fault
    const fn fault_set() -> [Fault; Fault::Other as usize + 1] {
        [
            Fault::ConsoleDisconnected,
            Fault::SensorChannelDisconnected,
            Fault::SensorSoftLimitHit,
            Fault::SensorHardLimitHit,
            Fault::StateQuery,
            Fault::Controls,
            Fault::SensorConnection,
            Fault::Timing,
            Fault::Other,
        ]
    }

    /// The "description" of the [`Fault`]. This will be a name like "Console Disconnected Fault".
    ///
    /// [`Fault`]: Fault
    pub const fn description(&self) -> &'static str {
        match self {
            Fault::ConsoleDisconnected => "Console Disconnected Fault",
            Fault::SensorChannelDisconnected => "Sensor Channel Disconnected Fault",
            Fault::SensorSoftLimitHit => "Sensor Soft Limit Hit Fault",
            Fault::SensorHardLimitHit => "Sensor Hard Limit Hit Fault",
            Fault::StateQuery => "State Query Fault",
            Fault::Controls => "Controls Fault",
            Fault::SensorConnection => "Sensor Connection Fault",
            Fault::Timing => "Timing Fault",
            Fault::Other => "Other Fault",
        }
    }
}

/// "Latch" for an individual fault. This struct and its methods are meant only to track the state
/// of a fault and implement no behaviour beyond that.
#[derive(Clone, Debug, Default)]
struct FaultLatch {
    name: &'static str,
    latch: Arc<AtomicBool>,
}

impl FaultLatch {
    /// Create a new [`FaultLatch`], defaulting to being unlatched.
    ///
    /// [`FaultLatch`]: FaultLatch
    pub fn new(name: &'static str) -> Self {
        FaultLatch {
            name,
            latch: Arc::new(AtomicBool::from(false)),
        }
    }

    /// Latch the [`FaultLatch`].
    ///
    /// [`FaultLatch`]: FaultLatch
    pub fn latch(&self) {
        if !self.latch.swap(true, atomic::Ordering::Release) {
            nile_common::warning!(TAG, "Latched fault latch for {}!", self.name);
        }
    }

    /// Unlatch the [`FaultLatch`].
    ///
    /// [`FaultLatch`]: FaultLatch
    pub fn unlatch(&self) {
        if self.latch.swap(false, atomic::Ordering::Release) {
            nile_common::info!(TAG, "Unlatched fault latch for {}!", self.name);
        }
    }

    /// `true` if this [`FaultLatch`] is currently latched.
    ///
    /// [`FaultLatch`]: FaultLatch
    pub fn is_latched(&self) -> bool {
        self.latch.load(atomic::Ordering::Acquire)
    }

    /// Create a name and format for this [`FaultLatch`] over a stream.
    ///
    /// [`FaultLatch`]: FaultLatch
    pub fn stream_format(&self) -> (String, Dec) {
        (
            self.name.to_owned(),
            Dec::Enumeration(HashMap::from([
                (false.into(), "Ok".to_string()),
                (true.into(), "Triggered".to_string()),
            ])),
        )
    }

    /// Create a [`Value`] corrosponding to the state of this [`FaultLatch`].
    ///
    /// [`Value`]: Value
    /// [`FaultLatch`]: FaultLatch
    pub fn stream_value(&self) -> Value {
        Value::Enumeration(self.latch.load(atomic::Ordering::Acquire).into())
    }
}

/// Declare fault related information over the given [`StreamServer`].
///
/// [`StreamServer`]: StreamServer
pub fn declare_fault_values(stream: &StreamServer, faults: &FaultRecord) -> DecHandle {
    match stream.declare(
        "System Faults".to_string(),
        Dec::Record(faults.faults.iter().map(|f| f.stream_format()).collect()),
    ) {
        Ok(handle) => handle,
        Err(e) => {
            nile_common::critical!(TAG, "Could not declare fault stream values: {}", e);
            exit(1)
        }
    }
}

/// Update fault related information over the given [`StreamServer`]. This function should be given
/// a [`DecHandle`] returned by [`declare_fault_values`].
///
/// [`DecHandle`]: DecHandle
/// [`StreamServer`]: StreamServer
/// [`declare_fault_values`]: declare_fault_values
pub fn update_fault_values(stream: &StreamServer, handle: DecHandle, faults: &FaultRecord) {
    match stream.update(
        handle,
        Value::Record(faults.faults.iter().map(|f| f.stream_value()).collect()),
    ) {
        Ok(()) => (),
        Err(e) => {
            nile_common::error!(TAG, "Could not update fault stream values: {}", e);
            exit(1)
        }
    }
}
