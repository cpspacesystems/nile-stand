//! Command handling for the NILE Stand. Architecturally this module occupies its own thread.

#![cfg(not(feature = "sim"))]

use crate::{
    drivers::dsub::{self, NileDsubController, ResponseKind},
    pneumatics::{
        FUEL_BACKPRESSURE_VALVE, FUEL_RUN_VALVE, FUEL_VENT_VALVE, OXODIZER_BACKPRESSURE_VALVE,
        OXODIZER_FILL_VALVE, OXODIZER_RUN_VALVE, OXODIZER_VENT_VALVE, PneumaticValve, ValveState,
    },
    safety::{
        classification::{self, Classification},
        faults,
    },
};
use nile_common::comms::commands::{
    CommandParseError, CommandResponseKind,
    controls::{self, Control},
    server::{CommandServer, CommandServerError, SingleClientTcpListener},
};
use std::{
    io,
    sync::{
        Arc,
        atomic::{self, AtomicBool},
    },
    thread,
    time::Duration,
};

const TAG: &'static str = "Commands";
const COMMAND_PERIOD: Duration = Duration::from_millis(10);

/// Handle to a command handler, which allows for shutdown and joining.
pub struct CommandHandlerHandle {
    must_exit: Arc<AtomicBool>,
    join_handle: thread::JoinHandle<()>,
}

impl CommandHandlerHandle {
    /// Shut down the command handler and block until it exits.
    pub fn shutdown(self) {
        self.must_exit.store(true, atomic::Ordering::Relaxed);

        if let Err(e) = self.join_handle.join() {
            nile_common::error!(TAG, "Failed to join command server thread: {:?}", e);
        }
    }
}

/// Spawn a seperate thread to handle incoming commands.
pub fn spawn_command_handler(
    command_server: CommandServer<SingleClientTcpListener>,
    dsub_controller: Option<Arc<NileDsubController>>,
    classification: Option<classification::StandClassification>,
) -> CommandHandlerHandle {
    let must_exit = Arc::new(AtomicBool::new(false));
    let thread_must_exit = must_exit.clone();
    let thread_dsub_controller = dsub_controller.map(|c| c.clone());

    let join_handle = thread::spawn(move || match (thread_dsub_controller, classification) {
        (Some(dsub), Some(c)) => command_handler(command_server, dsub, c, thread_must_exit),
        _ => dummy_command_handler(command_server, thread_must_exit),
    });

    CommandHandlerHandle {
        must_exit,
        join_handle,
    }
}

fn dummy_command_handler(
    mut command_server: CommandServer<SingleClientTcpListener>,
    must_exit: Arc<AtomicBool>,
) {
    while !must_exit.load(atomic::Ordering::Relaxed) {
        let start_time = nile_common::time::MonoTime::now().unwrap_or_default();

        if let Err(e) = command_server.handle_next_command(|cmd: Control| {
            const TAG: &'static str = "Command Handler";
            nile_common::info!(TAG, "Got command: {:?}", cmd);
            Ok(CommandResponseKind::Success)
        }) {
            nile_common::error!(TAG, "Error running command handler: {}", e);
        }

        thread::sleep(COMMAND_PERIOD.saturating_sub(start_time.since().unwrap_or_default()));
    }

    if let Err(e) = command_server.disconnect_current_client() {
        nile_common::error!(TAG, "Could not disconnect command client: {}", e);
    }
}

/// Command handling loop.
fn command_handler(
    mut command_server: CommandServer<SingleClientTcpListener>,
    dsub_controller: Arc<NileDsubController>,
    classification: classification::StandClassification,
    must_exit: Arc<AtomicBool>,
) {
    while !must_exit.load(atomic::Ordering::Relaxed) {
        let start_time = nile_common::time::MonoTime::now().unwrap_or_default();

        if let Err(e) = command_server.handle_next_command(|cmd| {
            handle_command(dsub_controller.clone(), &classification, cmd)
        }) {
            nile_common::error!(TAG, "Error running command handler: {}", e);
            classification
                .fault_record()
                .trigger(faults::Fault::ConsoleDisconnected);
            classification
                .fault_record()
                .trigger(faults::Fault::Controls);
            break;
        }

        thread::sleep(COMMAND_PERIOD.saturating_sub(start_time.since().unwrap_or_default()));
    }

    if let Err(e) = command_server.disconnect_current_client() {
        nile_common::error!(TAG, "Could not disconnect command client: {}", e);
    }
}

/// Handle an individual [`Control`].
///
/// [`Control`]: Control
fn handle_command(
    dsub_controller: Arc<NileDsubController>,
    classification: &classification::StandClassification,
    command: Control,
) -> Result<CommandResponseKind, CommandServerError> {
    const TAG: &'static str = "Command Handler";
    nile_common::info!(TAG, "Got command: {:?}", command);

    match command {
        Control::Safe => classification.safe_system(),

        Control::OpenValve(valve_handle) => {
            set_valve(dsub_controller, valve_handle, ValveState::Open)
        }
        Control::CloseValve(valve_handle) => {
            set_valve(dsub_controller, valve_handle, ValveState::Closed)
        }

        Control::Fire {
            burn_time_micros,
            ignition_offset_micros,
            propellants_offset_micros,
        } => fire(
            dsub_controller,
            classification,
            burn_time_micros,
            ignition_offset_micros,
            propellants_offset_micros,
        ),
    }
}

/// Set a single valve.
fn set_valve(
    dsub_controller: Arc<NileDsubController>,
    valve_handle: controls::ValveHandle,
    set: ValveState,
) -> Result<CommandResponseKind, CommandServerError> {
    let mut state_res = dsub_controller.state()?;

    if state_res.kind != ResponseKind::Ok {
        return Ok(CommandResponseKind::Other(
            "DSUB Controller response was not 'Ok'".to_string(),
        ));
    }

    let valve = valve_from_handle(valve_handle)?;
    let command = dsub_valve_command(valve, &mut state_res.state, set);
    dsub_command_action(dsub_controller, &[command, dsub::done()])
}

/// Send a complete fire sequence to the DSUB controller.
fn fire(
    dsub_controller: Arc<NileDsubController>,
    classification: &classification::StandClassification,
    burn_time_micros: u64,
    ignition_offset_micros: i64,
    propellants_offset_micros: i64,
) -> Result<CommandResponseKind, CommandServerError> {
    if classification.classify() != Classification::ReadyToFire {
        return Ok(CommandResponseKind::Other(
            "Firing precondition not met!".to_string(),
        ));
    }

    check_time(burn_time_micros)?;
    check_time(ignition_offset_micros.abs() as u64)?;
    check_time(propellants_offset_micros.abs() as u64)?;

    let state_res = dsub_controller.state()?;

    if state_res.kind != ResponseKind::Ok {
        return Ok(CommandResponseKind::Other(
            "DSUB Controller response was not 'Ok'.".to_string(),
        ));
    }

    if ignition_offset_micros > 0 {
        return Ok(CommandResponseKind::Other(
            "Positive ignition offsets not supported.".to_string(),
        ));
    }

    let mut valve_state = state_res.state;

    let (prop_valve_0, prop_valve_1) = match propellants_offset_micros {
        ..0 => (OXODIZER_RUN_VALVE, FUEL_RUN_VALVE),
        0.. => (FUEL_RUN_VALVE, OXODIZER_RUN_VALVE),
    };

    // If our propellants offset is negative then it overlaps with the ignition offset, so we
    // subtract it so that the total time waited is the expected duration.
    let ignition_delay = match propellants_offset_micros {
        ..0 => ignition_offset_micros.abs() - propellants_offset_micros.abs(),
        0.. => ignition_offset_micros.abs(),
    };

    let sequence = [
        // Ignite and wait
        dsub::ignite(),
        dsub::wait_us(ignition_delay.abs() as u32),
        // Open runs
        dsub_valve_command(prop_valve_0, &mut valve_state, ValveState::Open),
        dsub::wait_us(propellants_offset_micros.abs() as u32),
        dsub_valve_command(prop_valve_1, &mut valve_state, ValveState::Open),
        // Wait for our burn
        dsub::wait_us(burn_time_micros as u32),
        // Close runs
        dsub_valve_command(prop_valve_0, &mut valve_state, ValveState::Closed),
        dsub::wait_us(propellants_offset_micros.abs() as u32),
        dsub_valve_command(prop_valve_1, &mut valve_state, ValveState::Closed),
    ];

    classification.set_ignitor_lit();
    dsub_command_action(dsub_controller, &sequence)
}

/// Create a command to set the given [`PneumaticValve`] to the given [`ValveState`] and mutate the
/// given [`dsub::State`] to reflect this change.
///
/// [`PneumaticValve`]: PneumaticValve
/// [`ValveState`]: ValveState
/// [`dsub::State`]: dsub::State
fn dsub_valve_command(
    valve: PneumaticValve,
    state: &mut dsub::State,
    set: ValveState,
) -> dsub::Command {
    let new_state = match (valve, set) {
        (PneumaticValve::ActiveOpen(pin), ValveState::Open) => state.set(pin),
        (PneumaticValve::ActiveOpen(pin), ValveState::Closed) => state.clear(pin),

        (PneumaticValve::ActiveClosed(pin), ValveState::Open) => state.clear(pin),
        (PneumaticValve::ActiveClosed(pin), ValveState::Closed) => state.set(pin),

        (PneumaticValve::DoubleAction { close, open }, ValveState::Open) => {
            state.set(open).clear(close)
        }

        (PneumaticValve::DoubleAction { close, open }, ValveState::Closed) => {
            state.clear(open).set(close)
        }

        _ => *state,
    };

    *state = new_state;
    dsub::set_dsub(new_state)
}

/// Send a sequence to the DSUB controller as the last action in response to a command.
fn dsub_command_action(
    dsub_controller: Arc<NileDsubController>,
    sequence: &[dsub::Command],
) -> Result<CommandResponseKind, CommandServerError> {
    let res = dsub_controller
        .send_sequence(sequence)
        .map_err(|e| CommandServerError::Io(e))?;

    Ok(match res.kind {
        ResponseKind::Ok => CommandResponseKind::Success,
        _ => CommandResponseKind::Other("DSUB Controller response was not 'Ok'.".to_string()),
    })
}

/// If the given [`controls::ValveHandle`] corrosponds to a valve, return it.
///
/// [`controls::ValveHandle`]: controls::ValveHandle
fn valve_from_handle(
    valve_handle: controls::ValveHandle,
) -> Result<PneumaticValve, CommandServerError> {
    match valve_handle {
        controls::VALVE_OXODIZER_PRESSURE => Ok(OXODIZER_BACKPRESSURE_VALVE),
        controls::VALVE_OXODIZER_VENT => Ok(OXODIZER_VENT_VALVE),
        controls::VALVE_OXODIZER_RUN => Ok(OXODIZER_RUN_VALVE),
        controls::VALVE_OXODIZER_FILL => Ok(OXODIZER_FILL_VALVE),

        controls::VALVE_FUEL_PRESSURE => Ok(FUEL_BACKPRESSURE_VALVE),
        controls::VALVE_FUEL_VENT => Ok(FUEL_VENT_VALVE),
        controls::VALVE_FUEL_RUN => Ok(FUEL_RUN_VALVE),

        _ => Err(CommandServerError::Io(io::Error::new(
            io::ErrorKind::InvalidInput,
            format!("Valve Handle '{:?}' not recognized.", valve_handle),
        ))),
    }
}

/// Check that the given quantity is within the bounds of our DSUB controller's command format.
fn check_time(time_us: u64) -> Result<(), CommandServerError> {
    let err_msg =
        "All microsecond quantities must have an absolute value which fits in 24 bits.".to_string();

    if time_us > 0x_0000_0000_00FF_FFFF {
        return Err(CommandServerError::CommandParseError(
            CommandParseError::MalformedCommandData(err_msg),
        ));
    }

    Ok(())
}
