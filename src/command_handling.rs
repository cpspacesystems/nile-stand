//! Command handling for the NILE Stand. Architecturally this module occupies its own thread.

#![cfg(not(feature = "sim"))]

use crate::drivers::dsub::NileDsubController;
use nile_common::comms::commands::{
    CommandResponseKind,
    controls::Control,
    server::{CommandServer, CommandServerError, SingleClientTcpListener},
};
use std::{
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
) -> CommandHandlerHandle {
    let must_exit = Arc::new(AtomicBool::new(false));
    let thread_must_exit = must_exit.clone();
    let thread_dsub_controller = dsub_controller.map(|c| c.clone());
    let join_handle = thread::spawn(move || {
        command_handler(command_server, thread_dsub_controller, thread_must_exit)
    });

    CommandHandlerHandle {
        must_exit,
        join_handle,
    }
}

/// Command handling loop.
fn command_handler(
    mut command_server: CommandServer<SingleClientTcpListener>,
    _dsub_controller: Option<Arc<NileDsubController>>,
    must_exit: Arc<AtomicBool>,
) {
    while !must_exit.load(atomic::Ordering::Relaxed) {
        let start_time = nile_common::time::MonoTime::now().unwrap_or_default();

        if let Err(e) = command_server.handle_next_command(handle_command) {
            nile_common::error!(TAG, "Error running command handler: {}", e);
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
fn handle_command(command: Control) -> Result<CommandResponseKind, CommandServerError> {
    const TAG: &'static str = "Command Handler";
    nile_common::info!(TAG, "Got command: {:?}", command);
    Ok(CommandResponseKind::Success)
}
