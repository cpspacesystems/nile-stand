//! Command handling for the NILE Stand. Architecturally this module occupies its own thread.

#![cfg(not(feature = "sim"))]

use crate::drivers::dsub::NileDsubController;
use nile_common::comms::commands::{
    self,
    server::{CommandServer, SingleClientTcpListener},
};
use std::{thread, time::Duration};

const TAG: &'static str = "Commands";
const COMMAND_PERIOD: Duration = Duration::from_millis(10);

/// Spawn a seperate thread to handle incoming commands.
pub fn spawn_command_handler(
    command_server: CommandServer<SingleClientTcpListener>,
    dsub_controller: NileDsubController,
) -> thread::JoinHandle<()> {
    thread::spawn(move || command_handler(command_server, dsub_controller))
}

/// Command handling loop.
fn command_handler(
    mut command_server: CommandServer<SingleClientTcpListener>,
    _dsub_controller: NileDsubController,
) {
    loop {
        let start_time = nile_common::time::MonoTime::now().unwrap_or_default();

        if let Err(e) =
            command_server.handle_next_command(|command: commands::controls::Control| {
                const TAG: &'static str = "Command Handler";
                nile_common::info!(TAG, "Got command: {:?}", command);
                Ok(commands::CommandResponseKind::Success)
            })
        {
            nile_common::error!(TAG, "Error running command handler: {}", e);
        }

        thread::sleep(COMMAND_PERIOD.saturating_sub(start_time.since().unwrap_or_default()));
    }
}
