use crate::stand::run_stand;
use nile_common::{
    log::{self, TerminalTarget},
    stream::{self},
};
use std::{process::exit, sync};

mod chip_select;
mod drivers;
mod sensors;
mod stand;

const TAG: &'static str = "Main";

fn main() {
    // Still output basic logs before we start the server, may wish to start file logging now too.
    log::set_global_target(&TerminalTarget);

    static STREAM_SERVER: sync::LazyLock<stream::server::StreamServer> =
        sync::LazyLock::new(|| {
            match stream::server::StreamServer::bind_and_start("127.0.0.1:9880") {
                Ok(s) => s,
                Err(e) => {
                    nile_common::critical!(TAG, "Failed to start `StreamServer`: {}!", e);
                    exit(1);
                }
            }
        });

    static LOG_TARGET: sync::LazyLock<log::CompoundTarget> =
        sync::LazyLock::new(|| log::compile(&TerminalTarget, &*STREAM_SERVER));

    log::set_global_target(&*LOG_TARGET);

    nile_common::info!(TAG, "Starting stand ...");
    run_stand(&STREAM_SERVER);
}
