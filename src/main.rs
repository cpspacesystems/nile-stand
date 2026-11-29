#![cfg_attr(not(feature = "sim"), feature(iterator_try_collect))]
#![cfg_attr(not(feature = "sim"), feature(phantom_variance_markers))]

use crate::{stand::run_stand, stand_config::RuntimeConfig};
use core::net;
use nile_common::{
    comms::commands,
    comms::stream::{self},
    log::{self, FileTarget, TerminalTarget},
};
use std::{env, process::exit, sync, time};

mod command_handling;
mod drivers;
mod i2c;
mod info;
mod pneumatics;
mod ports;
mod safety;
mod sensors;
mod stand;
mod stand_config;

const TAG: &'static str = "Main";

fn main() {
    let args: Vec<String> = env::args().collect();
    let mut runtime_config = RuntimeConfig::default();

    if args.contains(&"-h".to_string()) || args.contains(&"--help".to_string()) {
        println!("Usage: nile-stand [options]");
        println!("Options:");
        println!("    -v, --version       Print version info and exit.");
        println!("    -h, --help          Print this help message and exit.");
        println!("    -d, --debug         Allow debug logs.");
        println!(
            "    -C, --no-controls   Disable controls, this allows for the relevant devices to be missing."
        );

        #[cfg(feature = "sim")]
        println!("Compiled with `sim` feature: running with no options runs the simulation stand.");
        #[cfg(not(feature = "sim"))]
        println!("Compiled with `real` feature: running with no options runs the stand.");
        exit(0);
    }

    if args.contains(&"-v".to_string()) || args.contains(&"--version".to_string()) {
        info::print_info();
        nile_common::print_info();
        exit(0);
    }

    if args.contains(&"-C".to_string()) || args.contains(&"--no-controls".to_string()) {
        runtime_config.disable_controls = true;
    }

    static LOG_TERMINAL: sync::LazyLock<log::TargetFilter<TerminalTarget>> =
        sync::LazyLock::new(|| {
            if env::args().any(|s| s == "-d") || env::args().any(|s| s == "--debug") {
                log::TargetFilter::new(log::Severity::Debug, TerminalTarget)
            } else {
                log::TargetFilter::new(log::Severity::Info, TerminalTarget)
            }
        });

    log::set_global_target(&*LOG_TERMINAL);

    // File we want to log to, named using the current wall clock time.
    static LOG_FILE: sync::LazyLock<FileTarget<std::string::String>> = sync::LazyLock::new(|| {
        FileTarget::new(|| {
            let now = time::SystemTime::now();
            let timestamp = humantime::format_rfc3339_seconds(now);
            format!("./NILE Stand {}.log", timestamp)
        })
    });

    // Second partial log target as we connect the stream to it.
    static PRE_LOG_TARGET: sync::LazyLock<log::CompoundTarget> =
        sync::LazyLock::new(|| log::compile(log::target(), &*LOG_FILE));

    log::set_global_target(&*PRE_LOG_TARGET);

    nile_common::info!(
        TAG,
        "NILE Stand Version {}.{}.{}",
        info::VERSION_MAJOR,
        info::VERSION_MINOR,
        info::VERSION_PATCH
    );

    nile_common::info!(
        TAG,
        "NILE Common Version {}.{}.{}",
        nile_common::VERSION_MAJOR,
        nile_common::VERSION_MINOR,
        nile_common::VERSION_PATCH
    );

    // Open our configuration, our next steps need it, must be static for stream initialization
    // since we use the stream as a log target and log targets must be static.
    static CONFIG: sync::LazyLock<stand_config::StandConfig> =
        sync::LazyLock::new(|| match stand_config::read_config() {
            Ok(conf) => conf,
            Err(e) => {
                nile_common::critical!(TAG, "Error while reading config: {}", e);
                exit(1);
            }
        });

    // Force this so our debug output is computed rather than a lazy placeholder.
    let _ = sync::LazyLock::force(&CONFIG);

    nile_common::debug!(TAG, "Using config: {:#?}", CONFIG);

    // Start the stream server, which must be static to be used as a log target.
    static STREAM_SERVER: sync::LazyLock<stream::server::StreamServer> =
        sync::LazyLock::new(|| {
            // Bind locally if the peer-to-peer address fails.
            let stream_addresses = [
                net::SocketAddr::from(([10, 0, 0, 1], CONFIG.stream_port)),
                net::SocketAddr::from(([127, 0, 0, 1], CONFIG.stream_port)),
            ];

            match stream::server::StreamServer::bind_and_start(&stream_addresses[..]) {
                Ok(s) => s,
                Err(e) => {
                    nile_common::critical!(TAG, "Failed to start `StreamServer`: {}!", e);
                    exit(1);
                }
            }
        });

    // Compose our final log target.
    static LOG_TARGET: sync::LazyLock<log::CompoundTarget> =
        sync::LazyLock::new(|| log::compile(log::target(), &*STREAM_SERVER));

    log::set_global_target(&*LOG_TARGET);

    if let Err(e) = info::publish_version(&STREAM_SERVER) {
        nile_common::error!(TAG, "Failed to publish version info: {}", e);
    }

    if let Err(e) = info::publish_nile_common_version(&STREAM_SERVER) {
        nile_common::error!(TAG, "Failed to publish version info: {}", e);
    }

    // Bind locally if the peer-to-peer address fails.
    let command_addresses = [
        net::SocketAddr::from(([10, 0, 0, 1], CONFIG.command_port)),
        net::SocketAddr::from(([127, 0, 0, 1], CONFIG.command_port)),
    ];

    let command_server =
        match commands::server::CommandServer::bind_and_listen(&command_addresses[..]) {
            Ok(cs) => cs,
            Err(e) => {
                nile_common::critical!(TAG, "Failed to start `CommandServer`: {}", e);
                exit(1);
            }
        };

    nile_common::info!(TAG, "Starting stand ...");
    run_stand(&CONFIG, &runtime_config, &STREAM_SERVER, command_server);
}
