//! Highest level call that actually starts the stand's job, including simulation modes.

use crate::sensors::stand_state_format;
use nile_common::{
    command::{self, server::SingleClientTcpListener},
    stream, time,
};
#[cfg(not(feature = "sim"))]
use std::sync::{Arc, RwLock};
use std::{process::exit, sync, time::Duration};

#[cfg(feature = "sim")]
use crate::sensors::spoof_sensors;
#[cfg(feature = "sim")]
use std::thread;

#[cfg(not(feature = "sim"))]
use crate::{chip_select::SpiChipSelect, drivers::dsub, i2c, sensors};

const TAG: &'static str = "Stand";

/// Period between printing basic info about the sampling.
const PRINT_PERIOD: Duration = Duration::from_secs(5);

/// Run the stand, differing to the selected cargo feature to determine if we are running a
/// simulation stand or a real stand.
pub fn run_stand(
    stream_server: &sync::LazyLock<stream::server::StreamServer>,
    command_server: command::server::CommandServer<SingleClientTcpListener>,
) {
    #[cfg(feature = "sim")]
    run_stand_sim(stream_server, command_server);

    #[cfg(not(feature = "sim"))]
    run_stand_real(stream_server, command_server);
}

/// Run the sim/spoof stand.
#[cfg(feature = "sim")]
fn run_stand_sim(
    stream_server: &sync::LazyLock<stream::server::StreamServer>,
    mut command_server: command::server::CommandServer<SingleClientTcpListener>,
) {
    let stream_handle = match stream_server.declare("Stand State".to_string(), stand_state_format())
    {
        Ok(h) => h,
        Err(e) => {
            nile_common::critical!(TAG, "Failed to declare stand state stream format: {}", e);
            exit(1);
        }
    };

    let mut total_updates = 0;
    let mut last_print = time::MonoTime::now().unwrap_or_default();

    loop {
        let start_time = match time::MonoTime::now() {
            Err(e) => {
                nile_common::critical!(TAG, "Could not get `MonoTime`: {}", e);
                exit(1);
            }

            Ok(t) => t,
        };

        if let Err(e) = command_server.handle_next_command(|command: command::controls::Control| {
            const TAG: &'static str = "Command Handler";
            nile_common::info!(TAG, "Got command: {:?}", command);
            Ok(command::CommandResponseKind::Success)
        }) {
            nile_common::error!(TAG, "Error running command handler: {}", e);
        }

        let state = spoof_sensors();

        if let Err(e) = stream_server.update(stream_handle, state.into()) {
            nile_common::error!(TAG, "Failed to update state: {}", e);
        }

        total_updates += 1;

        if last_print.since().unwrap_or_default() >= PRINT_PERIOD {
            nile_common::info!(TAG, "Produced {} total updates", total_updates);
            last_print = time::MonoTime::now().unwrap_or_default();
        }

        let sleep_time = match start_time.since() {
            Err(e) => {
                nile_common::critical!(TAG, "Could not get `MonoTime`: {}", e);
                exit(1);
            }

            Ok(t) => Duration::from_millis(1).saturating_sub(t),
        };

        thread::sleep(sleep_time);
    }
}

/// Run a real stand and actually perform sensor I/O.
#[cfg(not(feature = "sim"))]
fn run_stand_real(
    stream_server: &sync::LazyLock<stream::server::StreamServer>,
    mut command_server: command::server::CommandServer<SingleClientTcpListener>,
) {
    const I2C_BUS: &'static str = "/dev/i2c-2";
    const GPIO_CHIP: &'static str = "/dev/gpiochip0";
    const SPI_DEVICE: &'static str = "/dev/spidev0.0";

    let i2c = Arc::new(RwLock::new(match i2c::Bus::open(I2C_BUS) {
        Ok(i2c) => {
            nile_common::info!(TAG, "Opened I2C bus '{I2C_BUS}'.");
            i2c
        }

        Err(e) => {
            nile_common::critical!(TAG, "Could not open I2C: {}", e);
            exit(1);
        }
    }));

    let dsub_controller = match dsub::NileDsubController::open(i2c.clone()) {
        Ok(dsub) => {
            nile_common::info!(TAG, "Connected to NILE DSUB Controller.");
            dsub
        }

        Err(e) => {
            nile_common::critical!(TAG, "Could not open NILE DSUB Controller: {}", e);
            exit(1);
        }
    };

    let spi = match SpiChipSelect::open(SPI_DEVICE, GPIO_CHIP) {
        Ok(spi) => {
            nile_common::info!(
                TAG,
                "Started SPI bus using '{SPI_DEVICE}' for SPI and '{GPIO_CHIP}' for chip select."
            );
            spi
        }

        Err(e) => {
            nile_common::critical!(TAG, "Failed to open SPI chip select: {}", e);
            exit(1);
        }
    };

    let mut sensors = match sensors::init_sensors(&spi) {
        Ok(s) => s,
        Err(e) => {
            nile_common::critical!(TAG, "Failed to initialize sensors: {}", e);
            exit(1);
        }
    };

    let stream_handle = match stream_server.declare("Stand State".to_string(), stand_state_format())
    {
        Ok(h) => h,
        Err(e) => {
            nile_common::critical!(TAG, "Failed to declare stand state stream format: {}", e);
            exit(1);
        }
    };

    let mut total_updates = 0;
    let mut last_print = time::MonoTime::now().unwrap_or_default();

    loop {
        if let Err(e) = command_server.handle_next_command(|command: command::controls::Control| {
            const TAG: &'static str = "Command Handler";
            nile_common::info!(TAG, "Got command: {:?}", command);
            Ok(command::CommandResponseKind::Success)
        }) {
            nile_common::error!(TAG, "Error running command handler: {}", e);
        }

        let state = sensors.sample();

        if let Err(e) = stream_server.update(stream_handle, state.into()) {
            nile_common::error!(TAG, "Failed to update state: {}", e);
        }

        total_updates += 1;

        if last_print.since().unwrap_or_default() >= PRINT_PERIOD {
            nile_common::info!(TAG, "Produced {} total updates", total_updates);
            last_print = time::MonoTime::now().unwrap_or_default();
        }
    }
}
