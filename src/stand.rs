use nile_common::stream;
use std::{process::exit, sync};

#[cfg(not(feature = "sim"))]
use crate::{
    chip_select::SpiChipSelect,
    sensors::{self, stand_state_format},
};

#[cfg(feature = "sim")]
use crate::sensors::{spoof_sensors, stand_state_format};

const TAG: &'static str = "Stand";

/// Run the stand, differing to the selected cargo feature to determine if we are running a
/// simulation stand or a real stand.
pub fn run_stand(stream_server: &sync::LazyLock<stream::server::StreamServer>) {
    #[cfg(feature = "sim")]
    run_stand_sim(stream_server);

    #[cfg(not(feature = "sim"))]
    run_stand_real(stream_server);
}

/// Run the sim/spoof stand.
#[cfg(feature = "sim")]
fn run_stand_sim(stream_server: &sync::LazyLock<stream::server::StreamServer>) {
    let stream_handle = match stream_server.declare("Stand State".to_string(), stand_state_format())
    {
        Ok(h) => h,
        Err(e) => {
            nile_common::critical!(TAG, "Failed to declare stand state stream format: {}", e);
            exit(1);
        }
    };

    loop {
        let state = spoof_sensors();

        if let Err(e) = stream_server.update(stream_handle, state.into()) {
            nile_common::error!(TAG, "Failed to update state: {}", e);
        }
    }
}

/// Run a real stand and actually perform sensor I/O.
#[cfg(not(feature = "sim"))]
fn run_stand_real(stream_server: &sync::LazyLock<stream::server::StreamServer>) {
    let spi = match SpiChipSelect::open() {
        Ok(spi) => spi,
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

    loop {
        let state = sensors.sample();

        if let Err(e) = stream_server.update(stream_handle, state.into()) {
            nile_common::error!(TAG, "Failed to update state: {}", e);
        }
    }
}
