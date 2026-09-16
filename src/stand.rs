//! Highest level call that actually starts the stand's job, including simulation modes.

// common imports
use nile_common::{
    command::{self, server::SingleClientTcpListener},
    stream, time,
};
use std::{process::exit, sync, time::Duration};

// real stand imports
#[cfg(not(feature = "sim"))]
use crate::{chip_select::SpiChipSelect, drivers::dsub, i2c, sensors, stand_config::StandConfig};
#[cfg(not(feature = "sim"))]
use std::{
    fs,
    sync::{Arc, RwLock},
};

// simulation imports
#[cfg(feature = "sim")]
use nile_common::stream::raw::{Dec, DecHandle, Value};
#[cfg(feature = "sim")]
use std::thread;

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

/// Run a real stand and actually perform sensor I/O.
#[cfg(not(feature = "sim"))]
fn run_stand_real(
    stream_server: &sync::LazyLock<stream::server::StreamServer>,
    mut command_server: command::server::CommandServer<SingleClientTcpListener>,
) {
    const I2C_BUS: &'static str = "/dev/i2c-2";
    const GPIO_CHIP: &'static str = "/dev/gpiochip0";
    const SPI_DEVICE: &'static str = "/dev/spidev0.0";

    let config_text = fs::read_to_string("config.toml").unwrap();
    let config: StandConfig = ron::from_str(&config_text).unwrap();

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

    let mut sensors = sensors::init_sensors(config, &spi, stream_server);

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

        sensors.sample(stream_server);

        total_updates += 1;

        if last_print.since().unwrap_or_default() >= PRINT_PERIOD {
            nile_common::info!(TAG, "Produced {} total updates", total_updates);
            last_print = time::MonoTime::now().unwrap_or_default();
        }
    }
}

/// Run the sim/spoof stand.
#[cfg(feature = "sim")]
fn run_stand_sim(
    stream_server: &sync::LazyLock<stream::server::StreamServer>,
    mut command_server: command::server::CommandServer<SingleClientTcpListener>,
) {
    const COMMAND_PERIOD: Duration = Duration::from_millis(10);

    let mut total_updates = 0;
    let mut last_print = time::MonoTime::now().unwrap_or_default();
    let mut last_command_handle = time::MonoTime::now().unwrap_or_default();

    let decs = declare_spoof(stream_server);

    loop {
        let start_time = match time::MonoTime::now() {
            Err(e) => {
                nile_common::critical!(TAG, "Could not get `MonoTime`: {}", e);
                exit(1);
            }

            Ok(t) => t,
        };

        spoof(&decs, stream_server);

        if last_command_handle.since().unwrap() >= COMMAND_PERIOD {
            if let Err(e) =
                command_server.handle_next_command(|command: command::controls::Control| {
                    const TAG: &'static str = "Command Handler";
                    nile_common::info!(TAG, "Got command: {:?}", command);
                    Ok(command::CommandResponseKind::Success)
                })
            {
                nile_common::error!(TAG, "Error running command handler: {}", e);
            }

            last_command_handle = time::MonoTime::now().unwrap();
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

#[cfg(feature = "sim")]
fn declare_spoof(
    stream_server: &sync::LazyLock<stream::server::StreamServer>,
) -> Vec<(DecHandle, Dec)> {
    let decs = [
        ("Oxodizer Tank Pressure (PSIG)".to_string(), Dec::F32),
        ("Fuel Tank Pressure (PSIG)".to_string(), Dec::F32),
        ("Oxodizer Run Pressure (PSIG)".to_string(), Dec::F32),
        ("Fuel Run Pressure (PSIG)".to_string(), Dec::F32),
        ("Oxodizer Fill Pressure (PSIG)".to_string(), Dec::F32),
        (
            "Oxodizer Tank Scale (lbs)".to_string(),
            Dec::Group(vec![
                ("Oxodizer Tank Scale (lbs)".to_string(), Dec::F32),
                ("Load Cell 0".to_string(), Dec::F32),
                ("Load Cell 1".to_string(), Dec::F32),
            ]),
        ),
        (
            "Fuel Tank Scale (lbs)".to_string(),
            Dec::Group(vec![
                ("Fuel Tank Scale (lbs)".to_string(), Dec::F32),
                ("Load Cell 0".to_string(), Dec::F32),
                ("Load Cell 1".to_string(), Dec::F32),
            ]),
        ),
        (
            "Thrust Scale (lbs)".to_string(),
            Dec::Group(vec![
                ("Thrust Scale (lbs)".to_string(), Dec::F32),
                ("Load Cell 0".to_string(), Dec::F32),
                ("Load Cell 1".to_string(), Dec::F32),
                ("Load Cell 2".to_string(), Dec::F32),
            ]),
        ),
    ];

    let mut ret: Vec<(DecHandle, Dec)> = Vec::new();

    for (name, format) in decs {
        match stream_server.declare(name.clone(), format.clone()) {
            Ok(handle) => ret.push((handle, format)),
            Err(e) => {
                nile_common::error!(TAG, "Failed to declare '{name}' on `StreamServer`: {e}")
            }
        }
    }

    ret
}

#[cfg(feature = "sim")]
fn spoof(decs: &[(DecHandle, Dec)], stream_server: &sync::LazyLock<stream::server::StreamServer>) {
    for (handle, format) in decs {
        let value = create_spoof_value(format);

        if let Err(e) = stream_server.update(*handle, value) {
            nile_common::error!(TAG, "Error updating value with handle {handle}: {e}");
        }
    }
}

#[cfg(feature = "sim")]
fn create_spoof_value(dec: &Dec) -> Value {
    match dec {
        Dec::F32 => Value::F32(rand::random()),
        Dec::F64 => Value::F64(rand::random()),
        Dec::I16 => Value::I16(rand::random()),
        Dec::I32 => Value::I32(rand::random()),
        Dec::I64 => Value::I64(rand::random()),
        Dec::U16 => Value::U16(rand::random()),
        Dec::U32 => Value::U32(rand::random()),
        Dec::U64 => Value::U64(rand::random()),

        Dec::Enumeration(hash_map) => {
            let keys: Vec<i32> = hash_map.keys().map(|x| *x).collect();
            let e = rand::random_range(0..keys.len());
            Value::Enumeration(keys[e])
        }

        Dec::Record(items) => {
            Value::Record(items.iter().map(|i| create_spoof_value(&i.1)).collect())
        }

        Dec::ADT(hash_map) => {
            let keys: Vec<i32> = hash_map.keys().map(|x| *x).collect();
            let variant = rand::random_range(0..keys.len());

            Value::ADT(
                keys[variant],
                Box::new(create_spoof_value(&hash_map.get(&keys[variant]).unwrap().1)),
            )
        }

        Dec::Group(items) => Value::Group(items.iter().map(|i| create_spoof_value(&i.1)).collect()),
    }
}
