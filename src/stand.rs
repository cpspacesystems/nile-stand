//! Highest level call that actually starts the stand's job, including simulation modes.

// common imports
use crate::stand_config::{RuntimeConfig, StandConfig};
use nile_common::comms::{
    commands::server::{CommandServer, SingleClientTcpListener},
    stream::server::StreamServer,
};
use std::{
    process::exit,
    sync::{
        Arc,
        atomic::{self, AtomicBool},
    },
};

// real stand imports
#[cfg(not(feature = "sim"))]
use crate::{
    command_handling,
    drivers::dsub::{self, NileDsubController},
    i2c, pneumatics,
    safety::{classification, faults, limits},
    sensors,
};
#[cfg(not(feature = "sim"))]
use std::{fmt::Display, path::Path, sync::RwLock};

// simulation imports
#[cfg(feature = "sim")]
use nile_common::{
    comms::{
        commands,
        stream::raw::{Dec, DecHandle, Value},
    },
    time,
};
#[cfg(feature = "sim")]
use std::{thread, time::Duration};

const TAG: &'static str = "Stand";

#[cfg(not(feature = "sim"))]
const I2C_BUS: &'static str = "/dev/i2c-1";

/// Run the stand, differing to the selected cargo feature to determine if we are running a
/// simulation stand or a real stand.
pub fn run_stand(
    config: &StandConfig,
    runtime_config: &RuntimeConfig,
    stream_server: &StreamServer,
    command_server: CommandServer<SingleClientTcpListener>,
) -> ! {
    #[cfg(feature = "sim")]
    run_stand_sim(config, runtime_config, stream_server, command_server);

    #[cfg(not(feature = "sim"))]
    run_stand_real(config, runtime_config, stream_server, command_server);
}

/// Run a real stand and actually perform sensor I/O.
#[cfg(not(feature = "sim"))]
fn run_stand_real(
    config: &StandConfig,
    runtime_config: &RuntimeConfig,
    stream_server: &StreamServer,
    command_server: CommandServer<SingleClientTcpListener>,
) -> ! {
    let fault_record = faults::FaultRecord::new();

    let i2c = Arc::new(RwLock::new(init_i2c(I2C_BUS)));
    let dsub_controller = match runtime_config.disable_controls {
        true => None,
        false => Some(Arc::new(init_dsub(i2c))),
    };

    let sensors = sensors::init_sensors(config, stream_server);
    let (sampler_handles, sample_consumer) =
        sensors.spawn_sample_threads(fault_record.clone(), stream_server);
    let mut limit_check = limits::limit_check_from_config(fault_record.clone(), sample_consumer);

    let classification = dsub_controller
        .clone()
        .map(|dsub| init_classification(fault_record.clone(), dsub));

    let command_join_handle = command_handling::spawn_command_handler(
        command_server,
        dsub_controller.clone(),
        classification.clone(),
    );

    // Some telemetry values we produce manually

    let valve_state_handle = pneumatics::declare_state(stream_server);
    let class_handles = classification::declare_classification_values(stream_server);
    let fault_handle = faults::declare_fault_values(stream_server, &fault_record);

    // Keep process alive and report valve state:

    let signaled_exit = exit_signal_hook();
    while !signaled_exit.load(atomic::Ordering::Relaxed) {
        if let Some(ref class) = classification {
            let state = class.update();
            pneumatics::update_state(stream_server, valve_state_handle, state);
            classification::update_values(stream_server, class, class_handles);
        }

        faults::update_fault_values(stream_server, fault_handle, &fault_record);

        limit_check.recv();
        limit_check.check_limits();
    }

    // Cleanup:

    nile_common::info!(TAG, "Exit signal received ...");

    nile_common::info!(TAG, "Shutting down command server ...");
    command_join_handle.shutdown();

    nile_common::info!(TAG, "Stopping sample threads ...");
    sampler_handles.stop();

    exit(0)
}

/// Register hooks on termination signals.
fn exit_signal_hook() -> Arc<AtomicBool> {
    let signaled_exit = Arc::new(AtomicBool::new(false));

    for sig in signal_hook::consts::TERM_SIGNALS {
        if let Err(e) = signal_hook::flag::register(*sig, signaled_exit.clone()) {
            nile_common::error!(TAG, "Failed to register signal hook: {}", e);
            exit(1);
        }
    }

    signaled_exit
}

/// Run the sim/spoof stand.
#[cfg(feature = "sim")]
fn run_stand_sim(
    _config: &StandConfig,
    _runtime_config: &RuntimeConfig,
    stream_server: &StreamServer,
    mut command_server: CommandServer<SingleClientTcpListener>,
) -> ! {
    let mut total_updates = 0;
    let mut last_print = time::MonoTime::now().unwrap_or_default();
    let mut last_command_handle = time::MonoTime::now().unwrap_or_default();

    let decs = declare_spoof(stream_server);

    let signaled_exit = exit_signal_hook();
    while !signaled_exit.load(atomic::Ordering::Relaxed) {
        let start_time = match time::MonoTime::now() {
            Err(e) => {
                nile_common::critical!(TAG, "Could not get `MonoTime`: {}", e);
                exit(1);
            }

            Ok(t) => t,
        };

        spoof(&decs, stream_server);

        if last_command_handle.since().unwrap() >= Duration::from_millis(20) {
            if let Err(e) =
                command_server.handle_next_command(|command: commands::controls::Control| {
                    const TAG: &'static str = "Command Handler";
                    nile_common::info!(TAG, "Got command: {:?}", command);
                    Ok(commands::CommandResponseKind::Success)
                })
            {
                nile_common::error!(TAG, "Error running command handler: {}", e);
            }

            last_command_handle = time::MonoTime::now().unwrap();
        }

        total_updates += 1;

        if last_print.since().unwrap_or_default() >= Duration::from_secs(5) {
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

    nile_common::info!(TAG, "Exit signal recieved ...");

    // Cleanup:

    if let Err(e) = command_server.disconnect_current_client() {
        nile_common::error!(TAG, "Failed to disconnect command client: {}", e);
    }

    exit(0)
}

/// Initialize I2C, logging and exiting on errors.
#[cfg(not(feature = "sim"))]
fn init_i2c<P>(path: P) -> i2c::Bus
where
    P: AsRef<Path> + Display,
{
    match i2c::Bus::open(path.as_ref()) {
        Ok(i2c) => {
            nile_common::info!(TAG, "Opened I2C bus '{path}'.");
            i2c
        }

        Err(e) => {
            nile_common::critical!(TAG, "Could not open I2C: {}", e);
            exit(1);
        }
    }
}

/// Initialize DSUB, logging and exiting on errors.
#[cfg(not(feature = "sim"))]
fn init_dsub(i2c: Arc<RwLock<i2c::Bus>>) -> dsub::NileDsubController {
    match dsub::NileDsubController::open(i2c.clone()) {
        Ok(dsub) => {
            nile_common::info!(TAG, "Connected to NILE DSUB Controller.");
            dsub
        }

        Err(e) => {
            nile_common::critical!(TAG, "Could not open NILE DSUB Controller: {}", e);
            exit(1);
        }
    }
}

/// Initialize classification, logging and exiting on errors.
#[cfg(not(feature = "sim"))]
fn init_classification(
    fault_record: faults::FaultRecord,
    dsub_controller: Arc<NileDsubController>,
) -> classification::StandClassification {
    match classification::StandClassification::new(fault_record, dsub_controller) {
        Ok(dsub) => {
            nile_common::info!(TAG, "Initialized stand classification.");
            dsub
        }

        Err(e) => {
            nile_common::critical!(TAG, "Could not initialize stand classification: {}", e);
            exit(1);
        }
    }
}

/// Declare stream values for spoofing the stand.
#[cfg(feature = "sim")]
fn declare_spoof(stream_server: &StreamServer) -> Vec<(DecHandle, Dec)> {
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

/// Spoof values declared by [`declare_spoof`], filling them with random values.
///
/// [`declare_spoof`]: declare_spoof
#[cfg(feature = "sim")]
fn spoof(decs: &[(DecHandle, Dec)], stream_server: &StreamServer) {
    for (handle, format) in decs {
        let value = create_spoof_value(format);

        if let Err(e) = stream_server.update(*handle, value) {
            nile_common::error!(TAG, "Error updating value with handle {handle}: {e}");
        }
    }
}

/// Create a random [`Value`] for the given [`Dec`].
///
/// [`Dec`]: Dec
/// [`Value`]: Value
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
