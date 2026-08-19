use nile_common::{
    critical,
    log::{self, TerminalTarget},
    stream::{self},
};
use std::{process::exit, sync};

use crate::{chip_select::SpiChipSelect, sensors::stand_state_format};

mod chip_select;
mod drivers;
mod sensors;

const TAG: &'static str = "Stand";

fn main() {
    // Still output basic logs before we start the server, may wish to start file logging now too.
    log::set_global_target(&TerminalTarget);

    static STREAM_SERVER: sync::LazyLock<stream::server::StreamServer> =
        sync::LazyLock::new(|| {
            match stream::server::StreamServer::bind_and_start("127.0.0.1:9880") {
                Ok(s) => s,
                Err(e) => {
                    critical!(TAG, "Failed to start `StreamServer`: {}!", e);
                    exit(1);
                }
            }
        });

    static LOG_TARGET: sync::LazyLock<log::CompoundTarget> =
        sync::LazyLock::new(|| log::compile(&TerminalTarget, &*STREAM_SERVER));

    log::set_global_target(&*LOG_TARGET);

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

    let stream_handle = match STREAM_SERVER.declare("Stand State".to_string(), stand_state_format())
    {
        Ok(h) => h,
        Err(e) => {
            nile_common::critical!(TAG, "Failed to declare stand state stream format: {}", e);
            exit(1);
        }
    };

    loop {
        let state = sensors.sample();

        if let Err(e) = STREAM_SERVER.update(stream_handle, state.into()) {
            nile_common::error!(TAG, "Failed to update state: {}", e);
        }
    }

    //     let value_group = Dec::Group(vec![
    //         ("Time".to_string(), Dec::F64),
    //         ("Thrust".to_string(), Dec::F64),
    //         ("Weight".to_string(), Dec::F64),
    //     ]);

    //     let handle = STREAM_SERVER
    //         .declare("group".to_string(), value_group)
    //         .unwrap();

    //     loop {
    //         let start_time = time::MonoTime::now().unwrap();

    //         let value = Value::Group(vec![
    //             Value::F64(time::MonoTime::now().unwrap_or_default().seconds()),
    //             Value::F64(time::MonoTime::now().unwrap_or_default().seconds()),
    //             Value::F64(time::MonoTime::now().unwrap_or_default().seconds()),
    //         ]);

    //         if let Err(e) = STREAM_SERVER.update(handle, value) {
    //             error!(TAG, "Error updating value: {}", e)
    //         }

    //         if start_time.since().unwrap().as_millis() < 20 {
    //             let wait = Duration::from_millis(20) - start_time.since().unwrap();
    //             thread::sleep(wait);
    //         }
    //     }
}
