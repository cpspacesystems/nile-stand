//! Information/constant about the build, version, copyright, etc.

use nile_common::comms::stream::{
    raw::{Dec, StreamError, Value},
    server::StreamServer,
};

pub const VERSION_MAJOR: u16 = 2;
pub const VERSION_MINOR: u16 = 0;
pub const VERSION_PATCH: u16 = 0;

pub fn print_info() {
    println!(
        "NILE Stand Version {}.{}.{} (c) Evan Overman 2026",
        VERSION_MAJOR, VERSION_MINOR, VERSION_PATCH
    );
}

pub fn publish_version(stream: &StreamServer) -> Result<(), StreamError> {
    let handle = stream.declare(
        "NILE Stand Version".to_string(),
        Dec::Record(vec![
            ("Major".to_string(), Dec::U16),
            ("Minor".to_string(), Dec::U16),
            ("Patch".to_string(), Dec::U16),
        ]),
    )?;

    stream.update(
        handle,
        Value::Record(vec![
            Value::U16(VERSION_MAJOR),
            Value::U16(VERSION_MINOR),
            Value::U16(VERSION_PATCH),
        ]),
    )
}

pub fn publish_nile_common_version(stream: &StreamServer) -> Result<(), StreamError> {
    let handle = stream.declare(
        "NILE Common Version".to_string(),
        Dec::Record(vec![
            ("Major".to_string(), Dec::U16),
            ("Minor".to_string(), Dec::U16),
            ("Patch".to_string(), Dec::U16),
        ]),
    )?;

    stream.update(
        handle,
        Value::Record(vec![
            Value::U16(nile_common::VERSION_MAJOR),
            Value::U16(nile_common::VERSION_MINOR),
            Value::U16(nile_common::VERSION_PATCH),
        ]),
    )
}
