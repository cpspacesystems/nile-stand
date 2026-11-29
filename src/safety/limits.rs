//! Hard and soft limits which may trigger faults on the stand. These are configurable.

use crate::{
    safety::faults::{self, FaultRecord},
    sensors::{SampleConsumer, SensorId},
};
use nile_common::time;
use serde::{Deserialize, Serialize};
use std::{collections::BTreeMap, fs, io, process::exit, sync::mpsc::TryRecvError, time::Duration};

const TAG: &'static str = "Limits";

const CONFIG_FILE_NAME: &'static str = "NILE Limit Config.ron";
const CONFIG_FILE_SEARCH: [&'static str; 2] = [".", "/etc/NILE Stand/"];

const SOFT_LIMIT_LENGTH: Duration = Duration::from_millis(250);

/// Create a new [`LimitCheck`] by reading the limit config. This function exits on failure.
///
/// [`LimitCheck`]: LimitCheck
pub fn limit_check_from_config(
    fault_record: faults::FaultRecord,
    consumer: SampleConsumer,
) -> LimitCheck {
    let limits = match read_config() {
        Ok(config) => config_to_limits(config, &consumer.sensor_name_map),
        Err(e) => {
            nile_common::critical!(TAG, "Failed to read limit config: {}", e);
            exit(1)
        }
    };

    LimitCheck::new(fault_record, consumer, limits)
}

/// A record containing sensor histories which can check limits and trigger faults as appropriate.
pub struct LimitCheck {
    fault_record: FaultRecord,
    consumer: SampleConsumer,
    sample_map: BTreeMap<SensorId, Vec<(time::MonoTime, f32)>>,
    limits: Limits,
}

/// A set of limits on [`SensorId`]s.
///
/// [`SensorId`]: SensorId
struct Limits {
    map: BTreeMap<SensorId, f32>,
}

/// A config for limits on sensors, which are addressed via names.
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq, Default)]
pub struct LimitConfig {
    limits: Vec<LimitConfigLimit>,
}

/// An individual limit within the config.
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct LimitConfigLimit {
    name: String,
    limit: f32,
}

impl LimitCheck {
    /// Check limits, raising faults if the limit check fails.
    pub fn check_limits(&mut self) {
        self.prune();

        for (id, limit) in self.limits.map.iter() {
            let samples = match self.sample_map.get(&id) {
                Some(s) => s,
                None => {
                    self.fault_record.trigger(faults::Fault::SensorConnection);
                    continue;
                }
            };

            // We might want to do something more sophisticated than an average potentially.
            let avg = samples.iter().map(|(_, s)| s).sum::<f32>() / samples.len() as f32;

            if avg > *limit {
                nile_common::warning!(TAG, "Hit soft limit ({}) for sensor ID {}!", limit, id);
                self.fault_record.trigger(faults::Fault::SensorSoftLimitHit);
            }
        }
    }

    /// Receive new sensor samples for further limit checks.
    pub fn recv(&mut self) {
        loop {
            match self.consumer.sample_rx.try_recv() {
                Ok(sample) => self.add_sample(sample),

                Err(TryRecvError::Empty) => (),

                Err(TryRecvError::Disconnected) => {
                    self.fault_record
                        .trigger(faults::Fault::SensorChannelDisconnected);
                }
            }
        }
    }

    /// Create a new [`LimitCheck`] which will use values from the given [`SampleConsumer`] to check
    /// sensor limits against the given [`Limits`].
    ///
    /// [`Limits`]: Limits
    /// [`LimitCheck`]: LimitCheck
    /// [`SampleConsumer`]: SampleConsumer
    fn new(
        fault_record: faults::FaultRecord,
        consumer: SampleConsumer,
        limits: Limits,
    ) -> LimitCheck {
        LimitCheck {
            fault_record,
            consumer,
            sample_map: BTreeMap::new(),
            limits,
        }
    }

    /// Prune the sensor history to only contain values within a period of [`SOFT_LIMIT_LENGTH`].
    ///
    /// [`SOFT_LIMIT_LENGTH`]: SOFT_LIMIT_LENGTH
    fn prune(&mut self) {
        let now = match time::MonoTime::now() {
            Ok(t) => t,
            Err(e) => {
                nile_common::error!(TAG, "Failed to get time: {}", e);
                self.fault_record.trigger(faults::Fault::Timing);
                return;
            }
        };

        for v in self.sample_map.iter_mut() {
            *v.1 =
                v.1.into_iter()
                    .filter(|(t, _)| now.delta(t) <= SOFT_LIMIT_LENGTH)
                    .map(|&mut x| x)
                    .collect();
        }
    }

    /// Add a sample to the history.
    fn add_sample(&mut self, (id, value): (SensorId, f32)) {
        let timestamp = match time::MonoTime::now() {
            Ok(t) => t,
            Err(e) => {
                nile_common::error!(TAG, "Could not get timestamp: {}.", e);
                self.fault_record.trigger(faults::Fault::Timing);
                return;
            }
        };

        self.sample_map
            .entry(id)
            .and_modify(|v| v.push((timestamp, value)))
            .or_insert(vec![(timestamp, value)]);
    }
}

/// Convert a [`LimitConfig`] into [`Limits`] using the given map to convert names to [`SensorId`]s.
///
/// [`Limit`]: Limit
/// [`LimitConfig`]: LimitConfig
/// [`SensorId`]: SensorId
fn config_to_limits(config: LimitConfig, name_map: &BTreeMap<String, SensorId>) -> Limits {
    Limits {
        map: config
            .limits
            .into_iter()
            .filter_map(|lim| {
                let id = *name_map.get(&lim.name)?;
                Some((id, lim.limit))
            })
            .collect(),
    }
}

/// Read a [`LimitConfig`] from standard locations.
///
/// [`LimitConfig`]: LimitConfig
fn read_config() -> io::Result<LimitConfig> {
    for search_dir in CONFIG_FILE_SEARCH {
        let path = format!("{search_dir}/{CONFIG_FILE_NAME}");
        nile_common::info!(TAG, "Checking '{path}' for limit config ...");

        let metadata = fs::metadata(&path)?;

        if metadata.is_file() {
            nile_common::info!(TAG, "Found limit config at '{path}'.");

            let text = fs::read_to_string(path)?;
            nile_common::debug!(TAG, "Limit config text: {text}");

            let config = match ron::de::from_str(&text) {
                Ok(c) => c,
                Err(e) => {
                    nile_common::error!(TAG, "Could not parse limit config: {}", e);
                    return Err(io::Error::new(io::ErrorKind::InvalidData, e.to_string()));
                }
            };

            return Ok(config);
        }
    }

    nile_common::warning!(TAG, "No limit config found, using default!");
    Ok(LimitConfig::default())
}
