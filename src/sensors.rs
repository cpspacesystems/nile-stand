//! Sensor agregation, sampling, spoofing, and streaming.

#![cfg(not(feature = "sim"))]

use crate::{
    drivers::ads1220::{self, Ads1220, ConfigOptions},
    ports::Port,
    safety::faults,
    stand_config::{SensorConfig, SensorType, StandConfig},
};
use nile_common::comms::stream::{
    raw::{Dec, DecHandle, StreamError, Value},
    server::StreamServer,
};
use std::{
    collections::BTreeMap,
    fmt::Display,
    io,
    sync::{
        Arc,
        atomic::{self, AtomicBool},
        mpsc,
    },
    thread::{self, JoinHandle},
};

const TAG: &'static str = "Sensors";

/// Config for pressure transducers.
pub fn ads_config_pt() -> ads1220::ConfigOptions {
    ads1220::ConfigOptions {
        mux: ads1220::Mux::Compare0ToAVSS,
        gain: ads1220::Gain::Gain1,
        bypass_pga: true,

        mode_and_rate: ads1220::OperatingModeAndRate::TurboMode(ads1220::TurboModeRate::Rate2000),
        conversion_mode: ads1220::ConversionMode::ContinuousConversion,

        drdy_mode: ads1220::DataReadyMode::UseDoutDrdyAndDrdy,

        ..ConfigOptions::default()
    }
}

/// Config for load cells.
pub fn ads_config_lc() -> ads1220::ConfigOptions {
    ads1220::ConfigOptions {
        mux: ads1220::Mux::Compare1To0,
        gain: ads1220::Gain::Gain1,
        bypass_pga: true,

        mode_and_rate: ads1220::OperatingModeAndRate::TurboMode(ads1220::TurboModeRate::Rate2000),
        conversion_mode: ads1220::ConversionMode::ContinuousConversion,

        reference: Some(5f32),

        voltage_ref: ads1220::VoltageReference::DedicatedExternalReference,
        switch: ads1220::PowerSwitchConfig::AlwaysOpen,

        drdy_mode: ads1220::DataReadyMode::UseDoutDrdyAndDrdy,

        ..ConfigOptions::default()
    }
}

/// Complete set of sensors on the NILE Stand, according to configuration.
pub struct Sensors {
    sensor_groups: BTreeMap<u16, BTreeMap<DecHandle, StreamedSensor>>,
}

/// A set of handles to working sample threads for sensor groups and a record of the most recent
pub struct SamplerHandles {
    should_stop: Arc<AtomicBool>,
    join_handles: Vec<JoinHandle<()>>,
}

pub struct SampleConsumer {
    pub sensor_name_map: BTreeMap<String, SensorId>,
    pub sample_rx: mpsc::Receiver<(SensorId, f32)>,
}

/// A unique, unstable ID for sensors.
#[derive(PartialEq, Eq, Clone, Copy, Debug, PartialOrd, Ord)]
pub struct SensorId {
    num: u16,
    port: u16,
}

/// Initialize all sensors from the given [`StandConfig`]. This will apply the appropriate ADS1220
/// config for the type of sensor selected and apply the given options from the config to the sensor
/// to adjust measurements.
///
/// This function may fail, but exits the program on doing so.
pub fn init_sensors<'spi>(config: &StandConfig, stream: &StreamServer) -> Sensors {
    let mut sensor_groups: BTreeMap<u16, BTreeMap<DecHandle, StreamedSensor>> = BTreeMap::new();

    for (i, sensor_config) in config.sensors.iter().enumerate() {
        let (sensor, port) = match init_sensor(i as _, stream, sensor_config.clone()) {
            Ok(s) => s,
            Err(e) => {
                nile_common::critical!(
                    TAG,
                    "Failed to initialize sensor '{}': {}",
                    sensor_config.name(),
                    e
                );

                std::process::exit(1);
            }
        };

        let dec_handle = match sensor.declare(stream) {
            Ok(handle) => handle,
            Err(e) => {
                nile_common::critical!(
                    TAG,
                    "Could not declare '{}' over stream: {}",
                    sensor_config.name(),
                    e
                );

                std::process::exit(1);
            }
        };

        let sensor_map = sensor_groups
            .entry(port.device_group())
            .or_insert(BTreeMap::new());

        sensor_map.insert(dec_handle, sensor);
    }

    Sensors { sensor_groups }
}

impl Sensors {
    /// Spawn a set of sampling threads for sensors, one per sensor group. Since NILE Stand uses SPI
    /// this is one thread per SPI bus. For compound sensors (like sum sensors), the principle group
    /// is used, that being whichever group the first single sensor in the compound sensor belongs
    /// to.
    pub fn spawn_sample_threads(
        self,
        fault_record: faults::FaultRecord,
        stream: &StreamServer,
    ) -> (SamplerHandles, SampleConsumer) {
        let should_stop = Arc::new(AtomicBool::new(false));
        let mut join_handles = Vec::new();

        let mut sensor_name_map = BTreeMap::new();
        let (sample_tx, sample_rx) = mpsc::channel();

        for (group, sensor_map) in self.sensor_groups {
            nile_common::info!(
                TAG,
                "Starting thread for sampling sensor group {} ...",
                group
            );

            sensor_name_map.append(
                &mut sensor_map
                    .iter()
                    .flat_map(|(_, sensor)| sensor.name_map())
                    .collect(),
            );

            let join_handle = spawn_sample_thread(
                fault_record.clone(),
                group,
                should_stop.clone(),
                stream.clone(),
                sensor_map,
                sample_tx.clone(),
            );

            join_handles.push(join_handle);
        }

        (
            SamplerHandles {
                should_stop,
                join_handles,
            },
            SampleConsumer {
                sensor_name_map,
                sample_rx,
            },
        )
    }
}

/// An initialized sensor intended for publishing values over a [`StreamServer`].
///
/// [`StreamServer`]: StreamServer
enum StreamedSensor {
    /// Simple individual sensor.
    Individual {
        name: String,
        id: SensorId,
        ads: Ads1220,
    },

    /// "Sensor" which is made up of the sum of other sensors' measurements.
    SumOf {
        name: String,
        id: SensorId,
        components: Vec<StreamedSensor>,
    },
}

impl StreamedSensor {
    /// Declare this [`StreamedSensor`] over the [`StreamServer`] and return the created
    /// [`DecHandle`].
    ///
    /// [`StreamServer`]: StreamServer
    /// [`StreamedSensor`]: StreamedSensor
    /// [`DecHandle`]: DecHandle
    fn declare(&self, stream: &StreamServer) -> Result<DecHandle, StreamError> {
        let (name, format) = self.stream_format();
        stream.declare(name, format)
    }

    /// Sample the [`StreamedSensor`], producing a [`Value`] which matches [`Dec`]s produced by
    /// [`stream_format`].
    ///
    /// [`Dec`]: Dec
    /// [`Value`]: Value
    /// [`StreamedSensor`]: StreamedSensor
    /// [`stream_format`]: StreamedSensor::stream_format
    fn sample(&mut self, sample_tx: &mpsc::Sender<(SensorId, f32)>) -> io::Result<Value> {
        /// Sum of all f32 values and the same within groups, not generally useful outside this
        /// functon since it only handles the cases we care about here.
        fn value_of(value: &Value) -> f32 {
            match value {
                Value::F32(v) => *v,
                Value::Group(values) => values.iter().map(|v| value_of(v)).sum(),
                _ => 0f32,
            }
        }

        match self {
            StreamedSensor::Individual { id, ads, .. } => {
                let sample = ads.get()?;

                if let Err(e) = sample_tx.send((*id, sample)) {
                    nile_common::error!(
                        TAG,
                        "Failed to send sample over channel for sensor ID {}: {}",
                        id,
                        e
                    );
                }

                Ok(Value::F32(sample))
            }

            StreamedSensor::SumOf { id, components, .. } => {
                let mut component_values: Vec<Value> = components
                    .iter_mut()
                    .map(|c| c.sample(sample_tx))
                    .try_collect()?;

                let sum = component_values.iter().map(value_of).sum();

                if let Err(e) = sample_tx.send((*id, sum)) {
                    nile_common::error!(
                        TAG,
                        "Failed to send sample over channel for sensor ID {}: {}",
                        id,
                        e
                    );
                }

                component_values.insert(0, Value::F32(sum));
                Ok(Value::Group(component_values))
            }
        }
    }

    /// Create a [`Dec`] and name for this [`StreamedSensor`] which will match created [`Value`]s
    /// for publishing.
    ///
    /// [`Dec`]: Dec
    /// [`Value`]: Value
    /// [`StreamedSensor`]: StreamedSensor
    fn stream_format(&self) -> (String, Dec) {
        match self {
            StreamedSensor::Individual { name, .. } => (name.clone(), Dec::F32),
            StreamedSensor::SumOf {
                name, components, ..
            } => {
                let mut group_members: Vec<(String, Dec)> = vec![(name.clone(), Dec::F32)];

                group_members.append(
                    &mut components
                        .iter()
                        .map(StreamedSensor::stream_format)
                        .collect(),
                );

                (name.clone(), Dec::Group(group_members))
            }
        }
    }

    /// Get this [`StreamedSensor`]'s name.
    ///
    /// [`StreamedSensor`]: StreamedSensor
    fn name(&self) -> &str {
        match self {
            StreamedSensor::Individual { name, .. } => name,
            StreamedSensor::SumOf { name, .. } => name,
        }
    }

    /// Create a map of all names and [`SensorId`]s for this sensor and any component sensors.
    ///
    /// [`SensorId`]: SensorId
    fn name_map(&self) -> BTreeMap<String, SensorId> {
        match self {
            StreamedSensor::Individual { name, id, .. } => BTreeMap::from([(name.to_owned(), *id)]),

            StreamedSensor::SumOf {
                name,
                id,
                components,
            } => {
                let mut map: BTreeMap<String, SensorId> = components
                    .iter()
                    .flat_map(StreamedSensor::name_map)
                    .collect();
                map.insert(name.to_owned(), *id);
                map
            }
        }
    }
}

/// Initialize an individual sensor according to the given [`SensorConfig`].
///
/// [`SensorConfig`]: SensorConfig
fn init_sensor<'spi>(
    num: u16,
    stream: &StreamServer,
    config: SensorConfig,
) -> io::Result<(StreamedSensor, Port)> {
    match config {
        SensorConfig::Individual {
            name,
            sensor_type,
            zero_point,
            scale,
            port,
        } => {
            let config = match sensor_type {
                SensorType::LoadCell => ads_config_lc(),
                SensorType::PressureTransducer => ads_config_pt(),
            };

            let id = SensorId { num, port };

            let port = Port::new(port).ok_or(io::Error::new(
                io::ErrorKind::NotFound,
                format!("Port {} does not exist!", port),
            ))?;

            nile_common::info!(TAG, "Initializing sensor '{}' with sensor ID {}.", name, id);

            let ads = Ads1220::open(port, config)?
                .with_zero(zero_point)
                .with_scale(scale);

            Ok((StreamedSensor::Individual { name, id, ads }, port))
        }

        SensorConfig::SumOf { name, components } => {
            let id = SensorId {
                num,
                port: u16::MAX,
            };

            nile_common::info!(TAG, "Initializing sensor '{}' with sensor ID {}.", name, id);

            let sensors: Vec<(StreamedSensor, Port)> = components
                .into_iter()
                .map(|config| init_sensor(num, stream, config))
                .try_collect()?;

            let (components, ports): (Vec<_>, Vec<_>) = sensors.into_iter().unzip();
            let port = *ports
                .first()
                .ok_or(io::Error::new(io::ErrorKind::NotFound, "No devices in sum"))?;

            Ok((
                StreamedSensor::SumOf {
                    name,
                    id,
                    components,
                },
                port,
            ))
        }
    }
}

impl SamplerHandles {
    /// Stop all sample threads.
    pub fn stop(self) {
        self.should_stop.store(true, atomic::Ordering::Relaxed);

        for jh in self.join_handles {
            if let Err(e) = jh.join() {
                nile_common::error!(TAG, "Joining sample thread gave error: {:?}", e);
            }
        }
    }
}

/// Spawn a sampling thread for sampling the given [`StreamedSensor`]s from the given group,
/// shutting down when `should_stop` is true and sending all sampled down `sample_tx`.
///
/// This function will also publish on the given [`StreamServer`].
///
/// [`StreamServer`]: StreamServer
/// [`StreamedSensor`]: StreamedSensor
fn spawn_sample_thread(
    fault_record: faults::FaultRecord,
    group: u16,
    should_stop: Arc<AtomicBool>,
    stream: StreamServer,
    sensor_map: BTreeMap<DecHandle, StreamedSensor>,
    sample_tx: mpsc::Sender<(SensorId, f32)>,
) -> JoinHandle<()> {
    let tag = format!("Sensor Group {}", group);
    thread::spawn(move || {
        sample_sensor_group(
            fault_record,
            tag,
            should_stop,
            stream,
            sensor_map,
            sample_tx,
        )
    })
}

fn sample_sensor_group(
    fault_record: faults::FaultRecord,
    tag: String,
    should_stop: Arc<AtomicBool>,
    stream: StreamServer,
    mut sensor_map: BTreeMap<DecHandle, StreamedSensor>,
    sample_tx: mpsc::Sender<(SensorId, f32)>,
) {
    nile_common::info!(
        &tag,
        "Started sampling thread for {} sensors.",
        sensor_map.len()
    );

    while !should_stop.load(atomic::Ordering::Relaxed) {
        for (handle, sensor) in sensor_map.iter_mut() {
            let value = match sensor.sample(&sample_tx) {
                Ok(v) => v,
                Err(e) => {
                    nile_common::error!(&tag, "Failed to sample sensor '{}': {}", sensor.name(), e);
                    fault_record.trigger(faults::Fault::SensorConnection);
                    continue;
                }
            };

            if let Err(e) = stream.update(*handle, value) {
                nile_common::error!(&tag, "Could not send update on stream: {}", e);
            }
        }
    }

    nile_common::info!(&tag, "Exiting thread.");
}

impl Display for SensorId {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{:#04X},{:#04X}", self.num, self.port)
    }
}
