//! Sensor agregation, sampling, spoofing, and streaming.

#![cfg(not(feature = "sim"))]

use crate::{
    drivers::ads1220::{self, Ads1220, ConfigOptions},
    ports::Port,
    stand_config::{SensorConfig, SensorType, StandConfig},
};
use nile_common::comms::stream::{
    raw::{Dec, DecHandle, StreamError, Value},
    server::StreamServer,
};
use std::{collections::BTreeMap, io};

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
    sensor_map: BTreeMap<DecHandle, StreamedSensor>,
}

/// Initialize all sensors from the given [`StandConfig`]. This will apply the appropriate ADS1220
/// config for the type of sensor selected and apply the given options from the config to the sensor
/// to adjust measurements.
///
/// This function may fail, but exits the program on doing so.
pub fn init_sensors<'spi>(config: &StandConfig, stream: &StreamServer) -> Sensors {
    let mut sensor_map: BTreeMap<DecHandle, StreamedSensor> = BTreeMap::new();

    for sensor_config in config.sensors.iter() {
        let sensor = match init_sensor(stream, sensor_config.clone()) {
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

        let _ = sensor_map.insert(dec_handle, sensor);
    }

    Sensors { sensor_map }
}

impl Sensors {
    /// Sample each sensor and publish it over the given [`StreamServer`].
    ///
    /// [`StreamServer`]: StreamServer
    pub fn sample(&mut self, stream: &StreamServer) {
        for (dec_handle, streamed_sensor) in self.sensor_map.iter_mut() {
            let sample = match streamed_sensor.sample() {
                Ok(s) => s,
                Err(e) => {
                    nile_common::error!(
                        TAG,
                        "Failed to sample '{}': {}",
                        streamed_sensor.name(),
                        e
                    );
                    continue;
                }
            };

            if let Err(e) = stream.update(*dec_handle, sample) {
                nile_common::error!(
                    TAG,
                    "Failed to update '{}' over stream: {}",
                    streamed_sensor.name(),
                    e
                );
            }
        }
    }
}

/// An initialized sensor intended for publishing values over a [`StreamServer`].
///
/// [`StreamServer`]: StreamServer
enum StreamedSensor {
    /// Simple individual sensor.
    Individual { name: String, ads: Ads1220 },

    /// "Sensor" which is made up of the sum of other sensors' measurements.
    SumOf {
        name: String,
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
    fn sample(&mut self) -> io::Result<Value> {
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
            StreamedSensor::Individual { ads, .. } => Ok(Value::F32(ads.get()?)),
            StreamedSensor::SumOf { components, .. } => {
                let mut component_values: Vec<Value> =
                    components.iter_mut().map(Self::sample).try_collect()?;
                let sum = component_values.iter().map(value_of).sum();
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
            StreamedSensor::SumOf { name, components } => {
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
}

/// Initialize an individual sensor according to the given [`SensorConfig`].
///
/// [`SensorConfig`]: SensorConfig
fn init_sensor<'spi>(stream: &StreamServer, config: SensorConfig) -> io::Result<StreamedSensor> {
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

            let port = match Port::new(port) {
                Some(p) => p,
                None => {
                    return Err(io::Error::new(
                        io::ErrorKind::NotFound,
                        format!("Port {} does not exist!", port),
                    ));
                }
            };

            let ads = Ads1220::open(port, config)
                .unwrap()
                .with_zero(zero_point)
                .with_scale(scale);

            Ok(StreamedSensor::Individual { name, ads })
        }

        SensorConfig::SumOf { name, components } => {
            let components = components
                .into_iter()
                .map(|config| init_sensor(stream, config))
                .try_collect()?;

            Ok(StreamedSensor::SumOf { name, components })
        }
    }
}
