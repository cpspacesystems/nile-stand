//! Sensor agregation, sampling, spoofing, and streaming.

#[cfg(not(feature = "sim"))]
use crate::{
    chip_select::{SpiChipSelect, SpiError},
    drivers::ads1220::{self, Ads1220, ConfigOptions},
    stand_config::{SensorConfig, SensorType, StandConfig, port_number_spi_handle},
};
#[cfg(not(feature = "sim"))]
use nile_common::stream::{
    raw::{Dec, DecHandle, StreamError, Value},
    server::StreamServer,
};
#[cfg(not(feature = "sim"))]
use std::collections::BTreeMap;

const TAG: &'static str = "Sensors";

/// Config for pressure transducers.
#[cfg(not(feature = "sim"))]
fn ads_config_pt() -> ads1220::Config {
    ads1220::ConfigOptions {
        mux: ads1220::Mux::Compare0ToAVSS,
        gain: ads1220::Gain::Gain1,
        bypass_pga: true,

        mode_and_rate: ads1220::OperatingModeAndRate::TurboMode(ads1220::TurboModeRate::Rate1200),
        conversion_mode: ads1220::ConversionMode::ContinuousConversion,

        ..ConfigOptions::default()
    }
    .into()
}

/// Config for load cells.
#[cfg(not(feature = "sim"))]
fn ads_config_lc() -> ads1220::Config {
    ads1220::ConfigOptions {
        mux: ads1220::Mux::Compare0To3,
        gain: ads1220::Gain::Gain1,
        bypass_pga: true,

        mode_and_rate: ads1220::OperatingModeAndRate::TurboMode(ads1220::TurboModeRate::Rate1200),
        conversion_mode: ads1220::ConversionMode::ContinuousConversion,

        ..ConfigOptions::default()
    }
    .into()
}

/// Complete set of sensors on the NILE Stand, according to configuration.
#[cfg(not(feature = "sim"))]
pub struct Sensors<'spi> {
    sensor_map: BTreeMap<DecHandle, StreamedSensor<'spi>>,
}

/// Initialize all sensors from the given [`StandConfig`]. This will apply the appropriate ADS1220
/// config for the type of sensor selected and apply the given options from the config to the sensor
/// to adjust measurements.
///
/// This function may fail, but exits the program on doing so.
#[cfg(not(feature = "sim"))]
pub fn init_sensors<'spi>(
    config: StandConfig,
    spi: &'spi SpiChipSelect,
    stream: &StreamServer,
) -> Sensors<'spi> {
    let mut sensor_map: BTreeMap<DecHandle, StreamedSensor<'spi>> = BTreeMap::new();

    for sensor_config in config.sensors {
        let sensor = match init_sensor(stream, spi, sensor_config.clone()) {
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

#[cfg(not(feature = "sim"))]
impl<'spi> Sensors<'spi> {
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
#[cfg(not(feature = "sim"))]
enum StreamedSensor<'spi> {
    /// Simple individual sensor.
    Individual { name: String, ads: Ads1220<'spi> },

    /// "Sensor" which is made up of the sum of other sensors' measurements.
    SumOf {
        name: String,
        components: Vec<StreamedSensor<'spi>>,
    },
}

#[cfg(not(feature = "sim"))]
impl<'spi> StreamedSensor<'spi> {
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
    fn sample(&mut self) -> Result<Value, SpiError> {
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
#[cfg(not(feature = "sim"))]
fn init_sensor<'spi>(
    stream: &StreamServer,
    spi: &'spi SpiChipSelect,
    config: SensorConfig,
) -> Result<StreamedSensor<'spi>, SpiError> {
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

            // let handle = stream.declare(name, Dec::F32).unwrap();
            let ads = Ads1220::open(spi, port_number_spi_handle(port), config)
                .unwrap()
                .with_zero(zero_point)
                .with_scale(scale);

            Ok(StreamedSensor::Individual { name, ads })
        }

        SensorConfig::SumOf { name, components } => {
            let components = components
                .into_iter()
                .map(|config| init_sensor(stream, spi, config))
                .try_collect()?;

            Ok(StreamedSensor::SumOf { name, components })
        }
    }
}
