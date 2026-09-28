//! Dynamic configuration of sensors on the NILE stand.

use serde::{Deserialize, Serialize};
use std::{fs, io};

pub const TAG: &'static str = "Config";

pub const CONFIG_FILE_NAME: &'static str = "NILE Stand Config.ron";
pub const CONFIG_FILE_SEARCH: [&'static str; 2] = [".", "/etc/NILE Stand/"];

/// Read a config. This function searches for files names [`CONFIG_FILE_NAME`] within the
/// directories listed in [`CONFIG_FILE_SEARCH`] in the order of that array. Once one is found it is
/// parsed and returned. If none are found then the default is returned.
///
/// [`CONFIG_FILE_NAME`]: CONFIG_FILE_NAME
/// [`CONFIG_FILE_SEARCH`]: CONFIG_FILE_SEARCH
pub fn read_config() -> io::Result<StandConfig> {
    for search_dir in CONFIG_FILE_SEARCH {
        let path = format!("{search_dir}/{CONFIG_FILE_NAME}");
        nile_common::info!(TAG, "Checking '{path}' for config ...");

        let metadata = fs::metadata(&path)?;

        if metadata.is_file() {
            nile_common::info!(TAG, "Found config at '{path}'.");

            let text = fs::read_to_string(path)?;
            nile_common::debug!(TAG, "Config text: {text}");

            let config = match ron::de::from_str(&text) {
                Ok(c) => c,
                Err(e) => {
                    nile_common::error!(TAG, "Could not parse config: {}", e);
                    return Err(io::Error::new(io::ErrorKind::InvalidData, e.to_string()));
                }
            };

            return Ok(config);
        }
    }

    nile_common::warning!(TAG, "No config found, using default!");
    Ok(StandConfig::default())
}

/// A config constructed at runtime, usually by comand line parameters.
#[derive(Clone, Copy, Default)]
pub struct RuntimeConfig {
    pub disable_controls: bool,
}

/// Parent structure holding all configs of individual sensors.
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct StandConfig {
    pub stream_port: u16,
    pub command_port: u16,
    pub sensors: Vec<SensorConfig>,
}

/// A single publishing unit, this can be a single sensor or a combination who work in tandom to
/// produce a single measurement.
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub enum SensorConfig {
    /// Produce a single measurement directly from the sensor.
    Individual {
        /// Name of the sensor.
        name: String,

        /// Type of the sensor, used to decide what low level config to apply to the ADC.
        sensor_type: SensorType,

        /// The voltage which represents zero.
        zero_point: f32,

        /// What real unit quantity is represented per volt, e.g. 40PSI/V.
        scale: f32,

        /// The port number that this sensor is plugged into.
        port: u16,
    },

    /// Take a sum of multiple measurements to produce one measurement.
    SumOf {
        /// Name of the sum.
        name: String,

        /// The individual sensors making up this sum.
        components: Vec<SensorConfig>,
    },
}

#[cfg(not(feature = "sim"))]
impl SensorConfig {
    /// Get the name of the sensor.
    pub fn name(&self) -> &str {
        match self {
            SensorConfig::Individual { name, .. } => &name,
            SensorConfig::SumOf { name, .. } => &name,
        }
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Debug, Serialize, Deserialize)]
pub enum SensorType {
    LoadCell,
    PressureTransducer,
}

impl Default for StandConfig {
    fn default() -> Self {
        Self {
            stream_port: 8369,
            command_port: 8370,
            sensors: vec![
                SensorConfig::SumOf {
                    name: "Oxodizer Tank Scale (lbs)".to_string(),
                    components: vec![
                        SensorConfig::Individual {
                            name: "Load Cell 0".to_string(),
                            sensor_type: SensorType::LoadCell,
                            zero_point: 0f32,
                            scale: 1f32,
                            port: 0,
                        },
                        SensorConfig::Individual {
                            name: "Load Cell 1".to_string(),
                            sensor_type: SensorType::LoadCell,
                            zero_point: 0f32,
                            scale: 1f32,
                            port: 1,
                        },
                    ],
                },
                SensorConfig::SumOf {
                    name: "Fuel Tank Scale (lbs)".to_string(),
                    components: vec![
                        SensorConfig::Individual {
                            name: "Load Cell 0".to_string(),
                            sensor_type: SensorType::LoadCell,
                            zero_point: 0f32,
                            scale: 1f32,
                            port: 2,
                        },
                        SensorConfig::Individual {
                            name: "Load Cell 1".to_string(),
                            sensor_type: SensorType::LoadCell,
                            zero_point: 0f32,
                            scale: 1f32,
                            port: 3,
                        },
                    ],
                },
                SensorConfig::SumOf {
                    name: "Thrust Scale (lbs)".to_string(),
                    components: vec![
                        SensorConfig::Individual {
                            name: "Load Cell 0".to_string(),
                            sensor_type: SensorType::LoadCell,
                            zero_point: 0f32,
                            scale: 1f32,
                            port: 4,
                        },
                        SensorConfig::Individual {
                            name: "Load Cell 1".to_string(),
                            sensor_type: SensorType::LoadCell,
                            zero_point: 0f32,
                            scale: 1f32,
                            port: 5,
                        },
                        SensorConfig::Individual {
                            name: "Load Cell 2".to_string(),
                            sensor_type: SensorType::LoadCell,
                            zero_point: 0f32,
                            scale: 1f32,
                            port: 6,
                        },
                    ],
                },
                SensorConfig::Individual {
                    name: "Oxodizer Tank Pressure (PSIG)".to_string(),
                    sensor_type: SensorType::PressureTransducer,
                    zero_point: 0f32,
                    scale: 1f32,
                    port: 7,
                },
                SensorConfig::Individual {
                    name: "Oxodizer Run Pressure (PSIG)".to_string(),
                    sensor_type: SensorType::PressureTransducer,
                    zero_point: 0f32,
                    scale: 1f32,
                    port: 8,
                },
                SensorConfig::Individual {
                    name: "Fuel Tank Pressure (PSIG)".to_string(),
                    sensor_type: SensorType::PressureTransducer,
                    zero_point: 0f32,
                    scale: 1f32,
                    port: 9,
                },
                SensorConfig::Individual {
                    name: "Fuel Run Pressure (PSIG)".to_string(),
                    sensor_type: SensorType::PressureTransducer,
                    zero_point: 0f32,
                    scale: 1f32,
                    port: 10,
                },
                SensorConfig::Individual {
                    name: "Oxodizer Fill Pressure (PSIG)".to_string(),
                    sensor_type: SensorType::PressureTransducer,
                    zero_point: 0f32,
                    scale: 1f32,
                    port: 11,
                },
            ],
        }
    }
}

#[cfg(test)]
mod tests {
    use crate::stand_config::StandConfig;

    #[test]
    fn config_ron_roundtrip() {
        let config = StandConfig::default();
        let ron_text = ron::to_string(&config).unwrap();
        let de_config: StandConfig = ron::from_str(&ron_text).unwrap();
        assert_eq!(config, de_config);
    }
}
