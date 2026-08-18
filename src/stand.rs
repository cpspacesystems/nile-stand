use nile_common::stream::raw::{Dec, Declaration, Value};

use crate::{
    chip_select::{SpiChipSelect, SpiDeviceHandle, SpiError},
    drivers::ads1220::{self, Ads1220, ConfigOptions},
};

const TAG: &'static str = "Sensors";

const COUNT_PT_OX: usize = 3;
const COUNT_PT_FUEL: usize = 3;

const HANDLE_OX_PT0: SpiDeviceHandle = SpiDeviceHandle::new(0);
const HANDLE_OX_PT1: SpiDeviceHandle = SpiDeviceHandle::new(0);
const HANDLE_OX_PT2: SpiDeviceHandle = SpiDeviceHandle::new(0);

const HANDLE_OX_LC0: SpiDeviceHandle = SpiDeviceHandle::new(0);
const HANDLE_OX_LC1: SpiDeviceHandle = SpiDeviceHandle::new(0);

const HANDLE_FUEL_PT0: SpiDeviceHandle = SpiDeviceHandle::new(0);
const HANDLE_FUEL_PT1: SpiDeviceHandle = SpiDeviceHandle::new(0);
const HANDLE_FUEL_PT2: SpiDeviceHandle = SpiDeviceHandle::new(0);

const HANDLE_FUEL_LC0: SpiDeviceHandle = SpiDeviceHandle::new(0);
const HANDLE_FUEL_LC1: SpiDeviceHandle = SpiDeviceHandle::new(0);

const HANDLE_THRUST_LC0: SpiDeviceHandle = SpiDeviceHandle::new(0);
const HANDLE_THRUST_LC1: SpiDeviceHandle = SpiDeviceHandle::new(0);
const HANDLE_THRUST_LC2: SpiDeviceHandle = SpiDeviceHandle::new(0);

pub struct Sensors<'spi> {
    oxodizer_pts: [Ads1220<'spi>; COUNT_PT_OX],
    oxodizer_lcs: [Ads1220<'spi>; 2],

    fuel_pts: [Ads1220<'spi>; COUNT_PT_FUEL],
    fuel_lcs: [Ads1220<'spi>; 2],

    thrust_lcs: [Ads1220<'spi>; 3],
}

pub struct StandState {
    /// Pressures measured from the oxodizer pressure transducers. The length and order of this
    /// array will have parity with that of the sensors themselves in [`Sensors`].
    ///
    /// [`Sensors`]: Sensors
    oxodizer_pressures: [f32; COUNT_PT_OX],

    /// Weight of the oxodizer in pounds.
    oxodizer_weight: f32,

    /// Pressures measured from the fuel pressure transducers. The length and order of this array
    /// will have parity with that of the sensors themselves in [`Sensors`].
    ///
    /// [`Sensors`]: Sensors
    fuel_pressures: [f32; COUNT_PT_FUEL],

    /// Weight of the fuel in pounds.
    fuel_weight: f32,

    /// Measured thrust in pounds.
    thrust_weight: f32,
}

pub fn init_sensors(spi: &SpiChipSelect) -> Result<Sensors, SpiError> {
    let pt_config: ads1220::Config = ads1220::ConfigOptions {
        mux: ads1220::Mux::Compare0ToAVSS,
        gain: ads1220::Gain::Gain1,
        bypass_pga: true,

        mode_and_rate: ads1220::OperatingModeAndRate::TurboMode(ads1220::TurboModeRate::Rate1200),
        conversion_mode: ads1220::ConversionMode::ContinuousConversion,

        ..ConfigOptions::default()
    }
    .into();

    let oxodizer_pts = [
        Ads1220::open(&spi, HANDLE_OX_PT0, pt_config)?,
        Ads1220::open(&spi, HANDLE_OX_PT1, pt_config)?,
        Ads1220::open(&spi, HANDLE_OX_PT2, pt_config)?,
    ];

    let fuel_pts = [
        Ads1220::open(&spi, HANDLE_FUEL_PT0, pt_config)?,
        Ads1220::open(&spi, HANDLE_FUEL_PT1, pt_config)?,
        Ads1220::open(&spi, HANDLE_FUEL_PT2, pt_config)?,
    ];

    let lc_config: ads1220::Config = ads1220::ConfigOptions {
        mux: ads1220::Mux::Compare0ToAVSS,
        gain: ads1220::Gain::Gain1,
        bypass_pga: true,

        mode_and_rate: ads1220::OperatingModeAndRate::TurboMode(ads1220::TurboModeRate::Rate1200),
        conversion_mode: ads1220::ConversionMode::ContinuousConversion,

        ..ConfigOptions::default()
    }
    .into();

    let oxodizer_lcs = [
        Ads1220::open(&spi, HANDLE_OX_LC0, lc_config)?,
        Ads1220::open(&spi, HANDLE_OX_LC1, lc_config)?,
    ];

    let fuel_lcs = [
        Ads1220::open(&spi, HANDLE_FUEL_LC0, lc_config)?,
        Ads1220::open(&spi, HANDLE_FUEL_LC1, lc_config)?,
    ];

    let thrust_lcs = [
        Ads1220::open(&spi, HANDLE_THRUST_LC0, lc_config)?,
        Ads1220::open(&spi, HANDLE_THRUST_LC1, lc_config)?,
        Ads1220::open(&spi, HANDLE_THRUST_LC2, lc_config)?,
    ];

    Ok(Sensors {
        oxodizer_pts,
        oxodizer_lcs,
        fuel_pts,
        fuel_lcs,
        thrust_lcs,
    })
}

impl<'spi> Sensors<'spi> {
    /// Sample all sensors, swallowing and logging error.
    pub fn sample(&mut self) -> StandState {
        StandState {
            oxodizer_pressures: measure_pressure_transducers(&self.oxodizer_pts),
            oxodizer_weight: measure_scale(&self.oxodizer_lcs),

            fuel_pressures: measure_pressure_transducers(&self.fuel_pts),
            fuel_weight: measure_scale(&self.fuel_lcs),

            thrust_weight: measure_scale(&self.thrust_lcs),
        }
    }
}

/// Performs a "best available" measurement, which tries to compensate for failed sensors. Errors
/// are swallowed and logged rather that propogated, and then we try to compensate for the
/// non-available value.
fn measure_scale<'spi, const N: usize>(load_cells: &[Ads1220<'spi>; N]) -> f32 {
    let values: [f32; N] = load_cells.map(|lc| match lc.get() {
        Ok(x) => x,
        Err(e) => {
            nile_common::error!(TAG, "Failed to measure load cell ({}): {}", lc.handle(), e);
            f32::NAN
        }
    });

    let succeeded = values.into_iter().filter(|x| x.is_finite()).count();
    values.into_iter().filter(|x| x.is_finite()).sum::<f32>()
        * (load_cells.len() as f32 / succeeded as f32)
}

/// Measure the given pressure transducers, replacing failures with [`f32::NAN`].
///
/// [`f32::NAN`]: f32::NAN
fn measure_pressure_transducers<'spi, const N: usize>(
    pressure_transducers: &[Ads1220<'spi>; N],
) -> [f32; N] {
    pressure_transducers.map(|pt| match pt.get() {
        Ok(x) => x,
        Err(e) => {
            nile_common::error!(
                TAG,
                "Failed to measure pressure transducer ({}): {}",
                pt.handle(),
                e
            );
            f32::NAN
        }
    })
}

/// Produce the format for [`StandState`] values.
///
/// [`StandState`]: StandState
pub fn stand_state_format() -> Dec {
    Dec::Record(vec![
        ("Oxodizer Tank Pressure (PSI)".to_string(), Dec::F32),
        ("Oxodizer Run Pressure (PSI)".to_string(), Dec::F32),
        ("Oxodizer Engine Pressure (PSI)".to_string(), Dec::F32),
        ("Oxodizer Weight (lbs)".to_string(), Dec::F32),
        ("Fuel Tank Pressure (PSI)".to_string(), Dec::F32),
        ("Fuel Run Pressure (PSI)".to_string(), Dec::F32),
        ("Fuel Engine Pressure (PSI)".to_string(), Dec::F32),
        ("Fuel Weight (lbs)".to_string(), Dec::F32),
        ("Thrust Weight (lbs)".to_string(), Dec::F32),
    ])
}

impl Into<Value> for StandState {
    fn into(self) -> Value {
        Value::Record(vec![
            Value::F32(self.oxodizer_pressures[0]),
            Value::F32(self.oxodizer_pressures[1]),
            Value::F32(self.oxodizer_pressures[2]),
            Value::F32(self.oxodizer_weight),
            Value::F32(self.fuel_pressures[0]),
            Value::F32(self.fuel_pressures[1]),
            Value::F32(self.fuel_pressures[2]),
            Value::F32(self.fuel_weight),
            Value::F32(self.thrust_weight),
        ])
    }
}
