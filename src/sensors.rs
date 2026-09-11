//! Sensor agregation, sampling, spoofing, and streaming.

#[cfg(not(feature = "sim"))]
use crate::{
    chip_select::{SpiChipSelect, SpiError},
    drivers::ads1220::{self, Ads1220, ConfigOptions},
};
use nile_common::stream::raw::{Dec, Value};

#[cfg(not(feature = "sim"))]
const TAG: &'static str = "Sensors";

const COUNT_PT_OX: usize = 3;
const COUNT_PT_FUEL: usize = 2;

#[cfg(not(feature = "sim"))]
mod handles {
    use crate::chip_select::SpiDeviceHandle;

    pub const HANDLE_OX_PT0: SpiDeviceHandle = SpiDeviceHandle::new(0);
    pub const HANDLE_OX_PT1: SpiDeviceHandle = SpiDeviceHandle::new(0);
    pub const HANDLE_OX_PT2: SpiDeviceHandle = SpiDeviceHandle::new(0);

    pub const HANDLE_OX_LC0: SpiDeviceHandle = SpiDeviceHandle::new(0);
    pub const HANDLE_OX_LC1: SpiDeviceHandle = SpiDeviceHandle::new(0);

    pub const HANDLE_FUEL_PT0: SpiDeviceHandle = SpiDeviceHandle::new(0);
    pub const HANDLE_FUEL_PT1: SpiDeviceHandle = SpiDeviceHandle::new(0);

    pub const HANDLE_FUEL_LC0: SpiDeviceHandle = SpiDeviceHandle::new(0);
    pub const HANDLE_FUEL_LC1: SpiDeviceHandle = SpiDeviceHandle::new(0);

    pub const HANDLE_THRUST_LC0: SpiDeviceHandle = SpiDeviceHandle::new(0);
    pub const HANDLE_THRUST_LC1: SpiDeviceHandle = SpiDeviceHandle::new(0);
    pub const HANDLE_THRUST_LC2: SpiDeviceHandle = SpiDeviceHandle::new(0);
}

/// Complete set of sensors on the NILE Stand.
#[cfg(not(feature = "sim"))]
pub struct Sensors<'spi> {
    oxodizer_pts: [Ads1220<'spi>; COUNT_PT_OX],
    oxodizer_lcs: [Ads1220<'spi>; 2],

    fuel_pts: [Ads1220<'spi>; COUNT_PT_FUEL],
    fuel_lcs: [Ads1220<'spi>; 2],

    thrust_lcs: [Ads1220<'spi>; 3],
}

/// Measured state of the NILE Stand at some moment.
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

/// Initialize all sensors.
#[cfg(not(feature = "sim"))]
pub fn init_sensors<'spi>(spi: &'spi SpiChipSelect) -> Result<Sensors<'spi>, SpiError> {
    let pt_config: ads1220::Config = ads1220::ConfigOptions {
        mux: ads1220::Mux::Compare0ToAVSS,
        gain: ads1220::Gain::Gain1,
        bypass_pga: true,

        mode_and_rate: ads1220::OperatingModeAndRate::TurboMode(ads1220::TurboModeRate::Rate1200),
        conversion_mode: ads1220::ConversionMode::ContinuousConversion,

        ..ConfigOptions::default()
    }
    .into();

    let ox_pt0 = Ads1220::open(&spi, handles::HANDLE_OX_PT0, pt_config)?;
    nile_common::info!(TAG, "Opened and configured Oxodizer PT0.");
    let ox_pt1 = Ads1220::open(&spi, handles::HANDLE_OX_PT1, pt_config)?;
    nile_common::info!(TAG, "Opened and configured Oxodizer PT1.");
    let ox_pt2 = Ads1220::open(&spi, handles::HANDLE_OX_PT2, pt_config)?;
    nile_common::info!(TAG, "Opened and configured Oxodizer PT2.");

    let oxodizer_pts = [ox_pt0, ox_pt1, ox_pt2];

    let fuel_pt0 = Ads1220::open(&spi, handles::HANDLE_FUEL_PT0, pt_config)?;
    nile_common::info!(TAG, "Opened and configured Fuel PT0.");
    let fuel_pt1 = Ads1220::open(&spi, handles::HANDLE_FUEL_PT1, pt_config)?;
    nile_common::info!(TAG, "Opened and configured Fuel PT1.");

    let fuel_pts = [fuel_pt0, fuel_pt1];

    let lc_config: ads1220::Config = ads1220::ConfigOptions {
        mux: ads1220::Mux::Compare0To3,
        gain: ads1220::Gain::Gain1,
        bypass_pga: true,

        mode_and_rate: ads1220::OperatingModeAndRate::TurboMode(ads1220::TurboModeRate::Rate1200),
        conversion_mode: ads1220::ConversionMode::ContinuousConversion,

        ..ConfigOptions::default()
    }
    .into();

    let ox_lx0 = Ads1220::open(&spi, handles::HANDLE_OX_LC0, lc_config)?;
    nile_common::info!(TAG, "Opened and configured Oxodizer LC0.");
    let ox_lx1 = Ads1220::open(&spi, handles::HANDLE_OX_LC1, lc_config)?;
    nile_common::info!(TAG, "Opened and configured Oxodizer LC1.");

    let oxodizer_lcs = [ox_lx0, ox_lx1];

    let fuel_lc0 = Ads1220::open(&spi, handles::HANDLE_FUEL_LC0, lc_config)?;
    nile_common::info!(TAG, "Opened and configured Fuel LC0.");
    let fuel_lc1 = Ads1220::open(&spi, handles::HANDLE_FUEL_LC1, lc_config)?;
    nile_common::info!(TAG, "Opened and configured Fuel LC1.");

    let fuel_lcs = [fuel_lc0, fuel_lc1];

    let thrust_lc0 = Ads1220::open(&spi, handles::HANDLE_THRUST_LC0, lc_config)?;
    nile_common::info!(TAG, "Opened and configured Thrust LC0.");
    let thrust_lc1 = Ads1220::open(&spi, handles::HANDLE_THRUST_LC1, lc_config)?;
    nile_common::info!(TAG, "Opened and configured Thrust LC1.");
    let thrust_lc2 = Ads1220::open(&spi, handles::HANDLE_THRUST_LC2, lc_config)?;
    nile_common::info!(TAG, "Opened and configured Thrust LC2.");

    let thrust_lcs = [thrust_lc0, thrust_lc1, thrust_lc2];

    Ok(Sensors {
        oxodizer_pts,
        oxodizer_lcs,
        fuel_pts,
        fuel_lcs,
        thrust_lcs,
    })
}

#[cfg(not(feature = "sim"))]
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

/// Spoof semi-random values for the stand.
#[cfg(feature = "sim")]
pub fn spoof_sensors() -> StandState {
    StandState {
        oxodizer_pressures: [
            12f32 + rand::random_range(-0.8f32..0.8f32),
            0f32 + rand::random_range(-0.8f32..0.8f32),
            0f32 + rand::random_range(-0.8f32..0.8f32),
        ],
        oxodizer_weight: 6f32 + rand::random_range(-0.8f32..0.8f32),
        fuel_pressures: [
            13f32 + rand::random_range(-0.8f32..0.8f32),
            0f32 + rand::random_range(-0.8f32..0.8f32),
        ],
        fuel_weight: 4f32 + rand::random_range(-0.8f32..0.8f32),
        thrust_weight: 0f32 + rand::random_range(-0.8f32..0.8f32),
    }
}

/// Performs a "best available" measurement, which tries to compensate for failed sensors. Errors
/// are swallowed and logged rather that propogated, and then we try to compensate for the
/// non-available value.
#[cfg(not(feature = "sim"))]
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
#[cfg(not(feature = "sim"))]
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
        (
            "Oxodizer Back Pressure (Oxodizer PT0) (PSIG)".to_string(),
            Dec::F32,
        ),
        (
            "Oxodizer Run Pressure (Oxodizer PT1) (PSIG)".to_string(),
            Dec::F32,
        ),
        (
            "Oxodizer Fill Pressure (Oxodizer PT2) (PSIG)".to_string(),
            Dec::F32,
        ),
        (
            "Oxodizer Weight (Oxodizer LC0 + Oxodizer LC1) (lbs)".to_string(),
            Dec::F32,
        ),
        ("Fuel Back Pressure (Fuel PT0) (PSIG)".to_string(), Dec::F32),
        ("Fuel Run Pressure (Fuel PT1) (PSIG)".to_string(), Dec::F32),
        (
            "Fuel Weight (Fuel LC0 + Fuel LC1) (lbs)".to_string(),
            Dec::F32,
        ),
        (
            "Thrust Weight (Thrust LC0 + Thrust LC1 + Thrust LC2) (lbs)".to_string(),
            Dec::F32,
        ),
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
            Value::F32(self.fuel_weight),
            Value::F32(self.thrust_weight),
        ])
    }
}
