//! Driver for the Texas Instruments ADS1220 ADC.
//!
//! The low-level driver is implemented as loose functions which may take an exclusive reference to
//! an [`Spidev`], which is assumed to have selected an ADS1220 device.
//!
//! [`Spidev`]: Spidev

#![cfg(not(feature = "sim"))]

use crate::chip_select::{SpiChipSelect, SpiDevice, SpiDeviceHandle, SpiError};
use spidev::SpidevTransfer;
use std::{fmt::Debug, thread, time::Duration};

const TAG: &'static str = "ADS1220";

/// Type representing a handle to a configured and "open" ADS1220.
#[derive(Copy, Clone)]
pub struct Ads1220<'spi> {
    bus: &'spi SpiChipSelect,
    handle: SpiDeviceHandle,

    scale: f32,
    zero: f32,

    range: f32,
    drdy_is_dout: bool,
}

impl<'spi> Ads1220<'spi> {
    /// "Open" an ADS 1220 on the given [`SpiChipSelect`] and [`SpiDeviceHandle`] and write the
    /// given [`Config`] to it.
    ///
    /// [`SpiChipSelect`]: SpiChipSelect
    /// [`SpiDeviceHandle`]: SpiDeviceHandle
    /// [`Config`]: Config
    pub fn open(
        bus: &'spi SpiChipSelect,
        handle: SpiDeviceHandle,
        opts: ConfigOptions,
    ) -> Result<Self, SpiError> {
        let config: Config = opts.into();

        let mut device = bus.select_cs_pin(handle)?;
        let range = config.reg0.full_scale_range();
        let drdy_is_dout = (config.reg3.0 & ((DataReadyMode::UseDoutDrdyAndDrdy as u8) << 1)) > 0;

        // reset device config
        device.make_transfer(&mut [SpidevTransfer::write(&[Ads1220Command::Reset as u8])])?;
        thread::sleep(Duration::from_millis(10));

        // configure the device as per parameters
        let config_write = configure(config);
        device.make_transfer(&mut [SpidevTransfer::write(&config_write)])?;
        thread::sleep(Duration::from_millis(10));

        // read back the config
        let mut rx_buf = [0u8; 4];
        device.make_transfer(&mut [
            SpidevTransfer::write(&[(Ads1220Command::ReadRegisters as u8) | (0 << 2) | (4 - 1)]),
            SpidevTransfer::read(&mut rx_buf),
        ])?;

        // check the read config vs the written one for failure
        if config_write[1..] != rx_buf[..] {
            nile_common::error!(
                TAG,
                "Expected to read back {:?} but found {:?}",
                &config_write[1..],
                &rx_buf[..]
            );

            return Err(SpiError::ConfigFail);
        }

        // start conversions
        device.make_transfer(&mut [SpidevTransfer::write(&mut [
            Ads1220Command::StartSync as u8
        ])])?;

        Ok(Self {
            bus,
            handle,
            scale: 1f32,
            zero: 0f32,
            range,
            drdy_is_dout,
        })
    }

    /// Replace the "zero" value. This is used when calling [`Ads1220::get`] to set what _voltage_
    /// represents zero real world units.
    ///
    /// [`Ads1220::get`]: Ads1220::get
    pub fn with_zero(mut self, zero: f32) -> Self {
        self.zero = zero;
        self
    }

    /// Replace the "scale" value. This is used when calling [`Ads1220::get`] to set what real world
    /// quantity represents one volt, e.g. `30 PSI/V`.
    ///
    /// [`Ads1220::get`]: Ads1220::get
    pub fn with_scale(mut self, scale: f32) -> Self {
        self.scale = scale;
        self
    }

    /// Get a reading from the ADS 1220. The resulting data is a signed 24 bit integer, placed in
    /// the upper 3 bytes of a 32 bit integer.
    pub fn get_raw(&self) -> Result<i32, SpiError> {
        let mut device = self.bus.select_cs_pin(self.handle)?;
        read_data(&mut device, self.drdy_is_dout)
    }

    /// Get the current voltage read by the ADS 1220.
    pub fn get_voltage(&self) -> Result<f32, SpiError> {
        Ok((self.get_raw()? as f32 / i32::MAX as f32) * self.range)
    }

    /// Get the current real world unit value measured by the ADS 1220. This value is calculated as
    /// `(voltage - zero) * scale`. The `zero` and `scale` variables may be set using the
    /// [`Ads1220::with_zero`] and [`Ads1220::with_scale`] functions.
    ///
    /// [`Ads1220::with_zero`]: Ads1220::with_zero
    /// [`Ads1220::with_scale`]: Ads1220::with_scale
    pub fn get(&self) -> Result<f32, SpiError> {
        Ok((self.get_voltage()? - self.zero) * self.scale)
    }
}

// -----------------------------------------------------------------------------
// Low-level driver:
// -----------------------------------------------------------------------------

/// Create a sequence of bytes that, when written to the ADS 1220 over SPI, will configure it with
/// the given config options.
pub fn configure(config: Config) -> [u8; 5] {
    [
        (Ads1220Command::WriteRegisters as u8) | (0 << 2) | (4 - 1),
        config.reg0.0,
        config.reg1.0,
        config.reg2.0,
        config.reg3.0,
    ]
}

/// Read a conversion from the [`Ads1220`]. The returned value is a signed 32-bit integer, but
/// the ADS1220 gives a signed 24-bit integer as a result. The top three bytes of the return
/// value is that 24-bit integer (as to not remap the sign bit), and the eight bits are always
/// clear.
///
/// If the ADS1220 is configured such that the `DOUT` pin acts as `DRDY` then this function will
/// wait for new data to be ready before reading.
///
/// [`Ads1220`]: Ads1220
pub fn read_data(spi: &mut SpiDevice, drdy_is_dout: bool) -> Result<i32, SpiError> {
    if drdy_is_dout {
        let mut buf = [0u8; 1];

        loop {
            spi.make_transfer(&mut [SpidevTransfer::read(&mut buf)])?;

            if buf[0] == 0x00 {
                break;
            }
        }
    }

    let mut buf = [0u8; 3];

    {
        let mut transfers = [
            SpidevTransfer::write(&[Ads1220Command::ReadData as _]),
            SpidevTransfer::read(&mut buf),
        ];

        spi.make_transfer(&mut transfers)?;
    }

    Ok(i32::from_be_bytes([buf[0], buf[1], buf[2], 0]))
}

/// ADS1220 commands, available over SPI. All variants of this enum are bit masks which may need to
/// be OR'd with other values to make the desired command.
///
/// In descriptions:
/// rr = configuration register, which is two-bit
/// nn = number of bytes minus one, which is also two-bit
/// x = don't care
#[repr(u8)]
#[derive(Debug, Eq, PartialEq, PartialOrd, Ord, Clone, Copy)]
#[allow(dead_code)]
enum Ads1220Command {
    /// 'RESET' command, 0000 011x.
    ///
    /// "Reset the device."
    Reset = 0b0000_0110,

    /// 'START/SYNC' command , 0000 100x.
    ///
    /// "Start or restart conversions."
    StartSync = 0b0000_1000,

    /// 'POWERDOWN' command, 0000 001x.
    ///
    /// "Enter power-down mode."
    PowerDown = 0b0000_0010,

    /// 'RDATA' command, 0001 xxxx.
    ///
    /// "Read data by command."
    ReadData = 0b0001_0000,

    /// 'RREG' command, 0010 rrnn.
    ///
    /// "Read _nn_ + 1 registers starting at address _rr_"
    ReadRegisters = 0b0010_0000,

    /// 'WREG' command, 0100 rrnn.
    ///
    /// "Write _nn_ + 1 registers starting at address _rr_"
    WriteRegisters = 0b0100_0000,
}

/// A full configuration for the ADS 1220. Default value is meaningful and corrosponds to the
/// default/reset values of the ADS 1220 as per its data sheet.
#[derive(Default, Clone, Copy)]
pub struct Config {
    reg0: ConfigRegister0,
    reg1: ConfigRegister1,
    reg2: ConfigRegister2,
    reg3: ConfigRegister3,
}

/// Options struct for creating configs for the ADS 1220. See the documentation for the individual
/// config registers and types of the fields in this struct for more info.
#[derive(Default, Clone, Copy)]
pub struct ConfigOptions {
    pub mux: Mux,
    pub gain: Gain,
    pub bypass_pga: bool,

    pub mode_and_rate: OperatingModeAndRate,
    pub conversion_mode: ConversionMode,
    pub enable_temp_sensor: bool,
    pub current_sources_on: bool,

    pub voltage_ref: VoltageReference,
    pub filter: FilterConfig,
    pub switch: PowerSwitchConfig,
    pub idac: IdacCurrentSetting,

    pub idac1_routing: IdacRouting,
    pub idac2_routing: IdacRouting,
    pub drdy_mode: DataReadyMode,
}

impl From<ConfigOptions> for Config {
    fn from(value: ConfigOptions) -> Self {
        let ConfigOptions {
            mux,
            gain,
            bypass_pga,
            mode_and_rate,
            conversion_mode,
            enable_temp_sensor,
            current_sources_on,
            voltage_ref,
            filter,
            switch,
            idac,
            idac1_routing,
            idac2_routing,
            drdy_mode,
        } = value;

        Config {
            reg0: ConfigRegister0::new(mux, gain, bypass_pga),
            reg1: ConfigRegister1::new(
                mode_and_rate,
                conversion_mode,
                enable_temp_sensor,
                current_sources_on,
            ),
            reg2: ConfigRegister2::new(voltage_ref, filter, switch, idac),
            reg3: ConfigRegister3::new(idac1_routing, idac2_routing, drdy_mode),
        }
    }
}

// The reset for all config registers is 0x00, so the basic derived instances of `Default` is
// sufficiant for them.

/// Config register 0, offset = `0x00`.
#[derive(PartialEq, Eq, PartialOrd, Ord, Default, Clone, Copy, Debug)]
struct ConfigRegister0(u8);

/// Config register 1, offset = `0x01`.
#[derive(PartialEq, Eq, PartialOrd, Ord, Default, Clone, Copy, Debug)]
struct ConfigRegister1(u8);

/// Config register 2, offset = `0x02`.
#[derive(PartialEq, Eq, PartialOrd, Ord, Default, Clone, Copy, Debug)]
struct ConfigRegister2(u8);

/// Config register 3, offset = `0x03`.
#[derive(PartialEq, Eq, PartialOrd, Ord, Default, Clone, Copy, Debug)]
struct ConfigRegister3(u8);

impl ConfigRegister0 {
    /// Create a new [`ConfigRegister0`], containing the given [`Mux`] and [`Gain`] options, and
    /// optionally choosing to bypass the PGA. For some gains settings the PGA will be bypassed
    /// regardless of the option given here.
    ///
    /// [`ConfigRegister0`]: ConfigRegister0
    /// [`Mux`]: Mux
    /// [`Gain`]: Gain
    fn new(mux: Mux, gain: Gain, bypass_pga: bool) -> Self {
        Self((mux as u8) << 4 | (gain as u8) << 1 | bypass_pga as u8)
    }

    /// Calculate the full-scale range for this config. This is the maximum deviation from zero
    /// volts that the ADS 1220 can measure with the config.
    fn full_scale_range(&self) -> f32 {
        let gain = (self.0 >> 1) & 0b111;
        2f32.powi(gain as _)
    }
}

impl ConfigRegister1 {
    /// Create a new [`ConfigRegister1`] containting the given operating mode, conversion rate,
    /// converison mode, and options as to whether or not to enable the tempurature sensor and/or
    /// burn-out current sources.
    ///
    /// The burn-out current sources, when on, enables the onboard 10-µA burn-out current sources,
    /// which can be used to detect faults such as wire breaks and shorted sensors.
    ///
    /// [`ConfigRegister1`]: ConfigRegister1
    fn new(
        mode_and_rate: OperatingModeAndRate,
        conversion_mode: ConversionMode,
        enable_temp_sensor: bool,
        current_sources_on: bool,
    ) -> Self {
        Self(
            Into::<u8>::into(mode_and_rate) << 3
                | (conversion_mode as u8) << 2
                | (enable_temp_sensor as u8) << 1
                | current_sources_on as u8,
        )
    }
}

impl ConfigRegister2 {
    /// Create a new [`ConfigRegister2`] containg a config for the the given [`VoltageReference`],
    /// [`FilterConfig`], [`PowerSwitchConfig`], and [`IdacCurrentSetting`].
    ///
    /// [`ConfigRegister2`]: ConfigRegister2
    /// [`VoltageReference`]: VoltageReference
    /// [`FilterConfig`]: FilterConfig
    /// [`PowerSwitchConfig`]: PowerSwitchConfig
    /// [`IdacCurrentSetting`]: IdacCurrentSetting
    fn new(
        voltage_ref: VoltageReference,
        filter: FilterConfig,
        switch: PowerSwitchConfig,
        idac: IdacCurrentSetting,
    ) -> Self {
        Self((voltage_ref as u8) << 6 | (filter as u8) << 4 | (switch as u8) << 3 | idac as u8)
    }
}

impl ConfigRegister3 {
    /// Create a new [`ConfigRegister3`] with the given [`IdacRouting`]s for IDAC1 and IDAC2 as well
    /// as the given [`DataReadyMode`].
    ///
    /// [`ConfigRegister3`]: ConfigRegister3
    /// [`IdacRouting`]: IdacRouting
    /// [`DataReadyMode`]: DataReadyMode
    fn new(
        idac1_routing: IdacRouting,
        idac2_routing: IdacRouting,
        drdy_mode: DataReadyMode,
    ) -> Self {
        Self((idac1_routing as u8) << 5 | (idac2_routing as u8) << 2 | (drdy_mode as u8) << 1)
    }
}

/// Two pins are used at a time by the ADS 1220: analog inputs positive and negative. The pins these
/// corrospond two are determined by the selected value of this enum which corrolates to the "MUX"
/// bits of the first configuration register.
#[repr(u8)]
#[derive(Default, Clone, Copy)]
#[allow(dead_code)]
pub enum Mux {
    /// Differential measurement comparing AIN0 to AIN1.
    #[default]
    Compare0To1 = 0b0000,

    /// Differential measurement comparing AIN0 to AIN2.
    Compare0To2 = 0b0001,

    /// Differential measurement comparing AIN0 to AIN3.
    Compare0To3 = 0b0010,

    /// Differential measurement comparing AIN1 to AIN2.
    Compare1To2 = 0b0011,

    /// Differential measurement comparing AIN1 to AIN3.
    Compare1To3 = 0b0100,

    /// Differential measurement comparing AIN2 to AIN3.
    Compare2To3 = 0b0101,

    /// Differential measurement comparing AIN1 to AIN0.
    Compare1To0 = 0b0110,

    /// Differential measurement comparing AIN3 to AIN2.
    Compare3To2 = 0b0111,

    /// Single ended input comparing AIN0 to "ground".
    /// Bypass PGA
    Compare0ToAVSS = 0b1000,

    /// Single ended input comparing AIN1 to "ground".
    /// Bypass PGA
    Compare1ToAVSS = 0b1001,

    /// Single ended input comparing AIN2 to "ground".
    /// Bypass PGA
    Compare2ToAVSS = 0b1010,

    /// Single ended input comparing AIN3 to "ground".
    /// Bypass PGA
    Compare3ToAVSS = 0b1011,

    /// (V(REFPx) - V(REFNx)) / 4 monitor
    /// Bypass PGA
    CompareReferences = 0b1100,

    /// (AVDD - AVSS) / 4 monitor
    /// Bypass PGA
    CompareAnalogInToOut = 0b1101,

    /// Analog input positive and negative shorted to (AVDD + AVSS) / 2
    Shorted = 0b1110,
}

/// Set the device gain. Gains above 4 require the use of the PGA.
#[repr(u8)]
#[derive(Default, Clone, Copy)]
#[allow(dead_code)]
pub enum Gain {
    #[default]
    Gain1 = 0b000,
    Gain2 = 0b001,
    Gain4 = 0b010,
    Gain8 = 0b011,
    Gain16 = 0b100,
    Gain32 = 0b101,
    Gain64 = 0b110,
    Gain128 = 0b111,
}

/// Simultaniously set the operating mode and rate, the operating mode determines what exactly the
/// rate bits mean, so the options are tied together here.
#[derive(Clone, Copy)]
#[allow(dead_code)]
pub enum OperatingModeAndRate {
    /// Normal-mode, 256-kHz modulator clock.
    NormalMode(NormalModeRate),

    /// Duty-cycle mode (internal duty-cycle of 1:4).
    DutyCycleMode(DutyCycleRate),

    /// Turbo-mode, 512-kHz modulator clock.
    TurboMode(TurboModeRate),
}

impl Into<u8> for OperatingModeAndRate {
    fn into(self) -> u8 {
        match self {
            OperatingModeAndRate::NormalMode(rate) => (rate as u8) << 2 | 0b00,
            OperatingModeAndRate::DutyCycleMode(rate) => (rate as u8) << 2 | 0b01,
            OperatingModeAndRate::TurboMode(rate) => (rate as u8) << 2 | 0b10,
        }
    }
}

impl Default for OperatingModeAndRate {
    fn default() -> Self {
        OperatingModeAndRate::NormalMode(Default::default())
    }
}

/// Available rates in normal mode, `RateN` means N samples per second.
#[repr(u8)]
#[derive(Default, Clone, Copy)]
#[allow(dead_code)]
pub enum NormalModeRate {
    #[default]
    Rate20 = 0b000,
    Rate45 = 0b001,
    Rate90 = 0b010,
    Rate175 = 0b011,
    Rate330 = 0b100,
    Rate600 = 0b101,
    Rate1000 = 0b110,
}

/// Available rates in duty-cycle mode, `RateN` means N samples per second.
#[repr(u8)]
#[derive(Default, Clone, Copy)]
#[allow(dead_code)]
pub enum DutyCycleRate {
    #[default]
    Rate5 = 0b000,
    Rate11_25 = 0b001,
    Rate22_5 = 0b010,
    Rate55 = 0b011,
    Rate82_5 = 0b100,
    Rate150 = 0b101,
    Rate250 = 0b110,
}

/// Available rates in turbo mode, `RateN` means N samples per second.
#[repr(u8)]
#[derive(Default, Clone, Copy)]
#[allow(dead_code)]
pub enum TurboModeRate {
    #[default]
    Rate40 = 0b000,
    Rate90 = 0b001,
    Rate180 = 0b010,
    Rate350 = 0b011,
    Rate660 = 0b100,
    Rate1200 = 0b101,
    Rate2000 = 0b110,
}

/// Conversion modes.
#[repr(u8)]
#[derive(Default, Clone, Copy)]
#[allow(dead_code)]
pub enum ConversionMode {
    #[default]
    SingleShot = 0,
    ContinuousConversion = 1,
}

/// Choose what source is used as reference for conversion.
#[repr(u8)]
#[derive(Default, Clone, Copy)]
#[allow(dead_code)]
pub enum VoltageReference {
    /// Use the internal 2.048V reference.
    #[default]
    InternalReference = 0b00,

    /// Use the dedicated REFP0 and REFN0 inputs for external reference.
    DedicatedExternalReference = 0b01,

    /// Use the AIN0/REFP1 and AIN3/REFN1 inputs for external reference.
    AnalogInputExternalReference = 0b10,

    /// Use the analog supply (AVDD - AVSS) as external reference.
    AnalogSupply = 0b11,
}

/// Only use filtering for 20 samples per second in normal mode or 5 samples per second in duty
/// cycle mode, set to [`FilterConfig::NoRejection`] (which is default) for all other
/// configurations.
///
/// [`FilterConfig::NoRejection`]: FilterConfig::NoRejection
#[repr(u8)]
#[derive(Default, Clone, Copy)]
#[allow(dead_code)]
pub enum FilterConfig {
    /// Perform no filtering.
    #[default]
    NoRejection = 0b00,

    /// Reject at both 50Hz and 60Hz.
    SimultaniousRejection = 0b01,

    /// Reject at 50Hz.
    Reject50Hz = 0b10,

    /// Reject at 60Hz.
    Reject60Hz = 0b11,
}

/// Configure the behaviour of the low-side switch connected between AIN3/REFN1 and AVSS.
#[repr(u8)]
#[derive(Default, Clone, Copy)]
#[allow(dead_code)]
pub enum PowerSwitchConfig {
    /// Switch is always open.
    #[default]
    AlwaysOpen = 0,

    /// Close on [`Ads1220Command::StartSync`] and open on [`Ads1220Command::PowerDown`].
    ///
    /// [`Ads1220Command::StartSync`]: Ads1220Command::StartSync
    /// [`Ads1220Command::PowerDown`]: Ads1220Command::PowerDown
    Automatic = 1,
}

/// Set the current for both IDAC1 and IDAC2 excitation current sources. `SourceN` means N µA.
#[repr(u8)]
#[derive(Default, Clone, Copy)]
#[allow(dead_code)]
pub enum IdacCurrentSetting {
    #[default]
    SourceOff = 0b000,
    Source10 = 0b001,
    Source50 = 0b010,
    Source100 = 0b011,
    Source250 = 0b100,
    Source500 = 0b101,
    Source1000 = 0b110,
    Source1500 = 0b111,
}

/// Routing for either IDAC1 or IDAC2.
#[repr(u8)]
#[derive(Default, Clone, Copy)]
#[allow(dead_code)]
pub enum IdacRouting {
    #[default]
    Disabled = 0b000,
    ConnectToAIN0 = 0b001,
    ConnectToAIN1 = 0b010,
    ConnectToAIN2 = 0b011,
    ConnectToAIN3 = 0b100,
    ConnectToREFP0 = 0b101,
    ConnectToREFN0 = 0b110,
}

/// Controls the behavior of the DOUT/DRDY pin when new data is ready.
#[repr(u8)]
#[derive(Default, Clone, Copy)]
#[allow(dead_code)]
pub enum DataReadyMode {
    /// Use only the DRDY pin to indicate when data is ready.
    #[default]
    UseOnlyDrdy = 0,

    /// Use both DOUT/DRDY and DRDY to indicate when data is ready.
    UseDoutDrdyAndDrdy = 1,
}
