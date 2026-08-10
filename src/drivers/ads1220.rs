//! Driver for the Texas Instruments ADS1220 ADC. Implemented as loose functions which take an
//! exclusive reference to an [`Spidev`], which is assumed to have selected an ADS1220 device.
//!
//! [`Spidev`]: Spidev

#![cfg(not(feature = "sim"))]

use spidev::{Spidev, SpidevTransfer};
use std::{
    fmt::Debug,
    io::{self, Write},
};

pub fn reset(spi: &mut Spidev) -> io::Result<()> {
    spi.write_all(&[Ads1220Command::Reset as _])
}

pub fn start(spi: &mut Spidev) -> io::Result<()> {
    spi.write_all(&[Ads1220Command::StartSync as _])
}

pub fn power_down(spi: &mut Spidev) -> io::Result<()> {
    spi.write_all(&[Ads1220Command::PowerDown as _])
}

pub fn configure(spi: &mut Spidev, config: Config) -> io::Result<()> {
    let command = [
        (Ads1220Command::WriteRegisters as u8) | (0 << 2) | (4 - 1),
        config.reg0.0,
        config.reg1.0,
        config.reg2.0,
        config.reg3.0,
    ];

    let mut transfers = [SpidevTransfer::write(&command)];

    spi.transfer_multiple(&mut transfers)
}

/// Read a conversion from the [`Ads1220`]. The returned value is a signed 32-bit integer, but
/// the ADS1220 gives a signed 24-bit integer as a result. The top three bytes of the return
/// value is that 24-bit integer (as to not remap the sign bit), and the eight bits are always
/// clear.
///
/// [`Ads1220`]: Ads1220
pub fn read_data(spi: &mut Spidev) -> io::Result<i32> {
    let mut buf = [0u8; 3];

    {
        let mut transfers = [
            SpidevTransfer::write(&[Ads1220Command::ReadData as _]),
            SpidevTransfer::read(&mut buf),
        ];

        spi.transfer_multiple(&mut transfers)?;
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
#[derive(Default)]
pub struct Config {
    reg0: ConfigRegister0,
    reg1: ConfigRegister1,
    reg2: ConfigRegister2,
    reg3: ConfigRegister3,
}

/// Options struct for creating configs for the ADS 1220. See the documentation for the individual
/// config registers and types of the fields in this struct for more info.
#[derive(Default)]
pub struct ConfigOptions {
    mux: Mux,
    gain: Gain,
    bypass_pga: bool,

    mode_and_rate: OperatingModeAndRate,
    conversion_mode: ConversionMode,
    enable_temp_sensor: bool,
    current_sources_on: bool,

    voltage_ref: VoltageReference,
    filter: FilterConfig,
    switch: PowerSwitchConfig,
    idac: IdacCurrentSetting,

    idac1_routing: IdacRouting,
    idac2_routing: IdacRouting,
    drdy_mode: DataReadyMode,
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
#[derive(Default)]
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
#[derive(Default)]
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
#[derive(Default)]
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
#[derive(Default)]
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
#[derive(Default)]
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
#[derive(Default)]
pub enum ConversionMode {
    #[default]
    SingleShot = 0,
    ContinuousConversion = 1,
}

/// Choose what source is used as reference for conversion.
#[repr(u8)]
#[derive(Default)]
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
#[derive(Default)]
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
#[derive(Default)]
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
#[derive(Default)]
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
#[derive(Default)]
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
#[derive(Default)]
pub enum DataReadyMode {
    /// Use only the DRDY pin to indicate when data is ready.
    #[default]
    UseOnlyDrdy = 0,

    /// Use both DOUT/DRDY and DRDY to indicate when data is ready.
    UseDoutDrdyAndDrdy = 1,
}
