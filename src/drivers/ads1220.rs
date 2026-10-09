//! Driver for the Texas Instruments ADS1220 ADC.
//!
//! The low-level driver is implemented as loose functions which may take an exclusive reference to
//! an [`Spidev`], which is assumed to have selected an ADS1220 device.
//!
//! [`Spidev`]: Spidev

#![allow(dead_code)]
#![cfg(not(feature = "sim"))]

use nile_common::time;

use crate::{drivers::spi, ports::Port};
use std::{
    fmt::{Debug, Display},
    io,
    time::Duration,
};

const TAG: &'static str = "ADS1220";

/// The ADS1220 datasheet specifies timing requirements all less than 1000 nanoseconds, so we just
/// use one microsecond since thats as small as we can get.
const SPI_DELAY_US: u16 = 1;

const SAMPLE_TIMEOUT: Duration = Duration::from_micros(2500);

/// Type representing the SPI device for a configured ADS1220.
#[derive(Debug)]
pub struct Ads1220 {
    dev: spi::Device,

    /// Real quantity measured per volt in.
    scale: f32,
    /// Number of volts which is zero real world units.
    zero: f32,

    /// Voltage range we measure.
    range: f32,

    last_sample: i32,
}

impl Ads1220 {
    /// "Open" an ADS 1220 on the given [`Port`] and write the given [`Config`] to it. A reference
    /// voltage may be optionally provided to allow for the proper calculation of voltage ranges in
    /// the case that an external reference is used.
    ///
    /// If no reference voltage quantity is provided and the config uses an external reference
    /// voltage, then the internal range will be calculated assuming that the internal reference
    /// voltage of 2.048V is used.
    ///
    /// [`Config`]: Config
    /// [`Port`]: Port
    pub fn open(port: Port, opts: ConfigOptions) -> io::Result<Self> {
        let config: Config = opts.into();

        let device_path = port.device_path();
        let mut dev = spi::Device::open(
            &device_path,
            spi::DeviceOptions {
                mode: spi::Mode::Mode1,
                lsb_first: false,
                bits_per_word: 8,
                max_speed_hz: 6_000_000,
            },
        )?;

        configure(&mut dev, config)?;
        start_conversion(&mut dev)?;

        nile_common::info!(
            TAG,
            "Opened ADS1220 on Port {} (SPI device '{}')",
            port,
            device_path
        );

        opts.log_setup();

        // Default to making calculation with the internal reference voltage
        let range = opts.full_scale_range().unwrap_or_else(|| {
            let used_range = ConfigOptions {
                reference: Some(2.048),
                ..opts
            }
            .full_scale_range()
            .unwrap_or(2.048);

            nile_common::warning!(
                TAG,
                "Voltage reference set to be external, but no reference provided!"
            );
            nile_common::warning!(TAG, "Using range ±{}V for calculations.", used_range);
            used_range
        });

        Ok(Self {
            dev,
            scale: 1f32,
            zero: 0f32,
            range,
            last_sample: 0,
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
    ///
    /// Since NILE Stand doesn't have access to the DRDY pin of the ADS1220, and we can't directly
    /// check the state of DOUT/DRDY (MISO on SPI), we can instead assume that samples should have
    /// some amount of noise in the lower bits and take the bet that new data should have different
    /// noise. This will result in a few identical samples being lost.
    pub fn get_raw(&mut self) -> io::Result<i32> {
        let mut res = self.last_sample;
        let start_time = time::MonoTime::now()?;

        while res == self.last_sample {
            if start_time.since()? >= SAMPLE_TIMEOUT {
                return Err(io::Error::new(
                    io::ErrorKind::TimedOut,
                    "ADS1220 read timed out.",
                ));
            }

            res = read_data(&mut self.dev)?;
        }

        self.last_sample = res;
        Ok(res)
    }

    /// Get the current voltage read by the ADS 1220.
    pub fn get_voltage(&mut self) -> io::Result<f32> {
        Ok((self.get_raw()? as f32 / i32::MAX as f32) * self.range)
    }

    /// Get the current real world unit value measured by the ADS 1220. This value is calculated as
    /// `(voltage - zero) * scale`. The `zero` and `scale` variables may be set using the
    /// [`Ads1220::with_zero`] and [`Ads1220::with_scale`] functions.
    ///
    /// [`Ads1220::with_zero`]: Ads1220::with_zero
    /// [`Ads1220::with_scale`]: Ads1220::with_scale
    pub fn get(&mut self) -> io::Result<f32> {
        Ok((self.get_voltage()? - self.zero) * self.scale)
    }
}

// -----------------------------------------------------------------------------
// Low-level driver:
// -----------------------------------------------------------------------------

/// Reset the ADS1220, write the given configuration, then read it back and verify that it was
/// written correctly.
pub fn configure(dev: &mut spi::Device, config: Config) -> io::Result<()> {
    let tx_buf = [
        Ads1220Command::write_registers(0, 4),
        config.reg0.0,
        config.reg1.0,
        config.reg2.0,
        config.reg3.0,
    ];

    let mut rx_buf = [0u8; 4];

    // delay extra here, the ADS1220 needs some time after a reset. This time should be more
    // specific to the config, but because this is just setup for up I'm just delaying 10ms which
    // exceeds the requirement in all cases.
    dev.transfer(&[
        spi::Transfer::write(&[Ads1220Command::Reset as u8], 10_000),
        spi::Transfer::write(&tx_buf, SPI_DELAY_US),
        spi::Transfer::write(&[Ads1220Command::read_registers(0, 4)], SPI_DELAY_US),
        spi::Transfer::read(&mut rx_buf, SPI_DELAY_US),
    ])?;

    // check the read config vs the written one for failure
    if tx_buf[1..] != rx_buf[..] {
        nile_common::error!(TAG, "Config read and config written do not match!",);
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "Config mismatch!",
        ));
    }

    Ok(())
}

/// Start conversion on the ADS1220, issues the 'START/SYNC' command. If using single shot mode this
/// will make one conversion, for continuous conversions this will have the ADS1220 continually make
/// conversions after this point.
fn start_conversion(dev: &mut spi::Device) -> io::Result<()> {
    dev.transfer(&[spi::Transfer::write(
        &mut [Ads1220Command::StartSync as u8],
        SPI_DELAY_US,
    )])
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
fn read_data(dev: &mut spi::Device) -> io::Result<i32> {
    let mut buf = [0u8; 3];

    dev.transfer(&[
        spi::Transfer::write(&[Ads1220Command::ReadData as _], SPI_DELAY_US),
        spi::Transfer::read(&mut buf, SPI_DELAY_US),
    ])?;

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
    /// This command should be followed by a delay of 50 microseconds plus 32 times the clock
    /// period.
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

impl Ads1220Command {
    /// Create a command to read `n` registers starting at `idx`. This should be followed by a read
    /// of `n` bytes in the SPI transaction.
    const fn read_registers(idx: u8, n: u8) -> u8 {
        (Ads1220Command::ReadRegisters as u8) | (idx << 2) | (n - 1)
    }

    /// Create a command to write `n` registers starting at `idx`. This should be proceeded by `n`
    /// bytes for the `n` registers being written to in the SPI transfer.
    const fn write_registers(idx: u8, n: u8) -> u8 {
        (Ads1220Command::WriteRegisters as u8) | (idx << 2) | (n - 1)
    }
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

    /// Does not translate to a config option on the ADS1220, is used for calculations of voltages
    /// if an external reference is used.
    pub reference: Option<f32>,

    pub voltage_ref: VoltageReference,
    pub filter: FilterConfig,
    pub switch: PowerSwitchConfig,
    pub idac: IdacCurrentSetting,

    pub idac1_routing: IdacRouting,
    pub idac2_routing: IdacRouting,
    pub drdy_mode: DataReadyMode,
}

impl ConfigOptions {
    /// Calculate the full-scale range for this config. This is the maximum deviation from zero
    /// volts that the ADS 1220 can measure with the config.
    fn full_scale_range(&self) -> Option<f32> {
        let gain_setting = self.gain as i32;
        let gain = 1f32 / 2f32.powi(gain_setting as _);

        match self.voltage_ref {
            VoltageReference::InternalReference => Some(2.048 * gain),
            _ => self.reference.map(|r| r * gain),
        }
    }

    /// Log some information about the configuration. Indented for use during ADS1220 setup.
    fn log_setup(&self) {
        nile_common::info!(
            TAG,
            "\tVoltage Range: ±{}V",
            match self.full_scale_range() {
                Some(v) => v.to_string(),
                None => "?".to_string(),
            }
        );
        nile_common::info!(TAG, "\tGain: {}", 1f32 / 2f32.powi(self.gain as _));
        nile_common::info!(TAG, "\tGain Setting: {}", 2i32.pow(self.gain as _));
        nile_common::info!(TAG, "\tPGA Bypassed: {}", self.bypass_pga);
        nile_common::info!(TAG, "\tOperating Mode: {}", self.mode_and_rate);
        nile_common::info!(TAG, "\tConversion Mode: {}", self.conversion_mode);
        nile_common::info!(
            TAG,
            "\tDRDY is DOUT: {}",
            self.drdy_mode == DataReadyMode::UseDoutDrdyAndDrdy
        );
    }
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
            ..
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

impl Display for OperatingModeAndRate {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            OperatingModeAndRate::NormalMode(NormalModeRate::Rate20) => {
                write!(f, "Normal Mode @ 20 SPS")
            }
            OperatingModeAndRate::NormalMode(NormalModeRate::Rate45) => {
                write!(f, "Normal Mode @ 45 SPS")
            }
            OperatingModeAndRate::NormalMode(NormalModeRate::Rate90) => {
                write!(f, "Normal Mode @ 90 SPS")
            }
            OperatingModeAndRate::NormalMode(NormalModeRate::Rate175) => {
                write!(f, "Normal Mode @ 175 SPS")
            }
            OperatingModeAndRate::NormalMode(NormalModeRate::Rate330) => {
                write!(f, "Normal Mode @ 330 SPS")
            }
            OperatingModeAndRate::NormalMode(NormalModeRate::Rate600) => {
                write!(f, "Normal Mode @ 600 SPS")
            }
            OperatingModeAndRate::NormalMode(NormalModeRate::Rate1000) => {
                write!(f, "Normal Mode @ 1000 SPS")
            }
            OperatingModeAndRate::DutyCycleMode(DutyCycleRate::Rate5) => {
                write!(f, "Duty Cycle Mode @ 5 Samples per Second")
            }
            OperatingModeAndRate::DutyCycleMode(DutyCycleRate::Rate11_25) => {
                write!(f, "Duty Cycle Mode @ 11.25 Samples per Second")
            }
            OperatingModeAndRate::DutyCycleMode(DutyCycleRate::Rate22_5) => {
                write!(f, "Duty Cycle Mode @ 22.5 Samples per Second")
            }
            OperatingModeAndRate::DutyCycleMode(DutyCycleRate::Rate55) => {
                write!(f, "Duty Cycle Mode @ 55 Samples per Second")
            }
            OperatingModeAndRate::DutyCycleMode(DutyCycleRate::Rate82_5) => {
                write!(f, "Duty Cycle Mode @ 82.5, Samples per Second")
            }
            OperatingModeAndRate::DutyCycleMode(DutyCycleRate::Rate150) => {
                write!(f, "Duty Cycle Mode @ 150, Samples per Second")
            }
            OperatingModeAndRate::DutyCycleMode(DutyCycleRate::Rate250) => {
                write!(f, "Duty Cycle Mode @ 250, Samples per Second")
            }
            OperatingModeAndRate::TurboMode(TurboModeRate::Rate40) => {
                write!(f, "Turbo Mode @ 40 Sample per Second")
            }
            OperatingModeAndRate::TurboMode(TurboModeRate::Rate90) => {
                write!(f, "Turbo Mode @ 90 Sample per Second")
            }
            OperatingModeAndRate::TurboMode(TurboModeRate::Rate180) => {
                write!(f, "Turbo Mode @ 180 Sample per Second")
            }
            OperatingModeAndRate::TurboMode(TurboModeRate::Rate350) => {
                write!(f, "Turbo Mode @ 350 Sample per Second")
            }
            OperatingModeAndRate::TurboMode(TurboModeRate::Rate660) => {
                write!(f, "Turbo Mode @ 660 Sample per Second")
            }
            OperatingModeAndRate::TurboMode(TurboModeRate::Rate1200) => {
                write!(f, "Turbo Mode @ 1,200 Sample per Second")
            }
            OperatingModeAndRate::TurboMode(TurboModeRate::Rate2000) => {
                write!(f, "Turbo Mode @ 2,000 Sample per Second")
            }
        }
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

impl Display for ConversionMode {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            ConversionMode::SingleShot => write!(f, "Single Shot"),
            ConversionMode::ContinuousConversion => write!(f, "Continuous Conversion"),
        }
    }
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
#[derive(Default, Clone, Copy, Eq, PartialEq)]
#[allow(dead_code)]
pub enum DataReadyMode {
    /// Use only the DRDY pin to indicate when data is ready.
    #[default]
    UseOnlyDrdy = 0,

    /// Use both DOUT/DRDY and DRDY to indicate when data is ready.
    UseDoutDrdyAndDrdy = 1,
}

#[cfg(test)]
mod tests {
    use crate::drivers::ads1220::ConfigOptions;

    use super::{Gain, VoltageReference};

    #[test]
    fn voltage_range_calculations() {
        let opts = ConfigOptions {
            gain: Gain::Gain1,
            voltage_ref: VoltageReference::InternalReference,
            ..Default::default()
        };
        assert!((opts.full_scale_range().unwrap() - 2.048).abs() <= 0.0001);

        let opts = ConfigOptions {
            gain: Gain::Gain2,
            voltage_ref: VoltageReference::InternalReference,
            ..Default::default()
        };
        assert!((opts.full_scale_range().unwrap() - 1.024).abs() <= 0.0001);

        let opts = ConfigOptions {
            gain: Gain::Gain128,
            voltage_ref: VoltageReference::InternalReference,
            ..Default::default()
        };
        assert!((opts.full_scale_range().unwrap() - 0.016).abs() <= 0.0001);

        let opts = ConfigOptions {
            gain: Gain::Gain1,
            reference: Some(5f32),
            voltage_ref: VoltageReference::DedicatedExternalReference,
            ..Default::default()
        };
        assert!((opts.full_scale_range().unwrap() - 5f32).abs() <= 0.0001);

        let opts = ConfigOptions {
            gain: Gain::Gain4,
            reference: Some(5f32),
            voltage_ref: VoltageReference::DedicatedExternalReference,
            ..Default::default()
        };
        assert!((opts.full_scale_range().unwrap() - 1.25f32).abs() <= 0.0001);

        let opts = ConfigOptions {
            gain: Gain::Gain4,
            reference: None,
            voltage_ref: VoltageReference::DedicatedExternalReference,
            ..Default::default()
        };
        assert!(opts.full_scale_range().is_none());
    }
}
