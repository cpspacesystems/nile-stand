//! Manual chip selection for SPI using GPIO pins.

#![cfg(target_family = "unix")]
#![cfg(not(feature = "sim"))]

use gpio_cdev::{Chip, LineHandle, LineRequestFlags};
use spidev::{SpiModeFlags, Spidev, SpidevTransfer};
use std::{
    error::Error,
    fmt::Display,
    io,
    path::Path,
    sync::{RwLock, RwLockWriteGuard},
};

/// Logging tag.
const TAG: &'static str = "Chip Select";

/// Consumer ID for spidev API.
const CONSUMER_ID: &'static str = "nile-stand";

/// Number of available ports.
const NUM_PORTS: usize = 17;

/// The indices into this array are port numbers, the values are GPIO offsets.
const CHIP_SELECTS: [u32; NUM_PORTS] = [
    17, 27, 22, 0, 5, 6, 19, 26, 14, 15, 23, 24, 25, 1, 16, 20, 21,
];

/// Manager for the different devices connected to SPI and their chip select pins. This struct
/// provides safe and exclusive access to singular SPI devices at a time, (via [`SpiDevice`]), while
/// guaranteeing that there is only ever one [`SpiDevice`] at a time and that the device associated
/// with it is in fact the one selected.
///
/// For devices, this struct represents shared ownership of the SPI resources.
///
/// [`SpiDevice`]: SpiDevice
pub struct SpiChipSelect {
    hw: RwLock<SpiChipSelectHardware>,
}

struct SpiChipSelectHardware {
    spi: Spidev,
    _gpio: Chip,
    lines: [gpio_cdev::LineHandle; NUM_PORTS],
}

/// An individual device from an [`SpiChipSelect`]. This struct must be dropped before the same
/// [`SpiChipSelect`] can give access to another [`SpiDevice`].
///
/// [`SpiChipSelect`]: SpiChipSelect
/// [`SpiDevice`]: SpiDevice
pub struct SpiDevice<'dev> {
    device: SpiDeviceHandle,
    hw: RwLockWriteGuard<'dev, SpiChipSelectHardware>,
}

/// Handle to a device on the SPI bus.
#[derive(Debug, Clone, Copy, Eq, PartialEq)]
pub struct SpiDeviceHandle {
    /// Port number that the device is plugged into.
    port: u32,
}

// Active low logic constants

const PIN_ACTIVE: u8 = 0;
const PIN_INACTIVE: u8 = 1;

impl SpiChipSelect {
    /// Open both the GPIO and SPI devices needed to perform chip selection. Opens devices at the
    /// paths given.
    pub fn open(spi: impl AsRef<Path>, cs: impl AsRef<Path>) -> Result<Self, SpiError> {
        let mut spi = Spidev::open(spi)?;
        let mut gpio = Chip::new(cs)?;

        // open all of our lines and set them to be pull down output and then
        // set them high/inactive.
        let lines = CHIP_SELECTS.try_map(|offset| -> Result<LineHandle, SpiError> {
            let l = gpio.get_line(offset)?.request(
                LineRequestFlags::ACTIVE_LOW | LineRequestFlags::OUTPUT,
                PIN_ACTIVE,
                CONSUMER_ID,
            )?;
            l.set_value(PIN_INACTIVE)?;
            Ok(l)
        })?;

        nile_common::info!(
            TAG,
            "Opened SPI, using the following chip select lines for SPI:"
        );

        for i in 0..CHIP_SELECTS.len() {
            nile_common::info!(TAG, "\tPort\t{} on GPIO {}", i, CHIP_SELECTS[i]);
        }

        spi.configure(&spidev::SpidevOptions {
            bits_per_word: None,
            max_speed_hz: Some(1_000_000), // TODO: Try `None` again
            lsb_first: None,
            spi_mode: Some(SpiModeFlags::SPI_MODE_1 | SpiModeFlags::SPI_CS_HIGH),
        })?;

        Ok(SpiChipSelect {
            hw: RwLock::new(SpiChipSelectHardware {
                spi,
                _gpio: gpio,
                lines,
            }),
        })
    }

    /// Attempt to select an SPI device at the given [`SpiDeviceHandle`]. This function will block
    /// if the SPI bus is already in use by a yet to be dropped value returned by a previous call to
    /// this function.
    ///
    /// [`SpiDeviceHandle`]: SpiDeviceHandle
    pub fn select_cs_pin<'dev>(
        &'dev self,
        device: SpiDeviceHandle,
    ) -> Result<SpiDevice<'dev>, SpiError> {
        let hw = self.hw.write().map_err(|_| SpiError::LockFailure)?;
        hw.lines[device.port as usize].set_value(PIN_ACTIVE)?;

        Ok(SpiDevice { device, hw })
    }
}

impl<'dev> SpiDevice<'dev> {
    /// Make a compound transfer in a single system call.
    pub fn make_transfer(&mut self, transfers: &mut [SpidevTransfer]) -> Result<(), SpiError> {
        self.hw.spi.transfer_multiple(transfers)?;
        Ok(())
    }
}

impl SpiDeviceHandle {
    /// Create a new [`SpiDeviceHandle`] for a device on the given sensor port.
    ///
    /// [`SpiDeviceHandle`]: SpiDeviceHandle
    pub const fn from_port_number(port: u32) -> Option<SpiDeviceHandle> {
        if port as usize >= CHIP_SELECTS.len() {
            None
        } else {
            Some(SpiDeviceHandle { port })
        }
    }
}

impl Display for SpiDeviceHandle {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "SPI Device @ Port {}", self.port)
    }
}

impl<'dev> Drop for SpiDevice<'dev> {
    fn drop(&mut self) {
        // unselect the device
        if let Err(e) = self.hw.lines[self.device.port as usize].set_value(PIN_INACTIVE) {
            nile_common::error!(TAG, "Failed to set pin inactive: {}", e)
        }
    }
}

/// Errors for [`SpiDevice`]s and [`SpiChipSelect`].
///
/// [`SpiChipSelect`]: SpiChipSelect
/// [`SpiDevice`]: SpiDevice
#[derive(Debug)]
pub enum SpiError {
    /// An error from the [`gpio_cdev`] crate.
    ///
    /// [`gpio_cdev`]: gpio_cdev
    Gpio(gpio_cdev::Error),

    /// An I/O error, likely originating from spidev system calls.
    Io(io::Error),

    /// Failure to lock, i.e. resource busy.
    LockFailure,

    /// Device does not exist.
    NoDevice(String),

    /// Config write failed.
    ConfigFail,
}

impl Display for SpiError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            SpiError::Gpio(gpio_err) => write!(f, "GPIO Error: {}", gpio_err),
            SpiError::Io(io_err) => write!(f, "I/O Error: {}", io_err),
            SpiError::LockFailure => write!(f, "Failed to lock `RwLock`"),
            SpiError::NoDevice(s) => write!(f, "Device does not exist: {s}"),
            SpiError::ConfigFail => write!(f, "Failed to write config, or read it back."),
        }
    }
}

impl Error for SpiError {}

impl From<io::Error> for SpiError {
    fn from(value: io::Error) -> Self {
        SpiError::Io(value)
    }
}

impl From<gpio_cdev::Error> for SpiError {
    fn from(value: gpio_cdev::Error) -> Self {
        SpiError::Gpio(value)
    }
}
