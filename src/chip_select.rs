//! Manual chip selection for SPI using GPIO pins.

#![cfg(target_family = "unix")]
#![cfg(not(feature = "sim"))]

use gpio_cdev::{Chip, LineHandle, LineRequestFlags};
use spidev::{Spidev, SpidevTransfer};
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

/// Manager for the different devices connected to SPI and their chip select pins. This struct
/// provides safe and exclusive access to singular SPI devices at a time, (via [`SpiDevice`]), while
/// guaranteeing that there is only ever one [`SpiDevice`] at a time and that the device associated
/// with it is in fact the one selected.
///
/// For devices, this struct represents shared ownership of the SPI resources.
///
/// [`SpiDevice`]: SpiDevice
pub struct SpiChipSelect {
    sync: RwLock<(Spidev, Chip)>,
}

/// An individual device from an [`SpiChipSelect`]. This struct must be dropped before the same
/// [`SpiChipSelect`] can give access to another [`SpiDevice`].
///
/// [`SpiChipSelect`]: SpiChipSelect
/// [`SpiDevice`]: SpiDevice
pub struct SpiDevice<'dev> {
    cs_pin: LineHandle,
    wr: RwLockWriteGuard<'dev, (Spidev, Chip)>,
}

/// Handle to a device on the SPI bus.
#[derive(Debug, Clone, Copy, Eq, PartialEq)]
pub struct SpiDeviceHandle {
    /// GPIO offset to the devices CS pin.
    offset: u32,
}

// Active low logic constants

const PIN_ACTIVE: u8 = 0;
const PIN_INACTIVE: u8 = 1;

impl SpiChipSelect {
    /// Open both the GPIO and SPI devices needed to perform chip selection. Opens devices at the
    /// paths given.
    pub fn open(spi: impl AsRef<Path>, cs: impl AsRef<Path>) -> Result<Self, SpiError> {
        let bus = Spidev::open(spi)?;
        let chip = Chip::new(cs)?;

        Ok(SpiChipSelect {
            sync: RwLock::new((bus, chip)),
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
        let mut sync = self.sync.write().map_err(|_| SpiError::LockFailure)?;
        let cs_pin = sync.1.get_line(device.offset)?.request(
            LineRequestFlags::ACTIVE_LOW | LineRequestFlags::OUTPUT,
            PIN_ACTIVE,
            CONSUMER_ID,
        )?;

        Ok(SpiDevice { wr: sync, cs_pin })
    }
}

impl<'dev> SpiDevice<'dev> {
    /// Make a compound transfer in a single system call.
    pub fn make_transfer(&mut self, transfers: &mut [SpidevTransfer]) -> Result<(), SpiError> {
        self.wr.0.transfer_multiple(transfers)?;
        Ok(())
    }
}

impl SpiDeviceHandle {
    /// Create a new handle to an SPI device given a GPIO offset.
    pub const fn new(offset: u32) -> Self {
        SpiDeviceHandle { offset }
    }

    /// Create a new [`SpiDeviceHandle`] for a device on the given sensor port.
    ///
    /// [`SpiDeviceHandle`]: SpiDeviceHandle
    pub const fn from_port_number(port: u16) -> Option<SpiDeviceHandle> {
        Some(SpiDeviceHandle::new(port as _))
    }
}

impl Display for SpiDeviceHandle {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "SPI Device @ {}", self.offset)
    }
}

impl<'dev> Drop for SpiDevice<'dev> {
    fn drop(&mut self) {
        // unselect the device
        if let Err(e) = self.cs_pin.set_value(PIN_INACTIVE) {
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
}

impl Display for SpiError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            SpiError::Gpio(gpio_err) => write!(f, "GPIO Error: {}", gpio_err),
            SpiError::Io(io_err) => write!(f, "I/O Error: {}", io_err),
            SpiError::LockFailure => write!(f, "Failed to lock `RwLock`"),
            SpiError::NoDevice(s) => write!(f, "Device does not exist: {s}"),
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
