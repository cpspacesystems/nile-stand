#![cfg(not(feature = "sim"))]

use std::{
    error::Error,
    fmt::Display,
    io,
    sync::{RwLock, RwLockWriteGuard},
};

use gpio_cdev::{Chip, LineHandle, LineRequestFlags};
use spidev::{Spidev, SpidevTransfer};

/// Logging tag.
const TAG: &'static str = "Chip Select";

/// GPIO device we're using for chip select pins.
const GPIO_CHIP: &'static str = "/dev/gpiochip0";

/// The SPI device we hijack to do this chip select thing.
const SPI_DEVICE: &'static str = "/dev/spidev0.0";

/// Consumer ID for spidev API.
const CONSUMER_ID: &'static str = "nile-stand";

/// Manager for the different devices connected to SPI and their chip select pins. This struct
/// provides safe and exclusive access to singular SPI devices at a time, (via [`SpiDevice`]), while
/// guaranteeing that there is only ever one [`SpiDevice`] at a time and that the device associated
/// with it is in fact the one selected.
///
/// [`SpiDevice`]: SpiDevice
pub struct SpiChipSelect {
    bus: RwLock<Spidev>,
    chip: Chip,
}

/// An individual device from an [`SpiChipSelect`]. This struct must be dropped before the same
/// [`SpiChipSelect`] can give access to another [`SpiDevice`].
///
/// [`SpiChipSelect`]: SpiChipSelect
/// [`SpiDevice`]: SpiDevice
pub struct SpiDevice<'dev> {
    cs_pin: LineHandle,
    wr: RwLockWriteGuard<'dev, Spidev>,
}

// Active low logic constants

const PIN_ACTIVE: u8 = 0;
const PIN_INACTIVE: u8 = 1;

impl SpiChipSelect {
    /// Open both the GPIO and SPI devices needed to perform chip selection.
    pub fn open() -> Result<Self, gpio_cdev::Error> {
        let bus = RwLock::new(Spidev::open(SPI_DEVICE)?);
        let chip = Chip::new(GPIO_CHIP)?;
        Ok(SpiChipSelect { bus, chip })
    }

    /// Attempt to select an SPI device who's CS pin is connected to the GPIO pin at the given
    /// offset. This function will fail if the SPI bus is already in use by a yet to be dropped
    /// value returned by a previous call to this function.
    fn select_cs_pin<'dev>(&'dev mut self, offset: u32) -> Result<SpiDevice<'dev>, SpiError> {
        let wr = self.bus.try_write().map_err(|_| SpiError::LockFailure)?;
        let cs_pin = self.chip.get_line(offset)?.request(
            LineRequestFlags::ACTIVE_LOW | LineRequestFlags::OUTPUT,
            PIN_ACTIVE,
            CONSUMER_ID,
        )?;

        Ok(SpiDevice { wr, cs_pin })
    }
}

impl<'dev> SpiDevice<'dev> {
    /// Make a compound transfer in a single system call.
    pub fn make_transfer(&mut self, transfers: &mut [SpidevTransfer]) -> Result<(), SpiError> {
        self.wr.transfer_multiple(transfers)?;
        Ok(())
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
}

impl Display for SpiError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            SpiError::Gpio(gpio_err) => write!(f, "GPIO Error: {}", gpio_err),
            SpiError::Io(io_err) => write!(f, "I/O Error: {}", io_err),
            SpiError::LockFailure => write!(f, "Failed to lock `RwLock`"),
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
