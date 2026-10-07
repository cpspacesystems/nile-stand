//! Wrapper over Linux's userspace SPI API.

#![cfg(target_family = "unix")]
#![cfg(not(feature = "sim"))]
#![allow(unused)]

use libc::{O_RDWR, ioctl};
use std::{io, marker::PhantomCovariantLifetime, path::Path};

const TAG: &'static str = "SPI";

/// An SPI device, which is a wrapper over some SPI bus and chip select, usually a device
/// `/dev/spidevA.B` where `A` is the SPI bus and `B` is the chip select.
#[derive(Debug)]
pub struct Device {
    fd: libc::c_int,
}

macro_rules! ioctl_mbind {
    ($call:expr) => {{
        let res = $call;
        if res == -1 {
            Err(io::Error::last_os_error())
        } else {
            Ok(res)
        }
    }};
}

impl Device {
    /// Open an SPI device. This should be a device in the form `/dev/spidevA.B`, where `A` is the
    /// SPI bus and `B` is the chip select.
    pub fn open(dev: impl AsRef<Path>, opts: DeviceOptions) -> io::Result<Self> {
        let path = dev.as_ref().to_string_lossy();
        let null_terminated = format!("{}\0", path.to_owned());
        let fd = unsafe { libc::open(null_terminated.as_ptr().cast(), O_RDWR) };

        if fd < 0 {
            return Err(io::Error::last_os_error());
        }

        match unsafe {
            ioctl_mbind!(ioctl(fd, SPI_IOC_WR_MODE, &(opts.mode as u8) as *const u8))?;

            ioctl_mbind!(ioctl(
                fd,
                SPI_IOC_WR_LSB_FIRST,
                &(opts.lsb_first as u8) as *const u8
            ))?;

            ioctl_mbind!(ioctl(
                fd,
                SPI_IOC_RD_BITS_PER_WORD,
                &opts.bits_per_word as *const u8
            ))?;

            ioctl_mbind!(ioctl(
                fd,
                SPI_IOC_WR_MAX_SPEED_HZ,
                &opts.max_speed_hz as *const u32
            ))?;

            io::Result::Ok(())
        } {
            Ok(()) => (),
            Err(e) => {
                nile_common::error!(TAG, "Failed to configure SPI device '{}': {}", path, e);
            }
        }

        nile_common::info!(TAG, "Opened SPI Device '{}'.", path);

        Ok(Self { fd })
    }

    /// Perform a transfer over SPI.
    pub fn transfer<'a>(&mut self, transfer: &[Transfer<'a>]) -> io::Result<()> {
        unsafe {
            ioctl_mbind!(ioctl(
                self.fd,
                spi_ioc_message(transfer.len()),
                transfer.as_ptr()
            ))?;
        }

        Ok(())
    }
}

/// An SPI transfer.
pub struct Transfer<'a> {
    _buffer_lifetime: PhantomCovariantLifetime<'a>,
    _transfer: SpiIocTransfer,
}

impl<'a> Transfer<'a> {
    /// Create a "read" SPI transfer. Takes a buffer to read into and a delay in microseconds for
    /// after the transfer. This delay is left in the native `u16` rather than a nicer type because
    /// it would be easy to exceed the bounds of a `u16` using only microseconds.
    pub fn read(buffer: &'a mut [u8], delay_usecs: u16) -> Self {
        let ptr = buffer.as_ptr();
        Self {
            _buffer_lifetime: PhantomCovariantLifetime::new(),
            _transfer: SpiIocTransfer {
                rx_buf: ptr as u64,
                len: buffer.len() as _,
                delay_usecs,
                ..Default::default()
            },
        }
    }

    /// Create a "write" SPI transfer. Takes a buffer to write from and a delay in microseconds for
    /// after the transfer. This delay is left in the native `u16` rather than a nicer type because
    /// it would be easy to exceed the bounds of a `u16` using only microseconds.
    pub fn write(buffer: &'a [u8], delay_usecs: u16) -> Self {
        let ptr = buffer.as_ptr();
        Self {
            _buffer_lifetime: PhantomCovariantLifetime::new(),
            _transfer: SpiIocTransfer {
                tx_buf: ptr as u64,
                len: buffer.len() as _,
                delay_usecs,
                ..Default::default()
            },
        }
    }
}

#[derive(Clone, Copy)]
pub struct DeviceOptions {
    pub mode: Mode,
    pub lsb_first: bool,
    pub bits_per_word: u8,
    pub max_speed_hz: u32,
}

#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    Mode0 = SPI_MODE_0,
    Mode1 = SPI_MODE_1,
    Mode2 = SPI_MODE_2,
    Mode3 = SPI_MODE_3,
}

// These taken from `ioctl.h`
// See: https://github.com/torvalds/linux/blob/master/include/uapi/asm-generic/ioctl.h

const IOC_NR_BITS: u64 = 8;
const IOC_TYPE_BITS: u64 = 8;
const IOC_SIZE_BITS: u64 = 14;
const IOC_DIR_BITS: u64 = 2;

const IOC_NR_SHIFT: u64 = 0;
const IOC_TYPE_SHIFT: u64 = IOC_NR_SHIFT + IOC_NR_BITS;
const IOC_SIZE_SHIFT: u64 = IOC_TYPE_SHIFT + IOC_TYPE_BITS;
const IOC_DIR_SHIFT: u64 = IOC_SIZE_SHIFT + IOC_SIZE_BITS;

const IOC_WRITE: u64 = 1;
const IOC_READ: u64 = 2;

macro_rules! ioc {
    ($dir:expr, $type:expr, $nr:expr, $size:expr) => {
        (($dir) << IOC_DIR_SHIFT)
            | (($type) << IOC_TYPE_SHIFT)
            | (($nr) << IOC_NR_SHIFT)
            | (($size) << IOC_SIZE_SHIFT)
    };
}

macro_rules! ior {
    ($type:expr, $nr:expr, $argtype:ty) => {
        ioc!(IOC_READ, $type, $nr, size_of::<$argtype>() as u64)
    };
}

macro_rules! iow {
    ($type:expr, $nr:expr, $argtype:ty) => {
        ioc!(IOC_WRITE, $type, $nr, size_of::<$argtype>() as u64)
    };
}

// The following taken from `linux/spi/spi.h`
// See: https://github.com/torvalds/linux/blob/master/include/uapi/linux/spi/spi.h

#[inline]
const fn spi_msg_size(n: usize) -> usize {
    if n * size_of::<SpiIocTransfer>() < (1 << IOC_SIZE_BITS) {
        n * size_of::<SpiIocTransfer>()
    } else {
        0
    }
}

#[inline]
const fn spi_ioc_message(n: usize) -> u64 {
    ioc!(IOC_WRITE, SPI_IOC_MAGIC as u64, 0, spi_msg_size(n) as u64)
}

const SPI_CPHA: u8 = 0b01;
const SPI_CPOL: u8 = 0b10;

const SPI_MODE_0: u8 = 0 | 0;
const SPI_MODE_1: u8 = 0 | SPI_CPHA;
const SPI_MODE_2: u8 = SPI_CPOL | 0;
const SPI_MODE_3: u8 = SPI_CPOL | SPI_CPHA;

// The following is copied/translated from `linux/spi/spidev.h`
// See: https://github.com/torvalds/linux/blob/master/include/uapi/linux/spi/spidev.h

#[repr(C)]
#[derive(Clone, Copy, Default, Debug)]
struct SpiIocTransfer {
    tx_buf: u64,
    rx_buf: u64,

    len: u32,
    speed_hz: u32,

    delay_usecs: u16,
    bits_per_word: u8,
    cs_change: u8,
    tx_nbits: u8,
    rx_nbits: u8,
    word_delay_usecs: u8,
    pad: u8,
}

const SPI_IOC_MAGIC: u8 = b'k';

const SPI_IOC_RD_MODE: u64 = ior!(SPI_IOC_MAGIC as u64, 1, u8);
const SPI_IOC_WR_MODE: u64 = iow!(SPI_IOC_MAGIC as u64, 1, u8);

const SPI_IOC_RD_LSB_FIRST: u64 = ior!(SPI_IOC_MAGIC as u64, 2, u8);
const SPI_IOC_WR_LSB_FIRST: u64 = iow!(SPI_IOC_MAGIC as u64, 2, u8);

const SPI_IOC_RD_BITS_PER_WORD: u64 = ior!(SPI_IOC_MAGIC as u64, 3, u8);
const SPI_IOC_WR_BITS_PER_WORD: u64 = iow!(SPI_IOC_MAGIC as u64, 3, u8);

const SPI_IOC_RD_MAX_SPEED_HZ: u64 = ior!(SPI_IOC_MAGIC as u64, 4, u32);
const SPI_IOC_WR_MAX_SPEED_HZ: u64 = iow!(SPI_IOC_MAGIC as u64, 4, u32);
