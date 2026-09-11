//! Driver for the NILE DSUB Controller over I2C.

#![cfg(target_family = "unix")]
#![cfg(not(feature = "sim"))]

use crate::i2c;
use nile_common::stream::serial::Serialize;
use std::{
    io,
    sync::{Arc, RwLock},
};

/// A NILE DSUB Controller.
pub struct NileDsubController {
    bus: Arc<RwLock<i2c::Bus>>,
    addr: i2c::Address,
}

/// Address of the NILE DSUB Controller.
const ADDRESS: i2c::Address = i2c::Address::SevenBit(0x26);

impl NileDsubController {
    /// Open the NILE DSUB Controller on the I2C bus. This function tests the connection and sends a
    /// simple command to check that the device is operating normally.
    pub fn open(bus: Arc<RwLock<i2c::Bus>>) -> io::Result<NileDsubController> {
        let mut ret = NileDsubController { bus, addr: ADDRESS };
        let res = ret.send_sequence(&[wait_us(0), done()])?;

        if res != Response::Ok {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                format!("Expected `Ok` (0) but got {}", res as u8),
            ));
        }

        Ok(ret)
    }

    /// Send the given [`Command`] sequence. This function will not append a "done" command to the
    /// end, and one is needed, so the caller must end the sequence with a command from [`done`], or
    /// send further command eventually ending in [`done`].
    ///
    /// [`Command`]: Command
    /// [`done`]: done
    pub fn send_sequence(&mut self, seq: &[Command]) -> io::Result<Response> {
        let mut tx_buf: Vec<u8> = seq.iter().flat_map(Serialize::serialize).collect();
        let mut rx_buf = [0u8; 1];
        self.bus
            .write()
            .map_err(|e| io::Error::new(io::ErrorKind::Other, e.to_string()))?
            .write_read(self.addr, &mut tx_buf, &mut rx_buf)?;
        rx_buf[0].try_into()
    }
}

/// A command issuable to the NILE DSUB Controller.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Command(u32);

/// ID of a command.
#[repr(u8)]
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum CommandId {
    /// Set the DSUB state.
    Set = b'S',
    /// Wait some number of microseconds.
    Wait = b'W',
    /// End of sequence.
    Done = b'D',
}

/// A response from the NILE DSUB Controller.
#[repr(u8)]
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Response {
    /// Commands were valid and have been taken.
    Ok = 0,
    /// Currently busy, try again later, no data was saved from the transmission.
    Busy = 1,
    /// Problem with the command(s), likely a bug. The sequence will be resent and any sent bytes
    /// discarded.
    Malformed = 2,
    /// Exceeded max length. The sequence will be resent and any sent bytes discarded.
    Oversized = 3,
}

/// A total state of the DSUB connector, composed of many [`Pin`]s.
///
/// [`Pin`]: Pin
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct State(u32);

/// A single DSUB pin.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Pin(u32);

pub const PIN_0: Pin = Pin(0x0000_0001);

/// Make a command for waiting the given number of microseconds.
pub const fn wait_us(time_us: u32) -> Command {
    Command((CommandId::Wait as u32) << 24 | (time_us & 0x00FF_FFFF))
}

/// Create a command which sets the DSUB to the given [`State`].
///
/// [`State`]: State
pub const fn set_dsub(state: State) -> Command {
    Command((CommandId::Set as u32) << 24 | (state.0 & 0x00FF_FFFF))
}

/// Produce a "done" command.
pub const fn done() -> Command {
    Command((CommandId::Done as u32) << 24)
}

impl State {
    /// Conctruct a new [`State`], the same as the one given, but with the given [`Pin`] cleared.
    ///
    /// [`State`]: State
    /// [`Pin`]: Pin
    pub const fn clear(self, pin: Pin) -> State {
        State(self.0 & !pin.0)
    }

    /// Conctruct a new [`State`], the same as the one given, but with the given [`Pin`] set.
    ///
    /// [`State`]: State
    /// [`Pin`]: Pin
    pub const fn set(self, pin: Pin) -> State {
        State(self.0 | pin.0)
    }
}

impl Serialize for Command {
    fn serialize(&self) -> Vec<u8> {
        // Numbers are defined for serial here to be big endian so this is correct
        self.0.serialize()
    }
}

impl TryFrom<u8> for Response {
    type Error = io::Error;

    fn try_from(value: u8) -> Result<Self, Self::Error> {
        match value {
            _ if value == Self::Ok as _ => Ok(Self::Ok),
            _ if value == Self::Busy as _ => Ok(Self::Busy),
            _ if value == Self::Malformed as _ => Ok(Self::Malformed),
            _ if value == Self::Oversized as _ => Ok(Self::Oversized),
            v => Err(io::Error::new(
                io::ErrorKind::InvalidData,
                format!("{v} is not a valid response"),
            )),
        }
    }
}
