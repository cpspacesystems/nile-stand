//! Driver for the NILE DSUB Controller over I2C. This module is _not_ responsible for assigning
//! DSUB pins to solenoids _or_ pnuematic valves, it only facilitates timing, communication, and raw
//! pin control.

#![cfg(target_family = "unix")]
#![cfg(not(feature = "sim"))]

use crate::i2c;
use nile_common::comms::serial::Serialize;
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
    /// simple command to check that the device is operating normally, and then sets the start state
    /// of the DSUB controller.
    pub fn open(bus: Arc<RwLock<i2c::Bus>>) -> io::Result<NileDsubController> {
        let ret = NileDsubController { bus, addr: ADDRESS };
        let res = ret.send_sequence(&[wait_us(0), done()])?;

        if res.kind != ResponseKind::Ok {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                format!(
                    "Expected `Ok` ({}) but got {}",
                    ResponseKind::Ok as u8,
                    res.kind as u8
                ),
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
    pub fn send_sequence(&self, seq: &[Command]) -> io::Result<Response> {
        let mut tx_buf: Vec<u8> = seq.iter().flat_map(Serialize::serialize).collect();
        let mut rx_buf = [0u8; 4];

        self.bus
            .write()
            .map_err(|e| io::Error::new(io::ErrorKind::Other, e.to_string()))?
            .write_read(self.addr, &mut tx_buf, &mut rx_buf)?;

        let state = State(u32::from_be_bytes(rx_buf) & COMMAND_DATA_MASK).bit_unmash();
        let kind = rx_buf[0].try_into()?;

        Ok(Response { kind, state })
    }

    /// Send a minimal sequence to retreive a current state in a [`Response`].
    ///
    /// [`Response`]: Response
    pub fn state(&self) -> io::Result<Response> {
        self.send_sequence(&[done()])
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
    /// Light ignitor.
    Ignite = b'I',
    /// Wait some number of microseconds.
    Wait = b'W',
    /// End of sequence.
    Done = b'D',
}

/// Response to a send command or sequence thereof.
pub struct Response {
    pub kind: ResponseKind,

    /// Current state of the DSUB controller, as of completing the last command.
    pub state: State,
}

/// A response from the NILE DSUB Controller.
#[repr(u8)]
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ResponseKind {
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
pub struct Pin(pub(crate) u32);

const COMMAND_DATA_BITS: u32 = 24;
const COMMAND_DATA_MASK: u32 = 0x00FF_FFFF;

/// Make a command for waiting the given number of microseconds. If the given quantity does not fit
/// inside 24 bits then it is truncated.
pub const fn wait_us(time_us: u32) -> Command {
    Command((CommandId::Wait as u32) << COMMAND_DATA_BITS | (time_us & COMMAND_DATA_MASK))
}

/// Create a command which sets the DSUB to the given [`State`].
///
/// [`State`]: State
pub const fn set_dsub(state: State) -> Command {
    Command((CommandId::Set as u32) << COMMAND_DATA_BITS | (state.bit_mash().0 & COMMAND_DATA_MASK))
}

/// Create a command which will light the ignitor.
pub const fn ignite() -> Command {
    Command((CommandId::Ignite as u32) << COMMAND_DATA_BITS)
}

/// Produce a "done" command.
pub const fn done() -> Command {
    Command((CommandId::Done as u32) << COMMAND_DATA_BITS)
}

impl State {
    /// Construct a new [`State`] with all pins cleared.
    ///
    /// [`State`]: State
    pub const fn all_clear() -> State {
        State(0)
    }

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

    /// `true` if the given [`Pin`] is set.
    ///
    /// [`Pin`]: Pin
    pub const fn is_set(&self, pin: Pin) -> bool {
        (self.0 & pin.0) > 0
    }

    const DSUB_PIN_MASK_DIRECT: u32 = 0x00CFFFFF;
    const DSUB_PIN_MASK_EXTENDED: u32 = 0x00300000;
    const DSUB_EXTENSION_SHIFT: u32 = 4;

    /// Rearrange bits of the [`State`] to be the 24-bit bitflags that the DSUB controller expects
    /// from us.
    ///
    /// [`State`]: State
    const fn bit_mash(self) -> State {
        State(
            (self.0 & State::DSUB_PIN_MASK_DIRECT)
                | ((self.0 & !State::DSUB_PIN_MASK_DIRECT) >> State::DSUB_EXTENSION_SHIFT),
        )
    }

    /// Rearrange bits of the [`State`] from the 24-bit bitflags that the DSUB controller uses into
    /// a bit flag set we can use directly.
    ///
    /// [`State`]: State
    const fn bit_unmash(self) -> State {
        State(
            (self.0 & State::DSUB_PIN_MASK_DIRECT)
                | ((self.0 & State::DSUB_PIN_MASK_EXTENDED) << State::DSUB_EXTENSION_SHIFT),
        )
    }
}

impl Serialize for Command {
    fn serialize(&self) -> Vec<u8> {
        // Numbers are defined for serial here to be big endian so this is correct
        self.0.serialize()
    }
}

impl TryFrom<u8> for ResponseKind {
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
