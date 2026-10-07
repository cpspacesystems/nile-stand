//! Port to SPI handling for NILE Stand.

#![cfg(not(feature = "sim"))]

use std::fmt::Display;

pub const NUM_PORTS: u16 = 16;

/// A port on the NILE Stand for connecting sensors. Used to open sensors for sampling.
#[derive(Debug, Clone, Copy)]
pub struct Port(u16);

impl Port {
    /// Create a new [`Port`] from it number, checking that the port does exist.
    ///
    /// [`Port`]: Port
    pub fn new(num: u16) -> Option<Port> {
        if num < NUM_PORTS {
            Some(Port(num))
        } else {
            None
        }
    }

    /// Get the group number of the device on this [`Port`].
    ///
    /// [`Port`]: Port
    pub fn device_group(&self) -> u16 {
        match self.0 {
            0..8 => 0,
            8..NUM_PORTS => 1,
            _ => unreachable!("Port should be within `NUM_PORTS`"),
        }
    }

    /// Get the path to the SPI device for this [`Port`].
    ///
    /// [`Port`]: Port
    pub fn device_path(self) -> String {
        if self.0 >= 8 {
            format!("/dev/spidev{}.{}", self.device_group(), self.0 - 8)
        } else {
            format!("/dev/spidev{}.{}", self.device_group(), self.0)
        }
    }
}

impl Display for Port {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{}", self.0)
    }
}
