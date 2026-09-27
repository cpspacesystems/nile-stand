//! Port to SPI handling for NILE Stand.

use std::fmt::Display;

pub const NUM_PORTS: u16 = 16;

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

    /// Get the path to the SPI device for this [`Port`].
    ///
    /// [`Port`]: Port
    pub fn device_path(self) -> String {
        if self.0 >= 8 {
            format!("/dev/spidev1.{}", self.0 - 8)
        } else {
            format!("/dev/spidev0.{}", self.0)
        }
    }
}

impl Display for Port {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{}", self.0)
    }
}
