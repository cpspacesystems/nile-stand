use std::{
    error::Error,
    ops::{ControlFlow, Try},
};

/// Wrapper for sensors.
pub struct Sensor<S, E> {
    name: String,
    sensor: S,
    fault: Option<E>,
}

impl<S, E> Sensor<S, E> {
    /// Create a new [`Sensor`] using the initialization function given. Errors will be propagated
    /// via the [`Try`] trait.
    ///
    /// [`Sensor`]: Sensor
    /// [`Try`]: Try
    pub fn setup<R1, R2>(name: String, init_f: impl FnOnce() -> R1) -> R2
    where
        R1: Try<Output = S, Residual = E>,
        R2: Try<Output = Self, Residual = E>,
        E: Error,
    {
        match init_f().branch() {
            ControlFlow::Continue(sensor) => {
                nile_common::info!(&name, "Successful initialization of sensor!");

                R2::from_output(Self {
                    name,
                    sensor,
                    fault: None,
                })
            }

            ControlFlow::Break(err) => {
                nile_common::error!(&name, "Error initializing sensor: {}", err);
                R2::from_residual(err)
            }
        }
    }

    /// Run the given operation, obsorbing errors and returning [`None`] when they occur. Error
    /// produced by operations in this function may be access via [`Sensor::latest_fault`].
    ///
    /// The intented target for this function is primarily checking for a sampled value and getting
    /// it if one is available from some sensor.
    ///
    /// [`None`]: None
    /// [`Sensor::latest_fault`]: Sensor::latest_fault
    pub fn run<R, T>(&mut self, op: impl Fn(&mut S) -> R) -> Option<T>
    where
        R: Try<Output = Option<T>, Residual = E>,
        E: Error,
    {
        match op(&mut self.sensor).branch() {
            ControlFlow::Continue(res) => res,

            ControlFlow::Break(err) => {
                nile_common::error!(&self.name, "Error running operation: {}", err);
                self.fault = Some(err);
                None
            }
        }
    }

    /// Get the latest fault (error in [`Sensor::run`]).
    ///
    /// [`Sensor::run`]: Sensor::run
    pub fn latest_fault(&self) -> &Option<E> {
        &self.fault
    }
}
