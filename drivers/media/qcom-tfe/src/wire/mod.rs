//! Capture port selection and register geometry.
mod layout;
mod route;
mod stream;
pub use layout::{Config, Layout, Plane, Timeouts};
pub use route::{Camif, Outputs, Path, Paths, Pattern, Pdaf, Port, Sync};
pub use stream::{Format, Geometry, Mode, Sampling, Stream};
