//! Independent register maps. The ATU block is relative to its
//! unrolled region base inside the DBI aperture. CFG views a single
//! downstream function at a time.
pub mod atu;
pub mod cfg;
pub mod dbi;
pub mod elbi;
pub mod ia;
pub mod pcs;
pub mod pma;
pub mod soc;
pub mod sysreg;
pub mod udbg;
