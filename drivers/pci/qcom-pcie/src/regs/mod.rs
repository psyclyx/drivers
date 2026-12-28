//! Independent register maps. The state manager has none: its words are
//! an instruction memory that the board program fills.
pub mod atu;
pub mod dbi;
pub mod elbi;
pub mod parf;
pub mod phy;
