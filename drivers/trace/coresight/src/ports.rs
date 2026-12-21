//! Reference counts shared by programmable ATB links and trace aggregators.
/// Failure when building or changing a set of routes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PortError {
    /// The mask is empty or wider than the port array.
    Mask,
    /// The port does not exist or is disconnected.
    Port(u8),
    /// The counter is full.
    Overflow,
    /// No active users on a release.
    Unused,
}
impl core::fmt::Display for PortError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::Mask => f.write_str("invalid port mask"),
            Self::Port(i) => write!(f, "unconnected trace port {i}"),
            Self::Overflow => f.write_str("trace port reference overflow"),
            Self::Unused => f.write_str("trace port has no users"),
        }
    }
}
/// Track distinct users on up to 32 ports. Copy the state before a
/// change and publish it only after the hardware accepts the new mask.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ports<const N: usize> {
    allowed: u32,
    enabled: u32,
    users: [u16; N],
}
impl<const N: usize> Ports<N> {
    /// Require a nonempty subset of the declared ports.
    pub fn new(allowed: u32) -> Result<Self, PortError> {
        if N > 32 || allowed == 0 || allowed.checked_shr(N as u32).is_some_and(|high| high != 0) {
            return Err(PortError::Mask);
        }
        Ok(Self {
            allowed,
            enabled: 0,
            users: [0; N],
        })
    }
    /// Active port bitmap.
    pub const fn enabled(&self) -> u32 {
        self.enabled
    }
    /// Connected port bitmap.
    pub const fn allowed(&self) -> u32 {
        self.allowed
    }
    fn slot(&self, port: u8) -> Result<usize, PortError> {
        if usize::from(port) >= N || self.allowed & (1 << port) == 0 {
            return Err(PortError::Port(port));
        }
        Ok(usize::from(port))
    }
    /// Number of paths through a connected port.
    pub fn users(&self, port: u8) -> Result<u16, PortError> {
        Ok(self.users[self.slot(port)?])
    }
    /// Increment and indicate whether the port needs enabling.
    pub fn acquire(&mut self, port: u8) -> Result<bool, PortError> {
        let slot = self.slot(port)?;
        let next = self.users[slot].checked_add(1).ok_or(PortError::Overflow)?;
        self.users[slot] = next;
        self.enabled |= 1 << port;
        Ok(next == 1)
    }
    /// Decrement and indicate whether the port is now idle.
    pub fn release(&mut self, port: u8) -> Result<bool, PortError> {
        let slot = self.slot(port)?;
        let next = self.users[slot].checked_sub(1).ok_or(PortError::Unused)?;
        self.users[slot] = next;
        if next == 0 {
            self.enabled &= !(1 << port);
        }
        Ok(next == 0)
    }
}
