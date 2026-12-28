//! Clock voltage votes over shared regulator interfaces.
use crate::Rail;
use hw::{Diag, Sleep, error::BusError};
use regulator::Level;
/// Pair of supply votes. Level zero releases this provider's request.
pub trait Power {
    /// Supply error.
    type Error: BusError;
    /// Update one rail, waiting for it to settle.
    fn set<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        rail: Rail,
        level: u16,
    ) -> impl core::future::Future<Output = Result<(), Self::Error>>;
}
/// Two dedicated [`regulator::Level`] ports sharing a transport.
pub struct Rails<'a, B: ?Sized, C: ?Sized, M: ?Sized> {
    /// Transport.
    pub bus: &'a mut B,
    /// Core.
    pub cx: &'a mut C,
    /// Memory.
    pub mx: &'a mut M,
}
impl<B: ?Sized, C: Level<B> + ?Sized, M: Level<B> + ?Sized> Power for Rails<'_, B, C, M> {
    type Error = hw::Kind;
    async fn set<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        rail: Rail,
        level: u16,
    ) -> Result<(), Self::Error> {
        match rail {
            Rail::Cx => self
                .cx
                .level(self.bus, h, level)
                .await
                .map_err(|e| e.bus_kind()),
            Rail::Mx => self
                .mx
                .level(self.bus, h, level)
                .await
                .map_err(|e| e.bus_kind()),
            // Only the graphics controller votes here. See [`GpuRails`],
            // and [`MediaRails`] for the other two.
            Rail::Gx | Rail::Mmcx | Rail::Mxc => Err(hw::Kind::Unsupported),
        }
    }
}
/// The rails of the canoe multimedia controllers sharing a transport. A
/// controller leaves the ones its tables do not name alone.
pub struct MediaRails<'a, B: ?Sized, V: ?Sized, X: ?Sized, C: ?Sized> {
    /// Transport.
    pub bus: &'a mut B,
    /// Multimedia core.
    pub mmcx: &'a mut V,
    /// Memory.
    pub mx: &'a mut X,
    /// Multimedia memory.
    pub mxc: &'a mut C,
}
impl<B, V, X, C> Power for MediaRails<'_, B, V, X, C>
where
    B: ?Sized,
    V: Level<B> + ?Sized,
    X: Level<B> + ?Sized,
    C: Level<B> + ?Sized,
{
    type Error = hw::Kind;
    async fn set<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        rail: Rail,
        level: u16,
    ) -> Result<(), Self::Error> {
        match rail {
            Rail::Mmcx => {
                let set = self.mmcx.level(self.bus, h, level).await;
                set.map_err(|e| e.bus_kind())
            }
            Rail::Mx => {
                let set = self.mx.level(self.bus, h, level).await;
                set.map_err(|e| e.bus_kind())
            }
            Rail::Mxc => {
                let set = self.mxc.level(self.bus, h, level).await;
                set.map_err(|e| e.bus_kind())
            }
            Rail::Cx | Rail::Gx => Err(hw::Kind::Unsupported),
        }
    }
}
/// The graphics controller's three rails sharing a transport.
pub struct GpuRails<'a, B: ?Sized, C: ?Sized, M: ?Sized, G: ?Sized> {
    /// Transport.
    pub bus: &'a mut B,
    /// Core.
    pub cx: &'a mut C,
    /// Memory.
    pub mx: &'a mut M,
    /// Graphics core.
    pub gx: &'a mut G,
}
impl<B, C, M, G> Power for GpuRails<'_, B, C, M, G>
where
    B: ?Sized,
    C: Level<B> + ?Sized,
    M: Level<B> + ?Sized,
    G: Level<B> + ?Sized,
{
    type Error = hw::Kind;
    async fn set<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        rail: Rail,
        level: u16,
    ) -> Result<(), Self::Error> {
        if rail == Rail::Gx {
            return self
                .gx
                .level(self.bus, h, level)
                .await
                .map_err(|e| e.bus_kind());
        }
        Rails {
            bus: &mut *self.bus,
            cx: &mut *self.cx,
            mx: &mut *self.mx,
        }
        .set(h, rail, level)
        .await
    }
}
