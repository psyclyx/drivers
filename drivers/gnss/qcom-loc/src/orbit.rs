//! Orbit transfers acknowledge each one-based part before sending the next.
use crate::{
    Command, Controller, Error, Event, Invalid, Result,
    error::{CONFIG, STATE},
};
use hw::{Diag, Sleep};
use ipc::Packet;
use qmi::{
    loc::{
        self,
        assist::{Fragment, Limits, Receipt},
    },
    radio::{Method, Octets},
};

const TRANSFER: Error = Error::Invalid(Invalid::Transfer);
const MAX: u32 = 1024;

/// Which engine request is used to supply assistance.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Assistance {
    /// Predicted orbit assistance.
    Orbits,
    /// Dedicated XTRA command.
    Xtra,
}
impl Assistance {
    const fn id(self) -> u16 {
        match self {
            Self::Orbits => loc::Orbits::ID,
            Self::Xtra => loc::Xtra::ID,
        }
    }
}
/// Transfer descriptor. The owner must retain the original, unchanged
/// input while resuming a cancelled or timed-out upload.
#[derive(Clone, Copy)]
pub struct Upload<'a> {
    kind: Assistance,
    data: &'a [u8],
    format: Option<u32>,
    size: u32,
    parts: u16,
    chunk: u16,
}
impl<'a> Upload<'a> {
    /// Split an assistance file at the smaller of the advertised limit
    /// and the engine's 1024-byte maximum.
    pub fn new(
        kind: Assistance,
        data: &'a [u8],
        format: Option<u32>,
        limits: Limits,
    ) -> Result<Self> {
        let size = u32::try_from(data.len()).map_err(|_| CONFIG)?;
        let chunk = limits.part.min(MAX);
        if size == 0 || size > limits.file || chunk == 0 {
            return Err(CONFIG);
        }
        let parts = u16::try_from(size.div_ceil(chunk)).map_err(|_| CONFIG)?;
        Ok(Self {
            kind,
            data,
            format,
            size,
            parts,
            chunk: chunk as u16,
        })
    }
    /// Number of service operations.
    pub const fn parts(&self) -> u16 {
        self.parts
    }
    /// Get a part by one-based number.
    pub fn part(&self, n: u16) -> Option<Fragment<'a>> {
        if n == 0 || n > self.parts {
            return None;
        }
        let start = usize::from(n - 1).checked_mul(usize::from(self.chunk))?;
        let bytes = self.data.get(start..)?;
        Some(Fragment {
            size: self.size,
            parts: self.parts,
            part: n,
            bytes: Octets(&bytes[..bytes.len().min(usize::from(self.chunk))]),
            format: self.format,
        })
    }
    fn matches(&self, progress: Progress) -> bool {
        progress.kind == self.kind
            && progress.format == self.format
            && progress.size == self.size
            && progress.parts == self.parts
            && progress.offset
                == self
                    .size
                    .min(u32::from(progress.part) * u32::from(self.chunk))
    }
}
/// Last confirmed position in an assistance upload.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Progress {
    /// Transfer method.
    pub kind: Assistance,
    /// Payload format.
    pub format: Option<u32>,
    /// Total file size.
    pub size: u32,
    /// Total number of messages.
    pub parts: u16,
    /// Last accepted one-based number.
    pub part: u16,
    /// Bytes acknowledged.
    pub offset: u32,
}
impl Progress {
    /// Final part complete.
    pub const fn complete(self) -> bool {
        self.part == self.parts
    }

    pub(crate) fn next(
        previous: Option<Self>,
        kind: Assistance,
        data: Fragment<'_>,
    ) -> Result<Self> {
        let n = u32::try_from(data.bytes.0.len()).map_err(|_| TRANSFER)?;
        if n == 0 || n > MAX || data.part == 0 || data.part > data.parts {
            return Err(TRANSFER);
        }
        let start = match previous.filter(|p| !p.complete()) {
            Some(p)
                if p.kind == kind
                    && p.size == data.size
                    && p.parts == data.parts
                    && p.format == data.format
                    && p.part.checked_add(1) == Some(data.part) =>
            {
                p.offset
            }
            None if data.part == 1 => 0,
            _ => return Err(TRANSFER),
        };
        let offset = start.checked_add(n).ok_or(TRANSFER)?;
        let left = data.size.checked_sub(offset).ok_or(TRANSFER)?;
        let parts = u32::from(data.parts - data.part);
        if left < parts || left > parts * MAX {
            return Err(TRANSFER);
        }
        Ok(Self {
            kind,
            format: data.format,
            size: data.size,
            parts: data.parts,
            part: data.part,
            offset,
        })
    }
}
impl<T: AsMut<[u8]>, R: AsMut<[u8]>, C: AsMut<[u8]>> Controller<T, R, C> {
    /// Upload one complete file. Resume automatically when the controller
    /// retains a compatible unfinished transfer. Never change the input
    /// data during recovery, even if the byte counts would match.
    pub async fn upload<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        file: Upload<'_>,
        event: &mut impl FnMut(Event<'_>),
    ) -> Result<()> {
        self.checked(p, h)?;
        match file.kind {
            Assistance::Orbits => self.send_parts(p, h, loc::Orbits, file, event).await,
            Assistance::Xtra => self.send_parts(p, h, loc::Xtra, file, event).await,
        }
    }
    async fn send_parts<
        P: Packet + ?Sized,
        H: Sleep + Diag + ?Sized,
        M: for<'a> Command<Input<'a> = Fragment<'a>, Answer<'a> = Receipt>,
    >(
        &mut self,
        p: &mut P,
        h: &H,
        m: M,
        file: Upload<'_>,
        event: &mut impl FnMut(Event<'_>),
    ) -> Result<()> {
        let mut part = if let Some(header) = self.pending() {
            let candidate = self.device().uploading().ok_or(STATE)?;
            if header.id != file.kind.id() || !file.matches(candidate) {
                return Err(TRANSFER);
            }
            self.finish(p, h, m, event).await?;
            candidate.part
        } else if let Some(sent) = self.device().progress().filter(|s| !s.complete()) {
            if !file.matches(sent) {
                return Err(TRANSFER);
            }
            sent.part
        } else {
            0
        };
        while part < file.parts {
            part += 1;
            let input = file.part(part).ok_or(TRANSFER)?;
            self.execute(p, h, m, input, event).await?;
        }
        Ok(())
    }
}
