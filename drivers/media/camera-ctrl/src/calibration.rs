//! Gated sequential reads. Mirrors the ordered page select, enable,
//! readiness poll, read and disable in Linux `cam_eeprom_read_memory`.
use crate::{
    Addressing, Bus, Config, Controller, Gate, Invalid, Poll, Result, State, Target, Write,
    io::Window,
};
use hw::{Diag, Sleep, lifecycle::enter};

/// One contiguous calibration window. Each operation in the page
/// addresses the selected alias, including release after an interruption.
#[derive(Debug, Clone, Copy)]
pub struct Page<T> {
    /// Alternate target. `None` selects the controller's original address.
    pub target: Option<T>,
    /// Select a bank before enabling the window.
    pub select: Option<Write>,
    /// Enable the page and disable it after reading.
    pub gate: Option<Gate>,
    /// Wait after selection and enable.
    pub ready: Option<Poll>,
    /// First address.
    pub offset: u32,
    /// Bytes to append to calibration data.
    pub len: usize,
}

impl<T: Target> Config<T> {
    /// Validate all pages, including alias and release writes, and size
    /// the result before enabling any bank.
    pub fn page_bytes(&self, pages: &[Page<T>]) -> Result<usize> {
        self.validate()?;
        let mut bytes = 0usize;
        for p in pages {
            p.target.unwrap_or(self.target).validate(self.offset)?;
            if let Some(w) = p.select {
                self.writable(w)?;
            }
            if let Some(g) = p.gate {
                self.gate(g)?;
            }
            if let Some(r) = p.ready {
                self.poll(r)?;
            }
            self.access(p.offset, p.len, Addressing::Linear, false)?;
            bytes = bytes.checked_add(p.len).ok_or(Invalid::Length(p.len))?;
        }
        Ok(bytes)
    }
}

impl<T: Target> Controller<T> {
    /// Read calibration pages in order. A page counts as completed only
    /// after its disable write. Progress retains all confirmed data bytes.
    pub async fn read_pages<B: Bus<T> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        pages: &[Page<T>],
        out: &mut [u8],
    ) -> Result<usize> {
        if self.usable()? != State::Ready {
            return Err(Invalid::State.into());
        }
        let bytes = self.cfg.page_bytes(pages)?;
        if out.len() < bytes {
            return Err(Invalid::Buffers {
                output: bytes,
                scratch: 0,
            }
            .into());
        }
        self.applying(h);
        for &p in pages {
            let target = p.target.unwrap_or(self.cfg.target);
            let first = self.progress.output;
            let result = async {
                if let Some(w) = p.select {
                    self.put(b, h, target, w).await?;
                }
                if let Some(g) = p.gate {
                    self.open(b, h, target, g).await?;
                }
                if let Some(r) = p.ready {
                    self.poll(b, h, target, r).await?;
                }
                let w = Window {
                    target,
                    offset: p.offset,
                    addressing: Addressing::Linear,
                };
                self.read_batch(b, h, w, &mut out[first..first + p.len])
                    .await
            }
            .await;
            self.finish(b, h, State::Applying, result).await?;
            self.progress.completed += 1;
            self.progress.batch = 0;
        }
        enter(h, &mut self.state, State::Ready);
        Ok(bytes)
    }
}
