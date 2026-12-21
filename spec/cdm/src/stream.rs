//! Transactional dword emission and bounded, borrowing decode.
//! Opcode layouts match `cam_cdm_util.c`.
use crate::{Command, Composite, Dmi, Error, Interrupt, Result, Span};

/// Check and size a list, in dwords.
#[inline]
pub fn words(commands: &[Command<'_>]) -> Result<usize> {
    commands.iter().try_fold(0usize, |n, c| {
        n.checked_add(c.words()?).ok_or(Error::Length)
    })
}

/// Incremental output into a caller's dword slice.
pub struct Builder<'a> {
    dst: &'a mut [u32],
    used: usize,
}
impl<'a> Builder<'a> {
    /// Start a new stream.
    pub const fn new(dst: &'a mut [u32]) -> Self {
        Self { dst, used: 0 }
    }
    /// Dwords committed.
    #[must_use]
    pub const fn len(&self) -> usize {
        self.used
    }
    /// No commands committed yet.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.used == 0
    }
    /// Remaining space in dwords.
    #[must_use]
    pub const fn remaining(&self) -> usize {
        self.dst.len() - self.used
    }
    /// Read the committed prefix.
    #[must_use]
    pub fn written(&self) -> &[u32] {
        &self.dst[..self.used]
    }
    /// Append one complete instruction.
    #[inline]
    pub fn push(&mut self, c: Command<'_>) -> Result<()> {
        self.used += c.encode(&mut self.dst[self.used..])?;
        Ok(())
    }
    /// Validate the entire list before writing its first word.
    #[inline]
    pub fn extend(&mut self, commands: &[Command<'_>]) -> Result<()> {
        if words(commands)? > self.remaining() {
            return Err(Error::Capacity);
        }
        for &command in commands {
            self.push(command)?;
        }
        Ok(())
    }
    /// End the borrow of the builder and return committed dwords.
    #[must_use]
    pub fn finish(self) -> &'a [u32] {
        &self.dst[..self.used]
    }
}

/// Parse one complete instruction and return it with the remaining
/// dwords. Reject nonzero reserved fields and unsized or truncated data.
#[inline]
pub fn decode(words: &[u32]) -> Result<(Command<'_>, &[u32])> {
    let get = |i: usize| words.get(i).copied().ok_or(Error::Truncated);
    let first = get(0)?;
    let opcode = (first >> 24) as u8;
    let count = usize::from(first as u16);
    let span = || Span::new(u64::from(get(1)?), count + 1);
    let id = (first >> 8) as u8;
    let command = match opcode {
        1 | 10 | 11 => Command::Dmi {
            mode: match opcode {
                1 => Dmi::Native,
                10 => Dmi::Word,
                _ => Dmi::Double,
            },
            offset: get(2)? & 0xff_ffff,
            select: (get(2)? >> 24) as u8,
            source: span()?,
        },
        3 => Command::Continuous {
            offset: get(1)?,
            values: words.get(2..2 + count).ok_or(Error::Truncated)?,
        },
        4 => Command::Random(
            words
                .get(1..1 + 2 * count)
                .ok_or(Error::Truncated)?
                .as_chunks::<2>()
                .0,
        ),
        5 => Command::Indirect(span()?),
        6 => {
            let data = get(1)?;
            if first & 1 == 0 {
                Command::Irq(Interrupt::Shared(data))
            } else {
                let index = ((first >> 1) & 3) as u8;
                let irq = Interrupt::Fifo {
                    index,
                    tag: (data >> (8 * index)) as u8,
                };
                if irq.words()?[1] != data {
                    return Err(Error::Reserved);
                }
                Command::Irq(irq)
            }
        }
        7 => Command::Wait {
            id,
            mask: first as u8,
            inline: first & (1 << 23) != 0,
            offset: get(1)?,
            data: get(2)?,
        },
        8 => Command::Base(first & 0xff_ffff),
        9 => Command::Performance(first as u8),
        12..=14 => Command::Composite {
            op: match opcode {
                12 => Composite::Wait,
                13 => Composite::Clear,
                _ => Composite::PrefetchDisable,
            },
            id,
            masks: [get(1)?, get(2)?],
        },
        _ => return Err(Error::Opcode(opcode)),
    };
    let e = command.encoding()?;
    if e.first() != first {
        return Err(Error::Reserved);
    }
    Ok((command, words.get(e.len()..).ok_or(Error::Truncated)?))
}

/// Stream decoder. Stops at the first error and records its dword offset.
pub struct Decoder<'a> {
    tail: &'a [u32],
    offset: usize,
}
impl<'a> Decoder<'a> {
    /// Begin at offset zero.
    #[must_use]
    pub const fn new(words: &'a [u32]) -> Self {
        Self {
            tail: words,
            offset: 0,
        }
    }
    /// Length successfully consumed in dwords.
    #[must_use]
    pub const fn offset(&self) -> usize {
        self.offset
    }
}
impl<'a> Iterator for Decoder<'a> {
    type Item = Result<Command<'a>>;
    fn next(&mut self) -> Option<Self::Item> {
        if self.tail.is_empty() {
            return None;
        }
        Some(match decode(self.tail) {
            Ok((c, rest)) => {
                self.offset += self.tail.len() - rest.len();
                self.tail = rest;
                Ok(c)
            }
            Err(e) => {
                self.tail = &[];
                Err(e)
            }
        })
    }
}
impl core::iter::FusedIterator for Decoder<'_> {}

/// Validate a nonempty list of whole instructions and count them.
/// Indirect and DMI references are checked for shape only.
pub fn validate(words: &[u32]) -> Result<usize> {
    if words.is_empty() {
        return Err(Error::Length);
    }
    Decoder::new(words).try_fold(0, |n, c| c.map(|_| n + 1))
}
