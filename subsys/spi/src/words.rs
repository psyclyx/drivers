//! Optional multi-byte SPI words. The numeric shift register is
//! always clocked most significant bit first. The format specifies
//! how a numeric word is laid out in the caller's byte slice.
use crate::{Client, Cursor, Spi, Transfer};
use hw::{Diag, Sleep};

/// Per-message word size and buffer format. For example, bytes
/// `[1, 2, 3, 4]` are sent in that order with [`Self::Be32`] and
/// as `[4, 3, 2, 1]` with [`Self::Le32`]. No bit reversal.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Word {
    /// One byte, as in [`Spi::transfer`].
    Byte,
    /// Two bytes, most significant first in memory.
    Be16,
    /// Two bytes, least significant first in memory.
    Le16,
    /// Four bytes, most significant first in memory.
    Be32,
    /// Four bytes, least significant first in memory.
    Le32,
}
impl Word {
    /// Number of bytes in a word.
    pub const fn bytes(self) -> usize {
        match self {
            Self::Byte => 1,
            Self::Be16 | Self::Le16 => 2,
            Self::Be32 | Self::Le32 => 4,
        }
    }
    /// Convert between a little-endian FIFO load and the numeric
    /// shift-register value. Applying twice restores the low word.
    pub const fn convert_le(self, value: u32) -> u32 {
        match self {
            Self::Byte => value & 0xff,
            Self::Be16 => (value as u16).swap_bytes() as u32,
            Self::Le16 => value & 0xffff,
            Self::Be32 => value.swap_bytes(),
            Self::Le32 => value,
        }
    }
}

/// Adapter that clocks complete words with one CS assertion. Validate
/// all phase lengths and supported formats before asserting CS. All
/// phases use the same width and buffer byte order.
pub trait Words: Spi {
    /// Execute one message. [`Word::Byte`] has [`Spi::transfer`] semantics.
    fn transfer_words<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        client: Client,
        word: Word,
        ops: &mut [Transfer<'_>],
    ) -> impl Future<Output = Result<(), Self::Error>>;
}
impl<B: Words + ?Sized> Words for &mut B {
    fn transfer_words<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        client: Client,
        word: Word,
        ops: &mut [Transfer<'_>],
    ) -> impl Future<Output = Result<(), Self::Error>> {
        (**self).transfer_words(h, client, word, ops)
    }
}
/// Validated FIFO cursor. Use [`Self::output`] and [`Self::input`] for
/// numeric shift-register values. Adapters with hardware byte swapping
/// can use [`Self::output_le`] and [`Self::input_le`] for raw FIFO values.
#[derive(Debug)]
pub struct WordCursor<'a, 'b> {
    cursor: Cursor<'a, 'b>,
    word: Word,
}
impl<'a, 'b> WordCursor<'a, 'b> {
    /// Validate every phase before I/O. Empty messages are rejected.
    pub fn new(ops: &'a mut [Transfer<'b>], word: Word) -> Option<Self> {
        let cursor = Cursor::aligned(ops, word.bytes())?;
        Some(Self { cursor, word })
    }
    /// Message format.
    pub const fn word(&self) -> Word {
        self.word
    }
    /// Total transfer bytes.
    pub const fn total(&self) -> usize {
        self.cursor.total()
    }
    /// Number of whole words available for transmission.
    pub const fn remaining(&self) -> usize {
        self.cursor.remaining() / self.word.bytes()
    }
    /// Number of words awaiting matching input.
    pub const fn pending(&self) -> usize {
        self.cursor.pending() / self.word.bytes()
    }
    /// Every word has completed.
    pub const fn complete(&self) -> bool {
        self.cursor.complete()
    }
    /// Consume one output word in raw little-endian FIFO order.
    #[inline]
    pub fn output_le(&mut self) -> Option<u32> {
        if self.word == Word::Byte {
            return self.cursor.output().map(u32::from);
        }
        let mut bytes = [0; 4];
        for b in &mut bytes[..self.word.bytes()] {
            *b = self.cursor.output()?;
        }
        Some(u32::from_le_bytes(bytes))
    }
    /// Store a raw little-endian FIFO word. Surplus input is rejected.
    #[inline]
    pub fn input_le(&mut self, value: u32) -> bool {
        if self.word == Word::Byte {
            return self.cursor.input(value as u8);
        }
        value.to_le_bytes()[..self.word.bytes()]
            .iter()
            .all(|&v| self.cursor.input(v))
    }
    /// Consume one numeric output word in shift-register order.
    pub fn output(&mut self) -> Option<u32> {
        self.output_le().map(|v| self.word.convert_le(v))
    }
    /// Supply one numeric received word in shift-register order.
    pub fn input(&mut self, value: u32) -> bool {
        self.input_le(self.word.convert_le(value))
    }
}
