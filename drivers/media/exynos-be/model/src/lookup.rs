//! Independent emulation of lookup RAM windows and write pointers.
use crate::Error;
use exynos_be::{
    Bank, Block, Ram,
    regs::{rgbp as r, yuvp as y},
};
use hw::Reg;

#[derive(Default)]
pub(super) struct Tables {
    selected: Option<Bank>,
    active: Option<(Ram, usize)>,
    contents: [[Vec<u32>; 2]; 3],
}
impl Tables {
    pub(super) fn words(&self, ram: Ram, bank: Bank) -> &[u32] {
        &self.contents[ram as usize][bank as usize]
    }

    fn select(&mut self, value: u32) -> Result<(), Error> {
        self.active = None;
        self.selected = Some(match value {
            0 => Bank::A,
            1 => Bank::B,
            _ => return Err(Error::Register),
        });
        Ok(())
    }

    fn push(&mut self, ram: Ram, bank: Bank, value: u32) -> Result<(), Error> {
        let (active, cursor) = self.active.as_mut().ok_or(Error::Register)?;
        if self.selected != Some(bank)
            || *active != ram
            || *cursor >= ram.capacity()
            || (ram == Ram::Shading && value > 0x7fff)
        {
            return Err(Error::Register);
        }
        let data = &mut self.contents[ram as usize][bank as usize];
        if *cursor >= data.len() {
            data.resize(*cursor + 1, 0);
        }
        data[*cursor] = value;
        *cursor += 1;
        Ok(())
    }

    pub(super) fn write(&mut self, block: Block, reg: Reg<u32>, value: u32) -> Result<(), Error> {
        if block == Block::Rgbp {
            if reg == r::SHADING_SELECT {
                return self.select(value);
            }
            if reg == r::SHADING_START {
                if self.selected.is_none() || value >= 825 {
                    return Err(Error::Register);
                }
                self.active = Some((Ram::Shading, value as usize * 2));
            }
            for bank in [Bank::A, Bank::B] {
                if reg == r::SHADING_PORT.at(bank as usize, 4) {
                    return self.push(Ram::Shading, bank, value);
                }
            }
        } else if block == Block::Yuvp {
            if reg == y::TONE_SELECT {
                return self.select(value);
            }
            for (ram, base) in [(Ram::Tone, y::TONE_PORT), (Ram::Face, y::FACE_PORT)] {
                for bank in [Bank::A, Bank::B] {
                    let data = base.at(2 * (bank as usize), 4);
                    if reg == data.at(1, 4) {
                        if self.selected != Some(bank) || value != 1 {
                            return Err(Error::Register);
                        }
                        self.active = Some((ram, 0));
                    } else if reg == data {
                        return self.push(ram, bank, value);
                    }
                }
            }
        }
        Ok(())
    }
}
