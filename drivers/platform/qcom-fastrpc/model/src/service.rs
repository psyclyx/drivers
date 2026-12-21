//! Execute the simulated process and utility services.
use super::{Fault, Model, Request};
use fastrpc::{
    Page,
    service::{PROCESS, UTILITIES},
};
use hw::ByteSource;
use sim::Ctx;
const INVALID: i32 = -1;
const BUSY: i32 = -2;
const ABSENT: i32 = -3;
impl Model {
    pub(super) fn execute(
        &mut self,
        cx: &mut Ctx,
        req: &Request,
        fault: Option<Fault>,
        apply: impl FnOnce(&Request, &mut Ctx) -> Result<(), i32>,
    ) -> Result<(), i32> {
        let msg = req.message;
        let domain = msg.context.domain().map_err(|_| INVALID)?;
        if !matches!(msg.handle, PROCESS | UTILITIES) {
            if self.processes.get(&req.process(msg.client)) != Some(&domain) {
                return Err(ABSENT);
            }
            return apply(req, cx);
        }
        let first = req
            .inputs
            .first()
            .filter(|b| b.len() >= 4)
            .ok_or(INVALID)?
            .as_slice();
        if msg.handle == UTILITIES {
            return match req.method() {
                0 => {
                    let count = first.u32_at(0);
                    if count >= u32::from(fastrpc::service::ATTRIBUTES) {
                        return Err(INVALID);
                    }
                    let mut bytes = Vec::new();
                    for i in 0..count {
                        let value = self.capabilities.get(i as usize).copied().unwrap_or(0);
                        bytes.extend(value.to_le_bytes());
                    }
                    req.output(cx, &bytes)
                }
                1 if first.len() == 8 => {
                    self.cpu_info = Some(first.u64_at(0));
                    Ok(())
                }
                _ => Err(INVALID),
            };
        }
        let process = req.process(first.u32_at(0));
        let method = req.method();
        if matches!(method, 0 | 6..=8) {
            if self.processes.contains_key(&process) {
                return Err(BUSY);
            }
            if method == 8 {
                let name = req.inputs.get(1).ok_or(INVALID)?;
                let page = req.inputs.get(2).ok_or(INVALID)?;
                if first.len() != 12 || first.u32_at(4) as usize != name.len() {
                    return Err(INVALID);
                }
                match first.u32_at(8) {
                    0 if page == &[0; 16] => (),
                    1 if Page::parse(page).is_ok() => (),
                    _ => return Err(INVALID),
                }
            }
            self.processes.insert(process, domain);
            return Ok(());
        }
        if self.processes.get(&process) != Some(&domain) {
            return Err(ABSENT);
        }
        match method {
            1 => {
                if self.maps.keys().any(|k| k.0 == process) {
                    return Err(BUSY);
                }
                self.processes.remove(&process);
                Ok(())
            }
            2 | 4 | 10 => {
                let pages = Page::parse(req.inputs.get(1).ok_or(INVALID)?).map_err(|_| INVALID)?;
                if first.len() < if method == 10 { 24 } else { 16 } {
                    return Err(INVALID);
                }
                let suggested = first.u64_at(if method == 10 { 16 } else { 8 });
                let alias = if let Some(Fault::Alias(value)) = fault {
                    value
                } else if suggested == 0 {
                    let value = self.next_alias;
                    self.next_alias += pages.size();
                    value
                } else {
                    suggested
                };
                req.output(cx, &alias.to_le_bytes())?;
                self.maps.insert((process, alias), pages.size());
                Ok(())
            }
            3 | 5 | 11 if first.len() == 24 => {
                let key = (process, first.u64_at(8));
                if self.maps.get(&key) != Some(&first.u64_at(16)) {
                    return Err(ABSENT);
                }
                self.maps.remove(&key);
                Ok(())
            }
            9 => req.output(cx, &[1]),
            _ => Err(INVALID),
        }
    }
}
