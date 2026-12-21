//! Emulated profile store. Optional values survive unrelated updates.
use super::reject;
use qmi::{
    Builder, Header, Message, ServiceResult, Status,
    packed::Sequence,
    radio::{Fields, Method, Octets},
    wds::{
        self,
        profile::{self, Id},
    },
};

/// Stored profiles and network attach selection.
#[derive(Default)]
pub struct Profiles {
    slots: Vec<(Id, Vec<u8>)>,
    defaults: Vec<(u8, u8, u8)>,
    /// Current LTE attach profile numbers.
    pub attach: Vec<u16>,
    /// Selected profile notifications.
    pub watch: Vec<Id>,
}

fn update(previous: Option<&[u8]>, new: Message<'_>) -> ServiceResult<Vec<u8>> {
    let mut b = vec![0; qmi::HEADER + qmi::MAX_PAYLOAD];
    let mut w = Builder::new(&mut b, Header::request(0, 0))?;
    if let Some(bytes) = previous {
        for item in Message::parse(bytes)?.tlvs() {
            let v = item?;
            if new.get(v.tag)?.is_none() {
                w.bytes(v.tag, v.value)?;
            }
        }
    }
    for item in new.tlvs() {
        let v = item?;
        if v.tag != 1 {
            w.bytes(v.tag, v.value)?;
        }
    }
    let n = w.finish()?;
    b.truncate(n);
    Ok(b)
}
impl Profiles {
    /// Look up a stored profile by family and index.
    pub fn get(&self, id: Id) -> ServiceResult<Option<profile::Settings<'_>>> {
        self.slots
            .iter()
            .find(|s| s.0 == id)
            .map(|(_, bytes)| profile::Settings::read(Message::parse(bytes)?, &[]))
            .transpose()
    }
    fn current(&self, key: profile::Selector) -> Option<u8> {
        self.defaults
            .iter()
            .find(|t| t.0 == key.kind && t.1 == key.family)
            .map(|t| t.2)
    }
    pub(super) fn respond(&mut self, m: Message<'_>, b: &mut [u8]) -> ServiceResult<usize> {
        let h = m.header;
        match h.id {
            wds::CreateProfile::ID => {
                let kind = wds::CreateProfile.request(m)?.key;
                let Some(index) = (1..=u8::MAX)
                    .find(|i| !self.slots.iter().any(|s| s.0 == Id { kind, index: *i }))
                else {
                    return reject(b, h, 2);
                };
                let id = Id { kind, index };
                self.slots.push((id, update(None, m)?));
                return wds::CreateProfile.success(b, h, profile::Key { id });
            }
            wds::EditProfile::ID => {
                let key = wds::EditProfile.request(m)?.key;
                let Some((_, bytes)) = self.slots.iter_mut().find(|s| s.0 == key) else {
                    return reject(b, h, 10);
                };
                *bytes = update(Some(bytes), m)?;
            }
            wds::DeleteProfile::ID => {
                let id = wds::DeleteProfile.request(m)?.id;
                let Some(pos) = self.slots.iter().position(|s| s.0 == id) else {
                    return reject(b, h, 10);
                };
                self.slots.remove(pos);
                self.defaults.retain(|d| (d.0, d.2) != (id.kind, id.index));
            }
            wds::GetProfile::ID => {
                let id = wds::GetProfile.request(m)?.id;
                let Some(v) = self.get(id)? else {
                    return reject(b, h, 10);
                };
                return wds::GetProfile.success(b, h, v);
            }
            wds::GetDefaults::ID => {
                let kind = wds::GetDefaults.request(m)?.kind;
                let index = self
                    .current(profile::Selector { kind, family: 0 })
                    .unwrap_or(1);
                return wds::GetDefaults.success(
                    b,
                    h,
                    self.get(Id { kind, index })?.unwrap_or_default(),
                );
            }
            wds::ListProfiles::ID => {
                let kind = wds::ListProfiles.request(m)?.kind;
                let mut entries = Vec::new();
                for (id, bytes) in &self.slots {
                    if kind.is_none_or(|k| k == 255 || k == id.kind) {
                        let name = Message::parse(bytes)?.get(0x10)?.unwrap_or_default();
                        entries.push(profile::Entry {
                            id: *id,
                            name: Octets(name),
                        });
                    }
                }
                return wds::ListProfiles.success(
                    b,
                    h,
                    profile::List {
                        entries: Sequence::new(&entries),
                    },
                );
            }
            wds::GetDefaultIndex::ID => {
                let key = wds::GetDefaultIndex.request(m)?.selector;
                let Some(index) = self.current(key) else {
                    return reject(b, h, 10);
                };
                return wds::GetDefaultIndex.success(b, h, profile::Index { index });
            }
            wds::SetDefaultIndex::ID => {
                let v = wds::SetDefaultIndex.request(m)?.selection;
                let key = v.selector;
                if self
                    .get(Id {
                        kind: key.kind,
                        index: v.index,
                    })?
                    .is_none()
                {
                    return reject(b, h, 10);
                }
                self.defaults
                    .retain(|t| t.0 != key.kind || t.1 != key.family);
                self.defaults.push((key.kind, key.family, v.index));
            }
            wds::GetAttachLimit::ID => {
                wds::GetAttachLimit.request(m)?;
                return wds::GetAttachLimit.success(b, h, profile::Limit { max: Some(8) });
            }
            wds::SetAttachList::ID => {
                let profiles = wds::SetAttachList.request(m)?.profiles;
                if profiles.len() > 8 {
                    return reject(b, h, 48);
                }
                self.attach = profiles.iter().collect();
            }
            wds::GetAttachList::ID => {
                wds::GetAttachList.request(m)?;
                return wds::GetAttachList.success(
                    b,
                    h,
                    profile::Attach {
                        current: Some(Sequence::new(&self.attach)),
                        pending: None,
                    },
                );
            }
            wds::WatchProfiles::ID => {
                self.watch = wds::WatchProfiles
                    .request(m)?
                    .profiles
                    .into_iter()
                    .flat_map(Sequence::iter)
                    .collect();
            }
            _ => return reject(b, h, qmi::code::NOT_SUPPORTED),
        }
        qmi::respond(b, h, Status::OK)
    }
}
