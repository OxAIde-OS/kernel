//! Frame ownership audit (cargo feature `frame_audit`): walk the user page tables of every address space and compare
//! the mappings of each physical frame with the frame's PageInfo. Reports, per run:
//!   FREE-MAPPED   a frame that is on the allocator's free list but still mapped by some process (use-after-free)
//!   OVER-MAPPED   more mappings of the frame than its refcount allows
//!   COW-WRITABLE  a Cow-refcounted frame mapped writable
//!   ONE-MULTI     a frame with refcount One mapped by more than one address space
//! Racy by nature (no global stop-the-world): run it several times and trust repeated findings.
use alloc::{format, string::String, vec::Vec};
use core::fmt::Write;
use hashbrown::{HashMap, HashSet};

use crate::{
    context::contexts,
    memory::{get_page_info, Frame, RefCount},
    sync::CleanLockToken,
    syscall::error::Result,
};

struct Map {
    pid: usize,
    name: String,
    space: usize,
    va: usize,
    write: bool,
    /// Raw page table entry and the owning grant (provider, flags), for the report.
    raw: usize,
    grant: String,
}

fn walk_space(
    space: &alloc::sync::Arc<crate::context::memory::AddrSpaceWrapper>,
    pid: usize,
    name: &str,
    maps: &mut HashMap<Frame, Vec<Map>>,
    spaces: &mut HashSet<usize>,
    extra: &mut Vec<alloc::sync::Arc<crate::context::memory::AddrSpaceWrapper>>,
    nspaces: &mut usize,
    nmaps: &mut usize,
) {
    // Same lock-order shortcut as the debugger.
    let mut t2 = unsafe { CleanLockToken::new() };
    let guard = space.acquire_read(t2.downgrade());
    let p4 = guard.table.utable.table();
    let key = p4.phys().data();
    if !spaces.insert(key) {
        return;
    }
    *nspaces += 1;
    // Address spaces kept alive only by another process's borrowed (External) grants have no context any more but
    // still map (and reference) frames: follow those links so they are audited too.
    for (_base, g) in guard.grants.iter() {
        if let crate::context::memory::Provider::External { address_space, .. } = &g.provider {
            extra.push(alloc::sync::Arc::clone(address_space));
        }
    }
    for p4i in 0..256 {
        let Some(p3) = (unsafe { p4.next(p4i) }) else { continue };
        for p3i in 0..512 {
            let Some(p2) = (unsafe { p3.next(p3i) }) else { continue };
            for p2i in 0..512 {
                let Some(p1) = (unsafe { p2.next(p2i) }) else { continue };
                for p1i in 0..512 {
                    let Some(e) = (unsafe { p1.entry(p1i) }) else { continue };
                    let Ok(phys) = e.address() else { continue };
                    let va = (p1i << 12) | (p2i << 21) | (p3i << 30) | (p4i << 39);
                    *nmaps += 1;
                    let write = e.flags().has_write();
                    let grant = if write {
                        match guard
                            .grants
                            .contains(crate::memory::Page::containing_address(rmm::VirtualAddress::new(va)))
                        {
                            Some((base, g)) => format!("grant {:#x}+{} {:?} flags {:?}", base.start_address().data(), g.page_count(), g.provider, g.flags()),
                            None => String::from("NO GRANT"),
                        }
                    } else {
                        String::new()
                    };
                    maps.entry(Frame::containing(phys)).or_default().push(Map {
                        pid,
                        name: String::from(name),
                        space: key,
                        va,
                        write,
                        raw: e.data(),
                        grant,
                    });
                }
            }
        }
    }
}

pub fn resource(token: &mut CleanLockToken) -> Result<Vec<u8>> {
    let mut out = String::new();
    let mut maps: HashMap<Frame, Vec<Map>> = HashMap::new();
    let mut spaces: HashSet<usize> = HashSet::new();
    let mut nspaces = 0usize;
    let mut nmaps = 0usize;
    let mut extra: Vec<alloc::sync::Arc<crate::context::memory::AddrSpaceWrapper>> = Vec::new();
    {
        let mut ctxs = contexts(token.downgrade());
        let (ctxs, mut ltoken) = ctxs.token_split();
        for c in ctxs.iter() {
            let c = c.read(ltoken.token());
            let Some(space) = c.addr_space.as_ref() else { continue };
            walk_space(space, c.pid, c.name.as_str(), &mut maps, &mut spaces, &mut extra, &mut nspaces, &mut nmaps);
        }
    }
    while let Some(space) = extra.pop() {
        walk_space(&space, 0, "<borrowed-only>", &mut maps, &mut spaces, &mut extra, &mut nspaces, &mut nmaps);
    }
    let _ = writeln!(out, "audit: {nspaces} address spaces, {nmaps} user mappings, {} distinct frames", maps.len());
    let mut findings = 0;
    for (frame, ms) in maps.iter() {
        let Some(info) = get_page_info(*frame) else { continue };
        let describe = || {
            ms.iter()
                .take(4)
                .map(|m| format!("{}:{}@{:#x}{} pte={:#x} {}", m.pid, m.name, m.va, if m.write { "w" } else { "" }, m.raw, m.grant))
                .collect::<Vec<_>>()
                .join(" ")
        };
        let refs = match info.refcount() {
            None => {
                findings += 1;
                let _ = writeln!(out, "FREE-MAPPED frame {:#x}: {} mappings: {}", frame.base().data(), ms.len(), describe());
                continue;
            }
            Some(RefCount::One) => 1,
            Some(RefCount::Shared(n)) | Some(RefCount::Cow(n)) => n.get(),
        };
        if ms.len() > refs {
            findings += 1;
            let _ = writeln!(out, "OVER-MAPPED frame {:#x}: {} mappings, refcount {:?}: {}", frame.base().data(), ms.len(), info.refcount(), describe());
        }
        if matches!(info.refcount(), Some(RefCount::Cow(_))) && ms.iter().any(|m| m.write) {
            findings += 1;
            let _ = writeln!(out, "COW-WRITABLE frame {:#x} refcount {:?}: {}", frame.base().data(), info.refcount(), describe());
        }
        if matches!(info.refcount(), Some(RefCount::One)) {
            let distinct: HashSet<usize> = ms.iter().map(|m| m.space).collect();
            if distinct.len() > 1 {
                findings += 1;
                let _ = writeln!(out, "ONE-MULTI frame {:#x}: {} address spaces: {}", frame.base().data(), distinct.len(), describe());
            }
        }
        if findings > 60 {
            let _ = writeln!(out, "... (truncated)");
            break;
        }
    }
    let _ = writeln!(out, "findings: {findings}");
    Ok(out.into_bytes())
}
