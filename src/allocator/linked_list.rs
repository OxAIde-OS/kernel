use crate::memory::KernelMapper;
use core::{
    alloc::{GlobalAlloc, Layout},
    ptr::NonNull,
};
use linked_list_allocator::Heap;
use spin::Mutex;

static HEAP: Mutex<Option<Heap>> = Mutex::new(None);

/// Heap counters (feature `heap_stats`): calls, summed and maximum latency in timer ticks (including the wait for
/// the heap lock), and the heap's size and bytes in use after the last operation.
#[cfg(feature = "heap_stats")]
pub mod stats {
    #[cfg(feature = "heap_sites")]
    pub mod sites {
        use spin::Mutex;
        pub const SLOTS: usize = 8192;
        /// (ptr, call site) with linear probing; ptr 0 = free, 1 = tombstone.
        pub static TABLE: Mutex<[(usize, [usize; 4]); SLOTS]> = Mutex::new([(0, [0; 4]); SLOTS]);
        #[inline]
        fn interesting(size: usize) -> bool {
            (size > 704 && size <= 736) || (size > 800 && size <= 832)
        }
        #[inline(always)]
        pub unsafe fn caller_site() -> [usize; 4] {
            // frame record of the allocator function: [fp] = caller's fp, [fp + 8] = return address (shim); the
            // return addresses of the next frames up identify the code that called __rust_alloc.
            let mut fp: usize;
            unsafe { core::arch::asm!("mov {}, x29", out(reg) fp) };
            let mut out = [0usize; 4];
            let mut depth = 0;
            // skip our own frame (its return address is the shim)
            for i in 0..5 {
                if fp < 0xffff_0000_0000_0000 || fp & 7 != 0 {
                    break;
                }
                let ret = unsafe { *((fp + 8) as *const usize) };
                if i >= 1 && depth < 4 {
                    out[depth] = ret;
                    depth += 1;
                }
                fp = unsafe { *(fp as *const usize) };
            }
            out
        }
        pub fn on_alloc(ptr: usize, size: usize, site: [usize; 4]) {
            if !interesting(size) {
                return;
            }
            let mut t = TABLE.lock();
            let mut i = (ptr >> 4) % SLOTS;
            for _ in 0..SLOTS {
                if t[i].0 <= 1 {
                    t[i] = (ptr, site);
                    return;
                }
                i = (i + 1) % SLOTS;
            }
        }
        pub fn on_dealloc(ptr: usize, size: usize) {
            if !interesting(size) {
                return;
            }
            let mut t = TABLE.lock();
            let mut i = (ptr >> 4) % SLOTS;
            for _ in 0..SLOTS {
                if t[i].0 == ptr {
                    t[i].0 = 1;
                    return;
                }
                if t[i].0 == 0 {
                    return;
                }
                i = (i + 1) % SLOTS;
            }
        }
        pub fn report() -> alloc::string::String {
            use alloc::{collections::BTreeMap, format, string::String, vec::Vec};
            let mut m: BTreeMap<[usize; 4], usize> = BTreeMap::new();
            for e in TABLE.lock().iter() {
                if e.0 > 1 {
                    *m.entry(e.1).or_insert(0) += 1;
                }
            }
            let mut v: Vec<([usize; 4], usize)> = m.into_iter().collect();
            v.sort_by(|a, b| b.1.cmp(&a.1));
            let mut s = String::new();
            for (site, n) in v.into_iter().take(14) {
                s += &format!("kernel_site: live {} {:#x} {:#x} {:#x} {:#x}\n", n, site[0], site[1], site[2], site[3]);
            }
            s
        }
    }
    use core::sync::atomic::{AtomicU64, Ordering::Relaxed};
    pub static ALLOC_CALLS: AtomicU64 = AtomicU64::new(0);
    pub static ALLOC_TICKS: AtomicU64 = AtomicU64::new(0);
    pub static ALLOC_MAX_TICKS: AtomicU64 = AtomicU64::new(0);
    pub static DEALLOC_CALLS: AtomicU64 = AtomicU64::new(0);
    pub static DEALLOC_TICKS: AtomicU64 = AtomicU64::new(0);
    pub static DEALLOC_MAX_TICKS: AtomicU64 = AtomicU64::new(0);
    pub static HEAP_SIZE: AtomicU64 = AtomicU64::new(0);
    pub static HEAP_USED: AtomicU64 = AtomicU64::new(0);
    pub static GROWS: AtomicU64 = AtomicU64::new(0);
    /// Live allocations (allocs - deallocs) by power-of-two size class: bucket i holds sizes in (2^(i+3), 2^(i+4)],
    /// i.e. 0:<=16, 1:<=32, ... 12:<=64K, 13: larger.
    pub static LIVE: [core::sync::atomic::AtomicI64; 14] = [const { core::sync::atomic::AtomicI64::new(0) }; 14];
    /// Finer histogram for sizes in (512, 1024]: bucket i holds (512 + 32 i, 512 + 32 (i + 1)].
    pub static LIVE_FINE: [core::sync::atomic::AtomicI64; 16] = [const { core::sync::atomic::AtomicI64::new(0) }; 16];
    #[inline]
    pub fn fine_bucket(size: usize) -> Option<usize> {
        if size > 512 && size <= 1024 { Some((size - 513) / 32) } else { None }
    }
    #[inline]
    pub fn bucket(size: usize) -> usize {
        let s = size.max(16).next_power_of_two();
        ((s.trailing_zeros() as usize) - 4).min(13)
    }

    #[inline(always)]
    pub fn now() -> u64 {
        #[cfg(target_arch = "aarch64")]
        {
            let c: u64;
            unsafe { core::arch::asm!("mrs {}, cntvct_el0", out(reg) c) };
            c
        }
        #[cfg(not(target_arch = "aarch64"))]
        {
            0
        }
    }
    pub fn record(calls: &AtomicU64, ticks: &AtomicU64, max: &AtomicU64, t0: u64) {
        let dt = now().wrapping_sub(t0);
        calls.fetch_add(1, Relaxed);
        ticks.fetch_add(dt, Relaxed);
        max.fetch_max(dt, Relaxed);
    }
    pub fn lines() -> alloc::string::String {
        use alloc::format;
        let g = |a: &AtomicU64| a.load(Relaxed);
        format!(
            "kernel_heap_size: {}\nkernel_heap_used: {}\nkernel_heap_grows: {}\nkernel_alloc_calls: {}\nkernel_alloc_ticks: {}\nkernel_alloc_max_ticks: {}\nkernel_dealloc_calls: {}\nkernel_dealloc_ticks: {}\nkernel_dealloc_max_ticks: {}\n",
            g(&HEAP_SIZE), g(&HEAP_USED), g(&GROWS), g(&ALLOC_CALLS), g(&ALLOC_TICKS), g(&ALLOC_MAX_TICKS),
            g(&DEALLOC_CALLS), g(&DEALLOC_TICKS), g(&DEALLOC_MAX_TICKS)
        ) + &{
            let mut s = alloc::string::String::from("kernel_live_by_size:");
            for (i, c) in LIVE.iter().enumerate() {
                s += &format!(" {}:{}", 16usize << i, c.load(Relaxed));
            }
            s += "\nkernel_live_513_1024:";
            for (i, c) in LIVE_FINE.iter().enumerate() {
                s += &format!(" {}:{}", 544 + 32 * i, c.load(Relaxed));
            }
            #[cfg(feature = "heap_sites")]
            {
                s += "\n";
                s += &sites::report();
            }
            s += &format!(
                "\nkernel_sizeof: ContextLock {} FileDescription {} AddrSpaceWrapper {} LockedFdTbl+16 {} FdTbl {}\n",
                core::mem::size_of::<crate::context::ContextLock>() + 16,
                core::mem::size_of::<crate::context::file::LockedFileDescription>(),
                core::mem::size_of::<crate::context::memory::AddrSpaceWrapper>() + 16,
                core::mem::size_of::<crate::context::context::LockedFdTbl>() + 16,
                core::mem::size_of::<crate::context::context::FdTbl>(),
            );
            s
        }
    }
}

pub struct Allocator;

impl Allocator {
    pub unsafe fn init(offset: usize, size: usize) {
        unsafe {
            *HEAP.lock() = Some(Heap::new(offset, size));
        }
    }
}

/// Size-class free lists (feature `heap_sizeclass`): 16, 32, ..., 512 byte blocks.
#[cfg(feature = "heap_sizeclass")]
mod sizeclass {
    use core::alloc::Layout;
    use spin::Mutex;

    pub const CLASSES: usize = 6;
    /// Head of each class's free list; a free block's first word is the next block's address.
    static FREE: Mutex<[usize; CLASSES]> = Mutex::new([0; CLASSES]);

    #[inline]
    pub fn class_of(layout: &Layout) -> Option<usize> {
        if layout.size() > 512 || layout.align() > 16 {
            return None;
        }
        Some((layout.size().max(16).next_power_of_two().trailing_zeros() - 4) as usize)
    }
    #[inline]
    pub fn class_layout(class: usize) -> Layout {
        unsafe { Layout::from_size_align_unchecked(16usize << class, 16) }
    }
    #[inline]
    pub unsafe fn pop(class: usize) -> Option<*mut u8> {
        let mut free = FREE.lock();
        let head = free[class];
        if head == 0 {
            return None;
        }
        free[class] = unsafe { *(head as *const usize) };
        Some(head as *mut u8)
    }
    #[inline]
    pub unsafe fn push(class: usize, ptr: *mut u8) {
        let mut free = FREE.lock();
        unsafe { *(ptr as *mut usize) = free[class] };
        free[class] = ptr as usize;
    }
}

impl Allocator {
    unsafe fn slow_alloc(&self, layout: Layout) -> *mut u8 {
        unsafe {
            #[cfg(feature = "heap_stats")]
            let t0 = stats::now();
            while let Some(ref mut heap) = *HEAP.lock() {
                match heap.allocate_first_fit(layout) {
                    Ok(ptr) => {
                        #[cfg(feature = "heap_stats")]
                        {
                            use core::sync::atomic::Ordering::Relaxed;
                            stats::HEAP_SIZE.store(heap.size() as u64, Relaxed);
                            stats::HEAP_USED.store(heap.used() as u64, Relaxed);
                            stats::record(&stats::ALLOC_CALLS, &stats::ALLOC_TICKS, &stats::ALLOC_MAX_TICKS, t0);
                        }
                        return ptr.as_ptr();
                    }
                    Err(()) => {
                        let size = heap.size();
                        super::map_heap(
                            &mut KernelMapper::lock_rw(),
                            crate::kernel_heap_offset() + size,
                            super::KERNEL_HEAP_SIZE,
                        );
                        heap.extend(super::KERNEL_HEAP_SIZE);
                        #[cfg(feature = "heap_stats")]
                        stats::GROWS.fetch_add(1, core::sync::atomic::Ordering::Relaxed);
                    }
                }
            }
            panic!("__rust_allocate: heap not initialized");
        }
    }

    unsafe fn slow_dealloc(&self, ptr: *mut u8, layout: Layout) {
        unsafe {
            #[cfg(feature = "heap_stats")]
            let t0 = stats::now();
            HEAP.lock()
                .as_mut()
                .expect("heap not initialized")
                .deallocate(NonNull::new_unchecked(ptr), layout);
            #[cfg(feature = "heap_stats")]
            stats::record(&stats::DEALLOC_CALLS, &stats::DEALLOC_TICKS, &stats::DEALLOC_MAX_TICKS, t0);
        }
    }
}

unsafe impl GlobalAlloc for Allocator {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        unsafe {
            #[cfg(feature = "heap_sites")]
            let site = stats::sites::caller_site();
            let p = self.alloc_dispatch(layout);
            #[cfg(feature = "heap_sites")]
            if !p.is_null() {
                stats::sites::on_alloc(p as usize, layout.size(), site);
            }
            #[cfg(feature = "heap_stats")]
            if !p.is_null() {
                stats::LIVE[stats::bucket(layout.size())].fetch_add(1, core::sync::atomic::Ordering::Relaxed);
                if let Some(b) = stats::fine_bucket(layout.size()) {
                    stats::LIVE_FINE[b].fetch_add(1, core::sync::atomic::Ordering::Relaxed);
                }
            }
            p
        }
    }

    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        unsafe {
            #[cfg(feature = "heap_sites")]
            stats::sites::on_dealloc(ptr as usize, layout.size());
            #[cfg(feature = "heap_stats")]
            {
                stats::LIVE[stats::bucket(layout.size())].fetch_sub(1, core::sync::atomic::Ordering::Relaxed);
                if let Some(b) = stats::fine_bucket(layout.size()) {
                    stats::LIVE_FINE[b].fetch_sub(1, core::sync::atomic::Ordering::Relaxed);
                }
            }
            self.dealloc_dispatch(ptr, layout)
        }
    }

    // oxaide/surface-pro3 201af10a: the default realloc calls alloc/dealloc through `&self`; with rustc 1.98 / LLVM 21
    // ThinLTO, dead-argument elimination turned that `&self` into poison and deleted the null-check/copy/dealloc path as
    // UB (Vec shrink -> raw_vec::handle_error at boot). Allocator is a ZST: use a fresh value instead of `self`.
    unsafe fn realloc(&self, ptr: *mut u8, layout: Layout, new_size: usize) -> *mut u8 {
        unsafe {
            let a = Allocator;
            let new_layout = Layout::from_size_align_unchecked(new_size, layout.align());
            let new_ptr = GlobalAlloc::alloc(&a, new_layout);
            if !new_ptr.is_null() {
                core::ptr::copy_nonoverlapping(ptr, new_ptr, core::cmp::min(layout.size(), new_size));
                GlobalAlloc::dealloc(&a, ptr, layout);
            }
            new_ptr
        }
    }
}

impl Allocator {
    unsafe fn alloc_dispatch(&self, layout: Layout) -> *mut u8 {
        unsafe {
            #[cfg(feature = "heap_sizeclass")]
            if let Some(class) = sizeclass::class_of(&layout) {
                #[cfg(feature = "heap_stats")]
                let t0 = stats::now();
                if let Some(ptr) = sizeclass::pop(class) {
                    #[cfg(feature = "heap_stats")]
                    stats::record(&stats::ALLOC_CALLS, &stats::ALLOC_TICKS, &stats::ALLOC_MAX_TICKS, t0);
                    if (ptr as usize) < 0xffff_0000_0000_0000 {
                        #[cfg(target_arch = "aarch64")]
                        crate::arch::device::serial::raw_print(format_args!(
                            "SIZECLASS BAD POP: class {} ptr {:p} size {} align {}\n", class, ptr, layout.size(), layout.align()
                        ));
                    }
                    return ptr;
                }
                let p = self.slow_alloc(sizeclass::class_layout(class));
                if p.is_null() {
                    #[cfg(target_arch = "aarch64")]
                    crate::arch::device::serial::raw_print(format_args!(
                        "SIZECLASS slow_alloc NULL: class {} size {} align {}\n", class, layout.size(), layout.align()
                    ));
                }
                return p;
            }
            self.slow_alloc(layout)
        }
    }

    unsafe fn dealloc_dispatch(&self, ptr: *mut u8, layout: Layout) {
        unsafe {
            #[cfg(feature = "heap_sizeclass")]
            if let Some(class) = sizeclass::class_of(&layout) {
                #[cfg(feature = "heap_stats")]
                let t0 = stats::now();
                sizeclass::push(class, ptr);
                #[cfg(feature = "heap_stats")]
                stats::record(&stats::DEALLOC_CALLS, &stats::DEALLOC_TICKS, &stats::DEALLOC_MAX_TICKS, t0);
                return;
            }
            self.slow_dealloc(ptr, layout)
        }
    }
}
