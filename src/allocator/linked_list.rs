use crate::memory::KernelMapper;
use core::{
    alloc::{GlobalAlloc, Layout},
    ptr::NonNull,
};
use linked_list_allocator::Heap;
use spin::Mutex;

use core::sync::atomic::{AtomicU64, Ordering};
pub static ALLOC_CYC: AtomicU64 = AtomicU64::new(0);
pub static ALLOC_CNT: AtomicU64 = AtomicU64::new(0);
pub static DEALLOC_CYC: AtomicU64 = AtomicU64::new(0);
pub static DEALLOC_CNT: AtomicU64 = AtomicU64::new(0);
#[inline(always)]
fn tsc() -> u64 {
    #[cfg(target_arch = "x86_64")]
    unsafe {
        core::arch::x86_64::_rdtsc()
    }
    #[cfg(not(target_arch = "x86_64"))]
    0
}

pub static CLASS_CYC: AtomicU64 = AtomicU64::new(0); // alloc+dealloc through size classes
pub static CLASS_CNT: AtomicU64 = AtomicU64::new(0);
pub static FALL_CYC: AtomicU64 = AtomicU64::new(0); // alloc+dealloc falling through to the heap
pub static FALL_CNT: AtomicU64 = AtomicU64::new(0);
pub static LIVE: [core::sync::atomic::AtomicI64; 12] = [const { core::sync::atomic::AtomicI64::new(0) }; 12]; // live objects per class index (16<<i bytes); [11] = fallthrough
pub static FALL_SIZES: [AtomicU64; 24] = [const { AtomicU64::new(0) }; 24]; // alloc count by ceil(log2(size)); [23] = align > 64

static HEAP: Mutex<Option<Heap>> = Mutex::new(None);

pub struct Allocator;

impl Allocator {
    pub unsafe fn init(offset: usize, size: usize) {
        unsafe {
            *HEAP.lock() = Some(Heap::new(offset, size));
        }
    }
}

// The real alloc/dealloc/realloc work lives in functions that do not take `&self` (Allocator is a ZST).
// rustc 1.98/LLVM 21 ThinLTO dead-argument elimination turned the `&self` of GlobalAlloc::realloc's inner
// alloc/dealloc calls into poison and then deleted the null-check/memcpy/dealloc path as UB (Vec shrink ->
// raw_vec::handle_error at boot), so realloc is overridden below and never goes through the default impl.
unsafe fn alloc_raw(layout: Layout) -> *mut u8 {
    unsafe {
        let t0 = tsc();
        let cls = class_of(&layout);
        let r = match cls {
            Some(i) => unsafe { Allocator::class_alloc(i) },
            None => {
                let b = if layout.align() > MAX_CLASS_ALIGN {
                    23
                } else {
                    (layout.size().max(1).next_power_of_two().trailing_zeros() as usize).min(22)
                };
                FALL_SIZES[b].fetch_add(1, Ordering::Relaxed);
                unsafe { Allocator::alloc_inner(layout) }
            }
        };
        if !r.is_null() {
            LIVE[cls.unwrap_or(11)].fetch_add(1, Ordering::Relaxed);
            if cls == Some(2) {
                super::track64::on_alloc(r as usize);
            }
        }
        let dt = tsc().wrapping_sub(t0);
        if cls.is_some() {
            CLASS_CYC.fetch_add(dt, Ordering::Relaxed);
            CLASS_CNT.fetch_add(1, Ordering::Relaxed);
        } else {
            FALL_CYC.fetch_add(dt, Ordering::Relaxed);
            FALL_CNT.fetch_add(1, Ordering::Relaxed);
        }
        ALLOC_CYC.fetch_add(dt, Ordering::Relaxed);
        ALLOC_CNT.fetch_add(1, Ordering::Relaxed);
        r
    }
}

    unsafe fn dealloc_raw(ptr: *mut u8, layout: Layout) {
    unsafe {
        let t0 = tsc();
        let cls_d = class_of(&layout);
        if cls_d == Some(2) {
            super::track64::on_dealloc(ptr as usize);
        }
        match cls_d {
            Some(i) => {
                let mut h = FREE[i].lock();
                unsafe { *(ptr as *mut *mut u8) = h.0 };
                h.0 = ptr;
            }
            None => unsafe { Allocator::dealloc_inner(ptr, layout) },
        }
        LIVE[cls_d.unwrap_or(11)].fetch_sub(1, Ordering::Relaxed);
        let dt = tsc().wrapping_sub(t0);
        if cls_d.is_some() {
            CLASS_CYC.fetch_add(dt, Ordering::Relaxed);
            CLASS_CNT.fetch_add(1, Ordering::Relaxed);
        } else {
            FALL_CYC.fetch_add(dt, Ordering::Relaxed);
            FALL_CNT.fetch_add(1, Ordering::Relaxed);
        }
        DEALLOC_CYC.fetch_add(dt, Ordering::Relaxed);
        DEALLOC_CNT.fetch_add(1, Ordering::Relaxed);
    }
}

unsafe impl GlobalAlloc for Allocator {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        unsafe { alloc_raw(layout) }
    }

    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        unsafe { dealloc_raw(ptr, layout) }
    }

    unsafe fn realloc(&self, ptr: *mut u8, layout: Layout, new_size: usize) -> *mut u8 {
        unsafe {
            let new_layout = Layout::from_size_align_unchecked(new_size, layout.align());
            let (oc, nc) = (class_of(&layout), class_of(&new_layout));
            if oc.is_some() && oc == nc {
                // Same size class: the block already is large enough.
                return ptr;
            }
            let new_ptr = alloc_raw(new_layout);
            if !new_ptr.is_null() {
                core::ptr::copy_nonoverlapping(ptr, new_ptr, core::cmp::min(layout.size(), new_size));
                dealloc_raw(ptr, layout);
            }
            new_ptr
        }
    }
}

// Size-class free lists in front of the first-fit heap (old-tracker#36).
//
// linked_list_allocator is O(number of holes) per alloc/dealloc behind one global spin lock; under
// fork/thread churn the hole list fragments and alloc/dealloc grew from ~100 to 15k-33k cycles
// (QEMU, 2400 forks), slowing everything that allocates in the kernel. Small blocks are now recycled
// per size class (never returned to the heap), so the hot churn no longer touches the hole list.
const NUM_CLASSES: usize = 11; // 16, 32, ... 16384
const MAX_CLASS_ALIGN: usize = 64;

struct Head(*mut u8);
unsafe impl Send for Head {}

static FREE: [Mutex<Head>; NUM_CLASSES] = [const { Mutex::new(Head(core::ptr::null_mut())) }; NUM_CLASSES];

#[inline]
fn class_of(layout: &Layout) -> Option<usize> {
    if layout.align() > MAX_CLASS_ALIGN {
        return None;
    }
    let sz = core::cmp::max(layout.size(), layout.align()).max(16);
    if sz > (16 << (NUM_CLASSES - 1)) {
        return None;
    }
    Some((sz.next_power_of_two().trailing_zeros() - 4) as usize)
}

impl Allocator {
    unsafe fn class_alloc(i: usize) -> *mut u8 {
        let csz = 16usize << i;
        loop {
            {
                let mut h = FREE[i].lock();
                if !h.0.is_null() {
                    let p = h.0;
                    h.0 = unsafe { *(p as *mut *mut u8) };
                    return p;
                }
            }
            // Refill: carve a chunk of blocks out of the heap (heap lock taken without the class lock).
            let n = (4096 / csz).max(2);
            let chunk = unsafe {
                Layout::from_size_align_unchecked(csz * n, core::cmp::min(csz, MAX_CLASS_ALIGN))
            };
            let base = unsafe { Allocator::alloc_inner(chunk) };
            if base.is_null() {
                return base;
            }
            let mut h = FREE[i].lock();
            for k in 0..n {
                let b = unsafe { base.add(k * csz) };
                unsafe { *(b as *mut *mut u8) = h.0 };
                h.0 = b;
            }
        }
    }

    unsafe fn alloc_inner(layout: Layout) -> *mut u8 {
        unsafe {
            while let Some(ref mut heap) = *HEAP.lock() {
                match heap.allocate_first_fit(layout) {
                    Ok(ptr) => return ptr.as_ptr(),
                    Err(()) => {
                        let size = heap.size();
                        super::map_heap(
                            &mut KernelMapper::lock_rw(),
                            crate::kernel_heap_offset() + size,
                            super::KERNEL_HEAP_SIZE,
                        );
                        heap.extend(super::KERNEL_HEAP_SIZE);
                    }
                }
            }
            panic!("__rust_allocate: heap not initialized");
        }
    }

    unsafe fn dealloc_inner(ptr: *mut u8, layout: Layout) {
        unsafe {
            HEAP.lock()
                .as_mut()
                .expect("heap not initialized")
                .deallocate(NonNull::new_unchecked(ptr), layout)
        }
    }
}
