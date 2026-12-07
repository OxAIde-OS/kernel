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
        )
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

unsafe impl GlobalAlloc for Allocator {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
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

    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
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
