use core::{
    cell::SyncUnsafeCell,
    fmt, ptr,
    sync::atomic::{AtomicU32, Ordering},
};

use alloc::vec::Vec;
use spin::Mutex;

use super::{local_apic::ApicId, pic};
use crate::{
    acpi::madt::{self, Madt, MadtEntry, MadtIntSrcOverride, MadtIoApic},
    arch::{cpuid::cpuid, idt, interrupt::irq},
    cpu_set::LogicalCpuId,
    memory::{map_device_memory, PhysicalAddress},
    syscall::error::{Error, Result, EBUSY, ENOENT, ENOSPC},
};

pub struct IoApicRegs {
    pointer: *const u32,
}
impl IoApicRegs {
    fn ioregsel(&self) -> *const u32 {
        self.pointer
    }
    fn iowin(&self) -> *const u32 {
        // offset 0x10
        unsafe { self.pointer.offset(4) }
    }
    fn write_ioregsel(&mut self, value: u32) {
        unsafe { ptr::write_volatile::<u32>(self.ioregsel().cast_mut(), value) }
    }
    fn read_iowin(&self) -> u32 {
        unsafe { ptr::read_volatile::<u32>(self.iowin()) }
    }
    fn write_iowin(&mut self, value: u32) {
        unsafe { ptr::write_volatile::<u32>(self.iowin().cast_mut(), value) }
    }
    fn read_reg(&mut self, reg: u8) -> u32 {
        self.write_ioregsel(reg.into());
        self.read_iowin()
    }
    fn write_reg(&mut self, reg: u8, value: u32) {
        self.write_ioregsel(reg.into());
        self.write_iowin(value);
    }
    pub fn read_ioapicid(&mut self) -> u32 {
        self.read_reg(0x00)
    }
    pub fn read_ioapicver(&mut self) -> u32 {
        self.read_reg(0x01)
    }
    pub fn read_ioredtbl(&mut self, idx: u8) -> u64 {
        // IOREDTBL n is at register 0x10 + 2n, so at most 120 entries (the SP3 has 40).
        assert!(idx < 120);
        let lo = self.read_reg(0x10 + idx * 2);
        let hi = self.read_reg(0x10 + idx * 2 + 1);

        u64::from(lo) | (u64::from(hi) << 32)
    }
    pub fn write_ioredtbl(&mut self, idx: u8, value: u64) {
        // IOREDTBL n is at register 0x10 + 2n, so at most 120 entries (the SP3 has 40).
        assert!(idx < 120);

        let lo = value as u32;
        let hi = (value >> 32) as u32;

        self.write_reg(0x10 + idx * 2, lo);
        self.write_reg(0x10 + idx * 2 + 1, hi);
    }

    pub fn max_redirection_table_entries(&mut self) -> u8 {
        let ver = self.read_ioapicver();
        ((ver & 0x00FF_0000) >> 16) as u8
    }
    #[allow(dead_code)]
    pub fn id(&mut self) -> u8 {
        let id_reg = self.read_ioapicid();
        ((id_reg & 0x0F00_0000) >> 24) as u8
    }
}
pub struct IoApic {
    regs: Mutex<IoApicRegs>,
    gsi_start: u32,
    count: u8,
}
unsafe impl Send for IoApic {}
unsafe impl Sync for IoApic {}
impl IoApic {
    #[allow(dead_code)]
    pub fn new(regs_base: *const u32, gsi_start: u32) -> Self {
        let mut regs = IoApicRegs { pointer: regs_base };
        // IOAPICVER[23:16] is the "Maximum Redirection Entry", i.e. the number of entries minus
        // one (Intel 82093AA I/O APIC datasheet, register 01h).
        let count = regs.max_redirection_table_entries() + 1;

        Self {
            regs: Mutex::new(regs),
            gsi_start,
            count,
        }
    }
    /// Map an interrupt vector to a physical local APIC ID of a processor (thus physical mode).
    #[allow(dead_code)]
    pub fn map(&self, idx: u8, info: MapInfo) {
        self.regs.lock().write_ioredtbl(idx, info.as_raw())
    }
    pub fn set_mask(&self, gsi: u32, mask: bool) {
        let idx = (gsi - self.gsi_start) as u8;
        let mut guard = self.regs.lock();

        let mut reg = guard.read_ioredtbl(idx);
        reg &= !(1 << 16);
        reg |= u64::from(mask) << 16;
        guard.write_ioredtbl(idx, reg);
    }
}

#[repr(u8)]
#[derive(Clone, Copy, Debug)]
pub enum ApicTriggerMode {
    Edge = 0,
    Level = 1,
}
#[repr(u8)]
#[derive(Clone, Copy, Debug)]
pub enum ApicPolarity {
    ActiveHigh = 0,
    ActiveLow = 1,
}
#[repr(u8)]
#[derive(Clone, Copy, Debug)]
#[allow(unused)]
pub enum DestinationMode {
    Physical = 0,
    Logical = 1,
}
#[repr(u8)]
#[derive(Clone, Copy, Debug)]
#[allow(unused)]
pub enum DeliveryMode {
    Fixed = 0b000,
    LowestPriority = 0b001,
    Smi = 0b010,
    Nmi = 0b100,
    Init = 0b101,
    ExtInt = 0b111,
}

#[derive(Clone, Copy, Debug)]
pub struct MapInfo {
    pub dest: ApicId,
    pub mask: bool,
    pub trigger_mode: ApicTriggerMode,
    pub polarity: ApicPolarity,
    pub dest_mode: DestinationMode,
    pub delivery_mode: DeliveryMode,
    pub vector: u8,
}

impl MapInfo {
    pub fn as_raw(&self) -> u64 {
        assert!(self.vector >= 0x20);
        assert!(self.vector <= 0xFE);

        // TODO: Check for reserved fields.

        (u64::from(self.dest.get()) << 56)
            | (u64::from(self.mask) << 16)
            | ((self.trigger_mode as u64) << 15)
            | ((self.polarity as u64) << 13)
            | ((self.dest_mode as u64) << 11)
            | ((self.delivery_mode as u64) << 8)
            | u64::from(self.vector)
    }
}

impl fmt::Debug for IoApic {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        struct RedirTable<'a>(&'a Mutex<IoApicRegs>);

        impl fmt::Debug for RedirTable<'_> {
            fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
                let mut guard = self.0.lock();

                let max_idx = guard.max_redirection_table_entries();
                f.debug_list()
                    .entries((0..=max_idx).map(|i| guard.read_ioredtbl(i)))
                    .finish()
            }
        }

        f.debug_struct("IoApic")
            .field("redir_table", &RedirTable(&self.regs))
            .field("gsi_start", &self.gsi_start)
            .field("count", &self.count)
            .finish()
    }
}

#[derive(Clone, Copy, Debug)]
pub enum TriggerMode {
    ConformsToSpecs,
    Edge,
    Level,
}

#[derive(Clone, Copy, Debug)]
pub enum Polarity {
    ConformsToSpecs,
    ActiveHigh,
    ActiveLow,
}

#[derive(Clone, Copy, Debug)]
pub struct Override {
    bus_irq: u8,
    gsi: u32,

    trigger_mode: TriggerMode,
    polarity: Polarity,
}

// static mut because only the AP initializes the I/O Apic, and when that is done, it's solely
// accessed immutably.
static IOAPICS: SyncUnsafeCell<Option<Vec<IoApic>>> = SyncUnsafeCell::new(None);

// static mut for the same reason as above
static SRC_OVERRIDES: SyncUnsafeCell<Option<Vec<Override>>> = SyncUnsafeCell::new(None);

pub fn ioapics() -> &'static [IoApic] {
    unsafe { &*IOAPICS.get() }
        .as_ref()
        .map_or(&[], |vector| &vector[..])
}
pub fn src_overrides() -> &'static [Override] {
    unsafe { &*SRC_OVERRIDES.get() }
        .as_ref()
        .map_or(&[], |vector| &vector[..])
}

pub unsafe fn handle_ioapic(madt_ioapic: &'static MadtIoApic) {
    unsafe {
        // map the I/O APIC registers
        let virt = map_device_memory(PhysicalAddress::new(madt_ioapic.address as usize), 4096);

        let ioapic_registers = virt.data() as *const u32;
        let ioapic = IoApic::new(ioapic_registers, madt_ioapic.gsi_base);

        assert_eq!(
            ioapic.regs.lock().id(),
            madt_ioapic.id,
            "mismatched ACPI MADT I/O APIC ID, and the ID reported by the I/O APIC"
        );

        (*IOAPICS.get()).get_or_insert_with(Vec::new).push(ioapic);
    }
}
pub unsafe fn handle_src_override(src_override: &'static MadtIntSrcOverride) {
    unsafe {
        let flags = src_override.flags;

        let polarity_raw = (flags & 0x0003) as u8;
        let trigger_mode_raw = ((flags & 0x000C) >> 2) as u8;

        let polarity = match polarity_raw {
            0b00 => Polarity::ConformsToSpecs,
            0b01 => Polarity::ActiveHigh,
            0b10 => return, // reserved
            0b11 => Polarity::ActiveLow,

            _ => unreachable!(),
        };

        let trigger_mode = match trigger_mode_raw {
            0b00 => TriggerMode::ConformsToSpecs,
            0b01 => TriggerMode::Edge,
            0b10 => return, // reserved
            0b11 => TriggerMode::Level,
            _ => unreachable!(),
        };

        let over = Override {
            bus_irq: src_override.irq_source,
            gsi: src_override.gsi_base,
            polarity,
            trigger_mode,
        };
        (*SRC_OVERRIDES.get())
            .get_or_insert_with(Vec::new)
            .push(over);
    }
}

pub unsafe fn init() {
    unsafe {
        let bsp_apic_id = ApicId::new(u32::from(
            cpuid().get_feature_info().unwrap().initial_local_apic_id(),
        )); // TODO: remove unwraps

        // search the madt for all IOAPICs.
        if cfg!(feature = "acpi") {
            let madt: &'static Madt = match madt::madt() {
                Some(m) => m,
                // TODO: Parse MP tables too.
                None => return,
            };
            // find all I/O APICs (usually one).

            for entry in madt.iter() {
                match entry {
                    MadtEntry::IoApic(ioapic) => handle_ioapic(ioapic),
                    MadtEntry::IntSrcOverride(src_override) => handle_src_override(src_override),
                    _ => (),
                }
            }
            BSP_APIC_ID.store(bsp_apic_id.get(), Ordering::Relaxed);

            // FLAG_PCAT means a PC-AT dual-8259 is wired up. QEMU q35 sets it,
            // and `pic::init` already uses that controller. Masking it here and
            // taking the I/O APIC would change EOI for every IRQ on that machine.
            // Cloud Hypervisor has no 8259 and leaves the flag clear.
            //
            // The I/O APICs are still recorded: GSIs above 15 (PCI INTx, ACPI
            // devices such as I2C HID) exist only there and are routed on demand
            // by `route_gsi`, next to the 8259 handling IRQs 0-15.
            if madt.flags & madt::FLAG_PCAT != 0 {
                for apic in ioapics() {
                    println!(
                        "PC-AT 8259 present, keeping PIC; I/O APIC GSI {}-{} for routed GSIs.",
                        apic.gsi_start,
                        apic.gsi_start + u32::from(apic.count) - 1
                    );
                }
                return;
            }
        }

        if ioapics().is_empty() {
            println!("No I/O APIC described, keeping 8259 PIC.");
            return;
        }

        // With PCAT_COMPAT clear there should be no 8259, but if firmware has
        // one wired anyway, its IRQs would arrive alongside the I/O APIC's.
        pic::disable();

        // map the legacy PC-compatible IRQs (0-15) to 32-47, just like we did with 8259 PIC (if it
        // wouldn't have been disabled due to this I/O APIC)
        for legacy_irq in 0..=15 {
            let (gsi, trigger_mode, polarity) = match get_override(legacy_irq) {
                Some(over) => (over.gsi, over.trigger_mode, over.polarity),
                None => {
                    if src_overrides()
                        .iter()
                        .any(|over| over.gsi == u32::from(legacy_irq) && over.bus_irq != legacy_irq)
                        && !src_overrides()
                            .iter()
                            .any(|over| over.bus_irq == legacy_irq)
                    {
                        // there's an IRQ conflict, making this legacy IRQ inaccessible.
                        continue;
                    }
                    (
                        legacy_irq.into(),
                        TriggerMode::ConformsToSpecs,
                        Polarity::ConformsToSpecs,
                    )
                }
            };
            let apic = match find_ioapic(gsi) {
                Some(ioapic) => ioapic,
                None => {
                    println!("Unable to find a suitable APIC for legacy IRQ {} (GSI {}). It will not be mapped.", legacy_irq, gsi);
                    continue;
                }
            };
            let redir_tbl_index = (gsi - apic.gsi_start) as u8;

            let map_info = MapInfo {
                // only send to the BSP
                dest: bsp_apic_id,
                dest_mode: DestinationMode::Physical,
                delivery_mode: DeliveryMode::Fixed,
                mask: false,
                polarity: match polarity {
                    Polarity::ActiveHigh => ApicPolarity::ActiveHigh,
                    Polarity::ActiveLow => ApicPolarity::ActiveLow,
                    Polarity::ConformsToSpecs => ApicPolarity::ActiveHigh,
                },
                trigger_mode: match trigger_mode {
                    TriggerMode::Edge => ApicTriggerMode::Edge,
                    TriggerMode::Level => ApicTriggerMode::Level,
                    TriggerMode::ConformsToSpecs => ApicTriggerMode::Edge,
                },
                vector: 32 + legacy_irq,
            };
            apic.map(redir_tbl_index, map_info);
        }
        println!(
            "I/O APICs: {:?}, overrides: {:?}",
            ioapics(),
            src_overrides()
        );
        irq::set_irq_method(irq::IrqMethod::Apic);

        // tell the firmware that we're using APIC rather than the default 8259 PIC.

        // FIXME: With ACPI moved to userspace, we should instead allow userspace to check whether the
        // IOAPIC has been initialized, and then subsequently let some ACPI driver call the AML from
        // userspace.

        /*#[cfg(feature = "acpi")]
        {
            let method = {
                let namespace_guard = crate::acpi::ACPI_TABLE.namespace.read();
                if let Some(value) = namespace_guard.as_ref().unwrap().get("\\_PIC") {
                    value.get_as_method().ok()
                } else {
                    None
                }
            };
            if let Some(m) = method {
                m.execute("\\_PIC".into(), vec!(crate::acpi::aml::AmlValue::Integer(1)));
            }
        }*/
    }
}
fn get_override(irq: u8) -> Option<&'static Override> {
    src_overrides().iter().find(|over| over.bus_irq == irq)
}
fn resolve(irq: u8) -> u32 {
    get_override(irq).map_or(u32::from(irq), |over| over.gsi)
}
fn find_ioapic(gsi: u32) -> Option<&'static IoApic> {
    ioapics()
        .iter()
        .find(|apic| gsi >= apic.gsi_start && gsi < apic.gsi_start + u32::from(apic.count))
}

/// Local APIC ID that routed GSIs are delivered to (the BSP, like the legacy IRQs).
static BSP_APIC_ID: AtomicU32 = AtomicU32::new(0);

/// IRQ number (vector - 32) -> routed GSI, for the interrupt path. 0 means not routed;
/// otherwise bits 0..30 hold GSI + 1 and bit 31 is set for level-triggered lines.
static ROUTE_OF_IRQ: [AtomicU32; 224] = [const { AtomicU32::new(0) }; 224];
const ROUTE_LEVEL: u32 = 1 << 31;

struct GsiRoute {
    gsi: u32,
    irq: u8,
    level: bool,
    active_low: bool,
    users: usize,
}
static GSI_ROUTES: Mutex<Vec<GsiRoute>> = Mutex::new(Vec::new());

/// The legacy IRQ (0-15) that `init` or the 8259 already handles for this GSI, if any.
pub fn legacy_irq_for_gsi(gsi: u32) -> Option<u8> {
    if let Some(over) = src_overrides().iter().find(|over| over.gsi == gsi) {
        return Some(over.bus_irq);
    }
    // An identity-mapped ISA IRQ, unless an override moved that ISA IRQ elsewhere.
    let irq = u8::try_from(gsi).ok().filter(|&irq| irq < 16)?;
    if get_override(irq).is_some() {
        return None;
    }
    Some(irq)
}

/// Route a GSI to a free vector on the BSP and return its IRQ number (vector - 32).
/// Several openers of the same GSI share the route if they agree on trigger and polarity.
pub fn route_gsi(gsi: u32, level: bool, active_low: bool) -> Result<u8> {
    let mut routes = GSI_ROUTES.lock();
    if let Some(route) = routes.iter_mut().find(|route| route.gsi == gsi) {
        if route.level != level || route.active_low != active_low {
            return Err(Error::new(EBUSY));
        }
        route.users += 1;
        return Ok(route.irq);
    }
    let apic = find_ioapic(gsi).ok_or(Error::new(ENOENT))?;
    let bsp = LogicalCpuId::BSP;
    let irq = (16..224u16)
        .map(|irq| irq as u8)
        .find(|&irq| !idt::is_reserved(bsp, irq + 32))
        .ok_or(Error::new(ENOSPC))?;
    idt::set_reserved(bsp, irq + 32, true);
    ROUTE_OF_IRQ[usize::from(irq)].store(
        (gsi + 1) | if level { ROUTE_LEVEL } else { 0 },
        Ordering::SeqCst,
    );
    apic.map(
        (gsi - apic.gsi_start) as u8,
        MapInfo {
            dest: ApicId::new(BSP_APIC_ID.load(Ordering::Relaxed)),
            dest_mode: DestinationMode::Physical,
            delivery_mode: DeliveryMode::Fixed,
            mask: false,
            polarity: if active_low {
                ApicPolarity::ActiveLow
            } else {
                ApicPolarity::ActiveHigh
            },
            trigger_mode: if level {
                ApicTriggerMode::Level
            } else {
                ApicTriggerMode::Edge
            },
            vector: irq + 32,
        },
    );
    info!(
        "GSI {} ({}, active {}) routed to IRQ {} (vector {})",
        gsi,
        if level { "level" } else { "edge" },
        if active_low { "low" } else { "high" },
        irq,
        irq + 32
    );
    routes.push(GsiRoute {
        gsi,
        irq,
        level,
        active_low,
        users: 1,
    });
    Ok(irq)
}

/// Drop one user of a route made by `route_gsi`; the last one masks the line and frees the vector.
pub fn unroute_gsi(irq: u8) {
    let mut routes = GSI_ROUTES.lock();
    let Some(pos) = routes.iter().position(|route| route.irq == irq) else {
        return;
    };
    routes[pos].users -= 1;
    if routes[pos].users > 0 {
        return;
    }
    let route = routes.remove(pos);
    if let Some(apic) = find_ioapic(route.gsi) {
        apic.set_mask(route.gsi, true);
    }
    ROUTE_OF_IRQ[usize::from(irq)].store(0, Ordering::SeqCst);
    idt::set_reserved(LogicalCpuId::BSP, irq + 32, false);
}

/// Interrupt path for IRQs 16 and up: a routed level-triggered GSI is masked until the
/// IRQ scheme user acknowledges it, or it would fire again right after the EOI.
pub fn mask_routed_level(irq: u8) {
    let route = ROUTE_OF_IRQ
        .get(usize::from(irq))
        .map_or(0, |r| r.load(Ordering::Relaxed));
    if route & ROUTE_LEVEL != 0 {
        let gsi = (route & !ROUTE_LEVEL) - 1;
        if let Some(apic) = find_ioapic(gsi) {
            apic.set_mask(gsi, true);
        }
    }
}

/// Counterpart of `mask_routed_level`, called on acknowledge.
pub fn unmask_routed_level(irq: u8) {
    let route = ROUTE_OF_IRQ
        .get(usize::from(irq))
        .map_or(0, |r| r.load(Ordering::Relaxed));
    if route & ROUTE_LEVEL != 0 {
        let gsi = (route & !ROUTE_LEVEL) - 1;
        if let Some(apic) = find_ioapic(gsi) {
            apic.set_mask(gsi, false);
        }
    }
}

pub unsafe fn mask(irq: u8) {
    let gsi = resolve(irq);
    let apic = match find_ioapic(gsi) {
        Some(a) => a,
        None => return,
    };
    apic.set_mask(gsi, true);
}
pub unsafe fn unmask(irq: u8) {
    let gsi = resolve(irq);
    let apic = match find_ioapic(gsi) {
        Some(a) => a,
        None => return,
    };
    apic.set_mask(gsi, false);
}
