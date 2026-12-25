//! The virtio transports. A driver programs its device through `Transport`,
//! so one driver source runs on virtio-mmio (version 2) and on modern virtio-pci.

const std = @import("std");
const builtin = @import("builtin");
const Regs = @import("../mmio.zig");

/// The most status reads after a reset. A device that does not read 0 by then
/// is not usable.
const RESET_POLLS = 1000;

pub const Transport = union(enum) {
    mmio: Mmio,
    pci: Pci,

    /// The virtio device ID, or null when no virtio device answers.
    pub fn deviceType(self: *Transport) ?u32 {
        return switch (self.*) {
            inline else => |*t| t.deviceType(),
        };
    }

    /// Writes 0 to the device status and waits until the status reads 0.
    pub fn reset(self: *Transport) bool {
        return switch (self.*) {
            inline else => |*t| t.reset(),
        };
    }

    pub fn status(self: *Transport) u8 {
        return switch (self.*) {
            inline else => |*t| t.status(),
        };
    }

    pub fn setStatus(self: *Transport, value: u8) void {
        switch (self.*) {
            inline else => |*t| t.setStatus(value),
        }
    }

    /// The 32 feature bits from bit `select * 32` that the device offers.
    pub fn deviceFeatures(self: *Transport, select: u32) u32 {
        return switch (self.*) {
            inline else => |*t| t.deviceFeatures(select),
        };
    }

    /// Accepts the 32 feature bits from bit `select * 32`.
    pub fn driverFeatures(self: *Transport, select: u32, value: u32) void {
        switch (self.*) {
            inline else => |*t| t.driverFeatures(select, value),
        }
    }

    pub fn selectQueue(self: *Transport, queue: u16) void {
        switch (self.*) {
            inline else => |*t| t.selectQueue(queue),
        }
    }

    /// The largest size of the selected queue. 0 means that the queue does not exist.
    pub fn queueMax(self: *Transport) u16 {
        return switch (self.*) {
            inline else => |*t| t.queueMax(),
        };
    }

    pub fn setQueueSize(self: *Transport, size: u16) void {
        switch (self.*) {
            inline else => |*t| t.setQueueSize(size),
        }
    }

    pub fn setQueueAddrs(self: *Transport, desc: u64, driver: u64, device: u64) void {
        switch (self.*) {
            inline else => |*t| t.setQueueAddrs(desc, driver, device),
        }
    }

    /// Starts the selected queue. Gives false when the device cannot take a
    /// notify for it.
    pub fn enableQueue(self: *Transport) bool {
        return switch (self.*) {
            inline else => |*t| t.enableQueue(),
        };
    }

    pub fn notify(self: *Transport, queue: u16) void {
        switch (self.*) {
            inline else => |*t| t.notify(queue),
        }
    }

    /// Reads the device configuration at `offset`.
    pub fn config(self: *Transport, comptime T: type, offset: usize) T {
        return switch (self.*) {
            inline else => |*t| t.config(T, offset),
        };
    }

    /// Clears the interrupt status. The drivers poll, so this only keeps the line low.
    pub fn ackInterrupt(self: *Transport) void {
        switch (self.*) {
            inline else => |*t| t.ackInterrupt(),
        }
    }
};

/// virtio-mmio version 2, virtio 1.2 section 4.2.2.
pub const Mmio = struct {
    regs: Regs,

    pub const MAGIC: u32 = 0x74726976; // 'virt'
    pub const R_MAGIC = 0x000;
    pub const R_VERSION = 0x004;
    pub const R_DEVICE_ID = 0x008;
    pub const R_DEVICE_FEATURES = 0x010;
    pub const R_DEVICE_FEATURES_SEL = 0x014;
    pub const R_DRIVER_FEATURES = 0x020;
    pub const R_DRIVER_FEATURES_SEL = 0x024;
    pub const R_QUEUE_SEL = 0x030;
    pub const R_QUEUE_NUM_MAX = 0x034;
    pub const R_QUEUE_NUM = 0x038;
    pub const R_QUEUE_READY = 0x044;
    pub const R_QUEUE_NOTIFY = 0x050;
    pub const R_INTERRUPT_STATUS = 0x060;
    pub const R_INTERRUPT_ACK = 0x064;
    pub const R_STATUS = 0x070;
    pub const R_QUEUE_DESC_LOW = 0x080;
    pub const R_QUEUE_DRIVER_LOW = 0x090;
    pub const R_QUEUE_DEVICE_LOW = 0x0a0;
    pub const R_CONFIG = 0x100;

    pub fn deviceType(self: *Mmio) ?u32 {
        if (self.regs.read(u32, R_MAGIC) != MAGIC) return null;
        if (self.regs.read(u32, R_VERSION) != 2) return null; // modern only
        return self.regs.read(u32, R_DEVICE_ID);
    }

    pub fn reset(self: *Mmio) bool {
        self.regs.write(u32, R_STATUS, 0);
        for (0..RESET_POLLS) |_| {
            if (self.status() == 0) return true;
        }
        return false;
    }

    pub fn status(self: *Mmio) u8 {
        return @truncate(self.regs.read(u32, R_STATUS));
    }

    pub fn setStatus(self: *Mmio, value: u8) void {
        self.regs.write(u32, R_STATUS, value);
    }

    pub fn deviceFeatures(self: *Mmio, select: u32) u32 {
        self.regs.write(u32, R_DEVICE_FEATURES_SEL, select);
        return self.regs.read(u32, R_DEVICE_FEATURES);
    }

    pub fn driverFeatures(self: *Mmio, select: u32, value: u32) void {
        self.regs.write(u32, R_DRIVER_FEATURES_SEL, select);
        self.regs.write(u32, R_DRIVER_FEATURES, value);
    }

    pub fn selectQueue(self: *Mmio, queue: u16) void {
        self.regs.write(u32, R_QUEUE_SEL, queue);
    }

    pub fn queueMax(self: *Mmio) u16 {
        return @intCast(@min(self.regs.read(u32, R_QUEUE_NUM_MAX), 0xffff));
    }

    pub fn setQueueSize(self: *Mmio, size: u16) void {
        self.regs.write(u32, R_QUEUE_NUM, size);
    }

    pub fn setQueueAddrs(self: *Mmio, desc: u64, driver: u64, device: u64) void {
        self.pair(R_QUEUE_DESC_LOW, desc);
        self.pair(R_QUEUE_DRIVER_LOW, driver);
        self.pair(R_QUEUE_DEVICE_LOW, device);
    }

    fn pair(self: *Mmio, offset: usize, value: u64) void {
        self.regs.write(u32, offset, @truncate(value));
        self.regs.write(u32, offset + 4, @truncate(value >> 32));
    }

    pub fn enableQueue(self: *Mmio) bool {
        self.regs.write(u32, R_QUEUE_READY, 1);
        return true;
    }

    pub fn notify(self: *Mmio, queue: u16) void {
        self.regs.write(u32, R_QUEUE_NOTIFY, queue);
    }

    pub fn config(self: *Mmio, comptime T: type, offset: usize) T {
        return self.regs.read(T, R_CONFIG + offset);
    }

    pub fn ackInterrupt(self: *Mmio) void {
        self.regs.write(u32, R_INTERRUPT_ACK, self.regs.read(u32, R_INTERRUPT_STATUS));
    }
};

/// The vendor ID of every virtio PCI function.
pub const PCI_VENDOR_VIRTIO: u16 = 0x1af4;
/// The queues that the virtio-pci backend can notify.
pub const MAX_QUEUES = 4;

const PCI_ID = 0x00;
const PCI_COMMAND = 0x04;
// Bit 4 of the status register, in the upper half of the command dword.
const PCI_STATUS_CAP_LIST: u32 = 1 << 20;
const PCI_CAP_PTR = 0x34;
const PCI_CAP_VENDOR: u32 = 0x09;
// The capabilities come after the 64 byte header.
const PCI_CAP_FIRST = 0x40;
const MAX_CAPS = 48;

// struct virtio_pci_cap, and virtio_pci_notify_cap with the multiplier at 16.
const CAP_LEN = 16;
const NOTIFY_CAP_LEN = 20;
const CFG_COMMON: u8 = 1;
const CFG_NOTIFY: u8 = 2;
const CFG_ISR: u8 = 3;
const CFG_DEVICE: u8 = 4;

// struct virtio_pci_common_cfg, virtio 1.2 section 4.1.4.3.
const C_DEVICE_FEATURE_SELECT = 0x00;
const C_DEVICE_FEATURE = 0x04;
const C_DRIVER_FEATURE_SELECT = 0x08;
const C_DRIVER_FEATURE = 0x0c;
const C_DEVICE_STATUS = 0x14;
const C_QUEUE_SELECT = 0x16;
const C_QUEUE_SIZE = 0x18;
const C_QUEUE_ENABLE = 0x1c;
const C_QUEUE_NOTIFY_OFF = 0x1e;
const C_QUEUE_DESC = 0x20;
const C_QUEUE_DRIVER = 0x28;
const C_QUEUE_DEVICE = 0x30;
const COMMON_LEN = 0x38;

/// Reads one dword of the config space of a PCI function. `offset` is a
/// multiple of 4.
pub const ConfigRead = struct {
    ctx: ?*anyopaque,
    read: *const fn (ctx: ?*anyopaque, offset: u12) u32,
};

/// Makes the register access for the region at `cpu_addr`. A caller that must
/// live through a dead device gives guarded access here.
pub const MmioFactory = struct {
    ctx: ?*anyopaque,
    make: *const fn (ctx: ?*anyopaque, cpu_addr: u64) Regs,

    /// Plain volatile access at the CPU address.
    pub const direct: MmioFactory = .{ .ctx = null, .make = makeDirect };
};

fn makeDirect(_: ?*anyopaque, cpu_addr: u64) Regs {
    return Regs.direct(cpu_addr);
}

/// The virtio device type of a PCI function, or null when it is not virtio.
/// IDs 0x1041 to 0x107f are modern, the transitional IDs are in virtio 1.2
/// section 4.1.2.1.
pub fn virtioType(vendor: u16, device: u16) ?u16 {
    if (vendor != PCI_VENDOR_VIRTIO) return null;
    if (device > 0x1040 and device <= 0x107f) return device - 0x1040;
    return switch (device) {
        0x1000 => 1,
        0x1001 => 2,
        0x1002 => 5,
        0x1003 => 3,
        0x1004 => 8,
        0x1005 => 4,
        0x1009 => 9,
        else => null,
    };
}

const Cap = struct { bar: u3, offset: u32, length: u32, multiplier: u32 = 0 };
const Caps = struct { common: ?Cap = null, notify: ?Cap = null, isr: ?Cap = null, device: ?Cap = null };

// Walks the capability list and keeps the first capability of each type.
fn findCaps(cfg: ConfigRead) ?Caps {
    if (cfg.read(cfg.ctx, PCI_COMMAND) & PCI_STATUS_CAP_LIST == 0) return null;
    var caps: Caps = .{};
    var at: u8 = @truncate(cfg.read(cfg.ctx, PCI_CAP_PTR) & 0xfc);
    var seen: usize = 0;
    while (at != 0) : (seen += 1) {
        if (seen == MAX_CAPS or at < PCI_CAP_FIRST) return null;
        const head = cfg.read(cfg.ctx, at);
        if (head & 0xff == PCI_CAP_VENDOR and !addCap(cfg, &caps, at, head)) return null;
        at = @truncate((head >> 8) & 0xfc);
    }
    return caps;
}

// Gives false for a capability that is too short. A reserved bar value makes
// the driver ignore the capability, virtio 1.2 section 4.1.4.
fn addCap(cfg: ConfigRead, caps: *Caps, at: u8, head: u32) bool {
    const cfg_type: u8 = @truncate(head >> 24);
    const slot: *?Cap = switch (cfg_type) {
        CFG_COMMON => &caps.common,
        CFG_NOTIFY => &caps.notify,
        CFG_ISR => &caps.isr,
        CFG_DEVICE => &caps.device,
        else => return true,
    };
    if (slot.* != null) return true;
    const cap_len: u8 = @truncate(head >> 16);
    if (cap_len < CAP_LEN) return false;
    const base: u12 = at;
    const bar = cfg.read(cfg.ctx, base + 4) & 0xff;
    if (bar > 5) return true;
    var cap = Cap{ .bar = @intCast(bar), .offset = cfg.read(cfg.ctx, base + 8), .length = cfg.read(cfg.ctx, base + 12) };
    if (cfg_type == CFG_NOTIFY) {
        if (cap_len < NOTIFY_CAP_LEN) return false;
        cap.multiplier = cfg.read(cfg.ctx, base + 16);
    }
    slot.* = cap;
    return true;
}

fn regionAddr(bars: [6]u64, cap: Cap, min_length: u32) ?u64 {
    const base = bars[cap.bar];
    if (base == 0 or cap.length < min_length) return null;
    return std.math.add(u64, base, cap.offset) catch null;
}

/// Modern virtio-pci, virtio 1.2 section 4.1. The regions are in memory BARs.
pub const Pci = struct {
    common: Regs,
    notify_regs: Regs,
    isr: ?Regs,
    device: Regs,
    device_type: u16,
    notify_multiplier: u32,
    notify_length: u32,
    selected: u16 = 0,
    notify_offsets: [MAX_QUEUES]?u32 = @splat(null),

    /// Finds the regions of a virtio function. `bars` are the CPU addresses of
    /// its memory BARs, 0 for a BAR with no address. Gives null when a region
    /// is missing, too short or on a BAR with no address, or when the list loops.
    pub fn init(cfg: ConfigRead, bars: [6]u64, factory: MmioFactory) ?Pci {
        const id = cfg.read(cfg.ctx, PCI_ID);
        const device_type = virtioType(@truncate(id), @truncate(id >> 16)) orelse return null;
        const caps = findCaps(cfg) orelse return null;
        const common_cap = caps.common orelse return null;
        const notify_cap = caps.notify orelse return null;
        const device_cap = caps.device orelse return null;
        const common_addr = regionAddr(bars, common_cap, COMMON_LEN) orelse return null;
        const notify_addr = regionAddr(bars, notify_cap, 2) orelse return null;
        const device_addr = regionAddr(bars, device_cap, 1) orelse return null;
        var isr_addr: ?u64 = null;
        if (caps.isr) |isr| isr_addr = regionAddr(bars, isr, 1) orelse return null;

        const common_regs = factory.make(factory.ctx, common_addr);
        const notify_regs = factory.make(factory.ctx, notify_addr);
        const isr_regs: ?Regs = if (isr_addr) |addr| factory.make(factory.ctx, addr) else null;
        const device_regs = factory.make(factory.ctx, device_addr);
        return .{
            .common = common_regs,
            .notify_regs = notify_regs,
            .isr = isr_regs,
            .device = device_regs,
            .device_type = device_type,
            .notify_multiplier = notify_cap.multiplier,
            .notify_length = notify_cap.length,
        };
    }

    pub fn deviceType(self: *Pci) ?u32 {
        return self.device_type;
    }

    pub fn reset(self: *Pci) bool {
        self.common.write(u8, C_DEVICE_STATUS, 0);
        self.notify_offsets = @splat(null);
        for (0..RESET_POLLS) |_| {
            if (self.status() == 0) return true;
        }
        return false;
    }

    pub fn status(self: *Pci) u8 {
        return self.common.read(u8, C_DEVICE_STATUS);
    }

    pub fn setStatus(self: *Pci, value: u8) void {
        self.common.write(u8, C_DEVICE_STATUS, value);
    }

    pub fn deviceFeatures(self: *Pci, select: u32) u32 {
        self.common.write(u32, C_DEVICE_FEATURE_SELECT, select);
        return self.common.read(u32, C_DEVICE_FEATURE);
    }

    pub fn driverFeatures(self: *Pci, select: u32, value: u32) void {
        self.common.write(u32, C_DRIVER_FEATURE_SELECT, select);
        self.common.write(u32, C_DRIVER_FEATURE, value);
    }

    pub fn selectQueue(self: *Pci, queue: u16) void {
        self.selected = queue;
        self.common.write(u16, C_QUEUE_SELECT, queue);
    }

    pub fn queueMax(self: *Pci) u16 {
        return self.common.read(u16, C_QUEUE_SIZE);
    }

    pub fn setQueueSize(self: *Pci, size: u16) void {
        self.common.write(u16, C_QUEUE_SIZE, size);
    }

    // A 64-bit field is two 32-bit accesses, virtio 1.2 section 4.1.3.1.
    pub fn setQueueAddrs(self: *Pci, desc: u64, driver: u64, device: u64) void {
        self.pair(C_QUEUE_DESC, desc);
        self.pair(C_QUEUE_DRIVER, driver);
        self.pair(C_QUEUE_DEVICE, device);
    }

    fn pair(self: *Pci, offset: usize, value: u64) void {
        self.common.write(u32, offset, @truncate(value));
        self.common.write(u32, offset + 4, @truncate(value >> 32));
    }

    pub fn enableQueue(self: *Pci) bool {
        if (self.selected >= MAX_QUEUES) return false;
        const offset = @as(u64, self.common.read(u16, C_QUEUE_NOTIFY_OFF)) * self.notify_multiplier;
        if (offset + 2 > self.notify_length) return false;
        self.notify_offsets[self.selected] = @intCast(offset);
        self.common.write(u16, C_QUEUE_ENABLE, 1);
        return true;
    }

    pub fn notify(self: *Pci, queue: u16) void {
        std.debug.assert(queue < MAX_QUEUES);
        const offset = self.notify_offsets[queue].?;
        self.notify_regs.write(u16, offset, queue);
    }

    pub fn config(self: *Pci, comptime T: type, offset: usize) T {
        return self.device.read(T, offset);
    }

    // The ISR status clears on a read.
    pub fn ackInterrupt(self: *Pci) void {
        if (self.isr) |isr| _ = isr.read(u8, 0);
    }
};

/// A full memory barrier. It orders the virtqueue writes before the notify,
/// which also covers the `fence w,w` that River's store slot needs.
pub fn barrier() void {
    switch (builtin.cpu.arch) {
        .riscv64, .riscv32 => asm volatile ("fence" ::: .{ .memory = true }),
        .aarch64 => asm volatile ("dsb sy" ::: .{ .memory = true }),
        .x86_64, .x86 => asm volatile ("mfence" ::: .{ .memory = true }),
        else => asm volatile ("" ::: .{ .memory = true }),
    }
}

/// A request that the device does not use in this time fails.
pub const REQUEST_TIMEOUT_US: u64 = 1_000_000;

/// Waits until the device moves `used_idx` past `last`. With a clock, it gives
/// false after `REQUEST_TIMEOUT_US`. With no clock, the wait has no limit.
pub fn waitUsed(used_idx: *const u16, last: u16, now_us: ?*const fn () u64) bool {
    const start_us = if (now_us) |now| now() else 0;
    while (@atomicLoad(u16, used_idx, .acquire) == last) {
        if (now_us) |now| {
            if (now() -% start_us >= REQUEST_TIMEOUT_US) return false;
        }
        asm volatile ("" ::: .{ .memory = true });
    }
    return true;
}

const testing = std.testing;

// A config space of 256 bytes. Each capability is 16 bytes, a notify one 20.
const FakeConfig = struct {
    dwords: [64]u32 = @splat(0),

    fn readFn(ctx: ?*anyopaque, offset: u12) u32 {
        const self: *FakeConfig = @ptrCast(@alignCast(ctx.?));
        return if (offset / 4 < self.dwords.len) self.dwords[offset / 4] else 0;
    }

    fn configRead(self: *FakeConfig) ConfigRead {
        return .{ .ctx = self, .read = readFn };
    }

    fn cap(self: *FakeConfig, at: u8, next: u8, cfg_type: u8, bar: u8, offset: u32, length: u32) void {
        const len: u32 = if (cfg_type == CFG_NOTIFY) NOTIFY_CAP_LEN else CAP_LEN;
        self.dwords[at / 4] = PCI_CAP_VENDOR | @as(u32, next) << 8 | len << 16 | @as(u32, cfg_type) << 24;
        self.dwords[at / 4 + 1] = bar;
        self.dwords[at / 4 + 2] = offset;
        self.dwords[at / 4 + 3] = length;
    }
};

const BAR4: u64 = 0x4_0000_0000;
const qemu_bars = [6]u64{ 0, 0x4000_1000, 0, 0, BAR4, 0 };

// QEMU's layout: an MSI-X capability, a pci cfg access capability, and the
// four regions in BAR 4.
fn qemuConfig(device: u16) FakeConfig {
    var c = FakeConfig{};
    c.dwords[0] = PCI_VENDOR_VIRTIO | @as(u32, device) << 16;
    c.dwords[1] = PCI_STATUS_CAP_LIST;
    c.dwords[PCI_CAP_PTR / 4] = 0x98;
    c.dwords[0x98 / 4] = 0x11 | 0x84 << 8;
    c.cap(0x84, 0x70, 5, 0, 0, 0);
    c.cap(0x70, 0x60, CFG_NOTIFY, 4, 0x3000, 0x1000);
    c.dwords[0x70 / 4 + 4] = 4;
    c.cap(0x60, 0x50, CFG_DEVICE, 4, 0x2000, 0x1000);
    c.cap(0x50, 0x40, CFG_ISR, 4, 0x1000, 0x1000);
    c.cap(0x40, 0, CFG_COMMON, 4, 0x0000, 0x1000);
    return c;
}

const FakeRegion = struct { device: *FakeDevice, offset: u64 };

// The common region is memory. A write to the notify region keeps its offset and value.
const FakeDevice = struct {
    common: [COMMON_LEN]u8 = @splat(0),
    stuck: bool = false,
    notify_offset: ?usize = null,
    notify_value: u16 = 0,
    made: [4]u64 = @splat(0),
    count: usize = 0,
    regions: [4]FakeRegion = undefined,

    fn make(ctx: ?*anyopaque, cpu_addr: u64) Regs {
        const self: *FakeDevice = @ptrCast(@alignCast(ctx.?));
        const region = &self.regions[self.count];
        region.* = .{ .device = self, .offset = cpu_addr - BAR4 };
        self.made[self.count] = cpu_addr;
        self.count += 1;
        return .{ .ctx = region, .base = cpu_addr, .read_fn = regionRead, .write_fn = regionWrite };
    }

    fn factory(self: *FakeDevice) MmioFactory {
        return .{ .ctx = self, .make = make };
    }
};

fn regionRead(ctx: ?*anyopaque, off: usize, width: Regs.Width) u64 {
    const region: *FakeRegion = @ptrCast(@alignCast(ctx.?));
    if (region.offset != 0) return 0;
    if (region.device.stuck and off == C_DEVICE_STATUS) return 0xff;
    const bytes = region.device.common[off..];
    return switch (width) {
        .byte => bytes[0],
        .half => std.mem.readInt(u16, bytes[0..2], .little),
        .word => std.mem.readInt(u32, bytes[0..4], .little),
        .dword => std.mem.readInt(u64, bytes[0..8], .little),
    };
}

fn regionWrite(ctx: ?*anyopaque, off: usize, width: Regs.Width, val: u64) void {
    const region: *FakeRegion = @ptrCast(@alignCast(ctx.?));
    const device = region.device;
    switch (region.offset) {
        0 => {
            const bytes = device.common[off..];
            switch (width) {
                .byte => bytes[0] = @truncate(val),
                .half => std.mem.writeInt(u16, bytes[0..2], @truncate(val), .little),
                .word => std.mem.writeInt(u32, bytes[0..4], @truncate(val), .little),
                .dword => std.mem.writeInt(u64, bytes[0..8], val, .little),
            }
        },
        0x3000 => {
            device.notify_offset = off;
            device.notify_value = @truncate(val);
        },
        else => {},
    }
}

test "virtio_pci: the qemu layout gives the four regions in bar 4" {
    var config = qemuConfig(0x1042);
    var dev = FakeDevice{};
    const pci = Pci.init(config.configRead(), qemu_bars, dev.factory()).?;
    try testing.expectEqual(@as(usize, 4), dev.count);
    try testing.expectEqual([4]u64{ BAR4, BAR4 + 0x3000, BAR4 + 0x1000, BAR4 + 0x2000 }, dev.made);
    try testing.expectEqual(@as(u16, 2), pci.device_type);
    try testing.expectEqual(@as(u32, 4), pci.notify_multiplier);
    try testing.expect(pci.isr != null);
}

test "virtio_pci: the transport gives the type of a transitional id" {
    var config = qemuConfig(0x1001);
    var dev = FakeDevice{};
    var t: Transport = .{ .pci = Pci.init(config.configRead(), qemu_bars, dev.factory()).? };
    try testing.expectEqual(@as(?u32, 2), t.deviceType());
}

test "virtio_pci: a function with no common capability gives null" {
    var config = qemuConfig(0x1042);
    config.dwords[0x50 / 4] &= ~@as(u32, 0xff00);
    var dev = FakeDevice{};
    try testing.expect(Pci.init(config.configRead(), qemu_bars, dev.factory()) == null);
    try testing.expectEqual(@as(usize, 0), dev.count);
}

test "virtio_pci: a capability on an unassigned bar gives null" {
    var config = qemuConfig(0x1042);
    var dev = FakeDevice{};
    var bars = qemu_bars;
    bars[4] = 0;
    try testing.expect(Pci.init(config.configRead(), bars, dev.factory()) == null);
}

test "virtio_pci: a capability list that loops gives null" {
    var config = qemuConfig(0x1042);
    config.dwords[0x40 / 4] |= 0x50 << 8;
    var dev = FakeDevice{};
    try testing.expect(Pci.init(config.configRead(), qemu_bars, dev.factory()) == null);
}

test "virtio_pci: a common region shorter than the common cfg gives null" {
    var config = qemuConfig(0x1042);
    config.dwords[0x40 / 4 + 3] = COMMON_LEN - 1;
    var dev = FakeDevice{};
    try testing.expect(Pci.init(config.configRead(), qemu_bars, dev.factory()) == null);
}

test "virtio_pci: a clear capability list bit or another vendor gives null" {
    var dev = FakeDevice{};
    var no_list = qemuConfig(0x1042);
    no_list.dwords[1] = 0;
    try testing.expect(Pci.init(no_list.configRead(), qemu_bars, dev.factory()) == null);
    var other = qemuConfig(0x1042);
    other.dwords[0] = 0x1042_8086;
    try testing.expect(Pci.init(other.configRead(), qemu_bars, dev.factory()) == null);
}

test "virtio_pci: the notify address is the queue offset times the multiplier" {
    var config = qemuConfig(0x1042);
    var dev = FakeDevice{};
    var pci = Pci.init(config.configRead(), qemu_bars, dev.factory()).?;
    std.mem.writeInt(u16, dev.common[C_QUEUE_NOTIFY_OFF..][0..2], 3, .little);
    pci.selectQueue(1);
    try testing.expect(pci.enableQueue());
    pci.notify(1);
    try testing.expectEqual(@as(?usize, 12), dev.notify_offset);
    try testing.expectEqual(@as(u16, 1), dev.notify_value);
    try testing.expectEqual(@as(u16, 1), std.mem.readInt(u16, dev.common[C_QUEUE_ENABLE..][0..2], .little));
}

test "virtio_pci: a notify offset past the notify region fails the queue" {
    var config = qemuConfig(0x1042);
    var dev = FakeDevice{};
    var pci = Pci.init(config.configRead(), qemu_bars, dev.factory()).?;
    std.mem.writeInt(u16, dev.common[C_QUEUE_NOTIFY_OFF..][0..2], 0x400, .little);
    pci.selectQueue(0);
    try testing.expect(!pci.enableQueue());
}

test "virtio_pci: a reset fails while the status does not read 0" {
    var config = qemuConfig(0x1042);
    var dev = FakeDevice{ .stuck = true };
    var pci = Pci.init(config.configRead(), qemu_bars, dev.factory()).?;
    try testing.expect(!pci.reset());
    dev.stuck = false;
    try testing.expect(pci.reset());
}

test "virtio_pci: modern and transitional ids give the virtio type" {
    try testing.expectEqual(@as(?u16, 2), virtioType(0x1af4, 0x1042));
    try testing.expectEqual(@as(?u16, 16), virtioType(0x1af4, 0x1050));
    try testing.expectEqual(@as(?u16, 2), virtioType(0x1af4, 0x1001));
    try testing.expectEqual(@as(?u16, 1), virtioType(0x1af4, 0x1000));
    try testing.expectEqual(@as(?u16, null), virtioType(0x1af4, 0x1040));
    try testing.expectEqual(@as(?u16, null), virtioType(0x1af4, 0x1006));
    try testing.expectEqual(@as(?u16, null), virtioType(0x1af4, 0x1080));
    try testing.expectEqual(@as(?u16, null), virtioType(0x8086, 0x1042));
}
