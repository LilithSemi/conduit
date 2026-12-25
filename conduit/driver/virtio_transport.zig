//! The virtio transports. A driver programs its device through `Transport`,
//! so one driver source runs on virtio-mmio (version 2) and on modern virtio-pci.

const builtin = @import("builtin");
const Regs = @import("../mmio.zig");

/// The most status reads after a reset. A device that does not read 0 by then
/// is not usable.
const RESET_POLLS = 1000;

pub const Transport = union(enum) {
    mmio: Mmio,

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
