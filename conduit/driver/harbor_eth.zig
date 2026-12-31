//! Harbor Ethernet MAC driver, over an `Mmio`. It polls two descriptor rings
//! in system memory and talks to the PHY through Clause 22 MDIO. It uses no
//! interrupts.
//!
//! The MAC owns a descriptor while OWN is set. It writes the status word
//! before it clears OWN. The MAC removes the FCS from received frames and
//! pads short transmit frames to 60 bytes.

const std = @import("std");
const builtin = @import("builtin");
const Mmio = @import("../mmio.zig");
const match = @import("../match.zig");

pub const matcher = match.Matcher{
    .class = .net,
    .dt_compatible = &.{"harbor,ethernet-1"},
    .driver = "harbor_eth",
};

pub const rx_count = 16;
pub const tx_count = 8;
pub const buf_len = 2048;
/// The largest frame that `send` takes: 1500 bytes of data and the header.
pub const max_frame = 1514;

pub const Desc = extern struct {
    addr_lo: u32,
    addr_hi: u32,
    ctrl: u32,
    status: u32,
};

/// The caller puts this in memory that the MAC can reach, below 4 GiB.
pub const Buffers = struct {
    rx_desc: [rx_count]Desc align(64),
    tx_desc: [tx_count]Desc align(64),
    rx: [rx_count][buf_len]u8 align(64),
    tx: [tx_count][buf_len]u8 align(64),
};

pub const Speed = enum(u2) {
    s10 = 0,
    s100 = 1,
    s1000 = 2,
};

pub const Options = struct {
    clock_hz: u32,
    /// Null makes `init` scan the MDIO bus for the PHY.
    phy_addr: ?u5,
    /// The PHY adds the RGMII clock delays, as for phy-mode "rgmii-id".
    /// Only the RTL8211E has this setting here.
    rgmii_delays: bool = false,
    max_speed: Speed = .s1000,
    mac: [6]u8,
    now_us: *const fn () u64,
};

comptime {
    if (@sizeOf(Desc) != 16) @compileError("a descriptor must be 16 bytes");
    if (!std.math.isPowerOfTwo(rx_count) or !std.math.isPowerOfTwo(tx_count))
        @compileError("ring sizes must be powers of two");
    if (rx_count > 256 or tx_count > 256) @compileError("ring indices are u8");
    if (buf_len > 0xffff or buf_len < max_frame) @compileError("buf_len must fit a frame and the 16 bit length");
}

const ID = 0x000;
const HW_CAPS = 0x004;
const CTRL = 0x008;
const STATUS = 0x00c;
const INT_STATUS = 0x010;
const INT_ENABLE = 0x014;
const MAC_LO = 0x018;
const MAC_HI = 0x01c;
const TX_RING = 0x030;
const RX_RING = 0x050;
const RING_LO = 0x0;
const RING_HI = 0x4;
const RING_SIZE = 0x8;
const RING_TAIL = 0xc;
const RING_HEAD = 0x10;
const MDIO_CTRL = 0x070;
const MDIO_DATA = 0x074;
const MDIO_DIV = 0x078;

const id_value = 0x45544831;

const CAPS_GIGABIT: u32 = 1 << 3;
const CAPS_DESC_LOG2_SHIFT = 12;

const CTRL_TX_EN: u32 = 1 << 0;
const CTRL_RX_EN: u32 = 1 << 1;
const CTRL_SPEED_SHIFT = 4;
const CTRL_FULL_DUPLEX: u32 = 1 << 6;
const CTRL_SOFT_RESET: u32 = 1 << 7;

const STATUS_TX_RUNNING: u32 = 1 << 0;
const STATUS_RX_RUNNING: u32 = 1 << 1;
const STATUS_TX_RING_ERR: u32 = 1 << 2;
const STATUS_RX_RING_ERR: u32 = 1 << 3;
const STATUS_ERRORS: u32 = 0b1111 << 2;
const STATUS_PHY_RESET: u32 = 1 << 12;

const MDIO_PHY_SHIFT = 5;
const MDIO_WRITE: u32 = 1 << 10;
const MDIO_START: u32 = 1 << 12;
const MDIO_BUSY: u32 = 1 << 13;

const DESC_LEN: u32 = 0xffff;
const DESC_SOP: u32 = 1 << 16;
const DESC_EOP: u32 = 1 << 17;
const DESC_OWN: u32 = 1 << 31;
const RXS_ERR: u32 = 0b111 << 22;

const PHY_BMCR = 0;
const PHY_ID1 = 2;
const PHY_ID2 = 3;
const PHY_ANAR = 4;
const PHY_GBCR = 9;
const PHY_SSR = 17;
const PHY_PAGE = 31;
const RTL_EXT_PAGE = 30;
const RTL_DELAY = 28;
const RTL_DELAY_BITS: u16 = 0b111 << 11;
const rtl8211e_id = 0x001c_c915;
const BMCR_AN_RESTART: u16 = 1 << 9;
const BMCR_AN_ENABLE: u16 = 1 << 12;
const ANAR_100: u16 = 0b11 << 7;
const GBCR_1000: u16 = 0b11 << 8;
const SSR_LINK: u16 = 1 << 10;
const SSR_RESOLVED: u16 = 1 << 11;
const SSR_FULL_DUPLEX: u16 = 1 << 13;

const mdio_hz = 5_000_000;
const mdio_timeout_us = 10_000;
const stop_timeout_us = 50_000;
const phy_reset_timeout_us = 100_000;
const eth_header_len = 14;

pub const HarborEth = struct {
    mmio: Mmio,
    opts: Options,
    bufs: *Buffers,
    rx_next: u8,
    tx_next: u8,
    tx_done: u8,
    speed: Speed,
    caps: u32,
    /// The PHY address and ID after `init`.
    phy_addr: u5,
    phy_id: u32,

    pub fn bind(mmio: Mmio, bufs: *Buffers, opts: Options) HarborEth {
        const end = std.math.add(u64, @intFromPtr(bufs), @sizeOf(Buffers)) catch @panic("harbor_eth: buffers out of range");
        if (end > @as(u64, std.math.maxInt(u32)) + 1) @panic("harbor_eth: buffers must be below 4 GiB");
        for (&bufs.rx_desc) |*d| d.* = .{ .addr_lo = 0, .addr_hi = 0, .ctrl = DESC_OWN, .status = 0 };
        for (&bufs.tx_desc) |*d| d.* = .{ .addr_lo = 0, .addr_hi = 0, .ctrl = 0, .status = 0 };
        return .{
            .mmio = mmio,
            .opts = opts,
            .bufs = bufs,
            .rx_next = 0,
            .tx_next = 0,
            .tx_done = 0,
            .speed = .s10,
            .caps = 0,
            .phy_addr = opts.phy_addr orelse 0,
            .phy_id = 0,
        };
    }

    pub fn init(self: *HarborEth) error{ BadId, NoPhy, UnsupportedPhy }!void {
        if (self.mmio.read(u32, ID) != id_value) return error.BadId;
        self.caps = self.mmio.read(u32, HW_CAPS);
        if ((self.caps >> CAPS_DESC_LOG2_SHIFT) & 0xf != 4) return error.BadId;
        // If the DMA does not stop, the ring writes in link reset the rings
        // again when the DMA is idle.
        _ = self.stop();
        // The MAC holds the PHY in reset for a time after a SoC reset.
        if (!self.waitClear(STATUS, STATUS_PHY_RESET, phy_reset_timeout_us)) return error.NoPhy;
        self.mmio.write(u32, MDIO_DIV, mdioDiv(self.opts.clock_hz));

        if (self.opts.phy_addr) |addr| {
            self.phy_addr = addr;
            self.phy_id = try self.readPhyId() orelse return error.NoPhy;
        } else try self.scanPhy();
        if (self.opts.rgmii_delays) {
            if (self.phy_id != rtl8211e_id) return error.UnsupportedPhy;
            try self.setRtlDelays();
        }

        // The PHY must not get a speed that CTRL.SPEED cannot follow.
        const limit = self.maxSpeed();
        const gbcr = self.mdioRead(PHY_GBCR) orelse return error.NoPhy;
        const new_gbcr = if (limit == .s1000) gbcr | GBCR_1000 else gbcr & ~GBCR_1000;
        if (!self.mdioWrite(PHY_GBCR, new_gbcr)) return error.NoPhy;
        const anar = self.mdioRead(PHY_ANAR) orelse return error.NoPhy;
        const new_anar = if (limit != .s10) anar | ANAR_100 else anar & ~ANAR_100;
        if (!self.mdioWrite(PHY_ANAR, new_anar)) return error.NoPhy;
        const bmcr = self.mdioRead(PHY_BMCR) orelse return error.NoPhy;
        if (!self.mdioWrite(PHY_BMCR, bmcr | BMCR_AN_ENABLE | BMCR_AN_RESTART)) return error.NoPhy;
    }

    /// Null when no PHY answers at `phy_addr`.
    fn readPhyId(self: *HarborEth) error{NoPhy}!?u32 {
        const id1 = self.mdioRead(PHY_ID1) orelse return error.NoPhy;
        const id2 = self.mdioRead(PHY_ID2) orelse return error.NoPhy;
        const id = @as(u32, id1) << 16 | id2;
        return if (id == 0 or id == 0xffff_ffff) null else id;
    }

    // Some PHYs also answer at address 0 as a broadcast address, so 0 is
    // the last address to try.
    fn scanPhy(self: *HarborEth) error{NoPhy}!void {
        for (1..33) |i| {
            self.phy_addr = @truncate(i);
            if (try self.readPhyId()) |id| {
                self.phy_id = id;
                return;
            }
        }
        return error.NoPhy;
    }

    // The RTL8211E keeps the delay setting in reg 28 of extension page
    // 0xa4, which is on page 7.
    fn setRtlDelays(self: *HarborEth) error{NoPhy}!void {
        if (!self.mdioWrite(PHY_PAGE, 7)) return error.NoPhy;
        if (!self.mdioWrite(RTL_EXT_PAGE, 0xa4)) return error.NoPhy;
        const delay = self.mdioRead(RTL_DELAY) orelse return error.NoPhy;
        if (!self.mdioWrite(RTL_DELAY, delay | RTL_DELAY_BITS)) return error.NoPhy;
        if (!self.mdioWrite(PHY_PAGE, 0)) return error.NoPhy;
    }

    /// Call link once after init. To link again, call stop, init and link.
    /// It reads PHY reg 17 with the Marvell 88E1111 layout. The RTL8211E
    /// uses the same layout for these bits.
    pub fn link(self: *HarborEth, timeout_us: u64) ?Speed {
        const start_us = self.opts.now_us();
        while (true) {
            if (self.mdioRead(PHY_SSR)) |ssr| {
                if (ssr & SSR_RESOLVED != 0 and ssr & SSR_LINK != 0) {
                    if (std.enums.fromInt(Speed, ssr >> 14)) |phy_speed| {
                        const speed = slower(phy_speed, self.maxSpeed());
                        self.start(speed, ssr & SSR_FULL_DUPLEX != 0);
                        return speed;
                    }
                }
            }
            if (self.opts.now_us() -% start_us >= timeout_us) return null;
        }
    }

    pub fn send(self: *HarborEth, frame: []const u8) bool {
        if (frame.len == 0 or frame.len > max_frame) return false;
        self.reclaimTx();
        const next = (self.tx_next + 1) % tx_count;
        // One slot stays free: TAIL equal to HEAD means an empty ring.
        if (next == self.tx_done) return false;

        const slot = self.tx_next;
        @memcpy(self.bufs.tx[slot][0..frame.len], frame);
        const d: *volatile Desc = &self.bufs.tx_desc[slot];
        d.addr_lo = phys32(&self.bufs.tx[slot]);
        d.addr_hi = 0;
        d.status = 0;
        memFence();
        d.ctrl = DESC_OWN | DESC_SOP | DESC_EOP | @as(u32, @intCast(frame.len));
        cacheFlush();
        readBarrier(&d.ctrl);
        self.tx_next = next;
        self.mmio.write(u32, TX_RING + RING_TAIL, next);
        return true;
    }

    /// The next good frame. Its slot stays held until `release`, so a second
    /// call gives the same frame.
    pub fn recv(self: *HarborEth) ?[]u8 {
        var skipped: usize = 0;
        while (skipped < rx_count) : (skipped += 1) {
            cacheFlush();
            const slot = self.rx_next;
            const d: *volatile Desc = &self.bufs.rx_desc[slot];
            if (d.ctrl & DESC_OWN != 0) return null;
            memFence();
            const status = d.status;
            const len = status & DESC_LEN;
            const whole = status & (DESC_SOP | DESC_EOP) == DESC_SOP | DESC_EOP;
            if (status & RXS_ERR == 0 and whole and len >= eth_header_len and len <= buf_len)
                return self.bufs.rx[slot][0..len];
            self.release();
        }
        return null;
    }

    pub fn release(self: *HarborEth) void {
        const slot = self.rx_next;
        const d: *volatile Desc = &self.bufs.rx_desc[slot];
        if (d.ctrl & DESC_OWN != 0) return;
        self.armRx(slot);
        cacheFlush();
        readBarrier(&d.ctrl);
        // The DMA does not fill the slot at TAIL, so the ring holds
        // rx_count - 1 frames.
        self.mmio.write(u32, RX_RING + RING_TAIL, slot);
        self.rx_next = (slot + 1) % rx_count;
    }

    /// False when the DMA does not stop or SOFT_RESET does not clear in time.
    pub fn stop(self: *HarborEth) bool {
        self.mmio.write(u32, CTRL, 0);
        const idle = self.waitClear(STATUS, STATUS_TX_RUNNING | STATUS_RX_RUNNING, stop_timeout_us);
        self.mmio.write(u32, CTRL, CTRL_SOFT_RESET);
        const reset = self.waitClear(CTRL, CTRL_SOFT_RESET, stop_timeout_us);
        return idle and reset;
    }

    /// A ring error stops that ring. To recover, call stop, init and link.
    pub fn ringError(self: *HarborEth) bool {
        return self.mmio.read(u32, STATUS) & (STATUS_TX_RING_ERR | STATUS_RX_RING_ERR) != 0;
    }

    pub fn mdioRead(self: *HarborEth, reg: u5) ?u16 {
        if (!self.waitClear(MDIO_CTRL, MDIO_BUSY, mdio_timeout_us)) return null;
        self.mmio.write(u32, MDIO_CTRL, self.mdioCmd(reg) | MDIO_START);
        if (!self.waitClear(MDIO_CTRL, MDIO_BUSY, mdio_timeout_us)) return null;
        return @truncate(self.mmio.read(u32, MDIO_DATA));
    }

    pub fn mdioWrite(self: *HarborEth, reg: u5, value: u16) bool {
        if (!self.waitClear(MDIO_CTRL, MDIO_BUSY, mdio_timeout_us)) return false;
        self.mmio.write(u32, MDIO_DATA, value);
        self.mmio.write(u32, MDIO_CTRL, self.mdioCmd(reg) | MDIO_WRITE | MDIO_START);
        return self.waitClear(MDIO_CTRL, MDIO_BUSY, mdio_timeout_us);
    }

    fn mdioCmd(self: *const HarborEth, reg: u5) u32 {
        return @as(u32, reg) | @as(u32, self.phy_addr) << MDIO_PHY_SHIFT;
    }

    fn waitClear(self: *HarborEth, off: usize, mask: u32, timeout_us: u64) bool {
        const start_us = self.opts.now_us();
        while (self.mmio.read(u32, off) & mask != 0) {
            if (self.opts.now_us() -% start_us >= timeout_us) return false;
        }
        return true;
    }

    fn maxSpeed(self: *const HarborEth) Speed {
        const mac_max: Speed = if (self.caps & CAPS_GIGABIT != 0) .s1000 else .s100;
        return slower(self.opts.max_speed, mac_max);
    }

    fn armRx(self: *HarborEth, slot: u8) void {
        const d: *volatile Desc = &self.bufs.rx_desc[slot];
        d.addr_lo = phys32(&self.bufs.rx[slot]);
        d.addr_hi = 0;
        d.status = 0;
        memFence();
        d.ctrl = DESC_OWN | buf_len;
    }

    fn start(self: *HarborEth, speed: Speed, full_duplex: bool) void {
        self.mmio.write(u32, STATUS, STATUS_ERRORS);
        self.mmio.write(u32, INT_STATUS, 0xffff_ffff);
        const m = self.opts.mac;
        self.mmio.write(u32, MAC_LO, std.mem.readInt(u32, m[0..4], .little));
        self.mmio.write(u32, MAC_HI, std.mem.readInt(u16, m[4..6], .little));

        for (0..rx_count) |i| self.armRx(@intCast(i));
        for (&self.bufs.tx_desc) |*d| {
            const v: *volatile Desc = d;
            v.ctrl = 0;
            v.status = 0;
        }
        cacheFlush();
        readBarrier(&self.bufs.rx_desc[rx_count - 1].ctrl);
        self.rx_next = 0;
        self.tx_next = 0;
        self.tx_done = 0;

        self.setRing(TX_RING, &self.bufs.tx_desc, tx_count, 0);
        self.setRing(RX_RING, &self.bufs.rx_desc, rx_count, rx_count - 1);
        self.mmio.write(u32, INT_ENABLE, 0);

        const duplex = if (full_duplex) CTRL_FULL_DUPLEX else 0;
        const speed_bits = @as(u32, @backingInt(speed)) << CTRL_SPEED_SHIFT;
        self.mmio.write(u32, CTRL, CTRL_TX_EN | CTRL_RX_EN | duplex | speed_bits);
        self.speed = speed;
    }

    // A ring register write resets the ring and clears TAIL, so TAIL
    // goes last.
    fn setRing(self: *HarborEth, base: usize, ring: *const anyopaque, comptime count: u32, tail: u32) void {
        self.mmio.write(u32, base + RING_LO, phys32(ring));
        self.mmio.write(u32, base + RING_HI, 0);
        self.mmio.write(u32, base + RING_SIZE, std.math.log2_int(u32, count));
        self.mmio.write(u32, base + RING_TAIL, tail);
    }

    fn reclaimTx(self: *HarborEth) void {
        cacheFlush();
        while (self.tx_done != self.tx_next) {
            const d: *volatile Desc = &self.bufs.tx_desc[self.tx_done];
            if (d.ctrl & DESC_OWN != 0) return;
            self.tx_done = (self.tx_done + 1) % tx_count;
        }
    }
};

pub fn bind(mmio: Mmio, bufs: *Buffers, opts: Options) HarborEth {
    return HarborEth.bind(mmio, bufs, opts);
}

fn mdioDiv(clock_hz: u32) u32 {
    const div = std.math.divCeil(u32, clock_hz, mdio_hz) catch unreachable;
    return div -| 1;
}

fn slower(a: Speed, b: Speed) Speed {
    return if (@backingInt(a) < @backingInt(b)) a else b;
}

// On River a fence.i writes back and drops the whole data cache, so the MAC
// and the CPU see the same memory.
fn cacheFlush() void {
    switch (builtin.target.cpu.arch) {
        .riscv64, .riscv32 => asm volatile ("fence.i" ::: .{ .memory = true }),
        else => asm volatile ("" ::: .{ .memory = true }),
    }
}

fn memFence() void {
    switch (builtin.target.cpu.arch) {
        .riscv64, .riscv32 => asm volatile ("fence rw, rw" ::: .{ .memory = true }),
        else => asm volatile ("" ::: .{ .memory = true }),
    }
}

// A DRAM write ack comes before the data is in the array. A read of the
// same location completes only after the write lands, so the MAC never sees
// TAIL before the descriptor.
fn readBarrier(addr: *const volatile u32) void {
    _ = addr.*;
}

// `bind` checks that all of `Buffers` is below 4 GiB.
fn phys32(ptr: *const anyopaque) u32 {
    return @intCast(@intFromPtr(ptr));
}

// A model of the MAC and an 88E1111 PHY behind a fake `Mmio`. It walks the
// real descriptors in host memory.
const FakeMac = struct {
    const Ring = struct { lo: u32 = 0, size: u32 = 0, tail: u32 = 0, head: u32 = 0 };

    id: u32 = id_value,
    caps: u32 = CAPS_GIGABIT | 4 << CAPS_DESC_LOG2_SHIFT,
    ring_err: u32 = 0,
    dma_stuck: bool = false,
    ctrl: u32 = 0,
    ctrl_log: [8]u32 = @splat(0),
    ctrl_writes: usize = 0,
    status_cleared: u32 = 0,
    int_status_cleared: u32 = 0,
    int_enable: u32 = 0xff,
    mac_lo: u32 = 0,
    mac_hi: u32 = 0,
    tx: Ring = .{},
    rx: Ring = .{},
    mdio_ctrl: u32 = 0,
    mdio_data: u32 = 0,
    mdio_div: u32 = 0,
    mdio_busy_left: u32 = 0,
    mdio_stuck: bool = false,
    /// STATUS shows the PHY reset hold for this many reads.
    phy_reset_reads: u32 = 0,
    phy_addr: u5 = 7,
    phy: [32]u16 = phy_default,
    /// Reg 28 of RTL8211E extension page 0xa4.
    rtl_delay: u16 = 0,
    bmcr_written: u16 = 0,
    tx_frames: usize = 0,
    tx_last: [buf_len]u8 = @splat(0),
    tx_last_len: u32 = 0,
    tx_last_ctrl: u32 = 0,

    const phy_default = blk: {
        var regs: [32]u16 = @splat(0);
        regs[PHY_BMCR] = 0x1140;
        regs[1] = 0x7949;
        regs[PHY_ID1] = 0x0141;
        regs[PHY_ID2] = 0x0cc2;
        regs[PHY_ANAR] = 0x01e1;
        regs[PHY_GBCR] = 0x0300;
        regs[PHY_SSR] = 2 << 14 | SSR_FULL_DUPLEX | SSR_RESOLVED | SSR_LINK;
        break :blk regs;
    };

    const RingReg = struct { ring: *Ring, reg: usize };

    fn ringReg(self: *FakeMac, off: usize) ?RingReg {
        if (off >= TX_RING and off <= TX_RING + RING_HEAD) return .{ .ring = &self.tx, .reg = off - TX_RING };
        if (off >= RX_RING and off <= RX_RING + RING_HEAD) return .{ .ring = &self.rx, .reg = off - RX_RING };
        return null;
    }

    fn readFn(ctx: ?*anyopaque, off: usize, width: Mmio.Width) u64 {
        _ = width;
        const self: *FakeMac = @ptrCast(@alignCast(ctx));
        if (self.ringReg(off)) |rr| return switch (rr.reg) {
            RING_LO => rr.ring.lo,
            RING_SIZE => rr.ring.size,
            RING_TAIL => rr.ring.tail,
            RING_HEAD => rr.ring.head,
            else => 0,
        };
        return switch (off) {
            ID => self.id,
            HW_CAPS => self.caps,
            CTRL => self.ctrl,
            STATUS => blk: {
                const running = if (self.dma_stuck) STATUS_TX_RUNNING else self.ctrl & (STATUS_TX_RUNNING | STATUS_RX_RUNNING);
                const hold: u32 = if (self.phy_reset_reads > 0) STATUS_PHY_RESET else 0;
                if (self.phy_reset_reads > 0 and self.phy_reset_reads != std.math.maxInt(u32)) self.phy_reset_reads -= 1;
                break :blk running | self.ring_err | hold;
            },
            INT_ENABLE => self.int_enable,
            MAC_LO => self.mac_lo,
            MAC_HI => self.mac_hi,
            MDIO_CTRL => blk: {
                if (self.mdio_stuck) break :blk self.mdio_ctrl | MDIO_BUSY;
                if (self.mdio_busy_left > 0) {
                    self.mdio_busy_left -= 1;
                    break :blk self.mdio_ctrl | MDIO_BUSY;
                }
                break :blk self.mdio_ctrl;
            },
            MDIO_DATA => self.mdio_data,
            MDIO_DIV => self.mdio_div,
            else => 0,
        };
    }

    fn writeFn(ctx: ?*anyopaque, off: usize, width: Mmio.Width, val: u64) void {
        _ = width;
        const self: *FakeMac = @ptrCast(@alignCast(ctx));
        const v: u32 = @truncate(val);
        if (self.ringReg(off)) |rr| {
            const r = rr.ring;
            switch (rr.reg) {
                RING_TAIL => r.tail = v,
                RING_LO, RING_HI, RING_SIZE => {
                    // The MAC resets the ring on these writes.
                    r.tail = 0;
                    r.head = 0;
                    if (rr.reg == RING_LO) r.lo = v;
                    if (rr.reg == RING_SIZE) r.size = v;
                },
                else => {},
            }
            return;
        }
        switch (off) {
            CTRL => {
                if (self.ctrl_writes < self.ctrl_log.len) self.ctrl_log[self.ctrl_writes] = v;
                self.ctrl_writes += 1;
                self.ctrl = if (v & CTRL_SOFT_RESET != 0) 0 else v;
            },
            STATUS => {
                self.status_cleared = v;
                self.ring_err &= ~v;
            },
            INT_STATUS => self.int_status_cleared = v,
            INT_ENABLE => self.int_enable = v,
            MAC_LO => self.mac_lo = v,
            MAC_HI => self.mac_hi = v,
            MDIO_DATA => self.mdio_data = v,
            MDIO_DIV => self.mdio_div = v,
            MDIO_CTRL => self.mdioCmd(v),
            else => {},
        }
    }

    fn mdioCmd(self: *FakeMac, v: u32) void {
        self.mdio_ctrl = v & ~MDIO_START;
        if (v & MDIO_START == 0) return;
        self.mdio_busy_left = 2;
        const reg: u5 = @truncate(v);
        const phy: u5 = @truncate(v >> MDIO_PHY_SHIFT);
        if (v & MDIO_WRITE != 0) {
            if (phy != self.phy_addr) return;
            const value: u16 = @truncate(self.mdio_data);
            if (reg == RTL_DELAY and self.rtlExtPage()) {
                self.rtl_delay = value;
            } else if (reg == PHY_BMCR) {
                self.bmcr_written = value;
                self.phy[reg] = value & ~BMCR_AN_RESTART;
            } else self.phy[reg] = value;
        } else if (phy != self.phy_addr) {
            self.mdio_data = 0xffff;
        } else {
            self.mdio_data = if (reg == RTL_DELAY and self.rtlExtPage()) self.rtl_delay else self.phy[reg];
        }
    }

    fn rtlExtPage(self: *const FakeMac) bool {
        return self.phy[PHY_PAGE] == 7 and self.phy[RTL_EXT_PAGE] == 0xa4;
    }

    fn rtl8211e(addr: u5) FakeMac {
        var fake = FakeMac{ .phy_addr = addr, .rtl_delay = 0x0123 };
        fake.phy[PHY_ID1] = rtl8211e_id >> 16;
        fake.phy[PHY_ID2] = rtl8211e_id & 0xffff;
        return fake;
    }

    fn desc(r: *const Ring, slot: u32) *volatile Desc {
        return @ptrFromInt(r.lo + slot * @sizeOf(Desc));
    }

    // Puts one frame in the RX slot at HEAD. As in the RTL, the frame is
    // missed when HEAD equals TAIL or the slot at HEAD has OWN clear.
    fn deliver(self: *FakeMac, data: []const u8, err: u3) bool {
        if (self.rx.head == self.rx.tail) return false;
        const d = desc(&self.rx, self.rx.head);
        if (d.ctrl & DESC_OWN == 0) return false;
        const buf: [*]u8 = @ptrFromInt(d.addr_lo);
        @memcpy(buf[0..data.len], data);
        d.status = @as(u32, @intCast(data.len)) | DESC_SOP | DESC_EOP | @as(u32, err) << 22;
        d.ctrl &= ~DESC_OWN;
        self.rx.head = (self.rx.head + 1) % (@as(u32, 1) << @intCast(self.rx.size));
        return true;
    }

    // Sends up to `max` frames from HEAD towards TAIL.
    fn step(self: *FakeMac, max: usize) void {
        var n: usize = 0;
        while (n < max and self.tx.head != self.tx.tail) : (n += 1) {
            const d = desc(&self.tx, self.tx.head);
            if (d.ctrl & DESC_OWN == 0) return;
            const len = d.ctrl & DESC_LEN;
            const buf: [*]const u8 = @ptrFromInt(d.addr_lo);
            @memcpy(self.tx_last[0..len], buf[0..len]);
            self.tx_last_len = len;
            self.tx_last_ctrl = d.ctrl;
            self.tx_frames += 1;
            d.status = 1;
            d.ctrl &= ~DESC_OWN;
            self.tx.head = (self.tx.head + 1) % (@as(u32, 1) << @intCast(self.tx.size));
        }
    }

    fn mmio(self: *FakeMac) Mmio {
        return .{ .ctx = self, .base = 0, .read_fn = readFn, .write_fn = writeFn };
    }
};

var test_clock_us: u64 = 0;

fn testNow() u64 {
    test_clock_us += 1;
    return test_clock_us;
}

const test_opts = Options{
    .clock_hz = 75_000_000,
    .phy_addr = 7,
    .mac = .{ 0x02, 0x00, 0x5e, 0x12, 0x34, 0x56 },
    .now_us = testNow,
};

// The MAC reaches only 32 bit addresses. A 64 bit test host puts the
// buffers high, so map them at a fixed low address. harbor_sdio's tests
// use 0x3000_0000 in the same process.
var low_buffers: ?*Buffers = null;

fn lowBuffers() ?*Buffers {
    if (low_buffers) |p| return p;
    if (builtin.os.tag != .linux) return null;
    const size = (@sizeOf(Buffers) + 0xffff) & ~@as(usize, 0xffff);
    const mem = std.posix.mmap(
        @ptrFromInt(0x3800_0000),
        size,
        .{ .READ = true, .WRITE = true },
        .{ .TYPE = .PRIVATE, .ANONYMOUS = true, .FIXED_NOREPLACE = true },
        -1,
        0,
    ) catch return null;
    if (@intFromPtr(mem.ptr) + size > @as(u64, std.math.maxInt(u32)) + 1) {
        std.posix.munmap(mem);
        return null;
    }
    low_buffers = @ptrCast(@alignCast(mem.ptr));
    return low_buffers;
}

fn testEth(fake: *FakeMac, opts: Options) !HarborEth {
    const bufs = lowBuffers() orelse return error.SkipZigTest;
    test_clock_us = 0;
    return bind(fake.mmio(), bufs, opts);
}

fn linkedEth(fake: *FakeMac) !HarborEth {
    var eth = try testEth(fake, test_opts);
    try eth.init();
    try std.testing.expectEqual(Speed.s1000, eth.link(1000).?);
    return eth;
}

fn testFrame(tag: u8, len: usize) [buf_len]u8 {
    var f: [buf_len]u8 = @splat(0);
    for (f[0..len], 0..) |*b, i| b.* = tag +% @as(u8, @truncate(i));
    return f;
}

test "harbor_eth init with a wrong id gives BadId" {
    var fake = FakeMac{ .id = 0x12345678 };
    var eth = try testEth(&fake, test_opts);
    try std.testing.expectError(error.BadId, eth.init());
    try std.testing.expectEqual(@as(usize, 0), fake.ctrl_writes);
}

test "harbor_eth init with descriptors other than 16 bytes gives BadId" {
    var fake = FakeMac{ .caps = CAPS_GIGABIT | 5 << CAPS_DESC_LOG2_SHIFT };
    var eth = try testEth(&fake, test_opts);
    try std.testing.expectError(error.BadId, eth.init());
}

test "harbor_eth init waits for the phy reset hold before mdio" {
    var fake = FakeMac{ .phy_reset_reads = 20 };
    var eth = try testEth(&fake, test_opts);
    try eth.init();
    try std.testing.expectEqual(@as(u32, 0), fake.phy_reset_reads);
}

test "harbor_eth init gives NoPhy and no mdio when the phy reset does not end" {
    var fake = FakeMac{ .phy_reset_reads = std.math.maxInt(u32) };
    var eth = try testEth(&fake, test_opts);
    try std.testing.expectError(error.NoPhy, eth.init());
    try std.testing.expectEqual(@as(u32, 0), fake.mdio_ctrl);
}

test "harbor_eth init without a phy gives NoPhy" {
    var absent = FakeMac{ .phy_addr = 3 };
    var eth = try testEth(&absent, test_opts);
    try std.testing.expectError(error.NoPhy, eth.init());

    var zero = FakeMac{};
    zero.phy[PHY_ID1] = 0;
    zero.phy[PHY_ID2] = 0;
    eth = try testEth(&zero, test_opts);
    try std.testing.expectError(error.NoPhy, eth.init());

    var stuck = FakeMac{ .mdio_stuck = true };
    eth = try testEth(&stuck, test_opts);
    try std.testing.expectError(error.NoPhy, eth.init());
}

test "harbor_eth init with no phy address finds the phy on the bus" {
    var opts = test_opts;
    opts.phy_addr = null;
    for ([_]u5{ 1, 3, 31, 0 }) |addr| {
        var fake = FakeMac{ .phy_addr = addr };
        var eth = try testEth(&fake, opts);
        try eth.init();
        try std.testing.expectEqual(addr, eth.phy_addr);
        try std.testing.expectEqual(@as(u32, 0x0141_0cc2), eth.phy_id);
        try std.testing.expectEqual(BMCR_AN_ENABLE | BMCR_AN_RESTART, fake.bmcr_written & (BMCR_AN_ENABLE | BMCR_AN_RESTART));
    }

    var stuck = FakeMac{ .mdio_stuck = true };
    var eth = try testEth(&stuck, opts);
    try std.testing.expectError(error.NoPhy, eth.init());
}

test "harbor_eth init with no phy address and no phy gives NoPhy" {
    var fake = FakeMac{};
    fake.phy[PHY_ID1] = 0xffff;
    fake.phy[PHY_ID2] = 0xffff;
    var opts = test_opts;
    opts.phy_addr = null;
    var eth = try testEth(&fake, opts);
    try std.testing.expectError(error.NoPhy, eth.init());
    try std.testing.expectEqual(@as(u16, 0), fake.bmcr_written);
}

test "harbor_eth init sets the rgmii delays of an rtl8211e and goes back to page 0" {
    var fake = FakeMac.rtl8211e(1);
    var opts = test_opts;
    opts.phy_addr = null;
    opts.rgmii_delays = true;
    var eth = try testEth(&fake, opts);
    try eth.init();
    try std.testing.expectEqual(@as(u5, 1), eth.phy_addr);
    try std.testing.expectEqual(@as(u16, 0x0123 | 0b111 << 11), fake.rtl_delay);
    try std.testing.expectEqual(@as(u16, 0), fake.phy[PHY_PAGE]);
    try std.testing.expectEqual(Speed.s1000, eth.link(1000).?);
}

test "harbor_eth init leaves the delays when rgmii_delays is false" {
    var fake = FakeMac.rtl8211e(7);
    var eth = try testEth(&fake, test_opts);
    try eth.init();
    try std.testing.expectEqual(@as(u16, 0x0123), fake.rtl_delay);
    try std.testing.expectEqual(@as(u16, 0), fake.phy[PHY_PAGE]);
}

test "harbor_eth init with rgmii_delays and a phy other than the rtl8211e gives UnsupportedPhy" {
    var fake = FakeMac{};
    var opts = test_opts;
    opts.rgmii_delays = true;
    var eth = try testEth(&fake, opts);
    try std.testing.expectError(error.UnsupportedPhy, eth.init());
    try std.testing.expectEqual(@as(u16, 0), fake.bmcr_written);
}

test "harbor_eth init sets mdio div 14 for 75 mhz and restarts auto-negotiation" {
    var fake = FakeMac{};
    var eth = try testEth(&fake, test_opts);
    try eth.init();
    try std.testing.expectEqual(@as(u32, 14), fake.mdio_div);
    try std.testing.expectEqual(BMCR_AN_ENABLE | BMCR_AN_RESTART, fake.bmcr_written & (BMCR_AN_ENABLE | BMCR_AN_RESTART));
    try std.testing.expectEqual(@as(u16, 0x0300), fake.phy[PHY_GBCR]);
    try std.testing.expectEqual(@as(u32, 0), mdioDiv(0));
    try std.testing.expectEqual(@as(u32, 0), mdioDiv(5_000_000));
    try std.testing.expectEqual(@as(u32, 1), mdioDiv(5_000_001));
}

test "harbor_eth link at 1000 full sets ctrl 0x63 and starts the rings" {
    var fake = FakeMac{};
    const eth = try linkedEth(&fake);
    try std.testing.expectEqual(@as(u32, 0x63), fake.ctrl);
    try std.testing.expectEqual(Speed.s1000, eth.speed);
    try std.testing.expectEqual(@as(u32, 0x125e0002), fake.mac_lo);
    try std.testing.expectEqual(@as(u32, 0x5634), fake.mac_hi);
    try std.testing.expectEqual(STATUS_ERRORS, fake.status_cleared);
    try std.testing.expectEqual(@as(u32, 0xffff_ffff), fake.int_status_cleared);
    try std.testing.expectEqual(@as(u32, 0), fake.int_enable);
    try std.testing.expectEqual(phys32(&eth.bufs.tx_desc), fake.tx.lo);
    try std.testing.expectEqual(@as(u32, 3), fake.tx.size);
    try std.testing.expectEqual(@as(u32, 0), fake.tx.tail);
    try std.testing.expectEqual(phys32(&eth.bufs.rx_desc), fake.rx.lo);
    try std.testing.expectEqual(@as(u32, 4), fake.rx.size);
    try std.testing.expectEqual(@as(u32, rx_count - 1), fake.rx.tail);
    for (eth.bufs.rx_desc, 0..) |d, i| {
        try std.testing.expectEqual(DESC_OWN | buf_len, d.ctrl);
        try std.testing.expectEqual(phys32(&eth.bufs.rx[i]), d.addr_lo);
    }
}

test "harbor_eth link at 100 half clears full duplex" {
    var fake = FakeMac{};
    fake.phy[PHY_SSR] = 1 << 14 | SSR_RESOLVED | SSR_LINK;
    var eth = try testEth(&fake, test_opts);
    try eth.init();
    try std.testing.expectEqual(Speed.s100, eth.link(1000).?);
    try std.testing.expectEqual(CTRL_TX_EN | CTRL_RX_EN | 1 << CTRL_SPEED_SHIFT, fake.ctrl);
}

test "harbor_eth caps the speed by max_speed and by the gigabit cap" {
    var capped = FakeMac{};
    var opts = test_opts;
    opts.max_speed = .s100;
    var eth = try testEth(&capped, opts);
    try eth.init();
    try std.testing.expectEqual(@as(u16, 0), capped.phy[PHY_GBCR] & GBCR_1000);
    try std.testing.expectEqual(ANAR_100, capped.phy[PHY_ANAR] & ANAR_100);
    try std.testing.expectEqual(Speed.s100, eth.link(1000).?);
    try std.testing.expectEqual(@as(u32, 0x53), capped.ctrl);

    var no_gigabit = FakeMac{ .caps = 4 << CAPS_DESC_LOG2_SHIFT };
    eth = try testEth(&no_gigabit, test_opts);
    try eth.init();
    try std.testing.expectEqual(@as(u16, 0), no_gigabit.phy[PHY_GBCR] & GBCR_1000);
    try std.testing.expectEqual(Speed.s100, eth.link(1000).?);

    var slow = FakeMac{};
    opts.max_speed = .s10;
    eth = try testEth(&slow, opts);
    try eth.init();
    try std.testing.expectEqual(@as(u16, 0), slow.phy[PHY_ANAR] & ANAR_100);
    try std.testing.expectEqual(Speed.s10, eth.link(1000).?);
    try std.testing.expectEqual(@as(u32, 0x43), slow.ctrl);
}

test "harbor_eth link gives null when the phy does not resolve in time" {
    var fake = FakeMac{};
    fake.phy[PHY_SSR] = 2 << 14 | SSR_FULL_DUPLEX | SSR_LINK;
    var eth = try testEth(&fake, test_opts);
    try eth.init();
    const before = test_clock_us;
    try std.testing.expect(eth.link(500) == null);
    try std.testing.expect(test_clock_us - before >= 500);
    try std.testing.expectEqual(@as(u32, 0), fake.ctrl);
}

test "harbor_eth recv gives frames in order and release re-arms each slot" {
    var fake = FakeMac{};
    var eth = try linkedEth(&fake);
    try std.testing.expect(eth.recv() == null);

    for (0..3) |i| {
        const f = testFrame(@intCast(i * 16), 60 + i);
        try std.testing.expect(fake.deliver(f[0 .. 60 + i], 0));
    }
    for (0..3) |i| {
        const got = eth.recv().?;
        const want = testFrame(@intCast(i * 16), 60 + i);
        try std.testing.expectEqualSlices(u8, want[0 .. 60 + i], got);
        try std.testing.expectEqual(got.ptr, eth.recv().?.ptr);
        eth.release();
        try std.testing.expectEqual(@as(u32, @intCast(i)), fake.rx.tail);
        try std.testing.expectEqual(DESC_OWN | buf_len, eth.bufs.rx_desc[i].ctrl);
        try std.testing.expectEqual(@as(u32, 0), eth.bufs.rx_desc[i].status);
    }
    try std.testing.expect(eth.recv() == null);
}

test "harbor_eth rx holds 15 frames and wraps over 15 and 3 frames" {
    var fake = FakeMac{};
    var eth = try linkedEth(&fake);
    for (0..rx_count - 1) |i| {
        const f = testFrame(@intCast(i), 64);
        try std.testing.expect(fake.deliver(f[0..64], 0));
    }
    const extra = testFrame(0xaa, 64);
    try std.testing.expect(!fake.deliver(extra[0..64], 0));
    for (0..rx_count - 1) |i| {
        try std.testing.expectEqual(@as(u8, @intCast(i)), eth.recv().?[0]);
        eth.release();
    }
    try std.testing.expect(eth.recv() == null);
    try std.testing.expectEqual(@as(u32, rx_count - 2), fake.rx.tail);
    for (0..3) |i| {
        const f = testFrame(@intCast(0x80 + i), 100);
        try std.testing.expect(fake.deliver(f[0..100], 0));
    }
    for (0..3) |i| {
        const slot = (rx_count - 1 + i) % rx_count;
        const got = eth.recv().?;
        try std.testing.expectEqual(@as(usize, 100), got.len);
        try std.testing.expectEqual(@as(u8, @intCast(0x80 + i)), got[0]);
        try std.testing.expectEqual(@intFromPtr(&eth.bufs.rx[slot]), @intFromPtr(got.ptr));
        eth.release();
        try std.testing.expectEqual(@as(u32, @intCast(slot)), fake.rx.tail);
    }
}

test "harbor_eth rx puts a frame in slot 15 after one release" {
    var fake = FakeMac{};
    var eth = try linkedEth(&fake);
    for (0..rx_count - 1) |i| {
        const f = testFrame(@intCast(i), 64);
        try std.testing.expect(fake.deliver(f[0..64], 0));
    }
    try std.testing.expectEqual(@as(u8, 0), eth.recv().?[0]);
    eth.release();
    try std.testing.expectEqual(@as(u32, 0), fake.rx.tail);

    const late = testFrame(0xc0, 80);
    try std.testing.expect(fake.deliver(late[0..80], 0));
    try std.testing.expectEqual(@as(u32, 0), eth.bufs.rx_desc[rx_count - 1].ctrl & DESC_OWN);
    try std.testing.expect(!fake.deliver(late[0..80], 0));
    for (1..rx_count - 1) |i| {
        try std.testing.expectEqual(@as(u8, @intCast(i)), eth.recv().?[0]);
        eth.release();
    }
    const got = eth.recv().?;
    try std.testing.expectEqual(@as(u8, 0xc0), got[0]);
    try std.testing.expectEqual(@intFromPtr(&eth.bufs.rx[rx_count - 1]), @intFromPtr(got.ptr));
}

test "harbor_eth ringError reports a ring error until the next start" {
    var fake = FakeMac{};
    var eth = try linkedEth(&fake);
    try std.testing.expect(!eth.ringError());
    fake.ring_err = STATUS_TX_RING_ERR;
    try std.testing.expect(eth.ringError());
    fake.ring_err = STATUS_RX_RING_ERR;
    try std.testing.expect(eth.ringError());

    try std.testing.expect(eth.stop());
    try eth.init();
    try std.testing.expectEqual(Speed.s1000, eth.link(1000).?);
    try std.testing.expect(!eth.ringError());
}

test "harbor_eth recv skips a frame with an rx error" {
    var fake = FakeMac{};
    var eth = try linkedEth(&fake);
    const bad = testFrame(0x10, 64);
    const good = testFrame(0x20, 64);
    try std.testing.expect(fake.deliver(bad[0..64], 1));
    try std.testing.expect(fake.deliver(good[0..64], 0));
    const got = eth.recv().?;
    try std.testing.expectEqual(@as(u8, 0x20), got[0]);
    try std.testing.expectEqual(@as(u32, 0), fake.rx.tail);
    try std.testing.expectEqual(DESC_OWN | buf_len, eth.bufs.rx_desc[0].ctrl);
}

test "harbor_eth tx holds 7 frames and reuses slots the mac gives back" {
    var fake = FakeMac{};
    var eth = try linkedEth(&fake);
    const f = testFrame(0x40, 1514);
    for (0..tx_count - 1) |i| {
        try std.testing.expect(eth.send(f[0 .. 60 + i]));
        try std.testing.expectEqual(@as(u32, @intCast(i + 1)), fake.tx.tail);
    }
    try std.testing.expect(!eth.send(f[0..60]));
    try std.testing.expectEqual(@as(u32, 7), fake.tx.tail);

    fake.step(2);
    try std.testing.expectEqual(@as(usize, 2), fake.tx_frames);
    try std.testing.expectEqual(@as(u32, 61), fake.tx_last_len);
    try std.testing.expectEqual(DESC_OWN | DESC_SOP | DESC_EOP | 61, fake.tx_last_ctrl);
    try std.testing.expectEqualSlices(u8, f[0..61], fake.tx_last[0..61]);

    try std.testing.expect(eth.send(f[0..1514]));
    try std.testing.expectEqual(@as(u32, 0), fake.tx.tail);
    try std.testing.expect(eth.send(f[0..70]));
    try std.testing.expectEqual(@as(u32, 1), fake.tx.tail);
    try std.testing.expect(!eth.send(f[0..60]));
}

test "harbor_eth send rejects an empty frame and a frame over 1514 bytes" {
    var fake = FakeMac{};
    var eth = try linkedEth(&fake);
    const f = testFrame(0, buf_len);
    try std.testing.expect(!eth.send(f[0..0]));
    try std.testing.expect(!eth.send(f[0..1515]));
    try std.testing.expectEqual(@as(u32, 0), fake.tx.tail);
}

test "harbor_eth stop clears ctrl and then sets soft reset" {
    var fake = FakeMac{};
    var eth = try linkedEth(&fake);
    const first = fake.ctrl_writes;
    try std.testing.expect(eth.stop());
    try std.testing.expectEqual(first + 2, fake.ctrl_writes);
    try std.testing.expectEqual(@as(u32, 0), fake.ctrl_log[first]);
    try std.testing.expectEqual(CTRL_SOFT_RESET, fake.ctrl_log[first + 1]);
    try std.testing.expectEqual(@as(u32, 0), fake.ctrl);
}

test "harbor_eth stop gives false when the dma does not stop in time" {
    var fake = FakeMac{};
    var eth = try linkedEth(&fake);
    fake.dma_stuck = true;
    const before = test_clock_us;
    try std.testing.expect(!eth.stop());
    try std.testing.expect(test_clock_us - before >= stop_timeout_us);
    try std.testing.expectEqual(CTRL_SOFT_RESET, fake.ctrl_log[fake.ctrl_writes - 1]);
}

test "harbor_eth init advertises the speeds that the cap allows" {
    var fake = FakeMac{};
    fake.phy[PHY_GBCR] = 0;
    fake.phy[PHY_ANAR] = 0x0061;
    var eth = try testEth(&fake, test_opts);
    try eth.init();
    try std.testing.expectEqual(GBCR_1000, fake.phy[PHY_GBCR]);
    try std.testing.expectEqual(@as(u16, 0x01e1), fake.phy[PHY_ANAR]);
}
