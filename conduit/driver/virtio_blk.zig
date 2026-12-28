//! virtio-blk over a virtio `Transport` (virtio-mmio or modern virtio-pci). It
//! implements the `Block` contract. Ported from Weir's virtio/blk.zig: feature
//! handshake, one split virtqueue, polled completion. It is instance-based, so
//! the virtqueue lives in the struct. Discovery finds the device. The driver
//! does not scan a fixed address window.
//!
//! IMPORTANT: the device DMAs into this struct's embedded virtqueue. So the
//! struct must live at a stable address before you program the queue. The API
//! has two steps for this reason. `bind` fills fields only. `start` performs the
//! handshake and programs the queue against the final `*Virtio`. Call `start`
//! once the value is in its permanent home. DMA uses `@intFromPtr`
//! (identity-mapped, as in Weir's M-mode boot). A paged host must place the
//! struct and read buffers in DMA-coherent memory.

const Mmio = @import("../mmio.zig");
const Block = @import("../device/block.zig");
const match = @import("../match.zig");
const virtio_transport = @import("virtio_transport.zig");

pub const Transport = virtio_transport.Transport;

pub const Options = struct {
    /// A clock in microseconds. With it, a request that the device does not
    /// use in 1 s fails, and the driver stops. With no clock, the wait has no limit.
    now_us: ?*const fn () u64 = null,
};

pub const matcher = match.Matcher{
    .class = .block,
    .dt_compatible = &.{"virtio,mmio"},
    .driver = "virtio_blk",
};

const DEVICE_ID_BLOCK: u32 = 2;

const S_ACKNOWLEDGE: u8 = 1;
const S_DRIVER: u8 = 2;
const S_DRIVER_OK: u8 = 4;
const S_FEATURES_OK: u8 = 8;

const F_VERSION_1_HI: u32 = 1; // VIRTIO_F_VERSION_1 = bit 32

const QSIZE = 8;
const VIRTQ_DESC_F_NEXT: u16 = 1;
const VIRTQ_DESC_F_WRITE: u16 = 2;
const VIRTIO_BLK_T_IN: u32 = 0; // read
const VIRTIO_BLK_T_OUT: u32 = 1; // write
const F_RO: u32 = 1 << 5; // VIRTIO_BLK_F_RO
const CHUNK: u32 = 128; // max sectors per request

const Desc = extern struct { addr: u64, len: u32, flags: u16, next: u16 };
const Avail = extern struct { flags: u16, idx: u16, ring: [QSIZE]u16, used_event: u16 };
const UsedElem = extern struct { id: u32, len: u32 };
const Used = extern struct { flags: u16, idx: u16, ring: [QSIZE]UsedElem, avail_event: u16 };
const ReqHdr = extern struct { type: u32, reserved: u32, sector: u64 };

pub const Virtio = struct {
    transport: Transport,
    present: bool = false,
    last_used: u16 = 0,
    now_us: ?*const fn () u64 = null,
    /// A request timed out. Every later request fails at once.
    failed: bool = false,
    /// The device offers VIRTIO_BLK_F_RO, so it refuses writes.
    read_only: bool = false,

    desc: [QSIZE]Desc align(16) = undefined,
    avail: Avail align(16) = undefined,
    used: Used align(16) = undefined,
    req_hdr: ReqHdr align(16) = undefined,
    req_status: u8 align(16) = undefined,

    /// Run the virtio handshake and program the queue. Returns true if a
    /// modern block device is ready. Call it on the struct's final address.
    pub fn start(self: *Virtio) bool {
        const t = &self.transport;
        const id = t.deviceType() orelse return false;
        if (id != DEVICE_ID_BLOCK) return false;
        if (!t.reset()) return false;

        var status: u8 = S_ACKNOWLEDGE;
        t.setStatus(status);
        status |= S_DRIVER;
        t.setStatus(status);

        self.read_only = t.deviceFeatures(0) & F_RO != 0;
        // Accept exactly VIRTIO_F_VERSION_1. Decline device-specific features.
        t.driverFeatures(1, F_VERSION_1_HI);
        t.driverFeatures(0, 0);

        status |= S_FEATURES_OK;
        t.setStatus(status);
        if (t.status() & S_FEATURES_OK == 0) return false;

        t.selectQueue(0);
        if (t.queueMax() < QSIZE) return false;
        t.setQueueSize(QSIZE);

        self.avail = .{ .flags = 0, .idx = 0, .ring = @splat(0), .used_event = 0 };
        self.used = .{ .flags = 0, .idx = 0, .ring = @splat(.{ .id = 0, .len = 0 }), .avail_event = 0 };
        self.last_used = 0;

        t.setQueueAddrs(@intFromPtr(&self.desc), @intFromPtr(&self.avail), @intFromPtr(&self.used));
        if (!t.enableQueue()) return false;

        status |= S_DRIVER_OK;
        t.setStatus(status);
        self.present = true;
        return true;
    }

    /// Disk capacity in 512-byte sectors.
    pub fn capacity(self: *Virtio) u64 {
        const lo = self.transport.config(u32, 0);
        const hi = self.transport.config(u32, 4);
        return @as(u64, lo) | (@as(u64, hi) << 32);
    }

    /// One request. For a read the device writes `buf`, for a write it reads it.
    fn request(self: *Virtio, kind: u32, start_sector: u64, count: u32, buf: usize) bool {
        self.req_hdr = .{ .type = kind, .reserved = 0, .sector = start_sector };
        self.req_status = 0xff;

        const data_flags: u16 = if (kind == VIRTIO_BLK_T_IN) VIRTQ_DESC_F_NEXT | VIRTQ_DESC_F_WRITE else VIRTQ_DESC_F_NEXT;
        self.desc[0] = .{ .addr = @intFromPtr(&self.req_hdr), .len = @sizeOf(ReqHdr), .flags = VIRTQ_DESC_F_NEXT, .next = 1 };
        self.desc[1] = .{ .addr = buf, .len = count * 512, .flags = data_flags, .next = 2 };
        self.desc[2] = .{ .addr = @intFromPtr(&self.req_status), .len = 1, .flags = VIRTQ_DESC_F_WRITE, .next = 0 };

        self.avail.ring[self.avail.idx % QSIZE] = 0;
        virtio_transport.barrier();
        self.avail.idx +%= 1;
        virtio_transport.barrier();
        self.transport.notify(0);

        if (!virtio_transport.waitUsed(&self.used.idx, self.last_used, self.now_us)) {
            self.failed = true;
            _ = self.transport.reset();
            return false;
        }
        self.last_used = self.used.idx;
        self.transport.ackInterrupt();

        return self.req_status == 0;
    }

    /// Reads `count` sectors at `lba` into `buf`.
    pub fn read(self: *Virtio, lba: u64, count: u32, buf: [*]u8) bool {
        if (!self.present or self.failed) return false;
        var done: u32 = 0;
        while (done < count) {
            const n: u32 = @min(CHUNK, count - done);
            if (!self.request(VIRTIO_BLK_T_IN, lba + done, n, @intFromPtr(buf) + @as(usize, done) * 512)) return false;
            done += n;
        }
        return true;
    }

    /// Writes `count` sectors at `lba` from `buf`. A read-only device gives false.
    pub fn write(self: *Virtio, lba: u64, count: u32, buf: [*]const u8) bool {
        if (!self.present or self.failed or self.read_only) return false;
        var done: u32 = 0;
        while (done < count) {
            const n: u32 = @min(CHUNK, count - done);
            if (!self.request(VIRTIO_BLK_T_OUT, lba + done, n, @intFromPtr(buf) + @as(usize, done) * 512)) return false;
            done += n;
        }
        return true;
    }

    fn readBlocksImpl(ctx: ?*anyopaque, lba: u64, count: u32, buf: [*]u8) bool {
        const self: *Virtio = @ptrCast(@alignCast(ctx));
        return self.read(lba, count, buf);
    }

    fn writeBlocksImpl(ctx: ?*anyopaque, lba: u64, count: u32, buf: [*]const u8) bool {
        const self: *Virtio = @ptrCast(@alignCast(ctx));
        return self.write(lba, count, buf);
    }

    /// Present the disk as a generic block device.
    pub fn block(self: *Virtio) Block {
        return .{
            .ctx = self,
            .block_size = 512,
            .num_blocks = self.capacity(),
            .read_blocks = readBlocksImpl,
            .write_blocks = if (self.read_only) null else writeBlocksImpl,
        };
    }
};

/// Fill a `Virtio` over `transport`. Call `start` once it is at its final address.
pub fn bindTransport(transport: Transport, opts: Options) Virtio {
    return .{ .transport = transport, .now_us = opts.now_us };
}

/// Fill a `Virtio` over virtio-mmio registers, with no clock.
pub fn bind(mmio: Mmio) Virtio {
    return bindTransport(.{ .mmio = .{ .regs = mmio } }, .{});
}

/// Fill a `Virtio` over a modern virtio-pci function, with no clock.
pub fn bindPci(pci: virtio_transport.Pci) Virtio {
    return bindTransport(.{ .pci = pci }, .{});
}

const std = @import("std");

// A virtio-mmio block device with 64 sectors. With `answer`, each notify
// completes the request with status 0.
const FakeDisk = struct {
    v: *Virtio = undefined,
    status: u32 = 0,
    answer: bool = true,
    notifies: usize = 0,
    features: u32 = 0,
    last_type: u32 = 0xff,
    last_flags: u16 = 0,

    const R = virtio_transport.Mmio;

    fn read(ctx: ?*anyopaque, off: usize, width: Mmio.Width) u64 {
        _ = width;
        const self: *FakeDisk = @ptrCast(@alignCast(ctx.?));
        return switch (off) {
            R.R_MAGIC => R.MAGIC,
            R.R_VERSION => 2,
            R.R_DEVICE_ID => DEVICE_ID_BLOCK,
            R.R_QUEUE_NUM_MAX => QSIZE,
            R.R_STATUS => self.status,
            R.R_CONFIG => 64,
            R.R_DEVICE_FEATURES => self.features,
            else => 0,
        };
    }

    fn write(ctx: ?*anyopaque, off: usize, width: Mmio.Width, val: u64) void {
        _ = width;
        const self: *FakeDisk = @ptrCast(@alignCast(ctx.?));
        switch (off) {
            R.R_STATUS => self.status = @truncate(val),
            R.R_QUEUE_NOTIFY => {
                self.notifies += 1;
                if (self.answer) self.complete();
            },
            else => {},
        }
    }

    fn complete(self: *FakeDisk) void {
        const v = self.v;
        self.last_type = v.req_hdr.type;
        self.last_flags = v.desc[1].flags;
        v.req_status = 0;
        v.used.ring[v.used.idx % QSIZE] = .{ .id = 0, .len = 0 };
        v.used.idx +%= 1;
    }

    fn mmio(self: *FakeDisk) Mmio {
        return .{ .ctx = self, .base = 0, .read_fn = read, .write_fn = write };
    }
};

var fake_clock_us: u64 = 0;

fn fakeNow() u64 {
    fake_clock_us += 100_000;
    return fake_clock_us;
}

test "virtio_blk: a read completes on a device that answers" {
    var disk = FakeDisk{};
    var v = bindTransport(.{ .mmio = .{ .regs = disk.mmio() } }, .{ .now_us = fakeNow });
    disk.v = &v;
    try std.testing.expect(v.start());
    try std.testing.expectEqual(@as(u64, 64), v.capacity());
    var buf: [512]u8 = undefined;
    try std.testing.expect(v.read(0, 1, &buf));
    try std.testing.expect(!v.failed);
}

test "virtio_blk: a request with no answer in 1 s fails and later reads fail at once" {
    var disk = FakeDisk{ .answer = false };
    var v = bindTransport(.{ .mmio = .{ .regs = disk.mmio() } }, .{ .now_us = fakeNow });
    disk.v = &v;
    try std.testing.expect(v.start());
    var buf: [512]u8 = undefined;
    const before = fake_clock_us;
    try std.testing.expect(!v.read(0, 1, &buf));
    try std.testing.expect(v.failed);
    try std.testing.expectEqual(@as(u32, 0), disk.status);
    try std.testing.expect(fake_clock_us - before >= virtio_transport.REQUEST_TIMEOUT_US);
    try std.testing.expectEqual(@as(usize, 1), disk.notifies);
    try std.testing.expect(!v.read(0, 1, &buf));
    try std.testing.expectEqual(@as(usize, 1), disk.notifies);
}

test "virtio_blk: a write gives the device a buffer to read" {
    var disk = FakeDisk{};
    var v = bindTransport(.{ .mmio = .{ .regs = disk.mmio() } }, .{ .now_us = fakeNow });
    disk.v = &v;
    try std.testing.expect(v.start());
    const blk = v.block();
    try std.testing.expect(blk.writable());
    const buf: [512]u8 = @splat(0x5a);
    try std.testing.expect(blk.writeBlocks(3, 1, &buf));
    try std.testing.expectEqual(VIRTIO_BLK_T_OUT, disk.last_type);
    try std.testing.expectEqual(VIRTQ_DESC_F_NEXT, disk.last_flags);
    var back: [512]u8 = undefined;
    try std.testing.expect(v.read(3, 1, &back));
    try std.testing.expectEqual(VIRTIO_BLK_T_IN, disk.last_type);
    try std.testing.expectEqual(VIRTQ_DESC_F_NEXT | VIRTQ_DESC_F_WRITE, disk.last_flags);
}

test "virtio_blk: a read-only device has no write" {
    var disk = FakeDisk{ .features = F_RO };
    var v = bindTransport(.{ .mmio = .{ .regs = disk.mmio() } }, .{ .now_us = fakeNow });
    disk.v = &v;
    try std.testing.expect(v.start());
    try std.testing.expect(!v.block().writable());
    const buf: [512]u8 = @splat(0);
    try std.testing.expect(!v.write(0, 1, &buf));
    try std.testing.expectEqual(@as(usize, 0), disk.notifies);
}
