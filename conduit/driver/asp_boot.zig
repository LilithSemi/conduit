//! Host port of the `boot` device of the Albion Security Processor (ASP), over
//! an `Mmio`. It is a block of `size` bytes, apart from the mailbox. Accesses
//! are 32 bits.

const std = @import("std");
const Mmio = @import("../mmio.zig");

pub const size = 0x80;

const reg = struct {
    const result = 0x00;
    const entry = 0x04;
    const status = 0x08;
    const security = 0x0c;
    const rom_hash = 0x20;
    const loader_hash = 0x40;
};

/// What the check of the main firmware found. Two codes differ in 4 bits.
pub const Result = enum(u32) {
    none = 0,
    verified = 0x3A,
    not_verified = 0x5C,
    failed = 0x69,
    _,
};

pub const Status = packed struct(u32) {
    dram_on: bool,
    harts_in_reset: bool,
    settled: bool,
    rom_hash_written: bool,
    loader_hash_written: bool,
    reserved: u27 = 0,
};

pub const Security = packed struct(u32) {
    /// The options of the ID block.
    options: u24,
    integrity_error: bool,
    /// For later use by the ASP firmware.
    reserved: u7 = 0,
};

pub const Host = struct {
    mmio: Mmio,

    pub fn init(mmio: Mmio) Host {
        return .{ .mmio = mmio };
    }

    pub fn result(self: Host) Result {
        return @fromBackingInt(self.mmio.read(u32, reg.result));
    }

    /// The address where checked firmware starts.
    pub fn entry(self: Host) u32 {
        return self.mmio.read(u32, reg.entry);
    }

    pub fn status(self: Host) Status {
        return @bitCast(self.mmio.read(u32, reg.status));
    }

    pub fn security(self: Host) Security {
        return @bitCast(self.mmio.read(u32, reg.security));
    }

    /// Writes the hash of the mask ROM. Each word takes one write, until the
    /// enclave ends the writes. See `Status.rom_hash_written`.
    pub fn writeRomHash(self: Host, hash: *const [32]u8) void {
        self.writeHash(reg.rom_hash, hash);
    }

    /// Writes the hash of the first loader, as `writeRomHash` does.
    pub fn writeLoaderHash(self: Host, hash: *const [32]u8) void {
        self.writeHash(reg.loader_hash, hash);
    }

    pub fn romHash(self: Host) [32]u8 {
        return self.readHash(reg.rom_hash);
    }

    pub fn loaderHash(self: Host) [32]u8 {
        return self.readHash(reg.loader_hash);
    }

    fn writeHash(self: Host, first: usize, hash: *const [32]u8) void {
        for (0..8) |i|
            self.mmio.write(u32, first + i * 4, std.mem.readInt(u32, hash[i * 4 ..][0..4], .little));
    }

    fn readHash(self: Host, first: usize) [32]u8 {
        var hash: [32]u8 = undefined;
        for (0..8) |i|
            std.mem.writeInt(u32, hash[i * 4 ..][0..4], self.mmio.read(u32, first + i * 4), .little);
        return hash;
    }
};

// A block that follows the rules of the hardware for the host.
const Fake = struct {
    words: [size / 4]u32 = @splat(0),
    written: u16 = 0,
    over: bool = false,
    bad_access: bool = false,

    fn read(context: ?*anyopaque, off: usize, width: Mmio.Width) u64 {
        const self: *Fake = @ptrCast(@alignCast(context));
        if (width != .word) self.bad_access = true;
        return self.words[off / 4];
    }

    fn write(context: ?*anyopaque, off: usize, width: Mmio.Width, value: u64) void {
        const self: *Fake = @ptrCast(@alignCast(context));
        if (width != .word) self.bad_access = true;
        if (off < 0x20 or off >= 0x60 or self.over) return;
        const bit = @as(u16, 1) << @intCast((off - 0x20) / 4);
        if (self.written & bit != 0) return;
        self.written |= bit;
        self.words[off / 4] = @intCast(value);
    }

    fn mmio(self: *Fake) Mmio {
        return .{ .ctx = self, .base = 0, .read_fn = read, .write_fn = write };
    }
};

test "asp_boot reads the registers of the host" {
    var fake = Fake{};
    fake.words[0] = 0x5C;
    fake.words[1] = 0x8000_0000;
    fake.words[2] = 0b01101;
    fake.words[3] = 0x0100_0123;
    const boot = Host.init(fake.mmio());

    try std.testing.expectEqual(Result.not_verified, boot.result());
    try std.testing.expectEqual(@as(u32, 0x8000_0000), boot.entry());
    try std.testing.expectEqual(Status{
        .dram_on = true,
        .harts_in_reset = false,
        .settled = true,
        .rom_hash_written = true,
        .loader_hash_written = false,
    }, boot.status());
    try std.testing.expectEqual(Security{ .options = 0x123, .integrity_error = true }, boot.security());
    try std.testing.expect(!fake.bad_access);
    try std.testing.expectEqual(@as(u32, 0x3A), @backingInt(Result.verified));
    try std.testing.expectEqual(@as(u32, 0x69), @backingInt(Result.failed));
    try std.testing.expectEqual(@as(u32, 0), @backingInt(Result.none));
}

test "asp_boot writes the early hashes one time" {
    var fake = Fake{};
    const boot = Host.init(fake.mmio());
    var rom: [32]u8 = undefined;
    var loader: [32]u8 = undefined;
    for (&rom, &loader, 0..) |*r, *l, i| {
        r.* = @intCast(i);
        l.* = @intCast(0x80 + i);
    }

    boot.writeRomHash(&rom);
    boot.writeLoaderHash(&loader);
    // Byte 0 is in bits 7:0 of the first word.
    try std.testing.expectEqual(@as(u32, 0x03020100), fake.words[0x20 / 4]);
    try std.testing.expectEqual(@as(u32, 0x83828180), fake.words[0x40 / 4]);
    try std.testing.expectEqualSlices(u8, &rom, &boot.romHash());
    try std.testing.expectEqualSlices(u8, &loader, &boot.loaderHash());
    try std.testing.expect(!fake.bad_access);

    boot.writeRomHash(&loader);
    try std.testing.expectEqualSlices(u8, &rom, &boot.romHash());
}
