//! Mailbox of the Albion Security Processor (ASP), over an `Mmio`. It has the
//! ASP side and the host side of a channel. Both sides have the same register
//! offsets on their own port. Accesses are 32 bits and little endian.
//!
//! Each channel is 8 KiB: registers at 0x0000 and a 4096 byte buffer at 0x1000.
//! One side owns the buffer at a time. The host owns it after a reset, `send`
//! gives it to the ASP and `reply` gives it back.

const std = @import("std");
const Mmio = @import("../mmio.zig");
const resource = @import("../resource.zig");
const match = @import("../match.zig");

pub const matcher = match.Matcher{
    .class = .mailbox,
    .dt_compatible = &.{"lilithsemi,albion-mailbox"},
    .driver = "asp_mailbox",
};

pub const max_channels = 4;
pub const channel_stride = 0x2000;
pub const buffer_offset = 0x1000;
pub const buffer_len = 4096;
pub const id_value: u32 = 0x314D_4241; // "ABM1"

/// The number of channels that the node declares. Null when the property is
/// absent or out of range.
pub fn channelCount(resources: *const resource.List) ?u32 {
    const count = resources.number("lilithsemi,channels") orelse return null;
    return if (count >= 1 and count <= max_channels) count else null;
}

const reg = struct {
    const id = 0x00;
    const status = 0x04;
    const length = 0x08;
    const control = 0x0c;
    const interrupt = 0x10;
};

const status_asp_owns: u32 = 1 << 0;
const status_reply: u32 = 1 << 1;
const status_restarted: u32 = 1 << 2;
const status_bad_length: u32 = 1 << 3;
const status_bad_write: u32 = 1 << 4;
const status_clearing: u32 = 1 << 5;
const status_closed: u32 = 1 << 6;
// A write of 1 to these bits in STATUS clears them.
const status_clearable = status_reply | status_restarted | status_bad_length | status_bad_write;

const host_send: u32 = 1 << 0;
const asp_reply: u32 = 1 << 0;
const asp_close: u32 = 1 << 1;

// The clear of the buffer takes 1024 cycles, far fewer than this many reads.
const clear_polls = 10_000;

/// Protocol version 1: an 8 byte header, then the data of the command.
pub const protocol = struct {
    pub const version: u8 = 1;
    pub const header_len = 8;

    pub const Command = enum(u16) { hello = 0, identity = 1, _ };

    pub const Status = enum(u32) {
        ok = 0,
        bad_version = 1,
        unknown_command = 2,
        refused = 3,
        bad_length = 4,
        bad_header = 5,
        _,
    };

    pub const Header = struct {
        version: u8 = protocol.version,
        zero: u8 = 0,
        command: Command,
        /// `ok` in a request.
        status: Status = .ok,

        pub fn encode(self: Header, out: []u8) void {
            out[0] = self.version;
            out[1] = self.zero;
            std.mem.writeInt(u16, out[2..4], @backingInt(self.command), .little);
            std.mem.writeInt(u32, out[4..8], @backingInt(self.status), .little);
        }

        pub fn decode(bytes: []const u8) ?Header {
            if (bytes.len < header_len) return null;
            return .{
                .version = bytes[0],
                .zero = bytes[1],
                .command = @fromBackingInt(std.mem.readInt(u16, bytes[2..4], .little)),
                .status = @fromBackingInt(std.mem.readInt(u32, bytes[4..8], .little)),
            };
        }
    };

    /// The data of a hello reply.
    pub const Hello = struct {
        first_version: u8,
        last_version: u8,
        count: u16,
        list: []const u8,

        pub fn command(self: Hello, index: usize) ?Command {
            if (index >= self.count) return null;
            return @fromBackingInt(std.mem.readInt(u16, self.list[index * 2 ..][0..2], .little));
        }

        pub fn decode(data: []const u8) ?Hello {
            if (data.len < 4) return null;
            const count = std.mem.readInt(u16, data[2..4], .little);
            if (data.len - 4 < @as(usize, count) * 2) return null;
            return .{ .first_version = data[0], .last_version = data[1], .count = count, .list = data[4..] };
        }

        /// Writes the data of a hello reply for this version to `out`.
        pub fn encode(out: []u8, commands: []const Command) []u8 {
            out[0] = version;
            out[1] = version;
            std.mem.writeInt(u16, out[2..4], @intCast(commands.len), .little);
            for (commands, 0..) |c, i| std.mem.writeInt(u16, out[4 + i * 2 ..][0..2], @backingInt(c), .little);
            return out[0 .. 4 + commands.len * 2];
        }
    };

    /// The data of an identity reply.
    pub const Identity = struct {
        archid: u32,
        impid: u32,
        features: u32,
        security: u32,

        pub const len = 16;

        pub fn encode(self: Identity, out: []u8) void {
            for ([_]u32{ self.archid, self.impid, self.features, self.security }, 0..) |v, i|
                std.mem.writeInt(u32, out[i * 4 ..][0..4], v, .little);
        }

        pub fn decode(data: []const u8) ?Identity {
            if (data.len < len) return null;
            return .{
                .archid = std.mem.readInt(u32, data[0..4], .little),
                .impid = std.mem.readInt(u32, data[4..8], .little),
                .features = std.mem.readInt(u32, data[8..12], .little),
                .security = std.mem.readInt(u32, data[12..16], .little),
            };
        }
    };
};

const Channel = struct {
    mmio: Mmio,
    base: usize,

    fn bind(mmio: Mmio, index: u32) ?Channel {
        if (index >= max_channels) return null;
        const self = Channel{ .mmio = mmio, .base = @as(usize, index) * channel_stride };
        return if (self.get(reg.id) == id_value) self else null;
    }

    fn get(self: Channel, off: usize) u32 {
        return self.mmio.read(u32, self.base + off);
    }

    fn set(self: Channel, off: usize, value: u32) void {
        self.mmio.write(u32, self.base + off, value);
    }

    fn validLength(len: usize) bool {
        return len >= protocol.header_len and len <= buffer_len;
    }

    // The hardware drops a write of less than a word, so the last word gets
    // zeros as padding.
    fn store(self: Channel, message: []const u8) void {
        var i: usize = 0;
        while (i < message.len) : (i += 4) {
            var word: [4]u8 = @splat(0);
            const n = @min(4, message.len - i);
            @memcpy(word[0..n], message[i..][0..n]);
            self.set(buffer_offset + i, std.mem.readInt(u32, &word, .little));
        }
        self.set(reg.length, @intCast(message.len));
    }

    // Reads the length once, so the other side cannot change it after the
    // check.
    fn load(self: Channel, out: []u8) error{ BadLength, BufferTooSmall }![]u8 {
        const len = self.get(reg.length);
        if (!validLength(len)) return error.BadLength;
        if (len > out.len) return error.BufferTooSmall;
        var i: usize = 0;
        while (i < len) : (i += 4) {
            var word: [4]u8 = undefined;
            std.mem.writeInt(u32, &word, self.get(buffer_offset + i), .little);
            const n = @min(4, len - i);
            @memcpy(out[i..][0..n], word[0..n]);
        }
        return out[0..len];
    }
};

/// The ASP side of a channel.
pub const Asp = struct {
    channel: Channel,

    pub fn bind(mmio: Mmio, index: u32) ?Asp {
        return .{ .channel = Channel.bind(mmio, index) orelse return null };
    }

    /// True while a request waits for a reply.
    pub fn pending(self: Asp) bool {
        const status = self.channel.get(reg.status);
        return status & status_asp_owns != 0 and status & status_closed == 0;
    }

    /// Copies the request to `out`. Null when no request waits. After an error
    /// the ASP still owns the buffer, so it can reply.
    pub fn take(self: Asp, out: []u8) error{ BadLength, BufferTooSmall }!?[]u8 {
        if (!self.pending()) return null;
        return try self.channel.load(out);
    }

    pub fn reply(self: Asp, message: []const u8) error{ BadLength, NotOwner }!void {
        if (!Channel.validLength(message.len)) return error.BadLength;
        if (!self.pending()) return error.NotOwner;
        self.channel.store(message);
        self.channel.set(reg.control, asp_reply);
    }

    /// Closes the channel until the next reset.
    pub fn close(self: Asp) void {
        self.channel.set(reg.control, asp_close);
    }
};

pub const Outcome = enum { pending, reply, restarted, closed, bad_length };

/// How long a wait can last.
pub const Limit = union(enum) {
    polls: u32,
    time: struct { now_us: *const fn () u64, us: u64 },
};

pub const SendError = error{ BadLength, Closed, Restarted, Clearing, Busy, BadWrite };

/// The host side of a channel.
pub const Host = struct {
    channel: Channel,
    // The status bits that the driver reported and did not clear yet.
    reported: u32 = 0,

    /// Binds the channel and clears the status that an earlier user or the
    /// reset left.
    pub fn bind(mmio: Mmio, index: u32) ?Host {
        const channel = Channel.bind(mmio, index) orelse return null;
        channel.set(reg.status, channel.get(reg.status) & status_clearable);
        return .{ .channel = channel };
    }

    /// Gives a message to the ASP. An old reply or error status goes away.
    /// After `error.Restarted`, the ASP has lost its state: call `acknowledge`
    /// before the next send.
    pub fn send(self: *Host, message: []const u8) SendError!void {
        if (!Channel.validLength(message.len)) return error.BadLength;
        var status = self.channel.get(reg.status);
        var polls: u32 = clear_polls;
        while (status & status_clearing != 0 and polls > 0) : (polls -= 1)
            status = self.channel.get(reg.status);
        if (status & status_closed != 0) return error.Closed;
        if (status & status_restarted != 0) return self.report(SendError, status_restarted, error.Restarted);
        if (status & status_clearing != 0) return error.Clearing;
        if (status & status_asp_owns != 0) return error.Busy;

        self.channel.store(message);
        self.channel.set(reg.control, host_send);
        // A send that the hardware takes clears these.
        self.reported &= status_restarted;

        status = self.channel.get(reg.status);
        if (status & status_closed != 0) return error.Closed;
        if (status & status_restarted != 0) return self.report(SendError, status_restarted, error.Restarted);
        if (status & status_bad_write != 0) return self.report(SendError, status_bad_write, error.BadWrite);
        if (status & status_bad_length != 0) return self.report(SendError, status_bad_length, error.BadLength);
    }

    pub fn poll(self: *Host) Outcome {
        const status = self.channel.get(reg.status);
        if (status & status_closed != 0) return .closed;
        if (status & status_restarted != 0) return self.report(Outcome, status_restarted, .restarted);
        if (status & status_bad_length != 0) return self.report(Outcome, status_bad_length, .bad_length);
        if (status & status_reply != 0) return self.report(Outcome, status_reply, .reply);
        return .pending;
    }

    /// Polls until the outcome is not `pending` or the limit ends.
    pub fn wait(self: *Host, limit: Limit) Outcome {
        var polls: u32 = 0;
        const end = switch (limit) {
            .polls => 0,
            .time => |t| t.now_us() +| t.us,
        };
        while (true) {
            const outcome = self.poll();
            if (outcome != .pending) return outcome;
            polls +|= 1;
            switch (limit) {
                .polls => |max| if (polls >= max) return .pending,
                .time => |t| if (t.now_us() >= end) return .pending,
            }
        }
    }

    /// Copies the reply to `out`. `error.Lost` means that a reset or a close
    /// cleared the buffer during the copy.
    pub fn read(self: *Host, out: []u8) error{ NoReply, BadLength, BufferTooSmall, Lost }![]u8 {
        const before = self.channel.get(reg.status);
        if (before & status_reply == 0 or before & status_asp_owns != 0) return error.NoReply;
        const message = try self.channel.load(out);
        if (self.channel.get(reg.status) & (status_restarted | status_closed) != 0) return error.Lost;
        self.reported |= status_reply;
        return message;
    }

    /// Clears the status that the driver reported. Status that came later
    /// stays.
    pub fn acknowledge(self: *Host) void {
        self.channel.set(reg.status, self.reported);
        self.reported = 0;
    }

    /// The interrupt is a level for reply, restarted and closed.
    pub fn enableInterrupt(self: Host, enable: bool) void {
        self.channel.set(reg.interrupt, @intFromBool(enable));
    }

    fn report(self: *Host, comptime T: type, bit: u32, value: T) T {
        self.reported |= bit;
        return value;
    }
};

// A mailbox with one channel that follows the rules of the hardware, with a
// register port for the host and one for the ASP.
const Fake = struct {
    asp_owns: bool = false,
    reply_waits: bool = false,
    restarted: bool = true,
    bad_length: bool = false,
    bad_write: bool = false,
    closed: bool = false,
    interrupt: bool = false,
    /// STATUS reads that the clear of the buffer still takes.
    clearing: u32 = 0,
    length: u32 = 0,
    buffer: [buffer_len]u8 = @splat(0),
    length_reads: usize = 0,
    buffer_reads: usize = 0,

    fn reset(self: *Fake) void {
        self.* = .{ .clearing = 3 };
    }

    fn status(self: *Fake) u32 {
        var s: u32 = 0;
        for ([_]bool{ self.asp_owns, self.reply_waits, self.restarted, self.bad_length, self.bad_write, self.clearing > 0, self.closed }, 0..) |set, bit| {
            if (set) s |= @as(u32, 1) << @intCast(bit);
        }
        if (self.clearing > 0) self.clearing -= 1;
        return s;
    }

    fn read(self: *Fake, asp: bool, off: usize) u32 {
        if (off / channel_stride != 0) return 0;
        const owner = self.asp_owns == asp;
        return switch (off) {
            reg.id => id_value,
            reg.status => self.status(),
            reg.length => blk: {
                self.length_reads += 1;
                break :blk if (owner) self.length else 0;
            },
            reg.interrupt => if (asp) 0 else @intFromBool(self.interrupt),
            buffer_offset...buffer_offset + buffer_len - 1 => blk: {
                self.buffer_reads += 1;
                break :blk if (owner) std.mem.readInt(u32, self.buffer[off - buffer_offset ..][0..4], .little) else 0;
            },
            else => 0,
        };
    }

    fn write(self: *Fake, asp: bool, off: usize, width: Mmio.Width, value: u32) void {
        if (off / channel_stride != 0) return;
        const owner = self.asp_owns == asp;
        if (off >= buffer_offset) {
            if (!owner) return;
            if (width != .word) {
                self.bad_write = true;
                return;
            }
            std.mem.writeInt(u32, self.buffer[off - buffer_offset ..][0..4], value, .little);
            return;
        }
        const valid = self.length >= protocol.header_len and self.length <= buffer_len;
        switch (off) {
            reg.status => if (!asp) {
                if (value & 2 != 0) self.reply_waits = false;
                if (value & 4 != 0) self.restarted = false;
                if (value & 8 != 0) self.bad_length = false;
                if (value & 16 != 0) self.bad_write = false;
            },
            reg.length => if (owner) {
                self.length = value;
            },
            reg.interrupt => if (!asp) {
                self.interrupt = value & 1 != 0;
            },
            reg.control => if (asp) {
                if (value & 1 != 0 and owner) {
                    if (valid) {
                        self.asp_owns = false;
                        self.reply_waits = true;
                    } else self.bad_length = true;
                }
                if (value & 2 != 0) {
                    self.closed = true;
                    self.asp_owns = false;
                    self.buffer = @splat(0);
                    self.clearing = 3;
                }
            } else {
                if (value & 1 != 0 and owner and !self.closed and self.clearing == 0) {
                    if (valid) {
                        self.asp_owns = true;
                        self.reply_waits = false;
                        self.bad_length = false;
                        self.bad_write = false;
                    } else self.bad_length = true;
                }
            },
            else => {},
        }
    }

    fn Port(comptime asp: bool) type {
        return struct {
            fn readFn(ctx: ?*anyopaque, off: usize, _: Mmio.Width) u64 {
                const self: *Fake = @ptrCast(@alignCast(ctx));
                return self.read(asp, off);
            }
            fn writeFn(ctx: ?*anyopaque, off: usize, width: Mmio.Width, value: u64) void {
                const self: *Fake = @ptrCast(@alignCast(ctx));
                self.write(asp, off, width, @truncate(value));
            }
        };
    }

    fn host(self: *Fake) Mmio {
        return .{ .ctx = self, .base = 0, .read_fn = Port(false).readFn, .write_fn = Port(false).writeFn };
    }

    fn aspPort(self: *Fake) Mmio {
        return .{ .ctx = self, .base = 0, .read_fn = Port(true).readFn, .write_fn = Port(true).writeFn };
    }
};

const hello = [_]u8{ 1, 0, 0, 0, 0, 0, 0, 0 };

test "asp_mailbox binds only a channel that exists" {
    var fake = Fake{};
    try std.testing.expect(Host.bind(fake.host(), 0) != null);
    try std.testing.expect(Host.bind(fake.host(), 1) == null);
    try std.testing.expect(Host.bind(fake.host(), max_channels) == null);
    try std.testing.expect(Asp.bind(fake.aspPort(), 0) != null);
    try std.testing.expect(Asp.bind(fake.aspPort(), 1) == null);
}

test "asp_mailbox carries a request and a reply" {
    var fake = Fake{ .buffer = @splat(0xaa) };
    var host = Host.bind(fake.host(), 0).?;
    const asp = Asp.bind(fake.aspPort(), 0).?;
    var buf: [64]u8 = undefined;
    try std.testing.expect(!asp.pending());
    try std.testing.expectEqual(@as(?[]const u8, null), try asp.take(&buf));

    // 9 bytes, so the last word has three bytes of padding.
    const request = hello ++ [_]u8{0x5a};
    try host.send(&request);
    try std.testing.expect(!fake.bad_write);
    try std.testing.expectEqualSlices(u8, &.{ 0x5a, 0, 0, 0 }, fake.buffer[8..12]);
    try std.testing.expectEqual(Outcome.pending, host.poll());
    try std.testing.expectError(error.Busy, host.send(&request));

    try std.testing.expect(asp.pending());
    fake.length_reads = 0;
    fake.buffer_reads = 0;
    try std.testing.expectEqualSlices(u8, &request, (try asp.take(&buf)).?);
    try std.testing.expectEqual(@as(usize, 1), fake.length_reads);
    try std.testing.expectEqual(@as(usize, 3), fake.buffer_reads);

    try asp.reply(&hello);
    try std.testing.expectError(error.NotOwner, asp.reply(&hello));
    try std.testing.expectEqual(Outcome.reply, host.wait(.{ .polls = 1 }));
    try std.testing.expectEqualSlices(u8, &hello, try host.read(&buf));
    host.acknowledge();
    try std.testing.expectEqual(Outcome.pending, host.poll());
    try std.testing.expectError(error.NoReply, host.read(&buf));
}

test "asp_mailbox refuses a bad length on each side" {
    var fake = Fake{};
    var host = Host.bind(fake.host(), 0).?;
    const asp = Asp.bind(fake.aspPort(), 0).?;
    var long: [buffer_len + 1]u8 = @splat(0);
    try std.testing.expectError(error.BadLength, host.send(long[0..7]));
    try std.testing.expectError(error.BadLength, host.send(&long));
    try host.send(long[0..buffer_len]);

    var small: [16]u8 = undefined;
    try std.testing.expectError(error.BufferTooSmall, asp.take(&small));
    try std.testing.expectError(error.BadLength, asp.reply(long[0..7]));
    fake.length = buffer_len + 4;
    try std.testing.expectError(error.BadLength, asp.take(&long));

    try asp.reply(long[0..32]);
    try std.testing.expectError(error.BufferTooSmall, host.read(&small));
    fake.length = 0xffff_ffff;
    try std.testing.expectError(error.BadLength, host.read(&long));
}

test "asp_mailbox waits for the clear of the buffer before a send" {
    var fake = Fake{};
    var host = Host.bind(fake.host(), 0).?;
    fake.clearing = 5;
    try host.send(&hello);
    try std.testing.expect(fake.asp_owns);
}

test "asp_mailbox reports a restart to the host" {
    var fake = Fake{};
    var host = Host.bind(fake.host(), 0).?;
    try host.send(&hello);
    fake.reset();
    try std.testing.expectEqual(Outcome.restarted, host.wait(.{ .polls = 10 }));
    try std.testing.expectError(error.Restarted, host.send(&hello));
    host.acknowledge();
    try host.send(&hello);
}

test "asp_mailbox reports a closed channel" {
    var fake = Fake{};
    var host = Host.bind(fake.host(), 0).?;
    const asp = Asp.bind(fake.aspPort(), 0).?;
    try host.send(&hello);
    asp.close();
    try std.testing.expect(!asp.pending());
    try std.testing.expectEqual(Outcome.closed, host.poll());
    try std.testing.expectError(error.Closed, host.send(&hello));
}

var fake_us: u64 = 0;

fn fakeNow() u64 {
    fake_us += 100;
    return fake_us;
}

test "asp_mailbox ends a wait at the limit of the caller" {
    var fake = Fake{};
    var host = Host.bind(fake.host(), 0).?;
    try host.send(&hello);
    try std.testing.expectEqual(Outcome.pending, host.wait(.{ .polls = 3 }));
    fake_us = 0;
    try std.testing.expectEqual(Outcome.pending, host.wait(.{ .time = .{ .now_us = fakeNow, .us = 1000 } }));
    try std.testing.expect(fake_us >= 1000 and fake_us <= 1200);
    host.enableInterrupt(true);
    try std.testing.expect(fake.interrupt);
}

test "asp_mailbox protocol messages keep their layout" {
    var buf: [32]u8 = undefined;
    const header = protocol.Header{ .command = .identity, .status = .refused };
    header.encode(&buf);
    try std.testing.expectEqualSlices(u8, &.{ 1, 0, 1, 0, 3, 0, 0, 0 }, buf[0..8]);
    try std.testing.expectEqual(header, protocol.Header.decode(buf[0..8]).?);
    try std.testing.expectEqual(@as(?protocol.Header, null), protocol.Header.decode(buf[0..7]));

    const identity = protocol.Identity{ .archid = 1, .impid = 2, .features = 3, .security = 4 };
    identity.encode(buf[0..16]);
    try std.testing.expectEqual(identity, protocol.Identity.decode(buf[0..16]).?);

    const reply = [_]u8{ 1, 1, 2, 0, 0, 0, 1, 0 };
    const got = protocol.Hello.decode(&reply).?;
    try std.testing.expectEqual(@as(u16, 2), got.count);
    try std.testing.expectEqual(protocol.Command.identity, got.command(1).?);
    try std.testing.expectEqual(@as(?protocol.Command, null), got.command(2));
    try std.testing.expectEqual(@as(?protocol.Hello, null), protocol.Hello.decode(reply[0..6]));
    const out = protocol.Hello.encode(&buf, &.{ .hello, .identity });
    try std.testing.expectEqualSlices(u8, &reply, out);
}

test "asp_mailbox acknowledges only what it reported" {
    var fake = Fake{};
    var host = Host.bind(fake.host(), 0).?;
    try std.testing.expect(!fake.restarted);
    const asp = Asp.bind(fake.aspPort(), 0).?;
    try host.send(&hello);
    try asp.reply(&hello);
    try std.testing.expectEqual(Outcome.reply, host.poll());
    // A restart that lands before the acknowledge stays visible.
    fake.restarted = true;
    host.acknowledge();
    try std.testing.expectEqual(Outcome.restarted, host.poll());
    host.acknowledge();
    try std.testing.expectEqual(Outcome.pending, host.poll());
}

test "asp_mailbox sends over an old reply that nobody acknowledged" {
    var fake = Fake{};
    var host = Host.bind(fake.host(), 0).?;
    const asp = Asp.bind(fake.aspPort(), 0).?;
    try host.send(&hello);
    try asp.reply(&hello);
    try host.send(&hello);
    try std.testing.expectEqual(Outcome.pending, host.poll());
}
