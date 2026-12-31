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
    /// The manifest of a firmware image. It is opaque to the driver.
    pub const manifest_len = 1732;
    /// The most bytes in one `load_data` request.
    pub const max_load_part = 4096 - header_len - 4;

    pub const Command = enum(u16) {
        hello = 0,
        identity = 1,
        load_start = 2,
        load_data = 3,
        load_run = 4,
        check_start = 5,
        provision = 6,
        raise_floor = 7,
        close = 8,
        jtag_challenge = 9,
        jtag_unlock = 10,
        attest_key = 11,
        attest = 12,
        attest_rest = 13,
        seal = 14,
        unseal = 15,
        extend = 16,
        lock_reports = 17,
        counter_step = 18,
        save_table = 19,
        load_table = 20,
        check_loader = 21,
        kem_key = 22,
        kem_open = 23,
        _,
    };

    pub const Status = enum(u32) {
        ok = 0,
        bad_version = 1,
        unknown_command = 2,
        refused = 3,
        bad_length = 4,
        bad_header = 5,
        wrong_state = 6,
        bad_image = 7,
        bad_key = 8,
        bad_signature = 9,
        old_version = 10,
        bad_hash = 11,
        no_entropy = 12,
        bad_fuse = 13,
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

    /// The data of a `load_data` request. `offset` is the number of bytes sent
    /// before this part. A part is a multiple of 4 bytes and not empty.
    pub const LoadData = struct {
        offset: u32,
        bytes: []const u8,

        pub fn encode(self: LoadData, out: []u8) []u8 {
            std.mem.writeInt(u32, out[0..4], self.offset, .little);
            @memcpy(out[4..][0..self.bytes.len], self.bytes);
            return out[0 .. 4 + self.bytes.len];
        }

        pub fn decode(data: []const u8) ?LoadData {
            if (data.len <= 4 or data.len - 4 > max_load_part or data.len % 4 != 0) return null;
            return .{ .offset = std.mem.readInt(u32, data[0..4], .little), .bytes = data[4..] };
        }
    };

    /// The data of a `check_start` request. The address is physical and a
    /// multiple of 4.
    pub const CheckStart = struct {
        manifest_address: u32,

        pub const len = 8;

        pub fn encode(self: CheckStart, out: []u8) []u8 {
            std.mem.writeInt(u32, out[0..4], self.manifest_address, .little);
            std.mem.writeInt(u32, out[4..8], 0, .little);
            return out[0..len];
        }

        pub fn decode(data: []const u8) ?CheckStart {
            if (data.len != len or std.mem.readInt(u32, data[4..8], .little) != 0) return null;
            return .{ .manifest_address = std.mem.readInt(u32, data[0..4], .little) };
        }
    };

    /// The data of a `provision` request: the SHA-256 of root key 0, then of
    /// root key 1. Key 1 is all zeros when there is no spare.
    pub const Provision = struct {
        key_hashes: [2][32]u8,

        pub const len = 64;

        pub fn encode(self: Provision, out: []u8) []u8 {
            @memcpy(out[0..32], &self.key_hashes[0]);
            @memcpy(out[32..64], &self.key_hashes[1]);
            return out[0..len];
        }

        pub fn decode(data: []const u8) ?Provision {
            if (data.len != len) return null;
            return .{ .key_hashes = .{ data[0..32].*, data[32..64].* } };
        }
    };

    /// The data of a `provision` reply: the hashes as read back from the fuses.
    pub const Provisioned = struct {
        /// The number of fuse bits where one of the three copies is wrong.
        wrong_bits: u32,
        key_hashes: [2][32]u8,

        pub const len = 4 + Provision.len;

        pub fn encode(self: Provisioned, out: []u8) []u8 {
            std.mem.writeInt(u32, out[0..4], self.wrong_bits, .little);
            _ = (Provision{ .key_hashes = self.key_hashes }).encode(out[4..]);
            return out[0..len];
        }

        pub fn decode(data: []const u8) ?Provisioned {
            if (data.len != len) return null;
            const hashes = Provision.decode(data[4..]) orelse return null;
            return .{ .wrong_bits = std.mem.readInt(u32, data[0..4], .little), .key_hashes = hashes.key_hashes };
        }
    };

    /// The data of a `raise_floor` reply: the lowest version that each firmware
    /// can have from now on.
    pub const Floors = struct {
        enclave: u32,
        main: u32,

        pub const len = 8;

        pub fn encode(self: Floors, out: []u8) []u8 {
            std.mem.writeInt(u32, out[0..4], self.enclave, .little);
            std.mem.writeInt(u32, out[4..8], self.main, .little);
            return out[0..len];
        }

        pub fn decode(data: []const u8) ?Floors {
            if (data.len != len) return null;
            return .{
                .enclave = std.mem.readInt(u32, data[0..4], .little),
                .main = std.mem.readInt(u32, data[4..8], .little),
            };
        }
    };

    /// The data of a `close` request. At least one bit is set. A closed input
    /// stays closed for ever. The password goes with the `jtag` bit and is zero
    /// without it. With a zero password, only `jtag_unlock` opens JTAG.
    pub const Close = struct {
        serial_input: bool = false,
        jtag: bool = false,
        password: [16]u8 = @splat(0),

        pub const len = 20;

        const Bits = packed struct(u32) { serial_input: bool, jtag: bool, zero: u30 = 0 };

        pub fn encode(self: Close, out: []u8) []u8 {
            const bits = Bits{ .serial_input = self.serial_input, .jtag = self.jtag };
            std.mem.writeInt(u32, out[0..4], @bitCast(bits), .little);
            @memcpy(out[4..len], &self.password);
            return out[0..len];
        }

        pub fn decode(data: []const u8) ?Close {
            if (data.len != len) return null;
            const bits: Bits = @bitCast(std.mem.readInt(u32, data[0..4], .little));
            if (bits.zero != 0 or !(bits.serial_input or bits.jtag)) return null;
            if (!bits.jtag and !std.mem.allEqual(u8, data[4..len], 0)) return null;
            return .{ .serial_input = bits.serial_input, .jtag = bits.jtag, .password = data[4..len].* };
        }
    };

    /// The data of a `jtag_challenge` reply: random bytes for one unlock try.
    pub const JtagChallenge = struct {
        bytes: [32]u8,

        pub const len = 32;

        pub fn encode(self: JtagChallenge, out: []u8) []u8 {
            @memcpy(out[0..len], &self.bytes);
            return out[0..len];
        }

        pub fn decode(data: []const u8) ?JtagChallenge {
            if (data.len != len) return null;
            return .{ .bytes = data[0..len].* };
        }
    };

    /// The data of a `jtag_unlock` request: the LMS public key, then the
    /// signature.
    pub const JtagUnlock = struct {
        public_key: [48]u8,
        signature: [1620]u8,

        pub const len = 48 + 1620;

        pub fn encode(self: JtagUnlock, out: []u8) []u8 {
            @memcpy(out[0..48], &self.public_key);
            @memcpy(out[48..len], &self.signature);
            return out[0..len];
        }

        pub fn decode(data: []const u8) ?JtagUnlock {
            if (data.len != len) return null;
            return .{ .public_key = data[0..48].*, .signature = data[48..len].* };
        }
    };

    /// The data of an `attest_key` reply. The key is ML-DSA-87.
    pub const AttestKey = struct {
        security_version: u32,
        public_key: *const [2592]u8,

        pub const len = 4 + 2592;

        pub fn encode(self: AttestKey, out: []u8) []u8 {
            std.mem.writeInt(u32, out[0..4], self.security_version, .little);
            @memcpy(out[4..len], self.public_key);
            return out[0..len];
        }

        pub fn decode(data: []const u8) ?AttestKey {
            if (data.len != len) return null;
            return .{ .security_version = std.mem.readInt(u32, data[0..4], .little), .public_key = data[4..len] };
        }
    };

    /// The data of an `attest` request: bytes that the asker picks.
    pub const Attest = struct {
        bytes: [64]u8,

        pub const len = 64;

        pub fn encode(self: Attest, out: []u8) []u8 {
            @memcpy(out[0..len], &self.bytes);
            return out[0..len];
        }

        pub fn decode(data: []const u8) ?Attest {
            if (data.len != len) return null;
            return .{ .bytes = data[0..len].* };
        }
    };

    pub const evidence_len = 448;
    /// The part of the signature that fits in an `attest` reply.
    pub const signature_start_len = 3640;
    pub const signature_len = 4627;

    /// The data of an `attest` reply: the evidence, which is opaque to the
    /// driver, and the first part of its signature.
    pub const Attested = struct {
        evidence: *const [evidence_len]u8,
        signature_start: *const [signature_start_len]u8,

        pub const len = evidence_len + signature_start_len;

        pub fn encode(self: Attested, out: []u8) []u8 {
            @memcpy(out[0..evidence_len], self.evidence);
            @memcpy(out[evidence_len..len], self.signature_start);
            return out[0..len];
        }

        pub fn decode(data: []const u8) ?Attested {
            if (data.len != len) return null;
            return .{ .evidence = data[0..evidence_len], .signature_start = data[evidence_len..len] };
        }
    };

    /// The data of an `attest_rest` reply: the end of the signature.
    pub const AttestRest = struct {
        signature_end: *const [len]u8,

        pub const len = signature_len - signature_start_len;

        pub fn encode(self: AttestRest, out: []u8) []u8 {
            @memcpy(out[0..len], self.signature_end);
            return out[0..len];
        }

        pub fn decode(data: []const u8) ?AttestRest {
            if (data.len != len) return null;
            return .{ .signature_end = data[0..len] };
        }
    };

    pub const label_len = 32;
    /// A blob is this much longer than its message: a header and a tag.
    pub const blob_overhead = 80;
    pub const max_sealed = 3968;

    pub const slot_count = 32;
    pub const table_blob_len = 240;
    /// The most bytes to or from the storage part in one exchange.
    pub const max_exchange = 512;

    /// The data of a `counter_step` request.
    pub const CounterStep = struct {
        what: What,
        /// The last answer of the storage part. Only `answer` has these bytes.
        answer: []const u8 = &.{},

        pub const What = enum(u8) { start = 1, answer = 2, raise = 3, set_up = 4 };

        pub fn encode(self: CounterStep, out: []u8) []u8 {
            out[0..4].* = .{ @backingInt(self.what), 0, 0, 0 };
            @memmove(out[4..][0..self.answer.len], self.answer);
            return out[0 .. 4 + self.answer.len];
        }

        pub fn decode(data: []const u8) ?CounterStep {
            if (data.len < 4 or data.len - 4 > max_exchange or !std.mem.allEqual(u8, data[1..4], 0)) return null;
            const what: What = switch (data[0]) {
                1...4 => @fromBackingInt(data[0]),
                else => return null,
            };
            if (what != .answer and data.len != 4) return null;
            return .{ .what = what, .answer = data[4..] };
        }
    };

    /// The data of a `counter_step` reply.
    pub const CounterReply = struct {
        state: State,
        /// The number of bytes to read from the part.
        read_len: u16,
        count: u32,
        /// The bytes to send to the part. They can have a key.
        send: []const u8,

        pub const State = enum(u8) { done = 0, exchange = 1 };

        pub fn encode(self: CounterReply, out: []u8) []u8 {
            out[0..2].* = .{ @backingInt(self.state), 0 };
            std.mem.writeInt(u16, out[2..4], self.read_len, .little);
            std.mem.writeInt(u32, out[4..8], self.count, .little);
            @memcpy(out[8..][0..self.send.len], self.send);
            return out[0 .. 8 + self.send.len];
        }

        pub fn decode(data: []const u8) ?CounterReply {
            if (data.len < 8 or data.len - 8 > max_exchange or data[1] != 0) return null;
            const state: State = switch (data[0]) {
                0 => .done,
                1 => .exchange,
                else => return null,
            };
            const read_len = std.mem.readInt(u16, data[2..4], .little);
            if (read_len > max_exchange) return null;
            if (state == .done and (read_len != 0 or data.len != 8)) return null;
            return .{ .state = state, .read_len = read_len, .count = std.mem.readInt(u32, data[4..8], .little), .send = data[8..] };
        }
    };

    /// The data of a `seal` request. Bits 0 and 1 of `reports` choose report
    /// registers that the blob is bound to. A `slot` of 1 to `slot_count` gives
    /// replay protection, and 0 gives none.
    pub const Seal = struct {
        reports: u8,
        slot: u8,
        label: *const [label_len]u8,
        message: []const u8,

        const fixed_len = 4 + label_len;

        pub fn encode(self: Seal, out: []u8) []u8 {
            out[0..4].* = .{ self.reports, self.slot, 0, 0 };
            @memcpy(out[4..fixed_len], self.label);
            @memcpy(out[fixed_len..][0..self.message.len], self.message);
            return out[0 .. fixed_len + self.message.len];
        }

        pub fn decode(data: []const u8) ?Seal {
            if (data.len <= fixed_len or data.len - fixed_len > max_sealed) return null;
            if (data[1] > slot_count or !std.mem.allEqual(u8, data[2..4], 0)) return null;
            return .{ .reports = data[0], .slot = data[1], .label = data[4..fixed_len], .message = data[fixed_len..] };
        }
    };

    /// The data of an `unseal` request. The blob is opaque to the host.
    pub const Unseal = struct {
        label: *const [label_len]u8,
        blob: []const u8,

        pub fn encode(self: Unseal, out: []u8) []u8 {
            @memcpy(out[0..label_len], self.label);
            @memcpy(out[label_len..][0..self.blob.len], self.blob);
            return out[0 .. label_len + self.blob.len];
        }

        pub fn decode(data: []const u8) ?Unseal {
            if (data.len < label_len) return null;
            const blob = data[label_len..];
            if (blob.len <= blob_overhead or blob.len > max_sealed + blob_overhead) return null;
            return .{ .label = data[0..label_len], .blob = blob };
        }
    };

    /// The data of an `extend` request: a hash for one report register.
    pub const Extend = struct {
        register: u8,
        hash: *const [32]u8,

        pub const len = 36;

        pub fn encode(self: Extend, out: []u8) []u8 {
            out[0..4].* = .{ self.register, 0, 0, 0 };
            @memcpy(out[4..len], self.hash);
            return out[0..len];
        }

        pub fn decode(data: []const u8) ?Extend {
            if (data.len != len or !std.mem.allEqual(u8, data[1..4], 0)) return null;
            return .{ .register = data[0], .hash = data[4..len] };
        }
    };

    /// The data of an `extend` reply: the new value of the register.
    pub const Extended = struct {
        value: *const [32]u8,

        pub const len = 32;

        pub fn encode(self: Extended, out: []u8) []u8 {
            @memcpy(out[0..len], self.value);
            return out[0..len];
        }

        pub fn decode(data: []const u8) ?Extended {
            if (data.len != len) return null;
            return .{ .value = data[0..len] };
        }
    };

    pub const max_kem_secret = 2048;

    /// The data of a `kem_key` reply: an ML-KEM-1024 public key.
    pub const KemKey = struct {
        public_key: *const [1568]u8,

        pub const len = 1568;

        pub fn encode(self: KemKey, out: []u8) []u8 {
            @memcpy(out[0..len], self.public_key);
            return out[0..len];
        }

        pub fn decode(data: []const u8) ?KemKey {
            if (data.len != len) return null;
            return .{ .public_key = data[0..len] };
        }
    };

    /// The data of a `kem_open` request. The enclave removes its key at the
    /// first one, also after an error.
    pub const KemOpen = struct {
        /// The reply is a blob from `seal` and not the plain secret.
        sealed: bool,
        /// As in `Seal`.
        reports: u8,
        label: *const [label_len]u8,
        ciphertext: *const [1568]u8,
        tag: *const [16]u8,
        /// The encrypted secret.
        secret: []const u8,

        const fixed_len = 4 + label_len + 1568 + 16;

        pub fn encode(self: KemOpen, out: []u8) []u8 {
            out[0..4].* = .{ @intFromBool(self.sealed), self.reports, 0, 0 };
            @memcpy(out[4..36], self.label);
            @memcpy(out[36..1604], self.ciphertext);
            @memcpy(out[1604..fixed_len], self.tag);
            @memcpy(out[fixed_len..][0..self.secret.len], self.secret);
            return out[0 .. fixed_len + self.secret.len];
        }

        pub fn decode(data: []const u8) ?KemOpen {
            if (data.len <= fixed_len or data.len - fixed_len > max_kem_secret) return null;
            if (data[0] > 1 or data[2] != 0 or data[3] != 0) return null;
            return .{
                .sealed = data[0] == 1,
                .reports = data[1],
                .label = data[4..36],
                .ciphertext = data[36..1604],
                .tag = data[1604..fixed_len],
                .secret = data[fixed_len..],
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

/// Why a request did not succeed.
pub const Failure = union(enum) {
    /// The ASP answered with a status that is not `ok`.
    status: protocol.Status,
    /// Call `acknowledge` before the next request.
    restarted,
    closed,
    timeout,
    send: SendError,
    /// The reply is not an answer to the request.
    bad_reply,
    /// The length of the image does not fit its manifest.
    bad_image,
    /// The output does not fit the result. Nothing was sent.
    buffer_too_small,
};

/// A command that burns fuses gets this many times the limit of the caller.
pub const burn_wait_factor = 10;

fn burnLimit(limit: Limit) Limit {
    return switch (limit) {
        .polls => |polls| .{ .polls = polls *| burn_wait_factor },
        .time => |t| .{ .time = .{ .now_us = t.now_us, .us = t.us *| burn_wait_factor } },
    };
}

pub const ProvisionResult = union(enum) { ok: protocol.Provisioned, failed: Failure };
pub const FloorResult = union(enum) { ok: protocol.Floors, failed: Failure };
pub const ChallengeResult = union(enum) { ok: [protocol.JtagChallenge.len]u8, failed: Failure };
pub const KeyResult = union(enum) { ok: u32, failed: Failure };
pub const SealResult = union(enum) { ok: []u8, failed: Failure };
pub const ReportResult = union(enum) { ok: [protocol.Extended.len]u8, failed: Failure };

/// The most exchanges with the storage part in one counter step.
pub const max_exchanges = 16;

pub const CounterResult = union(enum) {
    /// The count of the counter.
    ok: u32,
    failed: Failure,
    /// The error of the function of the caller.
    exchange_failed: anyerror,
    too_many_exchanges,
};

/// Who serves the channel.
pub const Peer = union(enum) { rom, firmware, failed: Failure };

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
        try self.ready();
        self.channel.store(message);
        try self.submit();
    }

    // Waits until the host can write a message.
    fn ready(self: *Host) SendError!void {
        var status = self.channel.get(reg.status);
        var polls: u32 = clear_polls;
        while (status & status_clearing != 0 and polls > 0) : (polls -= 1)
            status = self.channel.get(reg.status);
        if (status & status_closed != 0) return error.Closed;
        if (status & status_restarted != 0) return self.report(SendError, status_restarted, error.Restarted);
        if (status & status_clearing != 0) return error.Clearing;
        if (status & status_asp_owns != 0) return error.Busy;
    }

    // Gives the written message to the ASP.
    fn submit(self: *Host) SendError!void {
        self.channel.set(reg.control, host_send);
        // A send that the hardware takes clears these.
        self.reported &= status_restarted;

        const status = self.channel.get(reg.status);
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

    /// Loads a firmware image through the boot ROM: the manifest, then the
    /// data. `limit` applies to each request. Null means that the ROM started
    /// the firmware.
    pub fn loadImage(self: *Host, buf: *[buffer_len]u8, image: []const u8, limit: Limit) ?Failure {
        const manifest_len = protocol.manifest_len;
        if (image.len < manifest_len) return .bad_image;
        const size = std.mem.readInt(u32, image[8..12], .little);
        const data = image[manifest_len..];
        if (size != data.len or size % 4 != 0) return .bad_image;

        const body = buf[protocol.header_len..];
        @memcpy(body[0..manifest_len], image[0..manifest_len]);
        switch (self.exchange(buf, .load_start, manifest_len, limit)) {
            .failed => |failure| return failure,
            .data => {},
        }
        var offset: usize = 0;
        while (offset < data.len) {
            const n = @min(data.len - offset, protocol.max_load_part);
            const part = protocol.LoadData{ .offset = @intCast(offset), .bytes = data[offset..][0..n] };
            switch (self.exchange(buf, .load_data, part.encode(body).len, limit)) {
                .failed => |failure| return failure,
                .data => {},
            }
            offset += n;
        }
        return switch (self.exchange(buf, .load_run, 0, limit)) {
            .failed => |failure| failure,
            .data => null,
        };
    }

    /// Asks the ASP firmware to check the main firmware in DRAM. The image must
    /// be in DRAM before the call, not only in a cache. Null means that the
    /// check starts: the ASP then resets the harts, so wait for that reset.
    pub fn startCheck(self: *Host, buf: *[buffer_len]u8, manifest_address: u32, limit: Limit) ?Failure {
        const data = protocol.CheckStart{ .manifest_address = manifest_address };
        const len = data.encode(buf[protocol.header_len..]).len;
        return switch (self.exchange(buf, .check_start, len, limit)) {
            .failed => |failure| failure,
            .data => null,
        };
    }

    /// Burns the root key hashes into a blank chip, through the boot ROM. It
    /// works only one time, and the chip then needs a reset. After a `timeout`
    /// or `restarted` failure, the state of the fuses is not known.
    pub fn provision(self: *Host, buf: *[buffer_len]u8, key_hashes: [2][32]u8, limit: Limit) ProvisionResult {
        const request = protocol.Provision{ .key_hashes = key_hashes };
        const len = request.encode(buf[protocol.header_len..]).len;
        return switch (self.exchange(buf, .provision, len, burnLimit(limit))) {
            .failed => |failure| .{ .failed = failure },
            .data => |data| if (protocol.Provisioned.decode(data)) |result|
                .{ .ok = result }
            else
                .{ .failed = .bad_reply },
        };
    }

    /// Asks the firmware to burn the version floors.
    pub fn raiseFloor(self: *Host, buf: *[buffer_len]u8, limit: Limit) FloorResult {
        return switch (self.exchange(buf, .raise_floor, 0, burnLimit(limit))) {
            .failed => |failure| .{ .failed = failure },
            .data => |data| if (protocol.Floors.decode(data)) |floors|
                .{ .ok = floors }
            else
                .{ .failed = .bad_reply },
        };
    }

    /// Closes the serial input, locks JTAG, or both, for ever.
    pub fn closeAccess(self: *Host, buf: *[buffer_len]u8, what: protocol.Close, limit: Limit) ?Failure {
        const len = what.encode(buf[protocol.header_len..]).len;
        const result = self.exchange(buf, .close, len, burnLimit(limit));
        // The request has the password.
        std.crypto.secureZero(u8, buf[protocol.header_len..][0..len]);
        return switch (result) {
            .failed => |failure| failure,
            .data => null,
        };
    }

    /// Gets the challenge for one `unlockJtag` try.
    pub fn jtagChallenge(self: *Host, buf: *[buffer_len]u8, limit: Limit) ChallengeResult {
        return switch (self.exchange(buf, .jtag_challenge, 0, limit)) {
            .failed => |failure| .{ .failed = failure },
            .data => |data| if (protocol.JtagChallenge.decode(data)) |challenge|
                .{ .ok = challenge.bytes }
            else
                .{ .failed = .bad_reply },
        };
    }

    /// Opens JTAG with the LMS public key and signature in `proof`. The ASP
    /// checks them. A challenge permits one try, also when it fails.
    pub fn unlockJtag(self: *Host, buf: *[buffer_len]u8, proof: *const [protocol.JtagUnlock.len]u8, limit: Limit) ?Failure {
        @memcpy(buf[protocol.header_len..][0..proof.len], proof);
        return switch (self.exchange(buf, .jtag_unlock, proof.len, limit)) {
            .failed => |failure| failure,
            .data => null,
        };
    }

    /// Copies the public attestation key to `out`. The first use after a boot
    /// also makes the key, which takes more time.
    pub fn attestKey(self: *Host, buf: *[buffer_len]u8, out: *[2592]u8, limit: Limit) KeyResult {
        const data = switch (self.exchange(buf, .attest_key, 0, limit)) {
            .failed => |failure| return .{ .failed = failure },
            .data => |data| data,
        };
        const key = protocol.AttestKey.decode(data) orelse return .{ .failed = .bad_reply };
        @memcpy(out, key.public_key);
        return .{ .ok = key.security_version };
    }

    /// Gets the evidence for `bytes` and its signature, in two requests. The
    /// ASP signs in software and the time is random, so give a long limit: some
    /// runs take more than 5 s at 75 MHz. After a failure, `evidence` and
    /// `signature` are not valid.
    pub fn attest(
        self: *Host,
        buf: *[buffer_len]u8,
        bytes: *const [64]u8,
        evidence: *[protocol.evidence_len]u8,
        signature: *[protocol.signature_len]u8,
        limit: Limit,
    ) ?Failure {
        const request = protocol.Attest{ .bytes = bytes.* };
        const len = request.encode(buf[protocol.header_len..]).len;
        const first = switch (self.exchange(buf, .attest, len, limit)) {
            .failed => |failure| return failure,
            .data => |data| protocol.Attested.decode(data) orelse return .bad_reply,
        };
        @memcpy(evidence, first.evidence);
        @memcpy(signature[0..first.signature_start.len], first.signature_start);

        const rest = switch (self.exchange(buf, .attest_rest, 0, limit)) {
            .failed => |failure| return failure,
            .data => |data| protocol.AttestRest.decode(data) orelse return .bad_reply,
        };
        @memcpy(signature[first.signature_start.len..], rest.signature_end);
        return null;
    }

    /// Seals a message under `label` and copies the blob to `out`. It clears
    /// `buf`, which has the plain message. See `protocol.Seal` for
    /// `reports` and `slot`.
    pub fn seal(
        self: *Host,
        buf: *[buffer_len]u8,
        reports: u8,
        slot: u8,
        label: *const [protocol.label_len]u8,
        message: []const u8,
        out: []u8,
        limit: Limit,
    ) SealResult {
        defer std.crypto.secureZero(u8, buf);
        if (message.len == 0 or message.len > protocol.max_sealed) return .{ .failed = .{ .send = error.BadLength } };
        const request = protocol.Seal{ .reports = reports, .slot = slot, .label = label, .message = message };
        const len = request.encode(buf[protocol.header_len..]).len;
        return self.transform(buf, .seal, len, message.len + protocol.blob_overhead, out, limit);
    }

    /// Opens a blob from `seal` and copies the message to `out`. It clears
    /// `buf` and the mailbox buffer, which have the plain message.
    pub fn unseal(
        self: *Host,
        buf: *[buffer_len]u8,
        label: *const [protocol.label_len]u8,
        blob: []const u8,
        out: []u8,
        limit: Limit,
    ) SealResult {
        defer std.crypto.secureZero(u8, buf);
        if (blob.len <= protocol.blob_overhead or blob.len > protocol.max_sealed + protocol.blob_overhead)
            return .{ .failed = .{ .send = error.BadLength } };
        const request = protocol.Unseal{ .label = label, .blob = blob };
        const len = request.encode(buf[protocol.header_len..]).len;
        defer self.wipe();
        return self.transform(buf, .unseal, len, blob.len - protocol.blob_overhead, out, limit);
    }

    // Writes zeros over the mailbox buffer, if the host owns it.
    fn wipe(self: Host) void {
        if (self.channel.get(reg.status) & status_asp_owns != 0) return;
        var i: usize = 0;
        while (i < buffer_len) : (i += 4) self.channel.set(buffer_offset + i, 0);
    }

    // Sends a request whose reply has a known length, and copies the reply out.
    fn transform(
        self: *Host,
        buf: *[buffer_len]u8,
        command: protocol.Command,
        len: usize,
        reply_len: usize,
        out: []u8,
        limit: Limit,
    ) SealResult {
        if (out.len < reply_len) return .{ .failed = .buffer_too_small };
        switch (self.exchange(buf, command, len, limit)) {
            .failed => |failure| return .{ .failed = failure },
            .data => |data| {
                if (data.len != reply_len) return .{ .failed = .bad_reply };
                @memcpy(out[0..reply_len], data);
                return .{ .ok = out[0..reply_len] };
            },
        }
    }

    /// Adds a hash to a report register and gives its new value.
    pub fn extend(self: *Host, buf: *[buffer_len]u8, register: u8, hash: *const [32]u8, limit: Limit) ReportResult {
        const request = protocol.Extend{ .register = register, .hash = hash };
        const len = request.encode(buf[protocol.header_len..]).len;
        return switch (self.exchange(buf, .extend, len, limit)) {
            .failed => |failure| .{ .failed = failure },
            .data => |data| if (protocol.Extended.decode(data)) |result|
                .{ .ok = result.value.* }
            else
                .{ .failed = .bad_reply },
        };
    }

    /// Locks the report registers against more hashes.
    pub fn lockReports(self: *Host, buf: *[buffer_len]u8, limit: Limit) ?Failure {
        return switch (self.exchange(buf, .lock_reports, 0, limit)) {
            .failed => |failure| failure,
            .data => null,
        };
    }

    /// Runs one counter operation. The ASP cannot reach the storage part, so
    /// `transfer` sends the bytes to it and fills `answer`, and also does the
    /// busy wait. `limit` applies to each request. It clears `buf` and the
    /// mailbox buffer, because `set_up` sends a key in the clear.
    pub fn stepCounter(
        self: *Host,
        buf: *[buffer_len]u8,
        what: protocol.CounterStep.What,
        context: anytype,
        comptime transfer: fn (@TypeOf(context), send: []const u8, answer: []u8) anyerror!void,
        limit: Limit,
    ) CounterResult {
        defer std.crypto.secureZero(u8, buf);
        var request = protocol.CounterStep{ .what = what };
        var exchanges: u32 = 0;
        while (true) : (exchanges += 1) {
            const len = request.encode(buf[protocol.header_len..]).len;
            const result = self.exchange(buf, .counter_step, len, limit);
            self.wipe();
            const data = switch (result) {
                .failed => |failure| return .{ .failed = failure },
                .data => |data| data,
            };
            const reply = protocol.CounterReply.decode(data) orelse return .{ .failed = .bad_reply };
            if (reply.state == .done) return .{ .ok = reply.count };
            if (exchanges == max_exchanges) return .too_many_exchanges;
            // The upper half of `buf` is free: `send` is in the lower half.
            const answer = buf[buffer_len / 2 ..][0..reply.read_len];
            transfer(context, reply.send, answer) catch |err| return .{ .exchange_failed = err };
            request = .{ .what = .answer, .answer = answer };
        }
    }

    /// Copies the slot table to `out`, sealed.
    pub fn saveTable(self: *Host, buf: *[buffer_len]u8, out: *[protocol.table_blob_len]u8, limit: Limit) ?Failure {
        switch (self.exchange(buf, .save_table, 0, limit)) {
            .failed => |failure| return failure,
            .data => |data| {
                if (data.len != out.len) return .bad_reply;
                @memcpy(out, data);
                return null;
            },
        }
    }

    /// Loads a table from `saveTable`. Null gives an empty table.
    pub fn loadTable(self: *Host, buf: *[buffer_len]u8, blob: ?*const [protocol.table_blob_len]u8, limit: Limit) ?Failure {
        var len: usize = 0;
        if (blob) |b| {
            @memcpy(buf[protocol.header_len..][0..b.len], b);
            len = b.len;
        }
        return switch (self.exchange(buf, .load_table, len, limit)) {
            .failed => |failure| failure,
            .data => null,
        };
    }

    /// Asks the ASP firmware to check the signed manifest of the FSBL. The
    /// words go from `manifest`, which can be flash, to the mailbox.
    pub fn checkLoader(self: *Host, manifest: *const volatile [protocol.manifest_len / 4]u32, limit: Limit) ?Failure {
        self.ready() catch |err| return sendFailure(err);
        var header: [protocol.header_len]u8 = undefined;
        (protocol.Header{ .command = .check_loader }).encode(&header);
        self.channel.set(buffer_offset, std.mem.readInt(u32, header[0..4], .little));
        self.channel.set(buffer_offset + 4, std.mem.readInt(u32, header[4..8], .little));
        for (0..manifest.len) |i|
            self.channel.set(buffer_offset + header.len + i * 4, std.mem.littleToNative(u32, manifest[i]));
        self.channel.set(reg.length, header.len + protocol.manifest_len);
        self.submit() catch |err| return sendFailure(err);
        return switch (self.receive(&header, .check_loader, limit)) {
            .failed => |failure| failure,
            .data => null,
        };
    }

    /// Copies the public key for one `kemOpen` to `out`.
    pub fn kemKey(self: *Host, buf: *[buffer_len]u8, out: *[protocol.KemKey.len]u8, limit: Limit) ?Failure {
        const data = switch (self.exchange(buf, .kem_key, 0, limit)) {
            .failed => |failure| return failure,
            .data => |data| data,
        };
        const key = protocol.KemKey.decode(data) orelse return .bad_reply;
        @memcpy(out, key.public_key);
        return null;
    }

    /// Opens a secret that the sender encrypted to the key from `kemKey`, and
    /// copies the secret or its blob to `out`. The enclave removes the key at
    /// the first request, so this does not send it again. It clears `buf` and
    /// the mailbox buffer.
    pub fn kemOpen(
        self: *Host,
        buf: *[buffer_len]u8,
        request: protocol.KemOpen,
        out: []u8,
        limit: Limit,
    ) SealResult {
        defer std.crypto.secureZero(u8, buf);
        if (request.secret.len == 0 or request.secret.len > protocol.max_kem_secret)
            return .{ .failed = .{ .send = error.BadLength } };
        const reply_len = request.secret.len + if (request.sealed) @as(usize, protocol.blob_overhead) else 0;
        const len = request.encode(buf[protocol.header_len..]).len;
        defer self.wipe();
        return self.transform(buf, .kem_open, len, reply_len, out, limit);
    }

    /// Only the boot ROM lists `load_start` in its hello reply.
    pub fn peer(self: *Host, buf: *[buffer_len]u8, limit: Limit) Peer {
        const data = switch (self.exchange(buf, .hello, 0, limit)) {
            .failed => |failure| return .{ .failed = failure },
            .data => |data| data,
        };
        const list = protocol.Hello.decode(data) orelse return .{ .failed = .bad_reply };
        var i: usize = 0;
        while (list.command(i)) |command| : (i += 1) {
            if (command == .load_start) return .rom;
        }
        return .firmware;
    }

    const Exchange = union(enum) { data: []const u8, failed: Failure };

    // Sends the `len` bytes of data that are in `buf` after the header, and
    // gives the data of the reply.
    fn exchange(self: *Host, buf: *[buffer_len]u8, command: protocol.Command, len: usize, limit: Limit) Exchange {
        (protocol.Header{ .command = command }).encode(buf);
        self.send(buf[0 .. protocol.header_len + len]) catch |err| return .{ .failed = sendFailure(err) };
        return self.receive(buf, command, limit);
    }

    fn sendFailure(err: SendError) Failure {
        return switch (err) {
            error.Restarted => .restarted,
            error.Closed => .closed,
            else => .{ .send = err },
        };
    }

    // Waits for the reply to `command` and copies it to `out`.
    fn receive(self: *Host, out: []u8, command: protocol.Command, limit: Limit) Exchange {
        switch (self.wait(limit)) {
            .reply => {},
            .pending => return .{ .failed = .timeout },
            .restarted => return .{ .failed = .restarted },
            .closed => return .{ .failed = .closed },
            .bad_length => return .{ .failed = .{ .send = error.BadLength } },
        }
        const reply = self.read(out) catch |err| return .{ .failed = switch (err) {
            error.Lost => .restarted,
            else => .bad_reply,
        } };
        self.acknowledge();
        const header = protocol.Header.decode(reply) orelse return .{ .failed = .bad_reply };
        if (header.status != .ok) return .{ .failed = .{ .status = header.status } };
        if (header.version != protocol.version or header.command != command) return .{ .failed = .bad_reply };
        return .{ .data = reply[protocol.header_len..] };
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
    status_reads: usize = 0,
    server: ?*Rom = null,

    fn reset(self: *Fake) void {
        self.* = .{ .clearing = 3, .server = self.server };
    }

    fn status(self: *Fake) u32 {
        self.status_reads += 1;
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
                        if (self.server) |server| server.serve(self);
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

fn testSignature() [4627]u8 {
    var signature: [4627]u8 = undefined;
    for (&signature, 0..) |*b, i| b.* = @truncate(i *% 11);
    return signature;
}

// Plays the ASP: it answers each request as soon as the host sends it.
const Rom = struct {
    lists_load: bool = true,
    requests: u32 = 0,
    /// The request, counted from 0, that gets `status`.
    fail_at: ?u32 = null,
    status: protocol.Status = .bad_hash,
    /// The request at which the ASP restarts.
    restart_at: ?u32 = null,
    received: [16384]u8 = undefined,
    received_len: usize = 0,
    ran: bool = false,
    checked: ?u32 = null,
    closed: ?protocol.Close = null,
    short_reply: bool = false,
    long_reply: bool = false,
    exchanges: u32 = 0,
    answers: u32 = 0,
    first_step: ?protocol.CounterStep.What = null,
    table_len: ?usize = null,
    register: ?u8 = null,
    reports: ?u8 = null,
    locked: bool = false,
    proof: [1668]u8 = @splat(0),

    fn serve(self: *Rom, fake: *Fake) void {
        const index = self.requests;
        self.requests += 1;
        if (self.restart_at == index) return fake.reset();

        const asp = Asp.bind(fake.aspPort(), 0).?;
        var buf: [buffer_len]u8 = undefined;
        const request = (asp.take(&buf) catch unreachable).?;
        const header = protocol.Header.decode(request).?;
        const data = request[protocol.header_len..];

        var reply: [buffer_len]u8 = undefined;
        var len: usize = protocol.header_len;
        var status: protocol.Status = .ok;
        switch (header.command) {
            .hello => {
                const commands: []const protocol.Command = if (self.lists_load) &.{ .hello, .load_start } else &.{ .hello, .identity };
                len += protocol.Hello.encode(reply[protocol.header_len..], commands).len;
            },
            .load_start => if (data.len != protocol.manifest_len) {
                status = .bad_length;
            } else {
                self.received_len = 0;
            },
            .load_data => if (protocol.LoadData.decode(data)) |part| {
                if (part.offset != self.received_len) status = .wrong_state else {
                    @memcpy(self.received[self.received_len..][0..part.bytes.len], part.bytes);
                    self.received_len += part.bytes.len;
                }
            } else {
                status = .bad_length;
            },
            .load_run => self.ran = true,
            .check_start => if (protocol.CheckStart.decode(data)) |check| {
                self.checked = check.manifest_address;
            } else {
                status = .bad_length;
            },
            .provision => if (protocol.Provision.decode(data)) |keys| {
                const result = protocol.Provisioned{ .wrong_bits = 2, .key_hashes = keys.key_hashes };
                len += result.encode(reply[protocol.header_len..]).len;
            } else {
                status = .bad_length;
            },
            .attest_key => {
                var key: [2592]u8 = undefined;
                for (&key, 0..) |*b, i| b.* = @truncate(i *% 3);
                len += (protocol.AttestKey{ .security_version = 6, .public_key = &key }).encode(reply[protocol.header_len..]).len;
            },
            // The evidence starts with the bytes of the asker.
            .attest => if (protocol.Attest.decode(data)) |asked| {
                var evidence: [protocol.evidence_len]u8 = @splat(0);
                @memcpy(evidence[0..64], &asked.bytes);
                const signature = testSignature();
                const result = protocol.Attested{ .evidence = &evidence, .signature_start = signature[0..protocol.signature_start_len] };
                len += result.encode(reply[protocol.header_len..]).len;
            } else {
                status = .bad_length;
            },
            .attest_rest => {
                const signature = testSignature();
                len += (protocol.AttestRest{ .signature_end = signature[protocol.signature_start_len..] }).encode(reply[protocol.header_len..]).len;
            },
            // The blob is 80 fixed bytes, then the message with all bits flipped.
            .seal => if (protocol.Seal.decode(data)) |asked| {
                self.reports = asked.reports;
                const blob = reply[protocol.header_len..][0 .. protocol.blob_overhead + asked.message.len];
                @memset(blob[0..protocol.blob_overhead], 0x77);
                for (blob[protocol.blob_overhead..], asked.message) |*to, from| to.* = ~from;
                len += blob.len;
            } else {
                status = .bad_length;
            },
            .unseal => if (protocol.Unseal.decode(data)) |asked| {
                const message = reply[protocol.header_len..][0 .. asked.blob.len - protocol.blob_overhead];
                for (message, asked.blob[protocol.blob_overhead..]) |*to, from| to.* = ~from;
                len += message.len;
            } else {
                status = .bad_length;
            },
            .extend => if (protocol.Extend.decode(data)) |asked| {
                self.register = asked.register;
                var value = asked.hash.*;
                for (&value) |*b| b.* = ~b.*;
                len += (protocol.Extended{ .value = &value }).encode(reply[protocol.header_len..]).len;
            } else {
                status = .bad_length;
            },
            .lock_reports => self.locked = true,
            .counter_step => if (protocol.CounterStep.decode(data)) |step| {
                if (step.what == .answer) {
                    self.answers += 1;
                    const wanted: [3]u8 = @splat(@intCast(0xa0 + self.answers - 1));
                    if (!std.mem.eql(u8, step.answer, &wanted)) status = .bad_header;
                } else {
                    self.first_step = step.what;
                    self.answers = 0;
                }
                const send = [_]u8{ 0xc0, @intCast(self.answers) };
                const next: protocol.CounterReply = if (self.answers < self.exchanges)
                    .{ .state = .exchange, .read_len = 3, .count = 0, .send = &send }
                else
                    .{ .state = .done, .read_len = 0, .count = 41, .send = &.{} };
                len += next.encode(reply[protocol.header_len..]).len;
            } else {
                status = .bad_length;
            },
            .save_table => {
                @memset(reply[protocol.header_len..][0..protocol.table_blob_len], 0x7b);
                len += protocol.table_blob_len;
            },
            .load_table => self.table_len = data.len,
            .check_loader => if (data.len != protocol.manifest_len) {
                status = .bad_length;
            } else {
                @memcpy(self.received[0..data.len], data);
                self.received_len = data.len;
                if (self.long_reply) len += 4;
            },
            .kem_key => {
                @memset(reply[protocol.header_len..][0..1568], 0x6b);
                len += 1568;
            },
            .kem_open => if (protocol.KemOpen.decode(data)) |asked| {
                const extra: usize = if (asked.sealed) protocol.blob_overhead else 0;
                const result = reply[protocol.header_len..][0 .. extra + asked.secret.len];
                @memset(result[0..extra], 0x77);
                for (result[extra..], asked.secret) |*to, from| to.* = ~from;
                len += result.len;
            } else {
                status = .bad_length;
            },
            .raise_floor => len += (protocol.Floors{ .enclave = 7, .main = 9 }).encode(reply[protocol.header_len..]).len,
            .jtag_challenge => len += (protocol.JtagChallenge{ .bytes = @splat(0x44) }).encode(reply[protocol.header_len..]).len,
            .jtag_unlock => if (protocol.JtagUnlock.decode(data) != null) {
                @memcpy(&self.proof, data);
            } else {
                status = .bad_length;
            },
            .close => if (protocol.Close.decode(data)) |close| {
                self.closed = close;
            } else {
                status = .bad_header;
            },
            else => status = .unknown_command,
        }
        if (self.short_reply) len -= 1;
        if (self.fail_at == index) status = self.status;
        (protocol.Header{ .command = header.command, .status = status }).encode(&reply);
        asp.reply(reply[0..len]) catch unreachable;
    }
};

const test_data_len = 10000;

fn testImage(out: *[protocol.manifest_len + test_data_len]u8) void {
    for (out, 0..) |*b, i| b.* = @truncate(i *% 13);
    std.mem.writeInt(u32, out[8..12], test_data_len, .little);
}

test "asp_mailbox loads an image in parts" {
    var rom = Rom{};
    var fake = Fake{ .server = &rom };
    var host = Host.bind(fake.host(), 0).?;
    var image: [protocol.manifest_len + test_data_len]u8 = undefined;
    testImage(&image);
    var buf: [buffer_len]u8 = undefined;

    try std.testing.expectEqual(@as(?Failure, null), host.loadImage(&buf, &image, .{ .polls = 4 }));
    // Start, three parts and run.
    try std.testing.expectEqual(@as(u32, 5), rom.requests);
    try std.testing.expectEqualSlices(u8, image[protocol.manifest_len..], rom.received[0..rom.received_len]);
    try std.testing.expect(rom.ran);
}

test "asp_mailbox stops a load at a bad status" {
    var rom = Rom{ .fail_at = 2 };
    var fake = Fake{ .server = &rom };
    var host = Host.bind(fake.host(), 0).?;
    var image: [protocol.manifest_len + test_data_len]u8 = undefined;
    testImage(&image);
    var buf: [buffer_len]u8 = undefined;

    try std.testing.expectEqual(Failure{ .status = .bad_hash }, host.loadImage(&buf, &image, .{ .polls = 4 }).?);
    try std.testing.expectEqual(@as(u32, 3), rom.requests);
    // The next load starts again from the manifest.
    rom = .{};
    try std.testing.expectEqual(@as(?Failure, null), host.loadImage(&buf, &image, .{ .polls = 4 }));
}

test "asp_mailbox reports a restart, a close and a timeout in a load" {
    var rom = Rom{ .restart_at = 2 };
    var fake = Fake{ .server = &rom };
    var host = Host.bind(fake.host(), 0).?;
    var image: [protocol.manifest_len + test_data_len]u8 = undefined;
    testImage(&image);
    var buf: [buffer_len]u8 = undefined;

    try std.testing.expectEqual(Failure.restarted, host.loadImage(&buf, &image, .{ .polls = 4 }).?);
    try std.testing.expectEqual(@as(u32, 3), rom.requests);
    host.acknowledge();

    fake.server = null;
    try std.testing.expectEqual(Failure.timeout, host.loadImage(&buf, &image, .{ .polls = 4 }).?);
    // The ASP still owns the buffer.
    try std.testing.expectEqual(Failure{ .send = error.Busy }, host.loadImage(&buf, &image, .{ .polls = 4 }).?);
    Asp.bind(fake.aspPort(), 0).?.close();
    try std.testing.expectEqual(Failure.closed, host.loadImage(&buf, &image, .{ .polls = 4 }).?);
}

test "asp_mailbox sends nothing of an image with a wrong length" {
    var rom = Rom{};
    var fake = Fake{ .server = &rom };
    var host = Host.bind(fake.host(), 0).?;
    var image: [protocol.manifest_len + test_data_len]u8 = undefined;
    testImage(&image);
    var buf: [buffer_len]u8 = undefined;

    for ([_][]const u8{ image[0..11], image[0 .. protocol.manifest_len - 1], image[0 .. image.len - 4] }) |short|
        try std.testing.expectEqual(Failure.bad_image, host.loadImage(&buf, short, .{ .polls = 4 }).?);
    std.mem.writeInt(u32, image[8..12], test_data_len - 2, .little);
    try std.testing.expectEqual(Failure.bad_image, host.loadImage(&buf, image[0 .. image.len - 2], .{ .polls = 4 }).?);
    try std.testing.expectEqual(@as(u32, 0), rom.requests);
}

test "asp_mailbox tells the ROM from the firmware" {
    var rom = Rom{};
    var fake = Fake{ .server = &rom };
    var host = Host.bind(fake.host(), 0).?;
    var buf: [buffer_len]u8 = undefined;
    try std.testing.expectEqual(Peer.rom, host.peer(&buf, .{ .polls = 4 }));
    rom.lists_load = false;
    try std.testing.expectEqual(Peer.firmware, host.peer(&buf, .{ .polls = 4 }));
    fake.server = null;
    try std.testing.expectEqual(Peer{ .failed = .timeout }, host.peer(&buf, .{ .polls = 4 }));
}

test "asp_mailbox protocol keeps the layout of a load part" {
    var out: [16]u8 = undefined;
    const part = protocol.LoadData{ .offset = 0x01020304, .bytes = &.{ 9, 8, 7, 6 } };
    try std.testing.expectEqualSlices(u8, &.{ 4, 3, 2, 1, 9, 8, 7, 6 }, part.encode(&out));
    try std.testing.expectEqualDeep(part, protocol.LoadData.decode(out[0..8]).?);
    try std.testing.expectEqual(@as(?protocol.LoadData, null), protocol.LoadData.decode(out[0..4]));
    try std.testing.expectEqual(@as(?protocol.LoadData, null), protocol.LoadData.decode(out[0..7]));
    var long: [4 + protocol.max_load_part + 4]u8 = @splat(0);
    try std.testing.expectEqual(@as(?protocol.LoadData, null), protocol.LoadData.decode(&long));
    try std.testing.expect(protocol.LoadData.decode(long[0 .. long.len - 4]) != null);
}

test "asp_mailbox protocol keeps the layout of a check start" {
    var out: [12]u8 = @splat(0xaa);
    const check = protocol.CheckStart{ .manifest_address = 0x01020304 };
    try std.testing.expectEqualSlices(u8, &.{ 4, 3, 2, 1, 0, 0, 0, 0 }, check.encode(&out));
    try std.testing.expectEqualDeep(check, protocol.CheckStart.decode(out[0..8]).?);
    try std.testing.expectEqual(@as(?protocol.CheckStart, null), protocol.CheckStart.decode(out[0..7]));
    try std.testing.expectEqual(@as(?protocol.CheckStart, null), protocol.CheckStart.decode(&out));
    out[7] = 1;
    try std.testing.expectEqual(@as(?protocol.CheckStart, null), protocol.CheckStart.decode(out[0..8]));
}

test "asp_mailbox asks for the check of the main firmware" {
    var rom = Rom{};
    var fake = Fake{ .server = &rom };
    var host = Host.bind(fake.host(), 0).?;
    var buf: [buffer_len]u8 = undefined;

    try std.testing.expectEqual(@as(?Failure, null), host.startCheck(&buf, 0x8000_1000, .{ .polls = 4 }));
    try std.testing.expectEqual(@as(u32, 1), rom.requests);
    try std.testing.expectEqual(@as(?u32, 0x8000_1000), rom.checked);
}

test "asp_mailbox reports why a check did not start" {
    var rom = Rom{ .fail_at = 0, .status = .wrong_state };
    var fake = Fake{ .server = &rom };
    var host = Host.bind(fake.host(), 0).?;
    var buf: [buffer_len]u8 = undefined;
    try std.testing.expectEqual(Failure{ .status = .wrong_state }, host.startCheck(&buf, 0x8000_0000, .{ .polls = 4 }).?);

    rom = .{ .restart_at = 0 };
    try std.testing.expectEqual(Failure.restarted, host.startCheck(&buf, 0x8000_0000, .{ .polls = 4 }).?);
    host.acknowledge();

    fake.server = null;
    try std.testing.expectEqual(Failure.timeout, host.startCheck(&buf, 0x8000_0000, .{ .polls = 4 }).?);
    Asp.bind(fake.aspPort(), 0).?.close();
    try std.testing.expectEqual(Failure.closed, host.startCheck(&buf, 0x8000_0000, .{ .polls = 4 }).?);
}

test "asp_mailbox protocol keeps the layout of the fuse commands" {
    var out: [72]u8 = undefined;

    const request = protocol.Provision{ .key_hashes = .{ @splat(0x11), @splat(0x22) } };
    const bytes = request.encode(&out);
    try std.testing.expectEqualSlices(u8, &(@as([32]u8, @splat(0x11)) ++ @as([32]u8, @splat(0x22))), bytes);
    try std.testing.expectEqualDeep(request, protocol.Provision.decode(bytes).?);
    try std.testing.expectEqual(@as(?protocol.Provision, null), protocol.Provision.decode(out[0..63]));

    const reply = protocol.Provisioned{ .wrong_bits = 0x01020304, .key_hashes = request.key_hashes };
    const read_back = reply.encode(&out);
    try std.testing.expectEqual(@as(usize, 68), read_back.len);
    try std.testing.expectEqualSlices(u8, &.{ 4, 3, 2, 1, 0x11 }, read_back[0..5]);
    try std.testing.expectEqualDeep(reply, protocol.Provisioned.decode(read_back).?);
    try std.testing.expectEqual(@as(?protocol.Provisioned, null), protocol.Provisioned.decode(out[0..67]));

    const floors = protocol.Floors{ .enclave = 3, .main = 5 };
    try std.testing.expectEqualSlices(u8, &.{ 3, 0, 0, 0, 5, 0, 0, 0 }, floors.encode(&out));
    try std.testing.expectEqualDeep(floors, protocol.Floors.decode(out[0..8]).?);
    try std.testing.expectEqual(@as(?protocol.Floors, null), protocol.Floors.decode(out[0..9]));

    const password: [16]u8 = "0123456789abcdef".*;
    const both = protocol.Close{ .serial_input = true, .jtag = true, .password = password };
    try std.testing.expectEqualSlices(u8, &(.{ 3, 0, 0, 0 } ++ password), both.encode(&out));
    try std.testing.expectEqualDeep(both, protocol.Close.decode(out[0..20]).?);
    try std.testing.expectEqual(@as(?protocol.Close, null), protocol.Close.decode(out[0..19]));
    try std.testing.expectEqual(@as(?protocol.Close, null), protocol.Close.decode(out[0..21]));
    // A zero password is good, also with the jtag bit.
    for ([_]protocol.Close{ .{ .jtag = true }, .{ .serial_input = true } }) |good|
        try std.testing.expectEqualDeep(good, protocol.Close.decode(good.encode(&out)).?);
    const zeros: [16]u8 = @splat(0);
    for ([_][20]u8{
        .{ 0, 0, 0, 0 } ++ zeros,
        .{ 4, 0, 0, 0 } ++ zeros,
        .{ 1, 0, 0, 1 } ++ zeros,
        .{ 1, 0, 0, 0 } ++ password,
        .{ 1, 0, 0, 0 } ++ zeros[0..15].* ++ .{1},
    }) |bad|
        try std.testing.expectEqual(@as(?protocol.Close, null), protocol.Close.decode(&bad));
    try std.testing.expectEqual(@as(?protocol.Close, null), protocol.Close.decode(&.{ 2, 0, 0, 0 }));

    try std.testing.expectEqual(@as(u32, 12), @backingInt(protocol.Status.no_entropy));
    try std.testing.expectEqual(@as(u32, 13), @backingInt(protocol.Status.bad_fuse));
}

test "asp_mailbox provisions, raises the floor and closes" {
    var rom = Rom{};
    var fake = Fake{ .server = &rom };
    var host = Host.bind(fake.host(), 0).?;
    var buf: [buffer_len]u8 = undefined;
    const hashes = [2][32]u8{ @splat(0x33), @splat(0) };

    const provisioned = host.provision(&buf, hashes, .{ .polls = 4 }).ok;
    try std.testing.expectEqual(@as(u32, 2), provisioned.wrong_bits);
    try std.testing.expectEqualDeep(hashes, provisioned.key_hashes);

    const floors = host.raiseFloor(&buf, .{ .polls = 4 }).ok;
    try std.testing.expectEqualDeep(protocol.Floors{ .enclave = 7, .main = 9 }, floors);

    try std.testing.expectEqual(@as(?Failure, null), host.closeAccess(&buf, .{ .jtag = true }, .{ .polls = 4 }));
    try std.testing.expectEqualDeep(@as(?protocol.Close, .{ .jtag = true }), rom.closed);
    try std.testing.expectEqual(@as(u32, 3), rom.requests);
}

test "asp_mailbox reports why a fuse command failed" {
    var rom = Rom{ .fail_at = 0, .status = .bad_fuse };
    var fake = Fake{ .server = &rom };
    var host = Host.bind(fake.host(), 0).?;
    var buf: [buffer_len]u8 = undefined;
    const bad_fuse = Failure{ .status = .bad_fuse };
    try std.testing.expectEqual(bad_fuse, host.provision(&buf, @splat(@splat(1)), .{ .polls = 4 }).failed);
    rom = .{ .fail_at = 0, .status = .no_entropy };
    try std.testing.expectEqual(Failure{ .status = .no_entropy }, host.raiseFloor(&buf, .{ .polls = 4 }).failed);
    rom = .{ .fail_at = 0, .status = .wrong_state };
    try std.testing.expectEqual(Failure{ .status = .wrong_state }, host.closeAccess(&buf, .{ .jtag = true }, .{ .polls = 4 }).?);
    rom = .{ .short_reply = true };
    try std.testing.expectEqual(Failure.bad_reply, host.provision(&buf, @splat(@splat(1)), .{ .polls = 4 }).failed);
    try std.testing.expectEqual(Failure.bad_reply, host.raiseFloor(&buf, .{ .polls = 4 }).failed);
}

test "asp_mailbox waits longer for a command that burns fuses" {
    var buf: [buffer_len]u8 = undefined;
    for (0..3) |i| {
        var fake = Fake{};
        var host = Host.bind(fake.host(), 0).?;
        const limit = Limit{ .time = .{ .now_us = fakeNow, .us = 1000 } };
        fake_us = 0;
        const failure = switch (i) {
            0 => host.provision(&buf, @splat(@splat(1)), limit).failed,
            1 => host.raiseFloor(&buf, limit).failed,
            else => host.closeAccess(&buf, .{ .jtag = true }, limit).?,
        };
        try std.testing.expectEqual(Failure.timeout, failure);
        try std.testing.expect(fake_us >= 1000 * burn_wait_factor);
    }
    // A limit in polls grows in the same way.
    var fake = Fake{};
    var host = Host.bind(fake.host(), 0).?;
    fake.status_reads = 0;
    _ = host.raiseFloor(&buf, .{ .polls = 5 });
    try std.testing.expect(fake.status_reads >= 5 * burn_wait_factor);
}

test "asp_mailbox protocol keeps the layout of the JTAG commands" {
    var out: [1669]u8 = undefined;

    const challenge = protocol.JtagChallenge{ .bytes = @splat(0x44) };
    try std.testing.expectEqualSlices(u8, &challenge.bytes, challenge.encode(&out));
    try std.testing.expectEqualDeep(challenge, protocol.JtagChallenge.decode(out[0..32]).?);
    try std.testing.expectEqual(@as(?protocol.JtagChallenge, null), protocol.JtagChallenge.decode(out[0..31]));
    try std.testing.expectEqual(@as(?protocol.JtagChallenge, null), protocol.JtagChallenge.decode(out[0..33]));

    const unlock = protocol.JtagUnlock{ .public_key = @splat(0x55), .signature = @splat(0x66) };
    const bytes = unlock.encode(&out);
    try std.testing.expectEqual(@as(usize, 1668), bytes.len);
    try std.testing.expectEqualSlices(u8, &.{ 0x55, 0x66 }, bytes[47..49]);
    try std.testing.expectEqualDeep(unlock, protocol.JtagUnlock.decode(bytes).?);
    try std.testing.expectEqual(@as(?protocol.JtagUnlock, null), protocol.JtagUnlock.decode(out[0..1667]));
    try std.testing.expectEqual(@as(?protocol.JtagUnlock, null), protocol.JtagUnlock.decode(&out));

    try std.testing.expectEqual(@as(u16, 9), @backingInt(protocol.Command.jtag_challenge));
    try std.testing.expectEqual(@as(u16, 10), @backingInt(protocol.Command.jtag_unlock));
}

test "asp_mailbox unlocks JTAG with a challenge and a proof" {
    var rom = Rom{};
    var fake = Fake{ .server = &rom };
    var host = Host.bind(fake.host(), 0).?;
    var buf: [buffer_len]u8 = undefined;

    const challenge = host.jtagChallenge(&buf, .{ .polls = 4 }).ok;
    try std.testing.expectEqualSlices(u8, &@as([32]u8, @splat(0x44)), &challenge);

    var proof: [1668]u8 = undefined;
    for (&proof, 0..) |*b, i| b.* = @truncate(i *% 7);
    try std.testing.expectEqual(@as(?Failure, null), host.unlockJtag(&buf, &proof, .{ .polls = 4 }));
    try std.testing.expectEqualSlices(u8, &proof, &rom.proof);
}

test "asp_mailbox reports why JTAG stays locked" {
    var rom = Rom{ .fail_at = 0, .status = .no_entropy };
    var fake = Fake{ .server = &rom };
    var host = Host.bind(fake.host(), 0).?;
    var buf: [buffer_len]u8 = undefined;
    const proof: [1668]u8 = @splat(0);
    try std.testing.expectEqual(Failure{ .status = .no_entropy }, host.jtagChallenge(&buf, .{ .polls = 4 }).failed);
    rom = .{ .fail_at = 0, .status = .bad_signature };
    try std.testing.expectEqual(Failure{ .status = .bad_signature }, host.unlockJtag(&buf, &proof, .{ .polls = 4 }).?);
    rom = .{ .short_reply = true };
    try std.testing.expectEqual(Failure.bad_reply, host.jtagChallenge(&buf, .{ .polls = 4 }).failed);
}

test "asp_mailbox does not leave the password in the buffer of the caller" {
    var rom = Rom{};
    var fake = Fake{ .server = &rom };
    var host = Host.bind(fake.host(), 0).?;
    var buf: [buffer_len]u8 = @splat(0);
    const password: [16]u8 = "0123456789abcdef".*;

    const what = protocol.Close{ .jtag = true, .password = password };
    try std.testing.expectEqual(@as(?Failure, null), host.closeAccess(&buf, what, .{ .polls = 4 }));
    try std.testing.expectEqualDeep(@as(?protocol.Close, what), rom.closed);
    try std.testing.expect(std.mem.find(u8, &buf, &password) == null);
}

test "asp_mailbox protocol keeps the layout of the attestation commands" {
    var out: [buffer_len]u8 = undefined;
    const key: [2592]u8 = @splat(0x11);
    const evidence: [protocol.evidence_len]u8 = @splat(0x22);
    const start: [protocol.signature_start_len]u8 = @splat(0x33);
    const end: [987]u8 = @splat(0x44);

    const attest_key = protocol.AttestKey{ .security_version = 0x01020304, .public_key = &key };
    const key_bytes = attest_key.encode(&out);
    try std.testing.expectEqual(@as(usize, 2596), key_bytes.len);
    try std.testing.expectEqualSlices(u8, &.{ 4, 3, 2, 1, 0x11 }, key_bytes[0..5]);
    try std.testing.expectEqualDeep(attest_key, protocol.AttestKey.decode(key_bytes).?);
    try std.testing.expectEqual(@as(?protocol.AttestKey, null), protocol.AttestKey.decode(out[0..2595]));
    try std.testing.expectEqual(@as(?protocol.AttestKey, null), protocol.AttestKey.decode(out[0..2597]));

    const request = protocol.Attest{ .bytes = @splat(0x55) };
    try std.testing.expectEqualSlices(u8, &request.bytes, request.encode(&out));
    try std.testing.expectEqualDeep(request, protocol.Attest.decode(out[0..64]).?);
    try std.testing.expectEqual(@as(?protocol.Attest, null), protocol.Attest.decode(out[0..63]));
    try std.testing.expectEqual(@as(?protocol.Attest, null), protocol.Attest.decode(out[0..65]));

    const attested = protocol.Attested{ .evidence = &evidence, .signature_start = &start };
    const first = attested.encode(&out);
    try std.testing.expectEqual(@as(usize, buffer_len - protocol.header_len), first.len);
    try std.testing.expectEqualSlices(u8, &.{ 0x22, 0x33 }, first[447..449]);
    try std.testing.expectEqualDeep(attested, protocol.Attested.decode(first).?);
    try std.testing.expectEqual(@as(?protocol.Attested, null), protocol.Attested.decode(out[0..4087]));
    try std.testing.expectEqual(@as(?protocol.Attested, null), protocol.Attested.decode(out[0..4089]));

    const rest = protocol.AttestRest{ .signature_end = &end };
    try std.testing.expectEqualSlices(u8, &end, rest.encode(&out));
    try std.testing.expectEqualDeep(rest, protocol.AttestRest.decode(out[0..987]).?);
    try std.testing.expectEqual(@as(?protocol.AttestRest, null), protocol.AttestRest.decode(out[0..986]));
    try std.testing.expectEqual(@as(?protocol.AttestRest, null), protocol.AttestRest.decode(out[0..988]));

    try std.testing.expectEqual(@as(u16, 11), @backingInt(protocol.Command.attest_key));
    try std.testing.expectEqual(@as(u16, 12), @backingInt(protocol.Command.attest));
    try std.testing.expectEqual(@as(u16, 13), @backingInt(protocol.Command.attest_rest));
}

test "asp_mailbox gets the attestation key and an attestation" {
    var rom = Rom{};
    var fake = Fake{ .server = &rom };
    var host = Host.bind(fake.host(), 0).?;
    var buf: [buffer_len]u8 = undefined;

    var public_key: [2592]u8 = undefined;
    try std.testing.expectEqual(@as(u32, 6), host.attestKey(&buf, &public_key, .{ .polls = 4 }).ok);
    for (public_key, 0..) |b, i| try std.testing.expectEqual(@as(u8, @truncate(i *% 3)), b);

    var evidence: [protocol.evidence_len]u8 = undefined;
    var signature: [4627]u8 = undefined;
    const bytes: [64]u8 = @splat(0x5a);
    try std.testing.expectEqual(@as(?Failure, null), host.attest(&buf, &bytes, &evidence, &signature, .{ .polls = 4 }));
    try std.testing.expectEqualSlices(u8, &bytes, evidence[0..64]);
    for (signature, 0..) |b, i| try std.testing.expectEqual(@as(u8, @truncate(i *% 11)), b);
    try std.testing.expectEqual(@as(u32, 3), rom.requests);
}

test "asp_mailbox fails an attestation when one of the two parts fails" {
    var rom = Rom{ .fail_at = 0, .status = .wrong_state };
    var fake = Fake{ .server = &rom };
    var host = Host.bind(fake.host(), 0).?;
    var buf: [buffer_len]u8 = undefined;
    var public_key: [2592]u8 = undefined;
    var evidence: [protocol.evidence_len]u8 = undefined;
    var signature: [4627]u8 = undefined;
    const bytes: [64]u8 = @splat(1);
    const wrong_state = Failure{ .status = .wrong_state };

    try std.testing.expectEqual(wrong_state, host.attestKey(&buf, &public_key, .{ .polls = 4 }).failed);
    rom = .{ .fail_at = 0, .status = .wrong_state };
    try std.testing.expectEqual(wrong_state, host.attest(&buf, &bytes, &evidence, &signature, .{ .polls = 4 }).?);
    try std.testing.expectEqual(@as(u32, 1), rom.requests);
    rom = .{ .fail_at = 1, .status = .wrong_state };
    try std.testing.expectEqual(wrong_state, host.attest(&buf, &bytes, &evidence, &signature, .{ .polls = 4 }).?);
    rom = .{ .short_reply = true };
    try std.testing.expectEqual(Failure.bad_reply, host.attestKey(&buf, &public_key, .{ .polls = 4 }).failed);
    try std.testing.expectEqual(Failure.bad_reply, host.attest(&buf, &bytes, &evidence, &signature, .{ .polls = 4 }).?);
}

test "asp_mailbox protocol keeps the layout of seal and unseal" {
    var out: [buffer_len]u8 = undefined;
    const label: [32]u8 = @splat(0x11);
    const long: [4049]u8 = @splat(0x22);

    const seal = protocol.Seal{ .reports = 3, .slot = 0, .label = &label, .message = "hi" };
    try std.testing.expectEqualSlices(u8, &(.{ 3, 0, 0, 0 } ++ label ++ "hi".*), seal.encode(&out));
    try std.testing.expectEqualDeep(seal, protocol.Seal.decode(out[0..38]).?);
    try std.testing.expectEqual(@as(?protocol.Seal, null), protocol.Seal.decode(out[0..36]));
    out[3] = 1;
    try std.testing.expectEqual(@as(?protocol.Seal, null), protocol.Seal.decode(out[0..38]));
    out[3] = 0;
    try std.testing.expect(protocol.Seal.decode(out[0 .. 36 + 3968]) != null);
    try std.testing.expectEqual(@as(?protocol.Seal, null), protocol.Seal.decode(out[0 .. 36 + 3969]));

    const unseal = protocol.Unseal{ .label = &label, .blob = long[0..81] };
    try std.testing.expectEqualSlices(u8, &(label ++ long[0..81].*), unseal.encode(&out));
    try std.testing.expectEqualDeep(unseal, protocol.Unseal.decode(out[0..113]).?);
    try std.testing.expectEqual(@as(?protocol.Unseal, null), protocol.Unseal.decode(out[0..112]));
    try std.testing.expect(protocol.Unseal.decode(out[0 .. 32 + 4048]) != null);
    try std.testing.expectEqual(@as(?protocol.Unseal, null), protocol.Unseal.decode(out[0 .. 32 + 4049]));

    try std.testing.expectEqual(@as(u16, 14), @backingInt(protocol.Command.seal));
    try std.testing.expectEqual(@as(u16, 15), @backingInt(protocol.Command.unseal));
}

test "asp_mailbox seals and unseals a message" {
    var rom = Rom{};
    var fake = Fake{ .server = &rom };
    var host = Host.bind(fake.host(), 0).?;
    var buf: [buffer_len]u8 = undefined;
    const label: [32]u8 = @splat(0x5a);
    var message: [protocol.max_sealed]u8 = undefined;
    for (&message, 0..) |*b, i| b.* = @truncate(i *% 7);

    for ([_]usize{ 1, protocol.max_sealed }) |len| {
        var sealed: [buffer_len]u8 = undefined;
        const blob = host.seal(&buf, 1, 0, &label, message[0..len], &sealed, .{ .polls = 4 }).ok;
        try std.testing.expectEqual(len + protocol.blob_overhead, blob.len);
        try std.testing.expect(std.mem.allEqual(u8, &buf, 0));

        var opened: [protocol.max_sealed]u8 = undefined;
        const plain = host.unseal(&buf, &label, blob, &opened, .{ .polls = 4 }).ok;
        try std.testing.expectEqualSlices(u8, message[0..len], plain);
        try std.testing.expect(std.mem.allEqual(u8, &buf, 0));
    }
}

test "asp_mailbox clears the buffer when a seal or unseal fails" {
    var rom = Rom{ .fail_at = 0, .status = .old_version };
    var fake = Fake{ .server = &rom };
    var host = Host.bind(fake.host(), 0).?;
    var buf: [buffer_len]u8 = undefined;
    const label: [32]u8 = @splat(1);
    const blob: [90]u8 = @splat(2);
    var out: [128]u8 = undefined;
    const old = Failure{ .status = .old_version };

    try std.testing.expectEqual(old, host.seal(&buf, 1, 0, &label, "secret", &out, .{ .polls = 4 }).failed);
    try std.testing.expect(std.mem.allEqual(u8, &buf, 0));
    rom = .{ .fail_at = 0, .status = .old_version };
    try std.testing.expectEqual(old, host.unseal(&buf, &label, &blob, &out, .{ .polls = 4 }).failed);

    // A reply whose length does not match the request.
    rom = .{ .short_reply = true };
    try std.testing.expectEqual(Failure.bad_reply, host.seal(&buf, 1, 0, &label, "secret", &out, .{ .polls = 4 }).failed);
    try std.testing.expect(std.mem.allEqual(u8, &buf, 0));
    try std.testing.expectEqual(Failure.bad_reply, host.unseal(&buf, &label, &blob, &out, .{ .polls = 4 }).failed);
    try std.testing.expect(std.mem.allEqual(u8, &buf, 0));

    fake.server = null;
    try std.testing.expectEqual(Failure.timeout, host.seal(&buf, 1, 0, &label, "secret", &out, .{ .polls = 4 }).failed);
    try std.testing.expect(std.mem.allEqual(u8, &buf, 0));
}

test "asp_mailbox sends nothing when a seal or unseal does not fit" {
    var rom = Rom{};
    var fake = Fake{ .server = &rom };
    var host = Host.bind(fake.host(), 0).?;
    var buf: [buffer_len]u8 = @splat(0xaa);
    const label: [32]u8 = @splat(1);
    const long: [4049]u8 = @splat(2);
    var out: [buffer_len]u8 = undefined;
    const bad_length = Failure{ .send = error.BadLength };

    for ([_][]const u8{ long[0..0], long[0..3969] }) |message|
        try std.testing.expectEqual(bad_length, host.seal(&buf, 1, 0, &label, message, &out, .{ .polls = 4 }).failed);
    for ([_][]const u8{ long[0..80], &long }) |blob|
        try std.testing.expectEqual(bad_length, host.unseal(&buf, &label, blob, &out, .{ .polls = 4 }).failed);
    try std.testing.expect(std.mem.allEqual(u8, &buf, 0));
    try std.testing.expectEqual(Failure.buffer_too_small, host.seal(&buf, 1, 0, &label, "secret", out[0..85], .{ .polls = 4 }).failed);
    try std.testing.expectEqual(Failure.buffer_too_small, host.unseal(&buf, &label, long[0..90], out[0..9], .{ .polls = 4 }).failed);
    try std.testing.expectEqual(@as(u32, 0), rom.requests);
}

test "asp_mailbox leaves no unsealed message in the mailbox" {
    var rom = Rom{};
    var fake = Fake{ .server = &rom };
    var host = Host.bind(fake.host(), 0).?;
    var buf: [buffer_len]u8 = undefined;
    const label: [32]u8 = @splat(1);
    const blob: [90]u8 = @splat(2);
    var out: [16]u8 = undefined;

    _ = host.unseal(&buf, &label, &blob, &out, .{ .polls = 4 }).ok;
    try std.testing.expect(std.mem.allEqual(u8, &fake.buffer, 0));
    rom = .{ .short_reply = true };
    try std.testing.expectEqual(Failure.bad_reply, host.unseal(&buf, &label, &blob, &out, .{ .polls = 4 }).failed);
    try std.testing.expect(std.mem.allEqual(u8, &fake.buffer, 0));

    // The host does not write to a buffer that the ASP owns.
    fake.server = null;
    try std.testing.expectEqual(Failure.timeout, host.unseal(&buf, &label, &blob, &out, .{ .polls = 4 }).failed);
    fake.bad_write = false;
    try std.testing.expectEqual(Failure{ .send = error.Busy }, host.unseal(&buf, &label, &blob, &out, .{ .polls = 4 }).failed);
    try std.testing.expectEqualSlices(u8, &label, fake.buffer[protocol.header_len..][0..32]);
}

test "asp_mailbox protocol keeps the layout of the report commands" {
    var out: [40]u8 = @splat(0xaa);
    const hash: [32]u8 = @splat(0x11);

    const extend = protocol.Extend{ .register = 1, .hash = &hash };
    try std.testing.expectEqualSlices(u8, &(.{ 1, 0, 0, 0 } ++ hash), extend.encode(&out));
    try std.testing.expectEqualDeep(extend, protocol.Extend.decode(out[0..36]).?);
    try std.testing.expectEqual(@as(?protocol.Extend, null), protocol.Extend.decode(out[0..35]));
    try std.testing.expectEqual(@as(?protocol.Extend, null), protocol.Extend.decode(out[0..37]));
    for (1..4) |i| {
        var bad = out;
        bad[i] = 1;
        try std.testing.expectEqual(@as(?protocol.Extend, null), protocol.Extend.decode(bad[0..36]));
    }

    const extended = protocol.Extended{ .value = &hash };
    try std.testing.expectEqualSlices(u8, &hash, extended.encode(&out));
    try std.testing.expectEqualDeep(extended, protocol.Extended.decode(out[0..32]).?);
    try std.testing.expectEqual(@as(?protocol.Extended, null), protocol.Extended.decode(out[0..31]));
    try std.testing.expectEqual(@as(?protocol.Extended, null), protocol.Extended.decode(out[0..33]));

    try std.testing.expectEqual(@as(u16, 16), @backingInt(protocol.Command.extend));
    try std.testing.expectEqual(@as(u16, 17), @backingInt(protocol.Command.lock_reports));
    try std.testing.expectEqual(@as(usize, 448), protocol.evidence_len);
    try std.testing.expectEqual(@as(usize, 3640), protocol.signature_start_len);
    try std.testing.expectEqual(@as(usize, 987), protocol.AttestRest.len);
    try std.testing.expectEqual(@as(usize, 4627), protocol.signature_len);
}

test "asp_mailbox extends and locks the report registers" {
    var rom = Rom{};
    var fake = Fake{ .server = &rom };
    var host = Host.bind(fake.host(), 0).?;
    var buf: [buffer_len]u8 = undefined;
    const hash: [32]u8 = @splat(0x0f);

    const value = host.extend(&buf, 2, &hash, .{ .polls = 4 }).ok;
    try std.testing.expectEqualSlices(u8, &@as([32]u8, @splat(0xf0)), &value);
    try std.testing.expectEqual(@as(?u8, 2), rom.register);
    try std.testing.expectEqual(@as(?Failure, null), host.lockReports(&buf, .{ .polls = 4 }));
    try std.testing.expect(rom.locked);

    rom = .{ .fail_at = 0, .status = .wrong_state };
    try std.testing.expectEqual(Failure{ .status = .wrong_state }, host.extend(&buf, 0, &hash, .{ .polls = 4 }).failed);
    rom = .{ .fail_at = 0, .status = .refused };
    try std.testing.expectEqual(Failure{ .status = .refused }, host.lockReports(&buf, .{ .polls = 4 }).?);
    rom = .{ .short_reply = true };
    try std.testing.expectEqual(Failure.bad_reply, host.extend(&buf, 0, &hash, .{ .polls = 4 }).failed);
}

test "asp_mailbox sends the report choice with a seal" {
    var rom = Rom{};
    var fake = Fake{ .server = &rom };
    var host = Host.bind(fake.host(), 0).?;
    var buf: [buffer_len]u8 = undefined;
    const label: [32]u8 = @splat(1);
    var out: [128]u8 = undefined;

    _ = host.seal(&buf, 2, 0, &label, "hi", &out, .{ .polls = 4 }).ok;
    try std.testing.expectEqual(@as(?u8, 2), rom.reports);
}

test "asp_mailbox protocol keeps the layout of the replay commands" {
    var out: [600]u8 = @splat(0xaa);
    const bytes: [513]u8 = @splat(0x11);

    const step = protocol.CounterStep{ .what = .answer, .answer = bytes[0..2] };
    try std.testing.expectEqualSlices(u8, &.{ 2, 0, 0, 0, 0x11, 0x11 }, step.encode(&out));
    try std.testing.expectEqualDeep(step, protocol.CounterStep.decode(out[0..6]).?);
    try std.testing.expectEqual(@as(?protocol.CounterStep, null), protocol.CounterStep.decode(out[0..3]));
    for ([_][]const u8{ &.{ 0, 0, 0, 0 }, &.{ 5, 0, 0, 0 }, &.{ 1, 1, 0, 0 }, &.{ 1, 0, 0, 1 }, &.{ 1, 0, 0, 0, 9 }, &.{ 3, 0, 0, 0, 9 }, &.{ 4, 0, 0, 0, 9 } }) |bad|
        try std.testing.expectEqual(@as(?protocol.CounterStep, null), protocol.CounterStep.decode(bad));
    for ([_]protocol.CounterStep.What{ .start, .answer, .raise, .set_up }) |what|
        try std.testing.expect(protocol.CounterStep.decode((protocol.CounterStep{ .what = what }).encode(&out)) != null);
    var long: [4 + 513]u8 = @splat(0);
    long[0] = 2;
    try std.testing.expect(protocol.CounterStep.decode(long[0..516]) != null);
    try std.testing.expectEqual(@as(?protocol.CounterStep, null), protocol.CounterStep.decode(&long));

    const reply = protocol.CounterReply{ .state = .exchange, .read_len = 0x0102, .count = 0x03040506, .send = bytes[0..1] };
    try std.testing.expectEqualSlices(u8, &.{ 1, 0, 2, 1, 6, 5, 4, 3, 0x11 }, reply.encode(&out));
    try std.testing.expectEqualDeep(reply, protocol.CounterReply.decode(out[0..9]).?);
    try std.testing.expectEqual(@as(?protocol.CounterReply, null), protocol.CounterReply.decode(out[0..7]));
    for ([_][]const u8{
        &.{ 2, 0, 0, 0, 0, 0, 0, 0 },
        &.{ 1, 1, 0, 0, 0, 0, 0, 0 },
        // A read of 513 bytes.
        &.{ 1, 0, 1, 2, 0, 0, 0, 0 },
        // `done` with a length, then with bytes.
        &.{ 0, 0, 1, 0, 0, 0, 0, 0 },
        &.{ 0, 0, 0, 0, 0, 0, 0, 0, 9 },
    }) |bad|
        try std.testing.expectEqual(@as(?protocol.CounterReply, null), protocol.CounterReply.decode(bad));

    const label: [32]u8 = @splat(0x22);
    const seal = protocol.Seal{ .reports = 1, .slot = 32, .label = &label, .message = "x" };
    try std.testing.expectEqualSlices(u8, &.{ 1, 32, 0, 0 }, seal.encode(&out)[0..4]);
    try std.testing.expectEqualDeep(seal, protocol.Seal.decode(out[0..37]).?);
    out[1] = 33;
    try std.testing.expectEqual(@as(?protocol.Seal, null), protocol.Seal.decode(out[0..37]));

    try std.testing.expectEqual(@as(u16, 18), @backingInt(protocol.Command.counter_step));
    try std.testing.expectEqual(@as(u16, 19), @backingInt(protocol.Command.save_table));
    try std.testing.expectEqual(@as(u16, 20), @backingInt(protocol.Command.load_table));
    try std.testing.expectEqual(@as(usize, 240), protocol.table_blob_len);
    try std.testing.expectEqual(@as(usize, 512), protocol.max_exchange);
    try std.testing.expectEqual(@as(usize, 32), protocol.slot_count);
}

// The storage part of the caller. It checks what the ASP told it to send.
const Part = struct {
    fake: *Fake,
    calls: u32 = 0,
    fails: bool = false,

    fn transfer(self: *Part, send: []const u8, answer: []u8) anyerror!void {
        if (self.fails) return error.PartBusy;
        try std.testing.expectEqualSlices(u8, &.{ 0xc0, @intCast(self.calls) }, send);
        try std.testing.expectEqual(@as(usize, 3), answer.len);
        // The reply that had these bytes is gone from the mailbox.
        try std.testing.expect(std.mem.allEqual(u8, &self.fake.buffer, 0));
        @memset(answer, @intCast(0xa0 + self.calls));
        self.calls += 1;
    }
};

test "asp_mailbox steps the counter with the part of the caller" {
    var rom = Rom{ .exchanges = 3 };
    var fake = Fake{ .server = &rom };
    var host = Host.bind(fake.host(), 0).?;
    var buf: [buffer_len]u8 = undefined;
    var part = Part{ .fake = &fake };

    try std.testing.expectEqual(@as(u32, 41), host.stepCounter(&buf, .set_up, &part, Part.transfer, .{ .polls = 4 }).ok);
    try std.testing.expectEqual(@as(u32, 3), part.calls);
    try std.testing.expectEqual(@as(u32, 4), rom.requests);
    try std.testing.expectEqual(@as(?protocol.CounterStep.What, .set_up), rom.first_step);
    try std.testing.expect(std.mem.allEqual(u8, &buf, 0));
    try std.testing.expect(std.mem.allEqual(u8, &fake.buffer, 0));

    rom = .{};
    part.calls = 0;
    try std.testing.expectEqual(@as(u32, 41), host.stepCounter(&buf, .start, &part, Part.transfer, .{ .polls = 4 }).ok);
    try std.testing.expectEqual(@as(u32, 0), part.calls);
}

test "asp_mailbox stops a counter step that fails" {
    var rom = Rom{ .exchanges = max_exchanges };
    var fake = Fake{ .server = &rom };
    var host = Host.bind(fake.host(), 0).?;
    var buf: [buffer_len]u8 = undefined;
    var part = Part{ .fake = &fake };
    const limit = Limit{ .polls = 4 };

    try std.testing.expectEqual(@as(u32, 41), host.stepCounter(&buf, .raise, &part, Part.transfer, limit).ok);
    try std.testing.expectEqual(@as(u32, 16), part.calls);

    rom = .{ .exchanges = max_exchanges + 1 };
    part.calls = 0;
    try std.testing.expectEqual(CounterResult.too_many_exchanges, host.stepCounter(&buf, .raise, &part, Part.transfer, limit));
    try std.testing.expectEqual(@as(u32, 16), part.calls);
    try std.testing.expect(std.mem.allEqual(u8, &buf, 0));

    rom = .{ .exchanges = 1 };
    part = .{ .fake = &fake, .fails = true };
    try std.testing.expectEqual(CounterResult{ .exchange_failed = error.PartBusy }, host.stepCounter(&buf, .start, &part, Part.transfer, limit));
    try std.testing.expect(std.mem.allEqual(u8, &buf, 0));

    rom = .{ .fail_at = 0, .status = .wrong_state };
    try std.testing.expectEqual(CounterResult{ .failed = .{ .status = .wrong_state } }, host.stepCounter(&buf, .start, &part, Part.transfer, limit));
    rom = .{ .short_reply = true };
    try std.testing.expectEqual(CounterResult{ .failed = .bad_reply }, host.stepCounter(&buf, .start, &part, Part.transfer, limit));
}

test "asp_mailbox saves and loads the slot table" {
    var rom = Rom{};
    var fake = Fake{ .server = &rom };
    var host = Host.bind(fake.host(), 0).?;
    var buf: [buffer_len]u8 = undefined;

    var blob: [protocol.table_blob_len]u8 = undefined;
    try std.testing.expectEqual(@as(?Failure, null), host.saveTable(&buf, &blob, .{ .polls = 4 }));
    try std.testing.expectEqualSlices(u8, &@as([240]u8, @splat(0x7b)), &blob);
    try std.testing.expectEqual(@as(?Failure, null), host.loadTable(&buf, &blob, .{ .polls = 4 }));
    try std.testing.expectEqual(@as(?usize, 240), rom.table_len);
    try std.testing.expectEqual(@as(?Failure, null), host.loadTable(&buf, null, .{ .polls = 4 }));
    try std.testing.expectEqual(@as(?usize, 0), rom.table_len);

    rom = .{ .short_reply = true };
    try std.testing.expectEqual(Failure.bad_reply, host.saveTable(&buf, &blob, .{ .polls = 4 }).?);
    rom = .{ .fail_at = 0, .status = .bad_signature };
    try std.testing.expectEqual(Failure{ .status = .bad_signature }, host.loadTable(&buf, &blob, .{ .polls = 4 }).?);
}

test "asp_mailbox protocol keeps the layout of the KEM commands" {
    var out: [1620 + 2049]u8 = @splat(0);
    const public_key: [1568]u8 = @splat(0x11);
    const key = protocol.KemKey{ .public_key = &public_key };
    try std.testing.expectEqualSlices(u8, &public_key, key.encode(&out));
    try std.testing.expectEqualDeep(key, protocol.KemKey.decode(out[0..1568]).?);
    try std.testing.expectEqual(@as(?protocol.KemKey, null), protocol.KemKey.decode(out[0..1567]));
    try std.testing.expectEqual(@as(?protocol.KemKey, null), protocol.KemKey.decode(out[0..1569]));

    const label: [32]u8 = @splat(0x22);
    const ciphertext: [1568]u8 = @splat(0x33);
    const tag: [16]u8 = @splat(0x44);
    const open = protocol.KemOpen{ .sealed = true, .reports = 3, .label = &label, .ciphertext = &ciphertext, .tag = &tag, .secret = "pw" };
    const bytes = open.encode(&out);
    try std.testing.expectEqual(@as(usize, 1622), bytes.len);
    try std.testing.expectEqualSlices(u8, &.{ 1, 3, 0, 0, 0x22 }, bytes[0..5]);
    try std.testing.expectEqualSlices(u8, &.{ 0x22, 0x33 }, bytes[35..37]);
    try std.testing.expectEqualSlices(u8, &.{ 0x33, 0x44 }, bytes[1603..1605]);
    try std.testing.expectEqualSlices(u8, &.{ 0x44, 'p', 'w' }, bytes[1619..]);
    try std.testing.expectEqualDeep(open, protocol.KemOpen.decode(bytes).?);
    try std.testing.expectEqual(@as(?protocol.KemOpen, null), protocol.KemOpen.decode(out[0..1620]));
    try std.testing.expect(protocol.KemOpen.decode(out[0 .. 1620 + 2048]) != null);
    try std.testing.expectEqual(@as(?protocol.KemOpen, null), protocol.KemOpen.decode(out[0 .. 1620 + 2049]));
    for ([_]struct { usize, u8 }{ .{ 0, 2 }, .{ 2, 1 }, .{ 3, 1 } }) |bad| {
        var copy = out;
        copy[bad[0]] = bad[1];
        try std.testing.expectEqual(@as(?protocol.KemOpen, null), protocol.KemOpen.decode(copy[0..1622]));
    }

    try std.testing.expectEqual(@as(u16, 21), @backingInt(protocol.Command.check_loader));
    try std.testing.expectEqual(@as(u16, 22), @backingInt(protocol.Command.kem_key));
    try std.testing.expectEqual(@as(u16, 23), @backingInt(protocol.Command.kem_open));
}

fn testManifest() [protocol.manifest_len / 4]u32 {
    var words: [protocol.manifest_len / 4]u32 = undefined;
    for (std.mem.sliceAsBytes(&words), 0..) |*b, i| b.* = @truncate(i *% 5);
    return words;
}

test "asp_mailbox sends the loader manifest from a source of words" {
    var rom = Rom{};
    var fake = Fake{ .server = &rom };
    var host = Host.bind(fake.host(), 0).?;
    const manifest = testManifest();

    try std.testing.expectEqual(@as(?Failure, null), host.checkLoader(&manifest, .{ .polls = 4 }));
    try std.testing.expectEqualSlices(u8, std.mem.sliceAsBytes(&manifest), rom.received[0..rom.received_len]);
    try std.testing.expect(!fake.bad_write);

    rom = .{ .fail_at = 0, .status = .bad_hash };
    try std.testing.expectEqual(Failure{ .status = .bad_hash }, host.checkLoader(&manifest, .{ .polls = 4 }).?);
    // A reply with data is not an answer to this command.
    rom = .{ .long_reply = true };
    try std.testing.expectEqual(Failure.bad_reply, host.checkLoader(&manifest, .{ .polls = 4 }).?);
    host.acknowledge();

    fake.server = null;
    try std.testing.expectEqual(Failure.timeout, host.checkLoader(&manifest, .{ .polls = 4 }).?);
    try std.testing.expectEqual(Failure{ .send = error.Busy }, host.checkLoader(&manifest, .{ .polls = 4 }).?);
}

test "asp_mailbox gets the KEM key and opens a secret" {
    var rom = Rom{};
    var fake = Fake{ .server = &rom };
    var host = Host.bind(fake.host(), 0).?;
    var buf: [buffer_len]u8 = undefined;

    var public_key: [1568]u8 = undefined;
    try std.testing.expectEqual(@as(?Failure, null), host.kemKey(&buf, &public_key, .{ .polls = 4 }));
    try std.testing.expectEqualSlices(u8, &@as([1568]u8, @splat(0x6b)), &public_key);

    var secret: [2048]u8 = undefined;
    for (&secret, 0..) |*b, i| b.* = @truncate(i *% 7);
    var request = protocol.KemOpen{ .sealed = false, .reports = 0, .label = &@splat(1), .ciphertext = &@splat(2), .tag = &@splat(3), .secret = undefined };
    var out: [2048 + protocol.blob_overhead]u8 = undefined;
    for ([_]usize{ 1, 2048 }) |len| {
        request.secret = secret[0..len];
        for ([_]bool{ false, true }) |sealed| {
            request.sealed = sealed;
            const got = host.kemOpen(&buf, request, &out, .{ .polls = 4 }).ok;
            const extra: usize = if (sealed) protocol.blob_overhead else 0;
            try std.testing.expectEqual(len + extra, got.len);
            for (got[extra..], secret[0..len]) |a, b| try std.testing.expectEqual(~b, a);
            try std.testing.expect(std.mem.allEqual(u8, &buf, 0));
            try std.testing.expect(std.mem.allEqual(u8, &fake.buffer, 0));
        }
    }
}

test "asp_mailbox sends kem_open one time and clears after a failure" {
    var rom = Rom{ .fail_at = 0, .status = .bad_image };
    var fake = Fake{ .server = &rom };
    var host = Host.bind(fake.host(), 0).?;
    var buf: [buffer_len]u8 = @splat(0xaa);
    const long: [2049]u8 = @splat(9);
    var request = protocol.KemOpen{ .sealed = false, .reports = 0, .label = &@splat(1), .ciphertext = &@splat(2), .tag = &@splat(3), .secret = "pw" };
    var out: [128]u8 = undefined;
    const limit = Limit{ .polls = 4 };

    try std.testing.expectEqual(Failure{ .status = .bad_image }, host.kemOpen(&buf, request, &out, limit).failed);
    try std.testing.expectEqual(@as(u32, 1), rom.requests);
    try std.testing.expect(std.mem.allEqual(u8, &buf, 0));
    rom = .{ .short_reply = true };
    try std.testing.expectEqual(Failure.bad_reply, host.kemOpen(&buf, request, &out, limit).failed);
    try std.testing.expectEqual(@as(u32, 1), rom.requests);
    try std.testing.expect(std.mem.allEqual(u8, &fake.buffer, 0));

    // Nothing is sent, so the ASP keeps its key.
    rom = .{};
    try std.testing.expectEqual(Failure.buffer_too_small, host.kemOpen(&buf, request, out[0..1], limit).failed);
    request.sealed = true;
    try std.testing.expectEqual(Failure.buffer_too_small, host.kemOpen(&buf, request, out[0..81], limit).failed);
    for ([_][]const u8{ long[0..0], &long }) |bad| {
        request.secret = bad;
        try std.testing.expectEqual(Failure{ .send = error.BadLength }, host.kemOpen(&buf, request, &out, limit).failed);
    }
    try std.testing.expectEqual(@as(u32, 0), rom.requests);

    fake.server = null;
    request.secret = "pw";
    try std.testing.expectEqual(Failure.timeout, host.kemOpen(&buf, request, &out, limit).failed);
    try std.testing.expect(std.mem.allEqual(u8, &buf, 0));
}
