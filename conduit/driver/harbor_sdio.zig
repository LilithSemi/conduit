//! Harbor SD/SDIO/eMMC host driver, over an `Mmio`. It implements the `Block`
//! contract. The controller is `HarborSdioController` (harbor's
//! lib/src/peripherals/sdio.dart). It is NOT the SD Host Controller Standard
//! (SDHCI) register map, so this driver must not be confused with a generic
//! sdhci one: the register layout below is Harbor's own.
//!
//! Each register sits in its own 8-byte slot, because the controller sits on a
//! byte-addressed fabric that decodes byte-offset >> 3 (like every other Harbor
//! peripheral). 4-byte spacing aliases every register.
//!   0x00 CTRL, 0x08 STATUS, 0x10 CLK_DIV, 0x18 CMD, 0x20 CMD_ARG,
//!   0x28 RESP0, 0x30 RESP1, 0x38 RESP2, 0x40 RESP3, 0x48 DATA,
//!   0x50 BLK_SIZE, 0x58 BLK_COUNT, 0x60 INT_STATUS, 0x68 INT_ENABLE,
//!   0x70 ADMA_ADDR.
//!
//! The driver runs the SD identification sequence, then reads and writes blocks
//! through the ADMA descriptor engine. ADMA, not PIO: the controller's DAT
//! engine paces itself from the SD clock, and only the ADMA path has the
//! flow control (it stalls the SD clock while a word waits) that keeps a
//! transfer correct at the 25 MHz data rate.

const std = @import("std");
const builtin = @import("builtin");
const Mmio = @import("../mmio.zig");
const Block = @import("../device/block.zig");
const sd = @import("../device/sd.zig");
const match = @import("../match.zig");

pub const matcher = match.Matcher{
    .class = .block,
    .dt_compatible = &.{ "harbor,sd-host", "harbor,sd-host-emmc" },
    .driver = "harbor_sdio",
};

/// Data-bus width to run the card at. The controller clamps the selection to
/// the width it was built with, so asking for more lanes than the hardware has
/// falls back to the hardware maximum.
pub const BusWidth = enum(u2) {
    one = 0,
    four = 1,
    eight = 2,
};

pub const Options = struct {
    /// Controller input clock in Hz. The driver derives the SD clock divider
    /// from it. 0 leaves the divider at its reset value, so the card runs at
    /// whatever rate the hardware came up with.
    freq: u32 = 0,
    /// Bus width to negotiate after identification. `.one` skips ACMD6.
    bus_width: BusWidth = .four,
    /// SD clock during identification. The spec window is 100..400 kHz.
    init_hz: u32 = 400_000,
    /// SD clock for data transfers, applied after identification.
    data_hz: u32 = 25_000_000,
    /// A clock in microseconds. With it, the wait for DAT0 before CMD0 has a
    /// limit of 500 ms. Without it, the limit is a count of register reads.
    now_us: ?*const fn () u64 = null,
    /// Switch a card that supports it to High Speed after identification,
    /// with CMD6, and run the data clock at up to 50 MHz.
    high_speed: bool = false,
    /// The highest SD clock that the board wiring supports. 0 sets no limit.
    max_hz: u32 = 0,
    /// `harbor,busy-timeout-clocks` of the controller node. The controller
    /// ends an R1b busy phase after this number of SD clocks.
    busy_timeout_clocks: u32 = 50_000_000,
};

/// What the host and the card reported when a write failed.
pub const Fault = struct {
    /// INT_STATUS of the host at the failure.
    int_status: u32 = 0,
    /// The card status (R1) from CMD13 after the failure. Null when the card
    /// did not answer.
    card_status: ?u32 = null,
};

/// What the host reported when a read failed.
pub const ReadFault = struct {
    /// INT_STATUS of the host after the read command.
    int_status: u32,
    /// STATUS of the host after the read command. A set busy bit means the
    /// controller did not go idle.
    status: u32,
    /// The index of the read command.
    cmd: u8,
    /// The address that the command sent: a block for high capacity, a byte
    /// for standard capacity.
    card_addr: u32,
    blocks: u16,
    /// The command got a good response.
    responded: bool,
    /// CMD12 after the read got a good response.
    stopped: bool,
};

pub const HarborSdio = struct {
    mmio: Mmio,
    clk_freq: u32 = 0,
    bus_width: BusWidth = .four,
    data_hz: u32 = 25_000_000,
    now_us: ?*const fn () u64 = null,
    high_speed: bool = false,
    max_hz: u32 = 0,
    /// The card runs in High Speed mode.
    in_high_speed: bool = false,
    /// The SD clock that the divider gives, in Hz. 0 when the input clock is
    /// not known.
    clock_hz: u32 = 0,
    // The card supports CMD6, command class 10 in the CSD.
    switch_class: bool = false,
    rca: u32 = 0,
    high_capacity: bool = false,
    num_blocks: u64 = 0,
    /// The CSD words from bring-up, in the order of the R2 response.
    csd: [4]u32 = @splat(0),
    // The step of a raw read. It runs on each busy poll while it is set.
    busy: ?Busy = null,
    present: bool = false,
    /// The number of status reads a written block has to become ready. A
    /// card that needs more fails the write.
    ready_polls: u32 = 100_000,
    busy_timeout_clocks: u32 = 50_000_000,
    // The controller stayed busy, so reset it before the next command.
    stuck: bool = false,
    /// The cause of the last failed write. Zero when no write failed.
    fault: Fault = .{},
    /// The cause of the last failed read. Null when the last read did not fail.
    read_fault: ?ReadFault = null,
    // The last card status that the wait for the transfer state read.
    last_status: ?u32 = null,
    // Card identity, captured from the ALL_SEND_CID R2 response at bring-up.
    cid: sd.Cid = .{ .raw = @splat(0) },
    // ADMA descriptor for one transfer: [buffer addr], [len[15:0] | end<<31].
    // It lives in the instance (DRAM in M-mode) so it has a stable physical
    // address the DMA master can fetch. 8-byte aligned for the two-word fetch.
    desc: [2]u32 align(8) = .{ 0, 0 },
    // Aligned bounce buffer, one multi-block chunk wide. The ADMA moves 32-bit
    // beats to and from a physical address, so it needs an aligned target the
    // caller's `buf` may not give.
    bounce: [CHUNK_BLOCKS * BLOCK_LEN]u8 align(8) = @splat(0),

    const CTRL = 0x00;
    const STATUS = 0x08;
    const CLK_DIV = 0x10;
    const CMD = 0x18;
    const CMD_ARG = 0x20;
    const RESP0 = 0x28; // RESP1..3 follow at +8, +16, +24
    const DATA = 0x48;
    const BLK_SIZE = 0x50;
    const BLK_COUNT = 0x58;
    const INT_STATUS = 0x60; // write-1-to-clear
    const INT_ENABLE = 0x68;
    const ADMA_ADDR = 0x70; // ADMA descriptor pointer (physical, 32-bit)
    // The sampled levels of the bus. A host older than this register reads 0.
    const DATA_TIMEOUT = 0x78; // SD clocks a read waits for a block start bit
    const DATA_TIMEOUT_MAX: u32 = (1 << 24) - 1;
    const DIAG = 0x90;
    const DIAG_DAT0: u32 = 1 << 4;
    // A card can hold DAT0 low for up to 500 ms while it programs. The read
    // count is the limit when the driver has no clock.
    const DAT0_WAIT_US: u64 = 500_000;
    const DAT0_POLL_MAX: usize = 1_000_000;
    // An SDXC card can program a block for up to 500 ms.
    const WRITE_BUSY_US: u64 = 500_000;

    // STATUS is read-only.
    const ST_CARD_DETECT: u32 = 1 << 0;
    const ST_BUSY: u32 = 1 << 8;
    const ST_DATA_VALID: u32 = 1 << 9; // a block word is ready to pop from DATA

    // CTRL[0] enable, CTRL[5:4] active bus width (0:1-bit, 1:4-bit, 2:8-bit),
    // CTRL[8] sample the card on the falling clock edge. A build can fix bit 8,
    // and then a write does not change it.
    const CTRL_ENABLE: u32 = 1 << 0;
    const CTRL_WIDTH_SHIFT: u5 = 4;
    const CTRL_SAMPLE_FALL: u32 = 1 << 8;
    const CTRL_RESET: u32 = 1 << 9; // stops the command and data engines

    // INT_STATUS bits (write-1-to-clear).
    const I_CMD_DONE: u32 = 0x01;
    const I_DATA_DONE: u32 = 0x02; // block transfer finished
    const I_DATA_REQ: u32 = 0x04; // the DATA holding register needs service
    const I_DATA_CRC: u32 = 0x08; // a received block failed CRC16
    const I_CMD_TIMEOUT: u32 = 0x10; // the card never drove a response
    const I_WRITE_ERR: u32 = 0x20; // the card rejected a written block
    const I_RX_OVERRUN: u32 = 0x40; // a received word was dropped, RX FIFO full
    const I_ADMA_ERR: u32 = 0x80; // the DMA engine faulted on memory
    const I_DATA_TIMEOUT: u32 = 0x100; // a read block never started
    const I_RESP_CRC: u32 = 0x200; // the response failed CRC7
    const I_RESP_END: u32 = 0x400; // bad end bit or transmission bit
    const I_RESP_INDEX: u32 = 0x800; // the response has another command index
    // A response with one of these never sets I_CMD_DONE.
    const I_CMD_ERRORS: u32 = I_CMD_TIMEOUT | I_RESP_CRC | I_RESP_END | I_RESP_INDEX;
    const I_ALL: u32 = 0xfff;

    // CMD register: [5:0] index, [7:6] response type, [8] data present, [9] read
    // direction, [10] ADMA DMA, [12] no CRC7 check, [13] no index check. The
    // controller uses the response-type bits to decide whether (and how long)
    // to capture the card's response. Without them it sends every command as
    // no-response and never fills RESP0..3.
    const R_NONE = 0; // no response (CMD0)
    const R_SHORT = 1; // 48-bit R1/R3/R6/R7
    const R_LONG = 2; // 136-bit R2 (CID/CSD)
    const R_BUSY = 3; // R1b (short + busy)
    const F_DATA = 1 << 8; // the command carries a data phase
    const F_READ = 1 << 9; // data direction card -> host (clear = host -> card)
    const F_DMA = 1 << 10; // stream the data phase through the ADMA engine
    // An R3 response has no CRC7 and no command index, so the host must not
    // check them.
    const F_R3 = (1 << 12) | (1 << 13);
    const F_DATA_READ = F_DATA | F_READ;
    const F_DATA_WRITE = F_DATA;

    const GO_IDLE = 0;
    const ALL_SEND_CID = 2;
    const SEND_REL_ADDR = 3;
    const SELECT_CARD = 7;
    const SEND_IF_COND = 8;
    const SEND_CSD = 9;
    const STOP_TRANSMISSION = 12; // CMD12, ends an open-ended multi-block read
    const SEND_STATUS = 13; // CMD13, the card status as R1
    const SET_BLOCKLEN = 16;
    const READ_SINGLE = 17;
    const READ_MULTIPLE = 18; // CMD18, streams BLK_COUNT blocks in one transfer
    const WRITE_SINGLE = 24;
    const WRITE_MULTIPLE = 25;
    const SET_BUS_WIDTH = 6; // ACMD6, arg 2 = 4-bit
    const SWITCH_FUNC = 6; // CMD6, with a 64 byte status on DAT
    const HIGH_SPEED_HZ = 50_000_000;
    // At or below this clock, either sample edge has margin for the card.
    const EDGE_FREE_HZ = 12_500_000;
    // Mode 0 checks and mode 1 sets function 1 of group 1 (High Speed). The
    // other groups keep their function (0xf).
    const SWITCH_CHECK_HS: u32 = 0x00ff_fff1;
    const SWITCH_SET_HS: u32 = 0x80ff_fff1;
    const SWITCH_STATUS_LEN = 64;
    const APP_CMD = 55;
    const SD_SEND_OP_COND = 41; // ACMD41

    // Card status (R1). Bits 12:9 hold the state, and 4 is the transfer state.
    // Bit 25 reports a locked card and is not an error.
    const CS_READY_FOR_DATA: u32 = 1 << 8;
    const CS_STATE_SHIFT: u5 = 9;
    const CS_STATE_MASK: u32 = 0xf;
    const CS_STATE_TRANSFER: u32 = 4;
    const CS_STATE_RECEIVE: u32 = 6;
    const CS_STATE_PROGRAM: u32 = 7;
    const CS_ERRORS: u32 = 0xfdf8_0000;

    const BLOCK_LEN = 512;
    // Blocks per multi-block DMA transfer. One CMD18 + one ADMA descriptor + one
    // coherency flush covers a whole chunk, amortising the per-block cost.
    //
    // CAPPED AT 16: a single CMD18 chunk larger than 16 blocks (>8 KiB) returns
    // CORRUPT data on this hardware (HW-measured: n=16 reads correct, n>=32
    // returns ok=false, and on the direct-DMA path the corruption escalates to a
    // core reset mid-transfer). The descriptor length field is fine (16-bit,
    // loads 16384 correctly), so the fault is in the CMD18/DAT receive path for
    // long continuous streams, not the descriptor. Until that RTL bug is fixed,
    // 16-block chunks are the largest verified-correct size; a larger logical
    // read is split into 16-block chunks by readBlocksImpl. n=16 runs at
    // ~545 us/blk, ~24x the old bounce-copy driver.
    const CHUNK_BLOCKS = 16;
    // The most blocks in one write. The byte count of the transfer stays below
    // 64 KiB, which every build of the controller can hold.
    const WRITE_MAX_BLOCKS = 127;

    // A command clears BUSY within a bounded number of SD clocks (the response
    // window, or the data phase plus the card's programming time). This cap sits
    // far above that at any divider, so a healthy transfer never reaches it. A
    // controller that never clears BUSY (unclocked or wedged) hits the cap and
    // the command fails, rather than hanging the machine on the poll.
    const BUSY_POLL_MAX: usize = 4_000_000;
    // A card can stay busy up to the busy timeout of the controller, which is
    // 125 s at 400 kHz. This count applies when the driver has no clock.
    const LONG_POLL_MAX: usize = 1 << 30;
    const STATE_POLLS = 5;
    const STATE_GAP_US: u64 = 1000;
    const STATE_GAP_POLLS: usize = 1000;

    /// CPU work that runs while a raw read waits for the controller.
    pub const Busy = struct {
        ctx: ?*anyopaque,
        step: *const fn (ctx: ?*anyopaque) void,
    };

    fn waitCmd(self: *HarborSdio) bool {
        var t: usize = BUSY_POLL_MAX;
        while (self.mmio.read(u32, STATUS) & ST_BUSY != 0) {
            if (self.busy) |b| b.step(b.ctx);
            t -= 1;
            if (t == 0) return false;
        }
        return true;
    }

    fn cmd(self: *HarborSdio, opcode: u32, arg: u32, resp: u32) ?[4]u32 {
        return self.cmdFlags(opcode, arg, resp, 0);
    }

    /// Issue one command. Returns the four response words, or null when the
    /// controller never went idle, the card never answered or the response
    /// was bad. Clearing
    /// INT_STATUS first is what makes the timeout check below mean this command
    /// and not a previous one.
    fn cmdFlags(self: *HarborSdio, opcode: u32, arg: u32, resp: u32, flags: u32) ?[4]u32 {
        // The controller ignores a CMD write while it is busy and does not
        // report the drop, so a command sent too early would read back the
        // previous one's response as its own. Wait for idle first.
        // The reset waits until here, so a fault report can still read STATUS.
        if (self.stuck) self.reset();
        if (!self.waitCmd()) {
            self.stuck = true;
            return null;
        }
        self.mmio.write(u32, INT_STATUS, I_ALL);
        self.mmio.write(u32, CMD_ARG, arg);
        self.mmio.write(u32, CMD, (opcode & 0x3f) | (resp << 6) | flags);
        const writes = flags & (F_DATA | F_READ) == F_DATA;
        const idle = if (resp == R_BUSY or writes) self.waitBusy() else self.waitCmd();
        if (!idle) {
            self.stuck = true;
            return if (resp == R_BUSY) self.afterBusyTimeout() else null;
        }
        const errors = self.mmio.read(u32, INT_STATUS) & I_CMD_ERRORS;
        // The controller ends a busy phase that is too long with a timeout.
        if (resp == R_BUSY and errors == I_CMD_TIMEOUT) return self.afterBusyTimeout();
        if (errors != 0) return null;
        return .{
            self.mmio.read(u32, RESP0),
            self.mmio.read(u32, RESP0 + 8),
            self.mmio.read(u32, RESP0 + 16),
            self.mmio.read(u32, RESP0 + 24),
        };
    }

    // Waits a little longer than the controller, so the controller ends the
    // busy phase of an R1b or a write first and reports it in INT_STATUS.
    fn waitBusy(self: *HarborSdio) bool {
        const us: u64 = if (self.clock_hz == 0) 0 else @as(u64, self.busy_timeout_clocks) * 1_000_000 / self.clock_hz;
        var wait = self.deadline(us + us / 8, LONG_POLL_MAX);
        if (self.clock_hz == 0) wait.now = null;
        while (self.mmio.read(u32, STATUS) & ST_BUSY != 0) {
            if (wait.over()) return false;
        }
        return true;
    }

    // Some cards hold DAT0 low after an R1b command that they completed. The
    // command is done when CMD13 shows the card ready in the transfer state,
    // and then the result is the CMD13 response.
    fn afterBusyTimeout(self: *HarborSdio) ?[4]u32 {
        var polls: u32 = STATE_POLLS;
        while (polls > 0) : (polls -= 1) {
            const resp = self.cmd(SEND_STATUS, self.rca << 16, R_SHORT) orelse return null;
            const state = (resp[0] >> CS_STATE_SHIFT) & CS_STATE_MASK;
            if (state == CS_STATE_TRANSFER and resp[0] & CS_READY_FOR_DATA != 0) return resp;
            var gap = self.deadline(STATE_GAP_US, STATE_GAP_POLLS);
            while (!gap.over()) _ = self.mmio.read(u32, STATUS);
        }
        return null;
    }

    fn reset(self: *HarborSdio) void {
        self.mmio.write(u32, CTRL, self.mmio.read(u32, CTRL) | CTRL_RESET);
        self.stuck = false;
    }

    /// Program the SD clock. The controller halves the input clock once more
    /// (CLK_DIV counts full periods), so the divider is freq/(2*hz) - 1. The
    /// division rounds up, so the clock is never faster than `hz`.
    fn setClock(self: *HarborSdio, hz: u32) void {
        if (hz == 0 or self.clk_freq == 0) return;
        const half = std.math.divCeil(u32, self.clk_freq, 2 * hz) catch unreachable;
        self.mmio.write(u32, CLK_DIV, half - 1);
        self.clock_hz = self.clk_freq / (2 * half);
        // A card starts a read block within 100 ms. Wait 250 ms.
        self.mmio.write(u32, DATA_TIMEOUT, @min(self.clock_hz / 4, DATA_TIMEOUT_MAX));
    }

    fn limit(self: *const HarborSdio, hz: u32) u32 {
        return if (self.max_hz != 0) @min(hz, self.max_hz) else hz;
    }

    /// The SD clock that `setClock(hz)` gives. Unknown when the input clock is
    /// unknown, so then the highest value.
    fn rate(self: *const HarborSdio, hz: u32) u32 {
        if (hz == 0 or self.clk_freq == 0) return std.math.maxInt(u32);
        return self.clk_freq / (2 * (std.math.divCeil(u32, self.clk_freq, 2 * hz) catch unreachable));
    }

    /// Selects the sample edge. False when the build fixes the other edge.
    fn setSampleFall(self: *HarborSdio, fall: bool) bool {
        const want: u32 = if (fall) CTRL_SAMPLE_FALL else 0;
        const ctrl = self.mmio.read(u32, CTRL) & ~CTRL_SAMPLE_FALL;
        self.mmio.write(u32, CTRL, ctrl | want);
        return self.mmio.read(u32, CTRL) & CTRL_SAMPLE_FALL == want;
    }

    fn setCtrl(self: *HarborSdio, width: BusWidth) void {
        const w: u32 = @backingInt(width);
        const edge = self.mmio.read(u32, CTRL) & CTRL_SAMPLE_FALL;
        self.mmio.write(u32, CTRL, edge | CTRL_ENABLE | (w << CTRL_WIDTH_SHIFT));
    }

    /// True while a card is in the slot, per the card-detect pin.
    pub fn cardDetect(self: *const HarborSdio) bool {
        return self.mmio.read(u32, STATUS) & ST_CARD_DETECT != 0;
    }

    /// Bring up the host and initialize the inserted card. Returns true on
    /// success. This is the SD (not eMMC) sequence: an eMMC part answers CMD1
    /// instead of ACMD41 and does not report an RCA, so it needs its own path.
    pub fn init(self: *HarborSdio) bool {
        self.present = false;
        self.setCtrl(.one); // power on, 1-bit
        self.mmio.write(u32, INT_ENABLE, 0); // poll, do not raise the line
        self.mmio.write(u32, INT_STATUS, I_ALL);
        self.mmio.write(u32, BLK_SIZE, BLOCK_LEN);
        self.mmio.write(u32, BLK_COUNT, 1);
        self.setClock(self.init_hz_or_default());

        // The card-detect pin is not gated on here. Its pull-up and polarity are
        // board wiring the hardware description does not always constrain, so a
        // wrong read would abort identification before the card sees a command.
        // CMD0 and CMD8 are the real presence test. `cardDetect()` stays public
        // for a board that knows its own CD wiring is good.

        // A card that still programs holds DAT0 low and can miss CMD0. On a
        // host with no DIAG the wait runs to its limit, then CMD0 goes out.
        _ = self.waitDat0High();
        _ = self.cmd(GO_IDLE, 0, R_NONE) orelse return false;

        const if_cond = self.cmd(SEND_IF_COND, 0x1aa, R_SHORT);
        const v2 = if (if_cond) |c| (c[0] & 0xff) == 0xaa else false;

        // ACMD41 with the host-capacity-support bit, until the card leaves its
        // power-up state (OCR bit 31).
        const hcs: u32 = if (v2) 0x40000000 else 0;
        var tries: usize = 100_000;
        var ocr: u32 = 0;
        while (tries > 0) : (tries -= 1) {
            _ = self.cmd(APP_CMD, 0, R_SHORT) orelse return false;
            const resp = self.cmdFlags(SD_SEND_OP_COND, hcs | 0x00ff8000, R_SHORT, F_R3) orelse return false;
            ocr = resp[0];
            if (ocr & 0x80000000 != 0) break;
        }
        if (ocr & 0x80000000 == 0) return false;
        self.high_capacity = ocr & 0x40000000 != 0;

        self.cid = sd.Cid.fromR2(self.cmd(ALL_SEND_CID, 0, R_LONG) orelse return false);
        const rel = self.cmd(SEND_REL_ADDR, 0, R_SHORT) orelse return false;
        self.rca = rel[0] >> 16;

        // CMD9 (SEND_CSD) is a stand-by-state command, so read the CSD BEFORE
        // selecting the card. After CMD7 the card is in transfer state and does
        // not answer CMD9.
        self.num_blocks = self.readCapacity();

        _ = self.cmd(SELECT_CARD, self.rca << 16, R_BUSY) orelse return false;

        if (!self.high_capacity) _ = self.cmd(SET_BLOCKLEN, BLOCK_LEN, R_SHORT) orelse return false;

        // Widen the bus. ACMD6 tells the card (arg 2 = 4-bit), then CTRL[5:4]
        // sets the controller lanes to match. Both sides must agree or the
        // receive engine samples the wrong lanes. eMMC 8-bit uses CMD6 (SWITCH),
        // not ACMD6, so only the 4-bit widening is done here.
        // A card or a host that refuses ACMD6 stays at 1 bit, which every SD
        // card supports.
        //
        // Do not send ACMD42 with an argument of 0. It turns off the pull-up
        // of the card on CD/DAT3, and the host does not keep DAT3 high at the
        // next CMD0. If ACMD42 is necessary, send it with 1 before a new init
        // without a power cycle.
        var width: BusWidth = .one;
        if (self.bus_width == .four and self.setCardWidth()) width = .four;
        self.bus_width = width;
        self.setCtrl(width);

        // A card in High Speed changes DAT on the rising edge, so the host must
        // sample on the rising edge. A build that fixes the falling edge stays in
        // Default Speed, unless the High Speed clock is slow enough for any edge.
        const hs_hz = self.limit(HIGH_SPEED_HZ);
        const rise_ok = self.setSampleFall(false);
        self.in_high_speed = self.high_speed and self.switch_class and
            (rise_ok or self.rate(hs_hz) <= EDGE_FREE_HZ) and self.switchHighSpeed();
        // In Default Speed the card changes DAT on the falling edge.
        var hz = if (self.in_high_speed) hs_hz else self.limit(self.data_hz);
        if (!self.setSampleFall(!self.in_high_speed)) hz = @min(hz, EDGE_FREE_HZ);
        self.setClock(hz);
        self.present = true;
        return true;
    }

    // DIAG samples DAT0 through one flop, so a read while the line changes
    // can give either level. Two high reads in a row count as high.
    fn waitDat0High(self: *HarborSdio) bool {
        var high: u32 = 0;
        var wait = self.deadline(DAT0_WAIT_US, DAT0_POLL_MAX);
        while (true) {
            high = if (self.mmio.read(u32, DIAG) & DIAG_DAT0 != 0) high + 1 else 0;
            if (high == 2) return true;
            if (wait.over()) return false;
        }
    }

    // Ends after `us` when the driver has a clock, else after `polls` checks.
    const Deadline = struct {
        now: ?*const fn () u64,
        end: u64,
        polls: usize,

        fn over(self: *Deadline) bool {
            if (self.now) |now| return now() >= self.end;
            if (self.polls <= 1) return true;
            self.polls -= 1;
            return false;
        }
    };

    fn deadline(self: *const HarborSdio, us: u64, polls: usize) Deadline {
        const start = if (self.now_us) |now| now() else 0;
        return .{ .now = self.now_us, .end = start + us, .polls = polls };
    }

    // CMD6 in mode 0, then in mode 1. Each gives a 64 byte status, with the
    // bits of group 1 in bytes 12 and 13 (support) and the low half of byte
    // 16 (the function that the card can set, or did set).
    fn switchHighSpeed(self: *HarborSdio) bool {
        const check = self.switchStatus(SWITCH_CHECK_HS) orelse return false;
        if (check[13] & 0x02 == 0 or check[16] & 0x0f != 1) return false;
        const set = self.switchStatus(SWITCH_SET_HS) orelse return false;
        return set[16] & 0x0f == 1;
    }

    fn switchStatus(self: *HarborSdio, arg: u32) ?*const [SWITCH_STATUS_LEN]u8 {
        const dst = phys32(&self.bounce) orelse return null;
        self.mmio.write(u32, ADMA_ADDR, dst);
        self.mmio.write(u32, BLK_SIZE, SWITCH_STATUS_LEN);
        self.mmio.write(u32, BLK_COUNT, 1);
        defer self.mmio.write(u32, BLK_SIZE, BLOCK_LEN);
        _ = self.cmdFlags(SWITCH_FUNC, arg, R_SHORT, F_DATA_READ | F_DMA) orelse return null;
        const status = self.mmio.read(u32, INT_STATUS);
        if (status & I_DATA_DONE == 0) return null;
        if (status & (I_DATA_CRC | I_RX_OVERRUN | I_DATA_TIMEOUT | I_ADMA_ERR) != 0) return null;
        self.mmio.write(u32, INT_STATUS, I_ALL);
        cacheFlush();
        return self.bounce[0..SWITCH_STATUS_LEN];
    }

    fn setCardWidth(self: *HarborSdio) bool {
        _ = self.cmd(APP_CMD, self.rca << 16, R_SHORT) orelse return false;
        _ = self.cmd(SET_BUS_WIDTH, 2, R_SHORT) orelse return false;
        return true;
    }

    fn init_hz_or_default(self: *const HarborSdio) u32 {
        _ = self;
        return 400_000;
    }

    /// Card capacity in 512-byte blocks, from the CSD (CMD9, R2).
    ///
    /// The controller stores the R2 response with direct alignment: resp[i]
    /// holds CSD bits [32*i+31 : 32*i], so resp[3] is CSD[127:96]. CSD_STRUCTURE
    /// is CSD[127:126], the top 2 bits of resp[3].
    fn readCapacity(self: *HarborSdio) u64 {
        const csd = self.cmd(SEND_CSD, self.rca << 16, R_LONG) orelse return 0;
        self.csd = csd;
        // CCC is CSD[95:84], and class 10 (CMD6) is CSD[94].
        self.switch_class = csd[2] & (1 << 30) != 0;
        const csd_structure = (csd[3] >> 30) & 0x3;
        if (csd_structure == 1) {
            // CSD v2 (SDHC/SDXC): C_SIZE is CSD[69:48].
            const c_size: u64 = ((@as(u64, csd[2]) & 0x3f) << 16) | (csd[1] >> 16);
            return (c_size + 1) * 1024;
        }
        if (csd_structure == 0) {
            // CSD v1 (SDSC): capacity = (C_SIZE+1) * 2^(C_SIZE_MULT+2) blocks of
            // 2^READ_BL_LEN bytes. C_SIZE is CSD[73:62], C_SIZE_MULT CSD[49:47],
            // READ_BL_LEN CSD[83:80].
            const read_bl_len: u6 = @intCast((csd[2] >> 16) & 0x0f);
            const c_size: u64 = ((@as(u64, csd[2]) & 0x3ff) << 2) | (csd[1] >> 30);
            const c_size_mult: u6 = @intCast((csd[1] >> 15) & 0x07);
            const mult = @as(u64, 1) << (c_size_mult + 2);
            const block_len = @as(u64, 1) << read_bl_len;
            return ((c_size + 1) * mult * block_len) / BLOCK_LEN;
        }
        return 0; // an unknown CSD version: report unknown, do not guess
    }

    // Flush the whole cache to keep DMA and the CPU coherent. On River any fence
    // flushes the entire D+I cache and the fetch TLB, so there is no line-address
    // math. This leans on that River behaviour, which is safe because the ADMA
    // master is River.
    fn cacheFlush() void {
        switch (builtin.target.cpu.arch) {
            .riscv64, .riscv32 => asm volatile ("fence.i" ::: .{ .memory = true }),
            else => asm volatile ("" ::: .{ .memory = true }),
        }
    }

    // DIAG ONLY: busy-wait to space out back-to-back DMA reads, to isolate
    // whether inter-read spacing is the missing factor vs the RTL idle-drain.
    fn drainCycles(n: u32) void {
        var i: u32 = 0;
        while (i < n) : (i += 1) asm volatile ("" ::: .{ .memory = true });
    }

    // Wait for everything already queued to DRAM to land, by reading one word of
    // it back.
    //
    // A DRAM write ACK does NOT mean the data reached the array: the controller
    // acks when it accepts the command. The fabric path to DRAM does serve one
    // request at a time from a single in-order queue though, and the burst
    // adapter flushes a held write burst that a read needs, so a read issued
    // after a write cannot complete before that write has landed. One round trip
    // replaces a spin of thousands of cycles.
    //
    // `addr` must be a location whose ordering matters, and must not be
    // satisfiable from cache: either just stored to (a write-through store
    // invalidates the line) or read after a cacheFlush.
    fn readBarrier(addr: *const volatile u32) void {
        _ = addr.*;
    }

    // Order and drain CPU stores to memory. The descriptor and (on a write) the
    // payload must reach DRAM before the DMA engine fetches them, or the engine
    // reads a posted stale copy.
    fn memFence() void {
        switch (builtin.target.cpu.arch) {
            .riscv64, .riscv32 => asm volatile ("fence rw, rw" ::: .{ .memory = true }),
            else => asm volatile ("" ::: .{ .memory = true }),
        }
    }

    // The ADMA master drives 32-bit addresses, so every buffer it touches must
    // live below 4 GiB. Report the failure rather than truncating the address
    // and letting the engine write over an unrelated page.
    fn phys32(ptr: *const anyopaque) ?u32 {
        const addr = @intFromPtr(ptr);
        if (addr > std.math.maxInt(u32)) return null;
        return @intCast(addr);
    }

    // Point the descriptor at physical address `dst` for `blocks` blocks, and
    // publish it to memory before the engine pre-fetches it at command issue.
    // One descriptor spans the whole transfer, so a multi-block CMD18 read
    // streams every block into `dst`..`dst`+blocks*512 through this single
    // descriptor. `blocks`*512 must fit the 16-bit length field (max 127 blocks).
    fn armDescriptor(self: *HarborSdio, dst: u32, blocks: u16) bool {
        // Direct single-buffer DMA: ADMA_ADDR is the buffer physical address and
        // BLK_COUNT*BLK_SIZE is the length. The controller reads NO descriptor
        // from DRAM, so there is no CPU-store-vs-engine-fetch race on the
        // descriptor (which on silicon let a stale fetch write a chunk to the
        // wrong buffer / the stack). All state goes straight into MMIO registers.
        self.mmio.write(u32, ADMA_ADDR, dst);
        self.mmio.write(u32, BLK_SIZE, BLOCK_LEN);
        self.mmio.write(u32, BLK_COUNT, blocks);
        return true;
    }

    // Read one block from `card_addr` straight into physical address `dst` over
    // ADMA. No cache maintenance here: the caller flushes ONCE for the whole
    // transfer. Single-block DMA is the proven path (a multi-block CMD18 burst
    // deadlocks the fabric under DDR posted-write backpressure).
    fn readOneDma(self: *HarborSdio, dst: u32, card_addr: u32) bool {
        if (!self.armDescriptor(dst, 1)) return false;
        // cmdFlags blocks on STATUS busy, which the controller holds through the
        // data phase, so it returns only once ADMA has streamed the block out.
        _ = self.cmdFlags(READ_SINGLE, card_addr, R_SHORT, F_DATA_READ | F_DMA) orelse return false;
        const status = self.mmio.read(u32, INT_STATUS);
        if (status & I_DATA_DONE == 0) return false; // never finished
        if (status & I_DATA_CRC != 0) return false; // bad CRC16
        // A dropped word leaves a hole in the buffer, so the block is wrong
        // even though the card and the CRC were both fine.
        if (status & I_RX_OVERRUN != 0) return false;
        if (status & I_DATA_TIMEOUT != 0) return false;
        if (status & I_ADMA_ERR != 0) return false; // the engine never reached memory
        self.mmio.write(u32, INT_STATUS, I_ALL);
        return true;
    }

    // Read `n` blocks from `card_addr` into physical `dst` in ONE CMD18
    // multi-block transfer over ADMA. The controller streams all n blocks'
    // words continuously into `dst`..`dst`+n*512 through one descriptor, so the
    // command issue, descriptor fetch, and completion handshake are paid once
    // for the whole chunk instead of per block. That, with the pipelined write
    // path feeding the posted DDR bridge, is what lets the read run at the SD
    // data rate rather than the per-block DDR-write-latency rate.
    //
    // CMD18 is open-ended: the card keeps streaming until CMD12. The controller
    // takes exactly BLK_COUNT (n) blocks then stops sampling, so CMD12 after the
    // data phase stops the card and leaves it idle for the next command.
    fn readChunkDma(self: *HarborSdio, dst: u32, card_addr: u32, n: u16) bool {
        if (!self.armDescriptor(dst, n)) return false;
        // cmdFlags blocks on STATUS busy, which the controller holds through the
        // whole multi-block data phase, so it returns only once ADMA has
        // streamed all n blocks out.
        var fault: ReadFault = .{
            .int_status = 0,
            .status = 0,
            .cmd = READ_MULTIPLE,
            .card_addr = card_addr,
            .blocks = n,
            .responded = true,
            .stopped = false,
        };
        _ = self.cmdFlags(READ_MULTIPLE, card_addr, R_SHORT, F_DATA_READ | F_DMA) orelse {
            fault.int_status = self.mmio.read(u32, INT_STATUS);
            fault.status = self.mmio.read(u32, STATUS);
            fault.responded = false;
            // The host saw no response, but the card can have started the
            // read. Stop it, so that it does not stream into the next command.
            fault.stopped = self.cmd(STOP_TRANSMISSION, 0, R_BUSY) != null;
            self.read_fault = fault;
            return false;
        };
        const status = self.mmio.read(u32, INT_STATUS);
        fault.int_status = status;
        fault.status = self.mmio.read(u32, STATUS);
        self.mmio.write(u32, INT_STATUS, I_ALL);
        // End the open-ended read so the card stops streaming. R1b: the card
        // holds BUSY through the stop, which waitCmd rides out.
        fault.stopped = self.cmd(STOP_TRANSMISSION, 0, R_BUSY) != null;
        const failed = status & I_DATA_DONE == 0 or // never finished
            status & I_DATA_CRC != 0 or // a block failed CRC16
            status & I_RX_OVERRUN != 0 or // a dropped word, so a hole
            status & I_DATA_TIMEOUT != 0 or
            status & I_ADMA_ERR != 0; // the engine never reached memory
        if (failed) self.read_fault = fault;
        return !failed;
    }

    // Write `blocks` blocks from physical `src` in one transfer over ADMA. The
    // engine fetches each word from memory and the DAT serializer stalls the SD
    // clock until the word arrives, so the blocks go out gapless.
    fn writeDma(self: *HarborSdio, src: u32, addr: u32, blocks: u16) bool {
        // Publish the payload before the engine fetches it.
        memFence();
        if (!self.armDescriptor(src, blocks)) return false;
        const multiple = blocks > 1;
        const opcode: u32 = if (multiple) WRITE_MULTIPLE else WRITE_SINGLE;

        if (self.cmdFlags(opcode, addr, R_SHORT, F_DATA_WRITE | F_DMA) == null) return self.writeFailed();

        const status = self.mmio.read(u32, INT_STATUS);
        if (status & I_DATA_DONE == 0) return self.writeFailed(); // never finished
        if (status & I_WRITE_ERR != 0) return self.writeFailed(); // card rejected a block
        // A memory fault while the engine fed the card makes the controller
        // send a bad CRC for every block left, so the card rejects them instead
        // of programming zeros. The whole transfer is lost.
        if (status & I_ADMA_ERR != 0) return self.writeFailed();
        self.mmio.write(u32, INT_STATUS, I_ALL);
        // CMD25 is open-ended, so the card receives until CMD12.
        if (multiple and self.cmd(STOP_TRANSMISSION, 0, R_BUSY) == null) return self.writeFailed();
        if (!self.waitTransfer()) {
            self.fault = .{ .int_status = status, .card_status = self.last_status };
            return false;
        }
        return true;
    }

    // Keeps the cause of a failed write, then brings the card back to the
    // transfer state, so the next command and a later CMD0 find DAT0 high. A
    // card that still receives data gets CMD12. A card that programs gets
    // time to finish. It always gives false.
    fn writeFailed(self: *HarborSdio) bool {
        self.fault = .{ .int_status = self.mmio.read(u32, INT_STATUS) };
        const first = self.cmd(SEND_STATUS, self.rca << 16, R_SHORT) orelse return false;
        self.fault.card_status = first[0];
        if ((first[0] >> CS_STATE_SHIFT) & CS_STATE_MASK == CS_STATE_RECEIVE)
            _ = self.cmd(STOP_TRANSMISSION, 0, R_BUSY);
        var polls = self.ready_polls;
        while (polls > 0) : (polls -= 1) {
            const resp = self.cmd(SEND_STATUS, self.rca << 16, R_SHORT) orelse return false;
            if ((resp[0] >> CS_STATE_SHIFT) & CS_STATE_MASK != CS_STATE_PROGRAM) return false;
        }
        return false;
    }

    // Wait until the card is in the transfer state again and ready for data.
    // The controller can report the end of a write before the card has
    // programmed the block, and a card in the programming state does not take
    // the next data command. A card that does not answer fails the wait.
    fn waitTransfer(self: *HarborSdio) bool {
        var wait = self.deadline(WRITE_BUSY_US, self.ready_polls);
        while (true) {
            self.last_status = null;
            const resp = self.cmd(SEND_STATUS, self.rca << 16, R_SHORT) orelse return false;
            const card = resp[0];
            self.last_status = card;
            if (card & CS_ERRORS != 0) return false;
            const state = (card >> CS_STATE_SHIFT) & CS_STATE_MASK;
            if (state == CS_STATE_TRANSFER and card & CS_READY_FOR_DATA != 0) return true;
            if (wait.over()) return false;
        }
    }

    /// Convert a logical block address to the card's addressing (block for
    /// high-capacity, byte for standard).
    fn cardAddr(self: *const HarborSdio, lba: u64) u32 {
        return if (self.high_capacity)
            @intCast(lba)
        else
            @intCast(lba * BLOCK_LEN);
    }

    fn readBlocksImpl(ctx: ?*anyopaque, lba: u64, count: u32, buf: [*]u8) bool {
        const self: *HarborSdio = @ptrCast(@alignCast(ctx));
        self.read_fault = null;
        if (!self.present) return false;

        // DMA STRAIGHT INTO the caller's buffer when it is 32-bit-addressable
        // and word-aligned: the bounce buffer's only purpose was one known
        // region to keep coherent, but the CPU-copy out of it costs ~27us/word
        // on the microcode core (a 4 KiB copy measured 28 ms, ~44x the raw
        // hardware transfer). The direct path skips the copy entirely; a whole-
        // cache fence.i (7 us) still invalidates the stale lines, and the
        // read-back proves the engine's writes landed. The bounce + copy stays
        // only as a fallback for an unaligned or above-4-GiB destination.
        var done: u32 = 0;
        var need_flush = false;
        while (done < count) {
            const n = @min(count - done, CHUNK_BLOCKS);
            const out: [*]align(1) u8 = buf + @as(usize, done) * BLOCK_LEN;
            const direct = (@intFromPtr(out) & 3) == 0;
            if (direct) {
                if (phys32(out)) |dst| {
                    if (!self.readChunkDma(dst, self.cardAddr(lba + done), @intCast(n))) return false;
                    // Land THIS chunk's ADMA writes before moving on, with a
                    // read-back of its last written word. The in-order fabric
                    // cannot serve that read until the write burst ahead of it
                    // has landed, so one load makes the whole chunk durable. This
                    // replaces the old hack of DEFERRING a single whole-cache
                    // fence.i to the end of the call: that left the tail chunks'
                    // posted writes un-landed when the caller read a large
                    // transfer, corrupting reads past ~1024 blocks per call. A
                    // read-back is not a fence.i, so it does not flush the CPU's
                    // stack/code and cannot glitch the core mid-stream. The dst
                    // region is DMA-written only (the CPU never cached it), so
                    // the read-back hits DRAM, not a stale line. A single final
                    // fence.i below still invalidates any pre-existing stale
                    // lines for a buffer the caller had touched before.
                    readBarrier(@ptrFromInt(dst + @as(u32, n) * BLOCK_LEN - 4));
                    need_flush = true;
                    done += n;
                    continue;
                }
            }
            // Fallback: bounce + CPU copy (unaligned or high destination). The
            // copy reads the bounce this iteration, so it must flush per chunk.
            const bounce_addr = phys32(&self.bounce) orelse return false;
            if (!self.readChunkDma(bounce_addr, self.cardAddr(lba + done), @intCast(n))) return false;
            cacheFlush();
            @memcpy(out[0 .. @as(usize, n) * BLOCK_LEN], self.bounce[0 .. @as(usize, n) * BLOCK_LEN]);
            done += n;
        }
        if (need_flush) cacheFlush();
        return true;
    }

    /// Reads `count` blocks at `lba` with ADMA straight into `buf`, for a test
    /// of DMA coherence. It does not flush the cache, so the CPU can see old
    /// data in `buf`. Use `block` for a normal read. `busy` runs before each
    /// chunk and on each busy poll, so a slow step also makes the time limit of
    /// a stuck controller longer. `buf` must be 4-byte aligned and below 4 GiB.
    pub fn readRaw(self: *HarborSdio, lba: u64, count: u32, buf: [*]u8, busy: ?Busy) bool {
        self.read_fault = null;
        if (!self.present or count == 0 or @intFromPtr(buf) & 3 != 0) return false;
        if (phys32(buf + @as(usize, count) * BLOCK_LEN - 1) == null) return false;
        const start = phys32(buf) orelse return false;
        self.busy = busy;
        defer self.busy = null;
        var done: u32 = 0;
        while (done < count) {
            const n = @min(count - done, CHUNK_BLOCKS);
            const dst = start + done * BLOCK_LEN;
            if (busy) |b| b.step(b.ctx);
            if (!self.readChunkDma(dst, self.cardAddr(lba + done), @intCast(n))) return false;
            readBarrier(@ptrFromInt(dst + @as(u32, n) * BLOCK_LEN - 4));
            done += n;
        }
        return true;
    }

    fn writeBlocksImpl(ctx: ?*anyopaque, lba: u64, count: u32, buf: [*]const u8) bool {
        const self: *HarborSdio = @ptrCast(@alignCast(ctx));
        self.fault = .{};
        if (!self.present) return false;
        var done: u32 = 0;
        while (done < count) {
            const src: [*]align(1) const u8 = buf + @as(usize, done) * BLOCK_LEN;
            var n: u32 = @min(count - done, WRITE_MAX_BLOCKS);
            // The copy to the bounce buffer is slow, so the engine reads the
            // buffer of the caller when it can reach all of it.
            const direct = if (@intFromPtr(src) & 3 == 0 and phys32(src + n * BLOCK_LEN - 1) != null) phys32(src) else null;
            const dma_addr = direct orelse bounce: {
                n = @min(n, CHUNK_BLOCKS);
                @memcpy(self.bounce[0 .. n * BLOCK_LEN], src[0 .. n * BLOCK_LEN]);
                break :bounce phys32(&self.bounce) orelse return false;
            };
            if (!self.writeDma(dma_addr, self.cardAddr(lba + done), @intCast(n))) return false;
            done += n;
        }
        return true;
    }

    /// Present the card as a generic read/write block device.
    pub fn block(self: *HarborSdio) Block {
        return .{
            .ctx = self,
            .block_size = BLOCK_LEN,
            .num_blocks = self.num_blocks,
            .read_blocks = readBlocksImpl,
            .write_blocks = writeBlocksImpl,
        };
    }

    /// The shared CID accessor type. See device/sd.zig for its field methods.
    pub const Cid = sd.Cid;

    /// The card identity, captured from ALL_SEND_CID (R2) at bring-up. It reads
    /// all zeros (`known()` false) when no card was identified.
    pub fn cidInfo(self: *const HarborSdio) Cid {
        return self.cid;
    }

    pub fn cardPresent(self: *const HarborSdio) bool {
        return self.present;
    }
};

pub fn bind(mmio: Mmio, opts: Options) HarborSdio {
    var dev = HarborSdio{
        .mmio = mmio,
        .clk_freq = opts.freq,
        .bus_width = opts.bus_width,
        .data_hz = opts.data_hz,
        .now_us = opts.now_us,
        .high_speed = opts.high_speed,
        .max_hz = opts.max_hz,
        .busy_timeout_clocks = opts.busy_timeout_clocks,
    };
    _ = dev.init();
    return dev;
}

// ---------------------------------------------------------------------------
// Host test: drive the driver against a fake controller + card behind a fake
// `Mmio`. The model answers each command the way the real controller does
// (RESP0..3 filled per the response type, INT_STATUS write-1-to-clear) and
// walks the ADMA descriptor for a data phase, so the real HarborSdio -> Mmio
// path runs end to end.
// ---------------------------------------------------------------------------

const FakeHost = struct {
    const S = HarborSdio;

    ctrl: u32 = 0,
    clk_div: u32 = 0,
    /// The sample edge that the build fixes: true for the falling edge. Null
    /// when CTRL[8] is writable.
    edge_fixed: ?bool = null,
    data_timeout: u32 = 1 << 22,
    cmd_arg: u32 = 0,
    blk_size: u32 = 0,
    blk_count: u32 = 0,
    adma: u32 = 0,
    int_status: u32 = 0,
    resp: [4]u32 = .{ 0, 0, 0, 0 },
    // ACMD41 reports "still powering up" this many times before it is ready, so
    // the driver's poll loop is exercised.
    op_cond_busy: u32 = 2,
    acmd: bool = false,
    /// CSD returned by CMD9, as the four response registers. Defaults to a
    /// CSD v2 (SDHC) with C_SIZE 0x1fff, so (0x1fff + 1) * 1024 blocks.
    csd: [4]u32 = .{ 0, 0x1fff0000, 0, 0x40000000 },
    /// CID returned by ALL_SEND_CID (R2), as the four response registers with
    /// direct alignment. This encodes MID 0x03, OEM "SD", product "SC64G", PRV
    /// 8.0, PSN 0x11223344, made 2021-09.
    cid: [4]u32 = .{ 0x44015900, 0x80112233, 0x43363447, 0x03534453 },
    // The card's one-block backing store, plus a note of what the driver did.
    media: [512]u8 = @splat(0),
    reads: usize = 0,
    writes: usize = 0,
    last_addr: u32 = 0,
    width_set: u32 = 0,
    /// DIAG reports DAT0 low for this many reads. Null makes DIAG read 0,
    /// as on a host older than the register.
    dat0_low_reads: ?u32 = 0,
    diag_reads: usize = 0,
    /// The card supports High Speed through CMD6.
    high_speed: bool = false,
    /// The card switched to High Speed.
    switched: bool = false,
    switch_cmds: usize = 0,
    // The data of the next read, in place of the media.
    status_data: ?[64]u8 = null,
    /// The card refuses ACMD6.
    refuse_width: bool = false,
    /// The card rejects each written block and stays in this state until
    /// CMD12.
    reject_writes: ?u32 = null,
    stuck_state: ?u32 = null,
    // Make one command time out, to check the driver reports the failure.
    timeout_cmd: ?u32 = null,
    /// Make the response to one command fail its CRC7, with no command done.
    bad_crc_cmd: ?u32 = null,
    /// Drop a received word on every read, the way a full RX FIFO does.
    overrun_on_read: bool = false,
    /// Fault the DMA engine on every data phase, read or write.
    adma_fault: bool = false,
    /// Report busy for this many STATUS reads, counting down one per read. A
    /// CMD write that arrives while busy is dropped, which is what the
    /// controller does, and counted in `dropped_cmds`.
    busy_reads: usize = 0,
    dropped_cmds: usize = 0,
    /// Each R1b command keeps the host busy for this many STATUS reads.
    r1b_busy_reads: usize = 0,
    /// Each data write keeps the host busy for this many STATUS reads.
    write_busy_reads: usize = 0,
    /// Each data read keeps the host busy for this many STATUS reads.
    read_busy_reads: usize = 0,
    /// An R1b command keeps the host busy until CTRL[9] resets it.
    hang_r1b: bool = false,
    hung: bool = false,
    /// After each write, the card reports the programming state for this many
    /// status reads.
    program_polls: u32 = 0,
    program_left: u32 = 0,
    /// The card answers no command after its first write.
    silent_after_write: bool = false,
    /// Error bits that the card puts in its status.
    status_errors: u32 = 0,
    status_polls: usize = 0,
    /// The data write commands, in order.
    write_log: [4]WriteCmd = undefined,
    write_cmds: usize = 0,
    stops: usize = 0,
    /// A write that came while the card was programming an earlier block.
    writes_while_programming: usize = 0,

    const WriteCmd = struct { index: u32, addr: u32, blocks: u32, first: u8 };

    fn descriptor(self: *FakeHost) struct { addr: u32, len: u32 } {
        // Direct single-buffer DMA (matches armDescriptor): ADMA_ADDR is the
        // buffer physical address itself and BLK_SIZE*BLK_COUNT is the length.
        // The controller fetches NO descriptor from DRAM, so ADMA_ADDR is not a
        // descriptor pointer to dereference.
        return .{ .addr = self.adma, .len = self.blk_size * self.blk_count };
    }

    fn dataPhase(self: *FakeHost, read: bool) void {
        const d = self.descriptor();
        const buf: [*]u8 = @ptrFromInt(d.addr);
        const n = @min(d.len, self.media.len);
        if (read) {
            if (self.status_data) |status| {
                @memcpy(buf[0..@min(d.len, status.len)], status[0..@min(d.len, status.len)]);
                self.status_data = null;
            } else {
                @memcpy(buf[0..n], self.media[0..n]);
            }
            self.reads += 1;
            self.busy_reads = self.read_busy_reads;
        } else {
            if (self.program_left > 0) self.writes_while_programming += 1;
            self.program_left = self.program_polls;
            @memcpy(self.media[0..n], buf[0..n]);
            self.writes += 1;
        }
        if (read and self.overrun_on_read) self.int_status |= S.I_RX_OVERRUN;
        if (self.adma_fault) self.int_status |= S.I_ADMA_ERR;
        if (!read) if (self.reject_writes) |state| {
            self.int_status |= S.I_WRITE_ERR;
            self.stuck_state = state;
        };
        self.int_status |= S.I_DATA_DONE;
    }

    fn onCmd(self: *FakeHost, value: u32) void {
        const index = value & 0x3f;
        const has_data = value & S.F_DATA != 0;
        const is_read = value & S.F_READ != 0;
        self.resp = .{ 0, 0, 0, 0 };

        if ((value >> 6) & 3 == S.R_BUSY) {
            self.busy_reads = self.r1b_busy_reads;
            self.hung = self.hang_r1b;
        }

        if (self.bad_crc_cmd) |c| if (c == index and !self.acmd) {
            self.int_status |= S.I_RESP_CRC;
            return;
        };
        // The OCR response fails the checks of the host unless the driver
        // turns them off.
        if (self.acmd and index == S.SD_SEND_OP_COND and value & S.F_R3 != S.F_R3) {
            self.acmd = false;
            self.int_status |= S.I_RESP_CRC | S.I_RESP_INDEX;
            return;
        }
        self.int_status |= S.I_CMD_DONE;

        if (self.timeout_cmd) |t| if (t == index and !self.acmd) {
            self.int_status |= S.I_CMD_TIMEOUT;
            self.acmd = false;
            return;
        };

        if (self.silent_after_write and self.writes > 0) {
            self.int_status |= S.I_CMD_TIMEOUT;
            return;
        }

        const app = self.acmd;
        self.acmd = false;
        if (app) {
            switch (index) {
                S.SD_SEND_OP_COND => {
                    if (self.op_cond_busy > 0) {
                        self.op_cond_busy -= 1;
                        self.resp[0] = 0x00ff8000; // still powering up
                    } else {
                        self.resp[0] = 0xc0ff8000; // ready | CCS (high capacity)
                    }
                },
                S.SET_BUS_WIDTH => if (self.refuse_width) {
                    self.int_status |= S.I_CMD_TIMEOUT;
                } else {
                    self.width_set = self.cmd_arg;
                },
                else => {},
            }
            return;
        }

        switch (index) {
            S.APP_CMD => self.acmd = true,
            S.SEND_IF_COND => self.resp[0] = 0x1aa, // v2, pattern echoed
            S.SEND_REL_ADDR => self.resp[0] = 0x4567 << 16,
            S.SEND_CSD => self.resp = self.csd,
            S.SWITCH_FUNC => {
                self.switch_cmds += 1;
                var status: [64]u8 = @splat(0);
                if (self.high_speed) status[13] = 0x03;
                status[16] = if (self.high_speed) 0x01 else 0x0f;
                if (self.high_speed and self.cmd_arg >> 31 == 1) self.switched = true;
                self.status_data = status;
            },
            S.ALL_SEND_CID => self.resp = self.cid,
            S.STOP_TRANSMISSION => {
                self.stops += 1;
                self.stuck_state = null;
            },
            S.SEND_STATUS => {
                self.status_polls += 1;
                // State 7 is programming, with the ready bit clear.
                if (self.stuck_state) |state| {
                    self.resp[0] = self.status_errors | (state << S.CS_STATE_SHIFT);
                } else if (self.program_left > 0) {
                    self.program_left -= 1;
                    self.resp[0] = self.status_errors | (7 << S.CS_STATE_SHIFT);
                } else {
                    self.resp[0] = self.status_errors | (S.CS_STATE_TRANSFER << S.CS_STATE_SHIFT) | S.CS_READY_FOR_DATA;
                }
            },
            else => {},
        }
        if (has_data) {
            // Record the data command's address before any trailing CMD12
            // (STOP_TRANSMISSION, arg 0) overwrites cmd_arg.
            self.last_addr = self.cmd_arg;
            if (!is_read) {
                const src: [*]const u8 = @ptrFromInt(self.adma);
                self.write_log[self.write_cmds % 4] = .{ .index = index, .addr = self.adma, .blocks = self.blk_count, .first = src[0] };
                self.write_cmds += 1;
                self.busy_reads = self.write_busy_reads;
            }
            self.dataPhase(is_read);
        }
    }

    fn readFn(ctx: ?*anyopaque, off: usize, width: Mmio.Width) u64 {
        _ = width;
        const self: *FakeHost = @ptrCast(@alignCast(ctx));
        return switch (off) {
            S.CTRL => self.ctrl,
            S.STATUS => blk: {
                if (self.hung) break :blk S.ST_CARD_DETECT | S.ST_BUSY;
                if (self.busy_reads > 0) {
                    self.busy_reads -= 1;
                    break :blk S.ST_CARD_DETECT | S.ST_BUSY;
                }
                break :blk S.ST_CARD_DETECT; // card in the slot, idle
            },
            S.CLK_DIV => self.clk_div,
            S.CMD_ARG => self.cmd_arg,
            S.RESP0 => self.resp[0],
            S.RESP0 + 8 => self.resp[1],
            S.RESP0 + 16 => self.resp[2],
            S.RESP0 + 24 => self.resp[3],
            S.BLK_SIZE => self.blk_size,
            S.BLK_COUNT => self.blk_count,
            S.INT_STATUS => self.int_status,
            S.ADMA_ADDR => self.adma,
            S.DIAG => blk: {
                self.diag_reads += 1;
                const left = self.dat0_low_reads orelse break :blk 0;
                if (left > 0) {
                    self.dat0_low_reads = left - 1;
                    break :blk 0;
                }
                break :blk S.DIAG_DAT0;
            },
            else => 0,
        };
    }

    fn writeFn(ctx: ?*anyopaque, off: usize, width: Mmio.Width, val: u64) void {
        _ = width;
        const self: *FakeHost = @ptrCast(@alignCast(ctx));
        const v: u32 = @truncate(val);
        switch (off) {
            S.CTRL => {
                // CTRL[9] is a strobe that reads back as 0.
                if (v & (1 << 9) != 0) {
                    self.hung = false;
                    self.busy_reads = 0;
                }
                const kept = v & ~@as(u32, 1 << 9);
                self.ctrl = if (self.edge_fixed) |fall|
                    kept & ~S.CTRL_SAMPLE_FALL | (if (fall) S.CTRL_SAMPLE_FALL else 0)
                else
                    kept;
            },
            S.CLK_DIV => self.clk_div = v,
            S.CMD_ARG => self.cmd_arg = v,
            S.CMD => {
                // The controller ignores a CMD write while busy, with nothing
                // to say it happened.
                if (self.hung or self.busy_reads > 0) self.dropped_cmds += 1 else self.onCmd(v);
            },
            S.BLK_SIZE => self.blk_size = v,
            S.BLK_COUNT => self.blk_count = v,
            S.INT_STATUS => self.int_status &= ~v, // write-1-to-clear
            S.ADMA_ADDR => self.adma = v,
            S.DATA_TIMEOUT => self.data_timeout = v,
            else => {},
        }
    }

    fn mmio(self: *FakeHost) Mmio {
        return .{
            .ctx = self,
            .base = 0,
            .read_fn = readFn,
            .write_fn = writeFn,
        };
    }
};

// The ADMA engine reaches 32 bits, and the driver's descriptor and bounce
// buffer live inside the device struct. On the target that struct sits in
// identity-mapped DRAM below 4 GiB; a 64-bit test host puts it far above. Map a
// low page and build the instance there, so the DMA path runs for real instead
// of being rejected by the reach check. Returns null when the host cannot give
// out that address, and the caller then skips.
var low_instance: ?*HarborSdio = null;

fn lowInstance() ?*HarborSdio {
    // The fixed address takes one mapping per process, so later callers get the
    // same instance back. Every test writes the whole struct before it runs.
    if (low_instance) |p| return p;
    if (@sizeOf(usize) <= 4) return null; // any address already fits
    if (builtin.os.tag != .linux) return null;
    const size = (@sizeOf(HarborSdio) + 0xffff) & ~@as(usize, 0xffff);
    const mem = std.posix.mmap(
        @ptrFromInt(0x3000_0000),
        size,
        .{ .READ = true, .WRITE = true },
        .{ .TYPE = .PRIVATE, .ANONYMOUS = true, .FIXED_NOREPLACE = true },
        -1,
        0,
    ) catch return null;
    if (@intFromPtr(mem.ptr) > std.math.maxInt(u32)) {
        std.posix.munmap(mem);
        return null;
    }
    low_instance = @ptrCast(@alignCast(mem.ptr));
    return low_instance;
}

test "harbor_sdio identifies an SDHC card, then reads and writes a block" {
    var host = FakeHost{};
    for (&host.media, 0..) |*b, i| b.* = @truncate(i);

    const dev = lowInstance() orelse return error.SkipZigTest;
    dev.* = bind(host.mmio(), .{ .freq = 50_000_000 });
    try std.testing.expect(dev.cardPresent());
    try std.testing.expect(dev.high_capacity);
    try std.testing.expectEqual(@as(u32, 0x4567), dev.rca);
    try std.testing.expectEqual(@as(u64, 8388608), dev.num_blocks); // 4 GiB

    // CID from the ALL_SEND_CID R2 response, decoded through the shared parser.
    const cid = dev.cidInfo();
    try std.testing.expect(cid.known());
    try std.testing.expectEqual(@as(u8, 0x03), cid.manufacturerId());
    try std.testing.expectEqualSlices(u8, "SD", &cid.oemId());
    try std.testing.expectEqualSlices(u8, "SC64G", &cid.productName());
    try std.testing.expectEqual(@as(u8, 8), cid.revision().major);
    try std.testing.expectEqual(@as(u32, 0x11223344), cid.serialNumber());
    try std.testing.expectEqual(@as(u16, 2021), cid.manufactureDate().year);
    try std.testing.expectEqual(@as(u8, 9), cid.manufactureDate().month);

    // ACMD6 asked the card for 4-bit, and CTRL[5:4] made the host match.
    try std.testing.expectEqual(@as(u32, 2), host.width_set);
    try std.testing.expectEqual(
        HarborSdio.CTRL_SAMPLE_FALL | HarborSdio.CTRL_ENABLE | (@as(u32, 1) << 4),
        host.ctrl,
    );
    // 50 MHz / (2 * 25 MHz) - 1 = 0.
    try std.testing.expectEqual(@as(u32, 0), host.clk_div);

    const blk = dev.block();
    try std.testing.expect(blk.writable());
    try std.testing.expectEqual(@as(u32, 512), blk.block_size);

    var buf: [512]u8 = undefined;
    try std.testing.expect(blk.readBlocks(7, 1, &buf));
    try std.testing.expectEqual(@as(usize, 1), host.reads);
    try std.testing.expectEqualSlices(u8, host.media[0..], buf[0..]);

    // A high-capacity card is block-addressed, so the argument is the LBA.
    try std.testing.expectEqual(@as(u32, 7), host.last_addr);

    var out: [512]u8 = undefined;
    for (&out, 0..) |*b, i| b.* = @truncate(i ^ 0xa5); // a distinct pattern
    try std.testing.expect(blk.writeBlocks(3, 1, &out));
    try std.testing.expectEqual(@as(usize, 1), host.writes);
    try std.testing.expectEqualSlices(u8, &out, host.media[0..]);
    try std.testing.expectEqual(@as(u32, 3), host.last_addr);
}

test "harbor_sdio refuses a transfer the DMA engine cannot reach" {
    if (@sizeOf(usize) <= 4) return error.SkipZigTest; // every address fits
    var host = FakeHost{};
    // On a 64-bit host this instance sits far above 4 GiB, which is exactly the
    // case the reach check exists for: report the failure rather than truncate
    // the address and let the engine write over an unrelated page.
    var dev = bind(host.mmio(), .{ .freq = 50_000_000 });
    try std.testing.expect(dev.cardPresent());

    const blk = dev.block();
    var buf: [512]u8 = undefined;
    try std.testing.expect(!blk.readBlocks(0, 1, &buf));
    try std.testing.expectEqual(@as(usize, 0), host.reads); // never issued
}

test "harbor_sdio runs a 1-bit card and leaves the bus narrow" {
    var host = FakeHost{};
    var dev = bind(host.mmio(), .{ .freq = 50_000_000, .bus_width = .one });
    try std.testing.expect(dev.cardPresent());
    try std.testing.expectEqual(@as(u32, 0), host.width_set); // no ACMD6
    try std.testing.expectEqual(HarborSdio.CTRL_SAMPLE_FALL | HarborSdio.CTRL_ENABLE, host.ctrl);
}

test "harbor_sdio reports a card that never answers CMD8/ACMD41" {
    var host = FakeHost{};
    host.timeout_cmd = HarborSdio.APP_CMD; // CMD55 always times out
    var dev = bind(host.mmio(), .{ .freq = 50_000_000 });
    try std.testing.expect(!dev.cardPresent());

    const blk = dev.block();
    try std.testing.expectEqual(@as(u64, 0), blk.num_blocks);
    var buf: [512]u8 = undefined;
    try std.testing.expect(!blk.readBlocks(0, 1, &buf));
    try std.testing.expect(!blk.writeBlocks(0, 1, &buf));
}

test "harbor_sdio derives the SD clock divider from the input clock" {
    var host = FakeHost{};
    var dev = HarborSdio{ .mmio = host.mmio(), .clk_freq = 100_000_000 };
    dev.setClock(400_000); // 100e6 / 800e3 - 1
    try std.testing.expectEqual(@as(u32, 124), host.clk_div);
    dev.setClock(25_000_000); // 100e6 / 50e6 - 1
    try std.testing.expectEqual(@as(u32, 1), host.clk_div);
    // A rate at or above half the input clock cannot divide further.
    dev.setClock(100_000_000);
    try std.testing.expectEqual(@as(u32, 0), host.clk_div);
    // 62.5 MHz is not a rate of the divider, so the next lower rate.
    dev.clk_freq = 50_000_000;
    dev.setClock(400_000);
    try std.testing.expectEqual(@as(u32, 62), host.clk_div);
    try std.testing.expectEqual(@as(u32, 396_825), dev.clock_hz);
}

test "harbor_sdio decodes a CSD v1 (SDSC) capacity" {
    var host = FakeHost{};
    var dev = HarborSdio{ .mmio = host.mmio() };
    // A 1 GiB SDSC: READ_BL_LEN 10 (1024 B), C_SIZE 3963, C_SIZE_MULT 7.
    // Blocks = (3963+1) * 2^9 * 1024 / 512 = 4059136.
    host.csd = .{
        0, // RESP0: CSD[31:0], not used by the capacity fields
        (@as(u32, 3963 & 0x3) << 30) | (7 << 15), // C_SIZE[1:0], C_SIZE_MULT
        (10 << 16) | (3963 >> 2), // READ_BL_LEN, C_SIZE[11:2]
        0, // CSD_STRUCTURE = 0
    };
    try std.testing.expectEqual(@as(u64, 4059136), dev.readCapacity());
}

test "harbor_sdio fails a read whose received word was dropped" {
    // A full RX FIFO drops a word and raises INT_STATUS[6]. The card answered
    // and the CRC was good, so nothing else in the status says the buffer has a
    // hole in it. A read that reported success here would hand the caller
    // corrupt data.
    var host = FakeHost{ .overrun_on_read = true };
    for (&host.media, 0..) |*b, i| b.* = @truncate(i);

    const dev = lowInstance() orelse return error.SkipZigTest;
    dev.* = bind(host.mmio(), .{ .freq = 50_000_000 });

    var buf: [512]u8 = undefined;
    try std.testing.expect(!dev.block().readBlocks(7, 1, &buf));
}

test "harbor_sdio still writes when the RX path reports no overrun" {
    // The overrun bit belongs to the receive path, so a write is unaffected.
    var host = FakeHost{ .overrun_on_read = true };
    const dev = lowInstance() orelse return error.SkipZigTest;
    dev.* = bind(host.mmio(), .{ .freq = 50_000_000 });

    var out: [512]u8 = undefined;
    for (&out, 0..) |*b, i| b.* = @truncate(i ^ 0x5a);
    try std.testing.expect(dev.block().writeBlocks(3, 1, &out));
    try std.testing.expectEqualSlices(u8, &out, host.media[0..]);
}

test "harbor_sdio clears the overrun bit so it cannot fail a later read" {
    // I_ALL has to cover the overrun bit. Left set, the sticky bit would fail
    // every read after the first one.
    var host = FakeHost{ .overrun_on_read = true };
    const dev = lowInstance() orelse return error.SkipZigTest;
    dev.* = bind(host.mmio(), .{ .freq = 50_000_000 });

    var buf: [512]u8 = undefined;
    try std.testing.expect(!dev.block().readBlocks(7, 1, &buf));
    const fault = dev.read_fault orelse return error.TestExpectedFault;
    try std.testing.expect(fault.int_status & HarborSdio.I_RX_OVERRUN != 0);
    try std.testing.expect(fault.responded);
    try std.testing.expect(fault.stopped);

    // The controller stops dropping words. The next read can only succeed if
    // the driver's status clear covered the overrun bit, because the bit is
    // sticky and nothing else clears it.
    host.overrun_on_read = false;
    try std.testing.expect(dev.block().readBlocks(7, 1, &buf));
}

test "harbor_sdio waits for an idle controller before it writes CMD" {
    // The controller ignores a CMD write while it is busy and reports nothing,
    // so a driver that writes CMD first loses the command and then reads the
    // previous one's response registers as if they answered it. Every command
    // has to wait for idle before it goes out.
    var host = FakeHost{ .busy_reads = 3 };
    for (&host.media, 0..) |*b, i| b.* = @truncate(i);

    const dev = lowInstance() orelse return error.SkipZigTest;
    dev.* = bind(host.mmio(), .{ .freq = 50_000_000 });
    try std.testing.expect(dev.high_capacity);
    try std.testing.expectEqual(@as(usize, 0), host.dropped_cmds);

    // A controller that goes busy again between transfers loses nothing either.
    host.busy_reads = 5;
    var buf: [512]u8 = undefined;
    try std.testing.expect(dev.block().readBlocks(7, 1, &buf));
    try std.testing.expectEqual(@as(usize, 0), host.dropped_cmds);
    try std.testing.expectEqualSlices(u8, host.media[0..], buf[0..]);
}

test "harbor_sdio fails a read the DMA engine faulted on" {
    // A memory fault during the data phase raises INT_STATUS[7]. The card and
    // the CRC both look fine, so this bit is the only sign the buffer never got
    // the data.
    var host = FakeHost{ .adma_fault = true };
    for (&host.media, 0..) |*b, i| b.* = @truncate(i);

    const dev = lowInstance() orelse return error.SkipZigTest;
    dev.* = bind(host.mmio(), .{ .freq = 50_000_000 });

    var buf: [512]u8 = undefined;
    try std.testing.expect(!dev.block().readBlocks(7, 1, &buf));
}

test "harbor_sdio fails a write the DMA engine faulted on" {
    // The engine reads memory to feed the card. A fault there makes the
    // controller send a bad CRC for the rest of the command, so the card
    // rejects those blocks. The transfer has to fail.
    var host = FakeHost{ .adma_fault = true };
    const dev = lowInstance() orelse return error.SkipZigTest;
    dev.* = bind(host.mmio(), .{ .freq = 50_000_000 });

    var out: [512]u8 = undefined;
    for (&out, 0..) |*b, i| b.* = @truncate(i ^ 0x3c);
    try std.testing.expect(!dev.block().writeBlocks(3, 1, &out));
}

test "harbor_sdio clears the DMA fault bit so it cannot fail a later transfer" {
    // I_ALL has to cover bit 7. The bit is sticky, so one left set would fail
    // every transfer after it.
    var host = FakeHost{ .adma_fault = true };
    const dev = lowInstance() orelse return error.SkipZigTest;
    dev.* = bind(host.mmio(), .{ .freq = 50_000_000 });

    var buf: [512]u8 = undefined;
    try std.testing.expect(!dev.block().readBlocks(7, 1, &buf));

    host.adma_fault = false;
    try std.testing.expect(dev.block().readBlocks(7, 1, &buf));
}

test "harbor_sdio waits for the card to finish a block before it writes the next" {
    // The controller reports the end of the data phase at once. A driver that
    // trusts it sends the second block to a card that still programs the first.
    var host = FakeHost{ .program_polls = 3 };
    const dev = lowInstance() orelse return error.SkipZigTest;
    dev.* = bind(host.mmio(), .{ .freq = 50_000_000 });

    var out: [1024]u8 = undefined;
    for (&out, 0..) |*b, i| b.* = @truncate(i *% 7);
    try std.testing.expect(dev.block().writeBlocks(3, 1, out[0..512]));
    try std.testing.expect(dev.block().writeBlocks(4, 1, out[512..1024]));
    try std.testing.expectEqual(@as(usize, 2), host.writes);
    try std.testing.expectEqual(@as(usize, 0), host.writes_while_programming);
    // Each block takes three busy answers and one ready answer.
    try std.testing.expectEqual(@as(usize, 8), host.status_polls);
    try std.testing.expectEqualSlices(u8, out[512..], host.media[0..]);
}

test "harbor_sdio fails a write when the card stops answering after the data" {
    var host = FakeHost{ .silent_after_write = true };
    const dev = lowInstance() orelse return error.SkipZigTest;
    dev.* = bind(host.mmio(), .{ .freq = 50_000_000 });

    var out: [1024]u8 = @splat(0x11);
    try std.testing.expect(!dev.block().writeBlocks(3, 2, &out));
    // The second block does not go out.
    try std.testing.expectEqual(@as(usize, 1), host.writes);
}

test "harbor_sdio fails a write when the card stays in the programming state" {
    var host = FakeHost{ .program_polls = 1000 };
    const dev = lowInstance() orelse return error.SkipZigTest;
    dev.* = bind(host.mmio(), .{ .freq = 50_000_000 });
    dev.ready_polls = 20;

    var out: [512]u8 = @splat(0x22);
    try std.testing.expect(!dev.block().writeBlocks(3, 1, &out));
    try std.testing.expectEqual(@as(usize, 20), host.status_polls);
}

test "harbor_sdio fails a write when the card status has an error bit" {
    // Bit 26 is a write protect violation.
    var host = FakeHost{ .status_errors = 1 << 26 };
    const dev = lowInstance() orelse return error.SkipZigTest;
    dev.* = bind(host.mmio(), .{ .freq = 50_000_000 });

    var out: [512]u8 = @splat(0x33);
    try std.testing.expect(!dev.block().writeBlocks(3, 1, &out));

    // Bit 25 only says that the card is locked.
    host.status_errors = 1 << 25;
    try std.testing.expect(dev.block().writeBlocks(3, 1, &out));
}

test "harbor_sdio stops the card after a read command with no response" {
    var host = FakeHost{};
    const dev = lowInstance() orelse return error.SkipZigTest;
    dev.* = bind(host.mmio(), .{ .freq = 50_000_000 });

    host.timeout_cmd = HarborSdio.READ_MULTIPLE;
    var buf: [512]u8 = undefined;
    try std.testing.expect(!dev.block().readBlocks(7, 1, &buf));
    try std.testing.expectEqual(@as(usize, 0), host.reads);
    try std.testing.expectEqual(@as(usize, 1), host.stops);
    const fault = dev.read_fault orelse return error.TestExpectedFault;
    try std.testing.expect(!fault.responded);
    try std.testing.expect(fault.stopped);
    try std.testing.expectEqual(@as(u8, HarborSdio.READ_MULTIPLE), fault.cmd);
    try std.testing.expectEqual(dev.cardAddr(7), fault.card_addr);
    try std.testing.expectEqual(@as(u16, 1), fault.blocks);
}

test "harbor_sdio fails a command when the response has a bad CRC7" {
    var host = FakeHost{};
    host.bad_crc_cmd = HarborSdio.SEND_REL_ADDR;
    var dev = bind(host.mmio(), .{ .freq = 50_000_000 });
    try std.testing.expect(!dev.cardPresent());
}

test "harbor_sdio clears the response error bits before the next command" {
    var host = FakeHost{};
    const dev = lowInstance() orelse return error.SkipZigTest;
    dev.* = bind(host.mmio(), .{ .freq = 50_000_000 });

    host.int_status |= HarborSdio.I_RESP_CRC | HarborSdio.I_RESP_END | HarborSdio.I_RESP_INDEX;
    var buf: [512]u8 = undefined;
    try std.testing.expect(dev.block().readBlocks(7, 1, &buf));
}

test "harbor_sdio stays at 1 bit when the card refuses ACMD6" {
    var host = FakeHost{ .refuse_width = true };
    var dev = bind(host.mmio(), .{ .freq = 50_000_000 });
    try std.testing.expect(dev.cardPresent());
    try std.testing.expectEqual(BusWidth.one, dev.bus_width);
    try std.testing.expectEqual(HarborSdio.CTRL_SAMPLE_FALL | HarborSdio.CTRL_ENABLE, host.ctrl);
}

test "harbor_sdio stops a card that rejected a block and keeps the cause" {
    const S = HarborSdio;
    var host = FakeHost{ .reject_writes = S.CS_STATE_RECEIVE };
    const dev = lowInstance() orelse return error.SkipZigTest;
    dev.* = bind(host.mmio(), .{ .freq = 50_000_000 });

    var out: [1024]u8 = @splat(0x44);
    try std.testing.expect(!dev.block().writeBlocks(3, 2, &out));
    try std.testing.expectEqual(@as(usize, 1), host.writes);
    try std.testing.expectEqual(@as(usize, 1), host.stops);
    try std.testing.expect(dev.fault.int_status & S.I_WRITE_ERR != 0);
    try std.testing.expectEqual(@as(?u32, S.CS_STATE_RECEIVE << S.CS_STATE_SHIFT), dev.fault.card_status);

    // The card is in the transfer state again, and the next write clears the
    // record.
    host.reject_writes = null;
    try std.testing.expect(dev.block().writeBlocks(3, 1, &out));
    try std.testing.expectEqual(@as(u32, 0), dev.fault.int_status);
}

test "harbor_sdio waits for a card that programs after a rejected block" {
    const S = HarborSdio;
    var host = FakeHost{ .reject_writes = S.CS_STATE_PROGRAM };
    const dev = lowInstance() orelse return error.SkipZigTest;
    dev.* = bind(host.mmio(), .{ .freq = 50_000_000 });
    dev.ready_polls = 5;

    var out: [512]u8 = @splat(0x55);
    try std.testing.expect(!dev.block().writeBlocks(3, 1, &out));
    try std.testing.expectEqual(@as(usize, 0), host.stops);
    // One status read for the record, then the wait.
    try std.testing.expectEqual(@as(usize, 6), host.status_polls);
}

test "harbor_sdio keeps the last card status when the card stays busy" {
    var host = FakeHost{ .program_polls = 1000 };
    const dev = lowInstance() orelse return error.SkipZigTest;
    dev.* = bind(host.mmio(), .{ .freq = 50_000_000 });
    dev.ready_polls = 3;

    var out: [512]u8 = @splat(0x66);
    try std.testing.expect(!dev.block().writeBlocks(3, 1, &out));
    try std.testing.expectEqual(@as(?u32, 7 << HarborSdio.CS_STATE_SHIFT), dev.fault.card_status);
}

test "harbor_sdio waits for DAT0 high before CMD0" {
    var host = FakeHost{ .dat0_low_reads = 50 };
    var dev = bind(host.mmio(), .{ .freq = 50_000_000 });
    try std.testing.expect(dev.cardPresent());
    // 50 low reads, then two high reads.
    try std.testing.expectEqual(@as(usize, 52), host.diag_reads);
}

test "harbor_sdio sends CMD0 on a host with no DIAG register" {
    var host = FakeHost{ .dat0_low_reads = null };
    var dev = bind(host.mmio(), .{ .freq = 50_000_000 });
    try std.testing.expect(dev.cardPresent());
    try std.testing.expectEqual(HarborSdio.DAT0_POLL_MAX, host.diag_reads);
}

var fake_clock_us: u64 = 0;

fn fakeNow() u64 {
    fake_clock_us += 1000;
    return fake_clock_us;
}

test "harbor_sdio limits the wait for DAT0 by time when it has a clock" {
    var host = FakeHost{ .dat0_low_reads = null };
    fake_clock_us = 0;
    var dev = bind(host.mmio(), .{ .freq = 50_000_000, .now_us = fakeNow });
    try std.testing.expect(dev.cardPresent());
    // Each clock read moves 1 ms, so 500 ms is 500 reads after the start.
    try std.testing.expectEqual(@as(usize, 500), host.diag_reads);
}

// Builds the driver in the low instance and runs init there, so the status
// of CMD6 can go to its bounce buffer over DMA.
fn initLow(host: *FakeHost, opts: Options) ?*HarborSdio {
    const dev = lowInstance() orelse return null;
    dev.* = .{
        .mmio = host.mmio(),
        .clk_freq = opts.freq,
        .high_speed = opts.high_speed,
        .max_hz = opts.max_hz,
    };
    _ = dev.init();
    return dev;
}

// The default CSD with command class 10 (CMD6) set.
const csd_with_switch: [4]u32 = .{ 0, 0x1fff0000, 1 << 30, 0x40000000 };

test "harbor_sdio switches a card to High Speed and doubles the clock" {
    var host = FakeHost{ .high_speed = true, .csd = csd_with_switch };
    const dev = initLow(&host, .{ .freq = 100_000_000, .high_speed = true }) orelse return error.SkipZigTest;
    try std.testing.expect(dev.cardPresent());
    try std.testing.expect(dev.in_high_speed);
    try std.testing.expect(host.switched);
    try std.testing.expectEqual(@as(usize, 2), host.switch_cmds);
    // 100 MHz / (2 * 50 MHz) - 1 = 0.
    try std.testing.expectEqual(@as(u32, 0), host.clk_div);
    try std.testing.expectEqual(@as(u32, 50_000_000), dev.clock_hz);
    // The block size is back at 512 for the reads.
    var buf: [512]u8 = undefined;
    try std.testing.expect(dev.block().readBlocks(7, 1, &buf));
    try std.testing.expectEqual(@as(u32, 512), host.blk_size);
}

test "harbor_sdio keeps the default speed without the option, the class or the function" {
    var off = FakeHost{ .high_speed = true, .csd = csd_with_switch };
    var dev = initLow(&off, .{ .freq = 100_000_000 }) orelse return error.SkipZigTest;
    try std.testing.expect(!dev.in_high_speed);
    try std.testing.expectEqual(@as(usize, 0), off.switch_cmds);

    var old = FakeHost{ .high_speed = true };
    dev = initLow(&old, .{ .freq = 100_000_000, .high_speed = true }).?;
    try std.testing.expect(!dev.in_high_speed);
    try std.testing.expectEqual(@as(usize, 0), old.switch_cmds);

    var slow = FakeHost{ .csd = csd_with_switch };
    dev = initLow(&slow, .{ .freq = 100_000_000, .high_speed = true }).?;
    try std.testing.expect(dev.cardPresent());
    try std.testing.expect(!dev.in_high_speed);
    // The check showed no High Speed, so no switch went out.
    try std.testing.expectEqual(@as(usize, 1), slow.switch_cmds);
    try std.testing.expect(!slow.switched);
    // 100 MHz / (2 * 25 MHz) - 1 = 1.
    try std.testing.expectEqual(@as(u32, 1), slow.clk_div);
}

test "harbor_sdio limits the clock to the maximum of the board" {
    var host = FakeHost{ .high_speed = true, .csd = csd_with_switch };
    const dev = initLow(&host, .{ .freq = 100_000_000, .high_speed = true, .max_hz = 40_000_000 }) orelse return error.SkipZigTest;
    try std.testing.expect(dev.in_high_speed);
    // 40 MHz is not a rate of the divider, so the next lower rate, 25 MHz.
    try std.testing.expectEqual(@as(u32, 1), host.clk_div);
    try std.testing.expectEqual(@as(u32, 25_000_000), dev.clock_hz);
}

test "harbor_sdio waits 250 ms for a read block" {
    var host = FakeHost{};
    const dev = bind(host.mmio(), .{ .freq = 50_000_000 });
    try std.testing.expect(dev.cardPresent());
    try std.testing.expectEqual(@as(u32, 25_000_000), dev.clock_hz);
    try std.testing.expectEqual(@as(u32, 6_250_000), host.data_timeout);
}

test "harbor_sdio waits 500 ms for a card that programs when it has a clock" {
    var host = FakeHost{ .program_polls = 100_000 };
    const dev = lowInstance() orelse return error.SkipZigTest;
    dev.* = bind(host.mmio(), .{ .freq = 50_000_000, .now_us = fakeNow });
    fake_clock_us = 0;

    var out: [512]u8 = @splat(0x44);
    try std.testing.expect(!dev.block().writeBlocks(3, 1, &out));
    // Each clock read moves 1 ms, so 500 ms is 500 status reads after the start.
    try std.testing.expectEqual(@as(usize, 500), host.status_polls);
}

// Longer than the poll count of a command with no busy phase.
const LONG_BUSY_READS = HarborSdio.BUSY_POLL_MAX + 1;

var fake_us: u64 = 0;
var fake_us_step: u64 = 0;

fn stepNow() u64 {
    fake_us += fake_us_step;
    return fake_us;
}

test "harbor_sdio waits out a long R1b" {
    const dev = lowInstance() orelse return error.SkipZigTest;
    fake_us_step = 0;
    for ([_]?*const fn () u64{ null, stepNow }) |now| {
        var host = FakeHost{};
        dev.* = bind(host.mmio(), .{ .freq = 50_000_000, .now_us = now });
        host.r1b_busy_reads = LONG_BUSY_READS;
        try std.testing.expect(dev.cmd(HarborSdio.STOP_TRANSMISSION, 0, HarborSdio.R_BUSY) != null);
    }
}

test "harbor_sdio gives up on an R1b after the busy timeout of the controller" {
    const dev = lowInstance() orelse return error.SkipZigTest;
    var host = FakeHost{};
    fake_us_step = 0;
    dev.* = bind(host.mmio(), .{ .freq = 50_000_000, .now_us = stepNow, .busy_timeout_clocks = 25_000_000 });
    host.hang_r1b = true;
    host.stuck_state = 3; // stand-by
    fake_us_step = 1000;
    const start = fake_us;
    try std.testing.expect(dev.cmd(HarborSdio.SELECT_CARD, 0, HarborSdio.R_BUSY) == null);
    // 25,000,000 clocks at 25 MHz is 1 s.
    try std.testing.expect(fake_us - start >= 1_000_000);
    try std.testing.expect(fake_us - start <= 1_200_000);
}

test "harbor_sdio resets a controller that stayed busy before the next command" {
    const dev = lowInstance() orelse return error.SkipZigTest;
    var host = FakeHost{};
    fake_us_step = 0;
    dev.* = bind(host.mmio(), .{ .freq = 50_000_000, .now_us = stepNow });
    const ctrl = host.ctrl;
    host.hang_r1b = true;
    host.stuck_state = 3; // stand-by
    fake_us_step = 1000;
    try std.testing.expect(dev.cmd(HarborSdio.SELECT_CARD, 0, HarborSdio.R_BUSY) == null);

    try std.testing.expect(dev.cmd(HarborSdio.SEND_STATUS, 0, HarborSdio.R_SHORT) != null);
    try std.testing.expectEqual(@as(usize, 0), host.dropped_cmds);
    try std.testing.expectEqual(ctrl, host.ctrl);
}

test "harbor_sdio goes on after an R1b timeout when the card is in the transfer state" {
    const dev = lowInstance() orelse return error.SkipZigTest;
    fake_us_step = 1000;
    // The driver ends the wait.
    var hung = FakeHost{ .hang_r1b = true };
    dev.* = bind(hung.mmio(), .{ .freq = 50_000_000, .now_us = stepNow });
    try std.testing.expect(dev.cardPresent());
    try std.testing.expectEqual(@as(usize, 0), hung.dropped_cmds);
    // The controller ends the wait and sets the command timeout bit.
    var timed_out = FakeHost{ .timeout_cmd = HarborSdio.SELECT_CARD };
    dev.* = bind(timed_out.mmio(), .{ .freq = 50_000_000, .now_us = stepNow });
    try std.testing.expect(dev.cardPresent());
    // The card needs more than one status poll.
    var slow = FakeHost{ .hang_r1b = true, .program_left = 2 };
    dev.* = bind(slow.mmio(), .{ .freq = 50_000_000, .now_us = stepNow });
    try std.testing.expect(dev.cardPresent());
}

test "harbor_sdio fails an R1b timeout when the card is not ready in the transfer state" {
    const dev = lowInstance() orelse return error.SkipZigTest;
    fake_us_step = 1000;
    // Stand-by, then transfer with no READY_FOR_DATA.
    for ([_]u32{ 3, HarborSdio.CS_STATE_TRANSFER }) |state| {
        var host = FakeHost{ .hang_r1b = true, .stuck_state = state };
        dev.* = bind(host.mmio(), .{ .freq = 50_000_000, .now_us = stepNow });
        try std.testing.expect(!dev.cardPresent());
    }
}

// A buffer that the DMA engine reaches, for a transfer with no copy.
var low_data: ?[]align(8) u8 = null;

fn lowBuffer() ?[]align(8) u8 {
    if (low_data) |b| return b;
    if (@sizeOf(usize) <= 4 or builtin.os.tag != .linux) return null;
    const mem = std.posix.mmap(
        @ptrFromInt(0x3100_0000),
        0x20000,
        .{ .READ = true, .WRITE = true },
        .{ .TYPE = .PRIVATE, .ANONYMOUS = true, .FIXED_NOREPLACE = true },
        -1,
        0,
    ) catch return null;
    low_data = @alignCast(mem);
    return low_data;
}

test "harbor_sdio writes many blocks with one CMD25 from the buffer of the caller" {
    const dev = lowInstance() orelse return error.SkipZigTest;
    const data = lowBuffer() orelse return error.SkipZigTest;
    var host = FakeHost{};
    dev.* = bind(host.mmio(), .{ .freq = 50_000_000 });
    const polls = host.status_polls;
    try std.testing.expect(dev.block().writeBlocks(3, 40, data[0 .. 40 * 512]));
    try std.testing.expectEqual(@as(usize, 1), host.write_cmds);
    try std.testing.expectEqual(@as(u32, HarborSdio.WRITE_MULTIPLE), host.write_log[0].index);
    try std.testing.expectEqual(@as(u32, 40), host.write_log[0].blocks);
    try std.testing.expectEqual(@intFromPtr(data.ptr), host.write_log[0].addr);
    try std.testing.expectEqual(@as(usize, 1), host.stops);
    try std.testing.expectEqual(@as(usize, 1), host.status_polls - polls);
}

test "harbor_sdio splits a write that is longer than one DMA transfer" {
    const dev = lowInstance() orelse return error.SkipZigTest;
    const data = lowBuffer() orelse return error.SkipZigTest;
    var host = FakeHost{};
    dev.* = bind(host.mmio(), .{ .freq = 50_000_000 });
    try std.testing.expect(dev.block().writeBlocks(3, 128, data[0 .. 128 * 512]));
    try std.testing.expectEqual(@as(usize, 2), host.write_cmds);
    try std.testing.expectEqual(@as(u32, 127), host.write_log[0].blocks);
    // The last block goes alone, so it uses CMD24 and needs no CMD12.
    try std.testing.expectEqual(@as(u32, HarborSdio.WRITE_SINGLE), host.write_log[1].index);
    try std.testing.expectEqual(@intFromPtr(data.ptr) + 127 * 512, host.write_log[1].addr);
    try std.testing.expectEqual(@as(u32, 130), host.last_addr);
    try std.testing.expectEqual(@as(usize, 1), host.stops);
}

test "harbor_sdio writes an unaligned buffer through the bounce buffer" {
    const dev = lowInstance() orelse return error.SkipZigTest;
    const data = lowBuffer() orelse return error.SkipZigTest;
    var host = FakeHost{};
    dev.* = bind(host.mmio(), .{ .freq = 50_000_000 });
    for (data[0 .. 40 * 512 + 1], 0..) |*b, i| b.* = @truncate(i / 512);
    try std.testing.expect(dev.block().writeBlocks(3, 40, data[1 .. 40 * 512 + 1]));
    try std.testing.expectEqual(@as(usize, 3), host.write_cmds);
    for ([_]u32{ 16, 16, 8 }, [_]u8{ 0, 16, 32 }, host.write_log[0..3]) |blocks, first, w| {
        try std.testing.expectEqual(blocks, w.blocks);
        try std.testing.expectEqual(first, w.first);
        try std.testing.expectEqual(@intFromPtr(&dev.bounce), w.addr);
    }
}

test "harbor_sdio stops the card after a failed CMD25" {
    const dev = lowInstance() orelse return error.SkipZigTest;
    const data = lowBuffer() orelse return error.SkipZigTest;
    var host = FakeHost{ .reject_writes = HarborSdio.CS_STATE_RECEIVE };
    dev.* = bind(host.mmio(), .{ .freq = 50_000_000 });
    try std.testing.expect(!dev.block().writeBlocks(3, 40, data[0 .. 40 * 512]));
    try std.testing.expectEqual(@as(usize, 1), host.write_cmds);
    try std.testing.expectEqual(@as(usize, 1), host.stops);
    try std.testing.expect(dev.fault.int_status & HarborSdio.I_WRITE_ERR != 0);
}

test "harbor_sdio waits out a long busy in a write" {
    const dev = lowInstance() orelse return error.SkipZigTest;
    const data = lowBuffer() orelse return error.SkipZigTest;
    var host = FakeHost{};
    dev.* = bind(host.mmio(), .{ .freq = 50_000_000 });
    host.write_busy_reads = LONG_BUSY_READS;
    try std.testing.expect(dev.block().writeBlocks(3, 1, data[0..512]));
}

const BusyCount = struct {
    host: *FakeHost,
    steps: usize = 0,
    // Steps that ran after the data command went out.
    in_transfer: usize = 0,

    fn step(ctx: ?*anyopaque) void {
        const self: *BusyCount = @ptrCast(@alignCast(ctx));
        self.steps += 1;
        if (self.host.reads > 0) self.in_transfer += 1;
    }

    fn busy(self: *BusyCount) HarborSdio.Busy {
        return .{ .ctx = self, .step = step };
    }
};

test "harbor_sdio keeps the CSD words" {
    var host = FakeHost{};
    const dev = lowInstance() orelse return error.SkipZigTest;
    dev.* = bind(host.mmio(), .{ .freq = 50_000_000 });
    try std.testing.expectEqual(host.csd, dev.csd);
}

test "harbor_sdio readRaw runs the busy step while the DMA fills the buffer" {
    var host = FakeHost{};
    for (&host.media, 0..) |*b, i| b.* = @truncate(i * 3);
    const dev = lowInstance() orelse return error.SkipZigTest;
    const buf = lowBuffer() orelse return error.SkipZigTest;
    dev.* = bind(host.mmio(), .{ .freq = 50_000_000 });
    host.read_busy_reads = 4;
    var count = BusyCount{ .host = &host };

    try std.testing.expect(dev.readRaw(0, 1, buf.ptr, count.busy()));
    try std.testing.expectEqualSlices(u8, host.media[0..], buf[0..512]);
    try std.testing.expectEqual(@intFromPtr(buf.ptr), host.adma);
    try std.testing.expectEqual(@as(usize, 4), count.in_transfer);

    // The step belongs to the raw read only.
    const steps = count.steps;
    host.busy_reads = 3;
    try std.testing.expect(dev.block().readBlocks(0, 1, buf[0..512]));
    try std.testing.expectEqual(steps, count.steps);
}

test "harbor_sdio readRaw reads a long run in chunks" {
    var host = FakeHost{};
    const dev = lowInstance() orelse return error.SkipZigTest;
    const buf = lowBuffer() orelse return error.SkipZigTest;
    dev.* = bind(host.mmio(), .{ .freq = 50_000_000 });
    var count = BusyCount{ .host = &host };

    try std.testing.expect(dev.readRaw(0, 20, buf.ptr, count.busy()));
    try std.testing.expectEqual(@as(usize, 2), host.reads);
    try std.testing.expectEqual(@intFromPtr(buf.ptr) + 16 * 512, host.adma);
    // One step before each chunk, also with an idle controller.
    try std.testing.expectEqual(@as(usize, 2), count.steps);
}

test "harbor_sdio readRaw fails without a copy to a bounce buffer" {
    var host = FakeHost{};
    const dev = lowInstance() orelse return error.SkipZigTest;
    const buf = lowBuffer() orelse return error.SkipZigTest;
    dev.* = bind(host.mmio(), .{ .freq = 50_000_000 });
    var high: [512]u8 align(4) = undefined;

    try std.testing.expect(!dev.readRaw(0, 1, buf.ptr + 1, null));
    try std.testing.expect(!dev.readRaw(0, 1, &high, null));
    try std.testing.expect(!dev.readRaw(0, 0, buf.ptr, null));
    try std.testing.expectEqual(@as(usize, 0), host.reads);

    host.adma_fault = true;
    var count = BusyCount{ .host = &host };
    try std.testing.expect(!dev.readRaw(0, 1, buf.ptr, count.busy()));
    try std.testing.expect(dev.read_fault != null);
    try std.testing.expect(dev.busy == null);
}
