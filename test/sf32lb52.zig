//! Round-trip tests for the SF32LB52 drivers over fake register files. They
//! need the generated registers, so `-Dsf32lb52=false` leaves them out.

const std = @import("std");
const fake = @import("fake.zig");
const sf32lb52_audio = @import("conduit").driver.sf32lb52_audio;
const sf32lb52_dmac = @import("conduit").driver.sf32lb52_dmac;
const sf32lb52_efuse = @import("conduit").driver.sf32lb52_efuse;
const sf32lb52_gpio = @import("conduit").driver.sf32lb52_gpio;
const sf32lb52_i2c = @import("conduit").driver.sf32lb52_i2c;
const sf32lb52_lcdc = @import("conduit").driver.sf32lb52_lcdc;
const sf32lb52_mpi = @import("conduit").driver.sf32lb52_mpi;
const sf32lb52_pdm = @import("conduit").driver.sf32lb52_pdm;
const sf32lb52_pmuc = @import("conduit").driver.sf32lb52_pmuc;
const sf32lb52_rtc = @import("conduit").driver.sf32lb52_rtc;
const sf32lb52_hpsys_rcc = @import("conduit").driver.sf32lb52_hpsys_rcc;
const sf32lb52_hpsys_cfg = @import("conduit").driver.sf32lb52_hpsys_cfg;
const sf32lb52_hpsys_aon = @import("conduit").driver.sf32lb52_hpsys_aon;
const sf32lb52_pinmux = @import("conduit").driver.sf32lb52_pinmux;
const sf32lb52_spi = @import("conduit").driver.sf32lb52_spi;
const sf32lb52_trng = @import("conduit").driver.sf32lb52_trng;
const sf32lb52_tsen = @import("conduit").driver.sf32lb52_tsen;
const sf32lb52_timer = @import("conduit").driver.sf32lb52_timer;
const sf32lb52_usart = @import("conduit").driver.sf32lb52_usart;
const sf32lb52_wdt = @import("conduit").driver.sf32lb52_wdt;

const RecordingDelay = struct {
    calls: usize = 0,
    total_us: u32 = 0,

    pub fn waitMicroseconds(self: *RecordingDelay, microseconds: u32) void {
        self.calls += 1;
        self.total_us += microseconds;
    }
};

test "sf32lb52 audio: codec playback power, volume, FIFO, and DMA" {
    var codec_regs = fake.Sparse{};
    var dma_regs = fake.Sparse{};
    var delay = RecordingDelay{};
    var codec = try sf32lb52_audio.bindCodec(
        codec_regs.mmio(),
        sf32lb52_audio.Delay.from(&delay),
        .{ .sample_rate = .hz16000, .volume_db = -18 },
    );
    try std.testing.expectEqual(@as(u64, 0x114), codec_regs.lastWrite(0x10).?);
    try std.testing.expectEqual(@as(u64, 3), (codec_regs.lastWrite(0x30).? >> 8) & 0xf);

    codec.start();
    try std.testing.expectEqual(@as(u32, 2276), delay.total_us);
    try std.testing.expectEqual(@as(u64, 0x00e0_0001), codec_regs.lastWrite(0xc0).?);
    try codec.writeWord(0x1234_5678);
    try std.testing.expectEqual(@as(u64, 0x1234_5678), codec_regs.lastWrite(0x50).?);

    var dma = sf32lb52_dmac.bind(dma_regs.mmio(), 4);
    try codec.configureDma(&dma, .ch2, true);
    try codec.startDma(&dma, .ch2, 0x2000_4000, 1024);
    try std.testing.expectEqual(@as(u64, 41 << 8), dma_regs.lastWrite(0xa8).?);
    try std.testing.expectEqual(@as(u64, 0x5008_8050), dma_regs.lastWrite(0x24).?);
    try std.testing.expect(codec_regs.lastWrite(0x30).? & 0x80 != 0);

    codec.powerOff();
    try std.testing.expectEqual(@as(u64, 0), codec_regs.lastWrite(0x74).? & 0x81);
}

test "sf32lb52 audio: codec validation and AUDPRC straight-through DMA" {
    var codec_regs = fake.Sparse{};
    var prc_regs = fake.Sparse{};
    var dma_regs = fake.Sparse{};
    var delay = RecordingDelay{};
    var codec = try sf32lb52_audio.bindCodec(
        codec_regs.mmio(),
        sf32lb52_audio.Delay.from(&delay),
        .{ .volume_db = -36, .poll_limit = 2 },
    );
    try std.testing.expectError(error.InvalidVolume, codec.setVolume(55));
    codec_regs.setRead(0x18, 8);
    try std.testing.expectError(error.Timeout, codec.writeWord(0));

    var prc = sf32lb52_audio.bindAudprc(prc_regs.mmio(), .{ .dac_strobe_div = 1000 });
    try std.testing.expectEqual(@as(u64, 1000), prc_regs.lastWrite(0x08).?);
    try std.testing.expectEqual(@as(u64, 3 << 20), prc_regs.lastWrite(0x54).?);
    var dma = sf32lb52_dmac.bind(dma_regs.mmio(), 4);
    try prc.configureDma(&dma, .ch1, true);
    try prc.startDma(&dma, .ch1, 0x2000_8000, 512);
    try std.testing.expectEqual(@as(u64, 51), dma_regs.lastWrite(0xa8).? & 0x3f);
    try std.testing.expectEqual(@as(u64, 0x5000_5014), dma_regs.lastWrite(0x10).?);
    try std.testing.expect(prc_regs.lastWrite(0x04).? & 0x41 == 0x41);
}

test "sf32lb52 LCDC1: configures PT2 JDI timing and asynchronous scanout" {
    var registers = fake.Sparse{};
    var delay = RecordingDelay{};
    var lcdc = try sf32lb52_lcdc.bind(
        registers.mmio(),
        sf32lb52_lcdc.Delay.from(&delay),
        .{ .lcdc_clock_hz = 240_000_000 },
    );

    try std.testing.expectEqual(@as(u64, 0x01e7_0079), registers.lastWrite(0xd0).?);
    try std.testing.expectEqual(@as(u64, 0x00a1_00a1), registers.lastWrite(0xdc).?);
    try std.testing.expectEqual(@as(u64, 0x4cba_4cba), registers.lastWrite(0xe0).?);

    try lcdc.present(.{
        .address = 0x2001_0000,
        .stride_bytes = 960,
    }, .{ .first_row = 10, .last_row = 19 });
    try std.testing.expectEqual(@as(u64, 0x2001_2580), registers.lastWrite(0x2c).?);
    try std.testing.expectEqual(@as(u64, 0x001d_00ef), registers.lastWrite(0x14).?);
    try std.testing.expect(registers.lastWrite(0x1c).? & 0x1c00_0000 == 0x1c00_0000);
    try std.testing.expectEqual(@as(u32, 36), delay.total_us);

    registers.setRead(0x08, 0x0010_0000);
    try std.testing.expectEqual(sf32lb52_lcdc.Event.frame_consumed, lcdc.handleInterrupt());
    try std.testing.expect(!lcdc.available());

    registers.setRead(0x08, 0x0010_0000);
    try std.testing.expectEqual(sf32lb52_lcdc.Event.none, lcdc.handleInterrupt());
    registers.setRead(0x08, 1);
    try std.testing.expectEqual(sf32lb52_lcdc.Event.complete, lcdc.handleInterrupt());
    try std.testing.expect(lcdc.available());
}

test "sf32lb52 LCDC1: validates scanout and reports underrun" {
    var registers = fake.Sparse{};
    var delay = RecordingDelay{};
    var lcdc = try sf32lb52_lcdc.bind(
        registers.mmio(),
        sf32lb52_lcdc.Delay.from(&delay),
        .{ .lcdc_clock_hz = 96_000_000 },
    );
    try std.testing.expectError(error.InvalidFrame, lcdc.present(.{
        .address = 3,
        .stride_bytes = 960,
    }, .{}));
    try std.testing.expectError(error.InvalidRegion, lcdc.present(.{
        .address = 0x2000_0000,
        .stride_bytes = 960,
    }, .{ .first_row = 42, .last_row = 41 }));

    try lcdc.present(.{ .address = 0x2000_0000, .stride_bytes = 960 }, .{});
    registers.setRead(0x08, 0x0020_0000);
    try std.testing.expectEqual(sf32lb52_lcdc.Event.underrun, lcdc.handleInterrupt());
    try std.testing.expect(lcdc.available());
    try std.testing.expectEqual(@as(u32, 0x6200_0000), sf32lb52_lcdc.systemBusAddress(0x1200_0000));
    try std.testing.expectEqual(@as(u32, 0x2000_0000), sf32lb52_lcdc.systemBusAddress(0x2000_0000));
}

test "sf32lb52 EFUSE: reads an unaligned range across bank boundaries" {
    var efuse_regs = fake.Sparse{};
    var pmuc_regs = fake.Sparse{};
    var delay = RecordingDelay{};
    efuse_regs.setRead(0x08, 1);
    efuse_regs.setRead(0x4c, 0xbbaa_2211);
    efuse_regs.setRead(0x50, 0x6655_4433);
    pmuc_regs.setRead(0x94, 9);

    var efuse = try sf32lb52_efuse.bind(
        efuse_regs.mmio(),
        pmuc_regs.mmio(),
        sf32lb52_efuse.Delay.from(&delay),
        .{ .pclk_hz = 48_000_000, .poll_limit = 4 },
    );
    var data: [6]u8 = undefined;
    try efuse.read(30, &data);

    try std.testing.expectEqualSlices(u8, &.{ 0xaa, 0xbb, 0x33, 0x44, 0x55, 0x66 }, &data);
    try std.testing.expect(efuse_regs.sawWrite(0x00, 1));
    try std.testing.expect(efuse_regs.sawWrite(0x00, (1 << 2) | 1));
    try std.testing.expect(pmuc_regs.sawWrite(0x94, 0xe));
    try std.testing.expectEqual(@as(u64, 9), pmuc_regs.lastWrite(0x94).?);
    try std.testing.expectEqual(@as(u32, 20), delay.total_us);
}

test "sf32lb52 EFUSE: validates ranges and restores voltage after timeout" {
    var efuse_regs = fake.Sparse{};
    var pmuc_regs = fake.Sparse{};
    var delay = RecordingDelay{};
    efuse_regs.setRead(0x08, 0);
    pmuc_regs.setRead(0x94, 0xc);
    var efuse = try sf32lb52_efuse.bind(
        efuse_regs.mmio(),
        pmuc_regs.mmio(),
        sf32lb52_efuse.Delay.from(&delay),
        .{ .pclk_hz = 96_000_000, .poll_limit = 2 },
    );

    var one: [1]u8 = undefined;
    try std.testing.expectError(error.OutOfRange, efuse.read(128, &one));
    try std.testing.expectError(error.Timeout, efuse.read(0, &one));
    try std.testing.expect(pmuc_regs.sawWrite(0x94, 0xf));
    try std.testing.expectEqual(@as(u64, 0xc), pmuc_regs.lastWrite(0x94).?);
}

test "sf32lb52 HPSYS_AON: sleep policy and wake pin routing" {
    var registers = fake.Sparse{};
    var aon = sf32lb52_hpsys_aon.bind(registers.mmio());
    aon.configureSleep(.standby, .{
        .hxt48 = true,
        .power = true,
        .power_down_ram = .{ true, false, true },
    });
    try std.testing.expectEqual(@as(u64, 0x146), registers.lastWrite(0x1c).?);
    try std.testing.expectEqual(@as(u64, 3), registers.lastWrite(0x00).?);

    try aon.configureWakePin(0, .rising);
    try std.testing.expectEqual(@as(u64, 2), registers.lastWrite(0x04).?);
    try std.testing.expectEqual(@as(u64, 0x8000_0100), registers.lastWrite(0x28).?);
    try std.testing.expectEqual(@as(u64, 0x100), registers.lastWrite(0x20).?);
    try std.testing.expectError(error.InvalidWakePin, aon.configureWakePin(5, .low));

    aon.enableWake(.rtc, true);
    try std.testing.expectEqual(@as(u64, 0x101), registers.lastWrite(0x20).?);
    aon.clearWakeStatus(0x101);
    try std.testing.expectEqual(@as(u64, 0x8000_0101), registers.lastWrite(0x28).?);
}

test "sf32lb52 HPSYS_AON: oscillator and LCPU requests are bounded" {
    var ready_registers = fake.Sparse{};
    ready_registers.setRead(0x10, 0x8000_0000);
    ready_registers.setRead(0x2c, 0x20);
    var ready = sf32lb52_hpsys_aon.bind(ready_registers.mmio());
    try ready.requestOscillator(.hxt48, 2);
    try ready.requestLcpu(2);

    var stalled_registers = fake.Sparse{};
    stalled_registers.setRead(0x10, 0);
    stalled_registers.setRead(0x2c, 0);
    var stalled = sf32lb52_hpsys_aon.bind(stalled_registers.mmio());
    try std.testing.expectError(error.Timeout, stalled.requestOscillator(.hrc48, 2));
    try std.testing.expectError(error.Timeout, stalled.requestLcpu(2));
}

test "sf32lb52 PMUC: deep wake, boot state, and regulator control" {
    var registers = fake.Flat(0x100){};
    var pmuc = sf32lb52_pmuc.bind(registers.mmio());

    try pmuc.configureWakePin(1, 20, .falling);
    try std.testing.expectEqual(@as(u32, (3 << 7) | (20 << 15)), registers.mmio().read(u32, 0x00));
    try std.testing.expectEqual(@as(u32, 1 << 4), registers.mmio().read(u32, 0x04));
    try std.testing.expectEqual(@as(u32, 1 << 4), registers.mmio().read(u32, 0x0c));
    try std.testing.expectError(error.InvalidPin, pmuc.configureWakePin(2, 0, .high));
    try std.testing.expectError(error.InvalidAonPin, pmuc.configureWakePin(0, 5, .high));

    pmuc.enableWake(.rtc, true);
    pmuc.setLowPowerClock(.xtal32);
    pmuc.setPinRetention(true);
    pmuc.setHibernateRequest(true);
    try std.testing.expectEqual(sf32lb52_pmuc.BootMode.hibernate, pmuc.bootReason().mode);
    pmuc.setHpsysVout(0xd);
    try std.testing.expectEqual(@as(u4, 0xd), pmuc.hpsysVout());
    pmuc.requestReboot();
    try std.testing.expect(registers.mmio().read(u32, 0x00) & (1 << 2) != 0);
}

test "sf32lb52 RTC: coherent calendar, setting, alarms, and wakeup" {
    var rtc_regs = fake.Sparse{};
    var cfg_regs = fake.Sparse{};
    const flags: u32 = (1 << 9) | 1 | (1 << 2);
    rtc_regs.setRead(0x0c, flags);
    cfg_regs.setRead(0x14, (@as(u32, 0x12) << 25) | (@as(u32, 0x34) << 18) | (@as(u32, 0x56) << 11));
    cfg_regs.setRead(0x18, (@as(u32, 0x26) << 16) | (@as(u32, 0x11) << 8) | 0x03);
    var rtc = sf32lb52_rtc.bind(rtc_regs.mmio(), cfg_regs.mmio(), 4);
    const now = rtc.rtc().now();
    try std.testing.expectEqual(@as(u16, 2026), now.year);
    try std.testing.expectEqual(@as(u8, 11), now.month);
    try std.testing.expectEqual(@as(u8, 3), now.day);
    try std.testing.expectEqual(@as(u8, 12), now.hour);
    try std.testing.expectEqual(@as(u8, 34), now.minute);
    try std.testing.expectEqual(@as(u8, 56), now.second);

    const value = @import("conduit").device.Rtc.DateTime{ .year = 2027, .month = 2, .day = 4, .hour = 5, .minute = 6, .second = 7 };
    try rtc.setChecked(value);
    try std.testing.expectEqual(@as(u64, (@as(u32, 0x05) << 25) | (@as(u32, 0x06) << 18) | (@as(u32, 0x07) << 11)), rtc_regs.lastWrite(0x00).?);
    try std.testing.expectEqual(@as(u64, (@as(u32, 0x27) << 16) | (@as(u32, 0x02) << 8) | 0x04), rtc_regs.lastWrite(0x04).?);
    try rtc.setAlarm(value);
    try std.testing.expectEqual(@as(u64, (1 << 8) | (1 << 11)), rtc_regs.lastWrite(0x08).?);
    try rtc.setWakeup(100, .seconds);
    try std.testing.expectEqual(@as(u64, 100), rtc_regs.lastWrite(0x14).?);
    try std.testing.expect(rtc_regs.lastWrite(0x08).? & ((1 << 9) | (1 << 12)) != 0);
}

test "sf32lb52 RTC: backup registers and bounded initialization" {
    var rtc_regs = fake.Sparse{};
    var cfg_regs = fake.Sparse{};
    var rtc = sf32lb52_rtc.bind(rtc_regs.mmio(), cfg_regs.mmio(), 2);
    try std.testing.expect(rtc.writeBackup(9, 0xfeedbeef));
    try std.testing.expectEqual(@as(u32, 0xfeedbeef), rtc.readBackup(9).?);
    try std.testing.expect(!rtc.writeBackup(10, 0));
    try std.testing.expectError(error.Timeout, rtc.setChecked(.{ .year = 2025, .month = 1, .day = 1, .hour = 0, .minute = 0, .second = 0 }));
    try std.testing.expectError(error.InvalidDateTime, rtc.setChecked(.{ .year = 2025, .month = 13, .day = 1, .hour = 0, .minute = 0, .second = 0 }));
}

test "sf32lb52 timers: GPTIM PWM timing, polarity, and channels" {
    var regs = fake.Sparse{};
    var timer = sf32lb52_timer.bindPwm(regs.mmio(), 48_000_000, 0xffff, false);
    try timer.pwm().configure(2, .{ .period_ns = 1_000_000, .active_ns = 250_000, .polarity = .active_low });
    try std.testing.expectEqual(@as(u64, 0), regs.lastWrite(0x28).?);
    try std.testing.expectEqual(@as(u64, 47_999), regs.lastWrite(0x2c).?);
    try std.testing.expectEqual(@as(u64, 12_000), regs.lastWrite(0x3c).?);
    try std.testing.expectEqual(@as(u64, (6 << 20) | (1 << 19)), regs.lastWrite(0x1c).?);
    try std.testing.expectEqual(@as(u64, 1 << 9), regs.lastWrite(0x20).?);
    try timer.pwm().enable(2, true);
    try std.testing.expectEqual(@as(u64, (1 << 9) | (1 << 8)), regs.lastWrite(0x20).?);
    try std.testing.expectError(error.InvalidChannel, timer.pwm().enable(4, true));
}

test "sf32lb52 timers: ATIM main output and basic timer events" {
    var atim_regs = fake.Sparse{};
    var atim = sf32lb52_timer.bindPwm(atim_regs.mmio(), 96_000_000, 0xffffffff, true);
    try atim.pwm().configure(0, .{ .period_ns = 20_000, .active_ns = 10_000 });
    try atim.pwm().enable(0, true);
    try std.testing.expectEqual(@as(u64, 1 << 15), atim_regs.lastWrite(0x44).?);
    var basic_regs = fake.Sparse{};
    var basic = sf32lb52_timer.bindBasic(basic_regs.mmio(), 48_000_000);
    try basic.configure(1_000_000_000, true);
    try std.testing.expectEqual(@as(u64, 47_999_999), basic_regs.lastWrite(0x2c).?);
    basic.enableUpdateInterrupt(true);
    basic.enableUpdateDma(true);
    try std.testing.expectEqual(@as(u64, 0x101), basic_regs.lastWrite(0x0c).?);
    basic_regs.setRead(0x10, 1);
    try std.testing.expect(basic.pending());
    basic.acknowledge();
    try std.testing.expectEqual(@as(u64, 0), basic_regs.lastWrite(0x10).?);
}

test "sf32lb52 PDM1: stereo microphone setup and DMA capture" {
    var pdm_regs = fake.Sparse{};
    var dma_regs = fake.Sparse{};
    var pdm = sf32lb52_pdm.bind(pdm_regs.mmio(), .{ .sample_rate = .hz48000, .depth = .bits16 });
    try std.testing.expectEqual(@as(u64, (1 << 8) | (1 << 7) | (1 << 6) | (1 << 2) | (1 << 1)), pdm_regs.lastWrite(0x00).?);
    try std.testing.expectEqual(@as(u64, 32), pdm_regs.lastWrite(0x08).?);
    try std.testing.expectEqual(@as(u64, 3), pdm_regs.lastWrite(0x38).?);
    try std.testing.expectEqual(@as(u64, 0x1326), pdm_regs.lastWrite(0x18).?);

    var dma = sf32lb52_dmac.bind(dma_regs.mmio(), 10);
    try pdm.configureDma(&dma, .ch3, .pdm1_left, true);
    try pdm.startDma(&dma, .ch3, 0x20002000, 1024);
    try std.testing.expectEqual(@as(u64, 0x5009a03c), dma_regs.lastWrite(0x38).?);
    try std.testing.expectEqual(@as(u64, 0x20002000), dma_regs.lastWrite(0x3c).?);
    try std.testing.expectEqual(@as(u64, 256), dma_regs.lastWrite(0x34).?);
    try std.testing.expect(pdm_regs.lastWrite(0x00).? & 1 != 0);
}

test "sf32lb52 PDM1: polling data and overflow errors" {
    var regs = fake.Sparse{};
    var pdm = sf32lb52_pdm.bind(regs.mmio(), .{ .channels = .right, .poll_limit = 2 });
    regs.setRead(0x44, 0);
    regs.setRead(0x40, 0x12345678);
    try std.testing.expectEqual(@as(u32, 0x12345678), try pdm.readWord(.right));
    regs.setRead(0x48, 1);
    try std.testing.expectError(error.OverflowRight, pdm.readWord(.right));
    pdm.clearOverflow();
    try std.testing.expectEqual(@as(u64, 3), regs.lastWrite(0x50).?);
}

test "sf32lb52 MPI2: indirect commands and GD25Q256E mapped reads" {
    var regs = fake.Sparse{};
    var mpi = sf32lb52_mpi.bind(regs.mmio(), .{ .prescaler = 3 });
    try std.testing.expectEqual(@as(u64, 3), regs.lastWrite(0x0c).?);
    try std.testing.expectEqual(@as(u64, 0x1ffff), regs.lastWrite(0x88).?);
    regs.setRead(0x10, 1);
    regs.setRead(0x54, 0);
    regs.setRead(0x04, 0xc8);
    const id = try mpi.readJedecId();
    try std.testing.expectEqualSlices(u8, &.{ 0xc8, 0xc8, 0xc8 }, &id);
    try std.testing.expectEqual(@as(u64, 2), regs.lastWrite(0x24).?);
    try std.testing.expectEqual(@as(u64, (1 << 18) | 1), regs.lastWrite(0x28).?);
    try std.testing.expectEqual(@as(u64, 0x9f), regs.lastWrite(0x18).?);

    try mpi.execute(.{ .opcode = 0x34, .address = 0x12345678, .address_bytes = 4, .address_mode = .single, .data_mode = .quad, .direction = .write }, &.{ 0xaa, 0x55 }, &.{});
    try std.testing.expect(regs.sawWrite(0x04, 0xaa));
    try std.testing.expect(regs.sawWrite(0x04, 0x55));
    mpi.configureGd25q256eMappedRead();
    try std.testing.expectEqual(@as(u64, 0xec), regs.lastWrite(0x40).? & 0xff);
    const expected: u64 = (3 << 18) | (4 << 13) | (3 << 8) | (3 << 6) | (3 << 3) | 1;
    try std.testing.expectEqual(expected, regs.lastWrite(0x48).?);
    try std.testing.expect(regs.lastWrite(0x00).? & ((1 << 20) | 1) == (1 << 20) | 1);
}

test "sf32lb52 MPI2: bounded command timeout" {
    var regs = fake.Sparse{};
    var mpi = sf32lb52_mpi.bind(regs.mmio(), .{ .poll_limit = 2 });
    try std.testing.expectError(error.Timeout, mpi.enterFourByteAddressMode());
}

test "sf32lb52 DMAC1: configure, start, status, and completion" {
    var regs = fake.Sparse{};
    var dma = sf32lb52_dmac.bind(regs.mmio(), 4);
    try dma.configure(.ch2, .{
        .request = .spi1_tx,
        .direction = .memory_to_peripheral,
        .memory_width = .word,
        .peripheral_width = .byte,
        .priority = .high,
        .transfer_interrupt = true,
    });
    const ccr: u32 = (2 << 12) | (2 << 10) | (1 << 7) | (1 << 4) | (1 << 3) | (1 << 1);
    try std.testing.expectEqual(@as(u64, ccr), regs.lastWrite(0x1c).?);
    try std.testing.expectEqual(@as(u64, 28 << 8), regs.lastWrite(0xa8).?);

    try dma.start(.ch2, 0x50095010, 0x20001000, 64);
    try std.testing.expectEqual(@as(u64, 0xf0), regs.lastWrite(0x04).?);
    try std.testing.expectEqual(@as(u64, 64), regs.lastWrite(0x20).?);
    try std.testing.expectEqual(@as(u64, 0x50095010), regs.lastWrite(0x24).?);
    try std.testing.expectEqual(@as(u64, 0x20001000), regs.lastWrite(0x28).?);
    try std.testing.expectEqual(@as(u64, ccr | 1), regs.lastWrite(0x1c).?);

    regs.setRead(0x00, 1 << 5);
    try std.testing.expect(dma.status(.ch2).complete);
    try dma.poll(.ch2);
    try std.testing.expectEqual(@as(u64, 0xf0), regs.lastWrite(0x04).?);
}

test "sf32lb52 DMAC1: errors and upper request mux" {
    var regs = fake.Sparse{};
    var dma = sf32lb52_dmac.bind(regs.mmio(), 2);
    try dma.configure(.ch8, .{ .request = .sdmmc1, .direction = .peripheral_to_memory });
    try std.testing.expectEqual(@as(u64, 57 << 24), regs.lastWrite(0xac).?);
    try std.testing.expectError(error.InvalidCount, dma.start(.ch8, 0, 0, 0));
    regs.setRead(0x00, @as(u32, 1) << 31);
    try std.testing.expectError(error.TransferError, dma.poll(.ch8));
}

test "sf32lb52 SPI: mode, divider, full-duplex transfer, and DMA requests" {
    var regs = fake.Sparse{};
    var controller = try sf32lb52_spi.bind(regs.mmio(), .{ .prescaler = 4, .mode = 3 });
    try std.testing.expectEqual(@as(u64, 0x104), regs.lastWrite(0x3c).?);
    try std.testing.expectEqual(@as(u64, (7 << 5) | (1 << 10) | (1 << 11)), regs.lastWrite(0x00).?);

    regs.setRead(0x14, (1 << 6) | (1 << 14));
    regs.setRead(0x10, 0xa5);
    var rx: [3]u8 = undefined;
    try controller.transferChecked(&.{ 1, 2 }, &rx);
    try std.testing.expectEqualSlices(u8, &.{ 0xa5, 0xa5, 0xa5 }, &rx);
    try std.testing.expect(regs.sawWrite(0x10, 1));
    try std.testing.expect(regs.sawWrite(0x10, 2));
    try std.testing.expect(regs.sawWrite(0x10, 0xff));
    try std.testing.expect(controller.lastError() == null);
    controller.configureDma(true, true);
    try std.testing.expectEqual(@as(u64, (1 << 10) | (1 << 11)), regs.lastWrite(0x04).?);
}

test "sf32lb52 SPI: checked timeout is retained through generic contract" {
    var regs = fake.Sparse{};
    var controller = try sf32lb52_spi.bind(regs.mmio(), .{ .poll_limit = 2 });
    try std.testing.expectError(error.Timeout, controller.transferChecked(&.{1}, &.{}));
    controller.spi().transfer(&.{1}, &.{});
    try std.testing.expectEqual(error.Timeout, controller.lastError().?);
}

test "sf32lb52 I2C: timing and combined write/read transfer" {
    var regs = fake.Sparse{};
    var controller = try sf32lb52_i2c.bind(regs.mmio(), .{});

    try std.testing.expectEqual(@as(u64, 9), regs.lastWrite(0x00).?);
    try std.testing.expectEqual(@as(u64, 0x73ff), regs.lastWrite(0x18).?);
    try std.testing.expectEqual(@as(u64, 25), regs.lastWrite(0x1c).?);

    regs.setRead(0x0c, (1 << 6) | (1 << 7));
    regs.setRead(0x10, 0x5a);
    var received: [2]u8 = undefined;
    try controller.transferChecked(0x50, &.{ 0x12, 0x34 }, &received);
    try std.testing.expectEqualSlices(u8, &.{ 0x5a, 0x5a }, &received);
    try std.testing.expectEqual(@as(u64, 0xa1), regs.lastWrite(0x10).?);
    try std.testing.expectEqual(@as(u64, 0x0d), regs.lastWrite(0x04).?);
    try std.testing.expect(controller.i2c().transfer(0x50, &.{}, &.{}));
}

test "sf32lb52 I2C: 10-bit addressing and explicit errors" {
    var regs = fake.Sparse{};
    var controller = try sf32lb52_i2c.bind(regs.mmio(), .{ .poll_limit = 2 });
    regs.setRead(0x0c, (1 << 6) | (1 << 7));
    regs.setRead(0x10, 0x33);
    var received: [1]u8 = undefined;
    try controller.transferChecked(0x2aa, &.{}, &received);
    try std.testing.expect(regs.sawWrite(0x10, 0xf4));
    try std.testing.expect(regs.sawWrite(0x10, 0xaa));
    try std.testing.expect(regs.sawWrite(0x10, 0xf5));
    try std.testing.expectEqual(@as(u8, 0x33), received[0]);
    try std.testing.expectError(error.InvalidAddress, controller.transferChecked(0x400, &.{}, &.{}));
    try std.testing.expectEqual(error.InvalidAddress, controller.lastError().?);

    var nack_regs = fake.Sparse{};
    var nack = try sf32lb52_i2c.bind(nack_regs.mmio(), .{});
    nack_regs.setRead(0x0c, 1 << 10);
    try std.testing.expectError(error.Nack, nack.transferChecked(0x50, &.{1}, &.{}));
    try std.testing.expectEqual(error.Nack, nack.lastError().?);
    try std.testing.expect(!nack.i2c().transfer(0x50, &.{1}, &.{}));

    var busy_regs = fake.Sparse{};
    var busy = try sf32lb52_i2c.bind(busy_regs.mmio(), .{ .poll_limit = 2 });
    busy_regs.setRead(0x0c, 1 << 3);
    try std.testing.expectError(error.BusBusy, busy.transferChecked(0x50, &.{}, &.{}));
}

test "sf32lb52 I2C: hardware bus recovery" {
    var regs = fake.Sparse{};
    var controller = try sf32lb52_i2c.bind(regs.mmio(), .{});
    regs.setRead(0x00, 9);
    try controller.recoverBus(9);
    try std.testing.expectEqual(@as(u64, 9), regs.lastWrite(0x20).?);
    try std.testing.expectEqual(@as(u64, 0x40000009), regs.lastWrite(0x00).?);
}

test "sf32lb52 RCC: atomic gates and asymmetric reset map" {
    var regs = fake.Sparse{};
    const rcc = sf32lb52_hpsys_rcc.bind(regs.mmio());

    try std.testing.expect(rcc.enable(.dmac1));
    try std.testing.expectEqual(@as(u64, 1), regs.lastWrite(0x10).?);
    try std.testing.expect(rcc.disable(.i2c4));
    try std.testing.expectEqual(@as(u64, 1 << 25), regs.lastWrite(0x1c).?);

    // USART1 is resettable but its clock is not gateable on SF32LB52.
    try std.testing.expect(!rcc.enable(.usart1));
    try std.testing.expect(rcc.assertReset(.usart1));
    try std.testing.expectEqual(@as(u64, 1 << 3), regs.lastWrite(0x00).?);
    try std.testing.expect(rcc.deassertReset(.usart1));
    try std.testing.expectEqual(@as(u64, 0), regs.lastWrite(0x00).?);
    try std.testing.expect(!rcc.assertReset(.secu1));

    regs.setRead(0x0c, 1 << 23);
    try std.testing.expect(rcc.isEnabled(.tsen));
    try std.testing.expect(rcc.isEnabled(.usart1));
}

test "sf32lb52 RCC: source selection and derived bus frequencies" {
    var regs = fake.Sparse{};
    const rcc = sf32lb52_hpsys_rcc.bind(regs.mmio());

    rcc.selectSystemSource(.dll1);
    rcc.selectPeripheralSource(.hxt48);
    rcc.selectMpiSource(.mpi2, .dll2);
    rcc.selectTickSource(.rtc);
    try std.testing.expectEqual(@as(u64, 3 | (2 << 6) | (1 << 12)), regs.lastWrite(0x20).?);

    rcc.configureBusDividers(3, .div2, .div8);
    try std.testing.expectEqual(@as(u64, 3 | (1 << 8) | (3 << 12)), regs.lastWrite(0x24).?);
    const clocks = sf32lb52_hpsys_rcc.Frequencies{ .dll1_hz = 288_000_000, .dll2_hz = 240_000_000 };
    try std.testing.expectEqual(@as(u32, 288_000_000), rcc.systemFrequency(clocks));
    try std.testing.expectEqual(@as(u32, 48_000_000), rcc.peripheralFrequency(clocks));
    try std.testing.expectEqual(@as(u32, 96_000_000), rcc.hclkFrequency(clocks));
    try std.testing.expectEqual(@as(u32, 48_000_000), rcc.pclkFrequency(.pclk1, clocks));
    try std.testing.expectEqual(@as(u32, 12_000_000), rcc.pclkFrequency(.pclk2, clocks));
}

test "sf32lb52 RCC: DLL bring-up validates, locks, and reports frequency" {
    var rcc_regs = fake.Sparse{};
    var cfg_regs = fake.Sparse{};
    var delay = RecordingDelay{};
    rcc_regs.setRead(0x30, 0x8000_0000);
    cfg_regs.setRead(0x88, 0xa0);
    const rcc = sf32lb52_hpsys_rcc.bindWithConfig(rcc_regs.mmio(), cfg_regs.mmio());

    try rcc.enableDll(.dll2, 240_000_000, sf32lb52_hpsys_rcc.Delay.from(&delay), 3);
    try std.testing.expect(rcc_regs.sawWrite(0x30, 0x1025));
    try std.testing.expectEqual(@as(u32, 10), delay.total_us);
    try std.testing.expectEqual(@as(u64, 0xa1), cfg_regs.lastWrite(0x88).?);
    try std.testing.expectError(
        error.InvalidFrequency,
        rcc.enableDll(.dll1, 250_000_000, sf32lb52_hpsys_rcc.Delay.from(&delay), 3),
    );

    var frequency_regs = fake.Sparse{};
    frequency_regs.setRead(0x2c, 1 | (11 << 2));
    const frequency_rcc = sf32lb52_hpsys_rcc.bind(frequency_regs.mmio());
    try std.testing.expectEqual(@as(u32, 288_000_000), frequency_rcc.dllFrequency(.dll1));
}

test "sf32lb52 RCC: a DLL that does not lock times out disabled" {
    var rcc_regs = fake.Sparse{};
    var delay = RecordingDelay{};
    rcc_regs.setRead(0x2c, 0);
    const rcc = sf32lb52_hpsys_rcc.bind(rcc_regs.mmio());
    try std.testing.expectError(
        error.Timeout,
        rcc.enableDll(.dll1, 192_000_000, sf32lb52_hpsys_rcc.Delay.from(&delay), 2),
    );
    try std.testing.expectEqual(@as(u64, 0x101c), rcc_regs.lastWrite(0x2c).?);
}

test "sf32lb52 TSEN: official power sequence and temperature conversion" {
    const FakeDelay = struct {
        waits: [8]u32 = undefined,
        count: usize = 0,

        pub fn waitMicroseconds(self: *@This(), us: u32) void {
            self.waits[self.count] = us;
            self.count += 1;
        }
    };

    var tsen_regs = fake.Sparse{};
    var cfg_regs = fake.Sparse{};
    var delay = FakeDelay{};
    cfg_regs.setRead(0x88, 0xa0);
    tsen_regs.setRead(0x08, 1 << 2);
    tsen_regs.setRead(0x04, 1_074);

    var sensor = try sf32lb52_tsen.bind(
        tsen_regs.mmio(),
        cfg_regs.mmio(),
        sf32lb52_tsen.Delay.from(&delay),
        .{ .pclk_hz = 48_000_000 },
    );
    try std.testing.expectEqual(@as(u64, 0xa1), cfg_regs.lastWrite(0x88).?);
    try std.testing.expectEqual(@as(i32, 25_000), try sensor.temperature().readMilliCelsius());
    try std.testing.expectEqualSlices(u32, &.{ 40, 20 }, delay.waits[0..delay.count]);
    try std.testing.expectEqual(@as(u64, 1), tsen_regs.lastWrite(0x08).?);
    try std.testing.expectEqual(@as(u64, 0x3f006), tsen_regs.lastWrite(0x00).?);

    sensor.deinit();
    try std.testing.expectEqual(@as(u64, 0xa0), cfg_regs.lastWrite(0x88).?);
}

test "sf32lb52 TSEN: timeout powers the analog block down" {
    const NoopDelay = struct {
        pub fn waitMicroseconds(_: *@This(), _: u32) void {}
    };
    var tsen_regs = fake.Sparse{};
    var cfg_regs = fake.Sparse{};
    var delay = NoopDelay{};
    var sensor = try sf32lb52_tsen.bind(
        tsen_regs.mmio(),
        cfg_regs.mmio(),
        sf32lb52_tsen.Delay.from(&delay),
        .{ .pclk_hz = 8_000_000, .poll_limit = 2, .manage_bandgap = false },
    );
    try std.testing.expectError(error.Timeout, sensor.temperature().readMilliCelsius());
    try std.testing.expectEqual(@as(u64, 0x10006), tsen_regs.lastWrite(0x00).?);
    try std.testing.expect(cfg_regs.lastWrite(0x88) == null);
}

test "sf32lb52 watchdog: reset-only and two-stage operation" {
    var regs = fake.Sparse{};
    var driver = sf32lb52_wdt.bind(regs.mmio(), 32_768);
    const watchdog = driver.watchdog();

    // One second maps exactly to 32768 counter ticks. CR reset-length bits are
    // preserved while response mode is selected.
    regs.setRead(0x08, 5);
    try watchdog.start(.{ .timeout_ns = 1_000_000_000 });
    try std.testing.expectEqual(@as(u64, 32_768), regs.lastWrite(0x00).?);
    try std.testing.expectEqual(@as(u64, 0), regs.lastWrite(0x04).?);
    try std.testing.expectEqual(@as(u64, 5), regs.lastWrite(0x08).?);
    try std.testing.expectEqual(@as(u64, 0x76), regs.lastWrite(0x0c).?);
    try std.testing.expectEqual(@as(u64, 0x58ab99fc), regs.lastWrite(0x18).?);

    try watchdog.start(.{ .timeout_ns = 250_000_000, .warning_ns = 500_000_000 });
    try std.testing.expectEqual(@as(u64, 8_192), regs.lastWrite(0x00).?);
    try std.testing.expectEqual(@as(u64, 16_384), regs.lastWrite(0x04).?);
    try std.testing.expectEqual(@as(u64, 5 | (1 << 4)), regs.lastWrite(0x08).?);

    watchdog.feed();
    try std.testing.expectEqual(@as(u64, 0x76), regs.lastWrite(0x0c).?);
    try std.testing.expect(watchdog.acknowledge());
    try std.testing.expectEqual(@as(u64, 1), regs.lastWrite(0x10).?);
    try watchdog.stop();
    try std.testing.expectEqual(@as(u64, 0x34), regs.lastWrite(0x0c).?);

    regs.setRead(0x14, 0x3);
    try std.testing.expect(driver.active());
    try std.testing.expect(driver.warningPending());
}

test "sf32lb52 watchdog rejects unrepresentable durations" {
    var regs = fake.Sparse{};
    var driver = sf32lb52_wdt.bind(regs.mmio(), 32_768);
    const watchdog = driver.watchdog();

    try std.testing.expectError(error.InvalidTimeout, watchdog.start(.{ .timeout_ns = 0 }));
    try std.testing.expectError(error.InvalidTimeout, watchdog.start(.{ .timeout_ns = 1_000_000_000_000 }));
    try std.testing.expect(regs.lastWrite(0x18) == null);
}

test "sf32lb52 TRNG: checked 256-bit batches implement Entropy" {
    var regs = fake.Sparse{};
    var driver = sf32lb52_trng.bind(regs.mmio(), 8);
    const entropy = driver.entropy();

    // Internal seed and random output are valid. Each output register is read
    // little-endian, including a partial final word.
    regs.setRead(0x04, (1 << 1) | (1 << 3));
    regs.setRead(0x30, 0x44332211);
    regs.setRead(0x34, 0x88776655);
    var bytes: [6]u8 = undefined;
    try entropy.fill(&bytes);
    try std.testing.expectEqualSlices(u8, &.{ 0x11, 0x22, 0x33, 0x44, 0x55, 0x66 }, &bytes);
    try std.testing.expectEqual(@as(u64, 1 << 1), regs.lastWrite(0x00).?);
}

test "sf32lb52 TRNG: initialization, timeout, and lockup are surfaced" {
    var regs = fake.Sparse{};
    var driver = sf32lb52_trng.bind(regs.mmio(), 2);
    var byte: [1]u8 = undefined;

    try std.testing.expectError(error.Timeout, driver.entropy().fill(&byte));
    try std.testing.expectEqual(@as(u64, 1), regs.lastWrite(0x08).?);
    try std.testing.expectEqual(@as(u64, 1), regs.lastWrite(0x00).?);

    regs.setRead(0x0c, 1 << 2);
    try std.testing.expectError(error.HealthTestFailed, driver.entropy().fill(&byte));
}

test "sf32lb52 USART: 1 Mbaud 8N1 and exact byte-stream I/O" {
    var regs = fake.Sparse{};
    var usart = try sf32lb52_usart.bind(regs.mmio(), .{
        .clock_hz = 48_000_000,
        .baud = 1_000_000,
    });

    try std.testing.expectEqual(@as(u64, 48), regs.lastWrite(0x0c).?);
    try std.testing.expectEqual(@as(u64, (2 << 27) | 0x0d), regs.lastWrite(0x00).?);
    try std.testing.expectEqual(@as(u64, 0), regs.lastWrite(0x04).?);
    try std.testing.expectEqual(@as(u64, 0), regs.lastWrite(0x08).?);
    try std.testing.expectEqual(@as(u64, 0x25f), regs.lastWrite(0x20).?);

    regs.setRead(0x1c, 0x80 | 0x20 | 0x0a); // TXE, RXNE, framing + overrun.
    regs.setRead(0x24, 0x41);
    usart.serial().write("A\n");
    try std.testing.expectEqual(@as(u64, '\n'), regs.lastWrite(0x28).?);

    var bytes: [2]u8 = undefined;
    try std.testing.expectEqual(@as(usize, 2), usart.serial().read(&bytes));
    try std.testing.expectEqualSlices(u8, "AA", &bytes);
    const errors = usart.takeRxErrors();
    try std.testing.expect(errors.framing and errors.overrun);
    try std.testing.expect(!errors.parity and !errors.noise);
    try std.testing.expectEqual(@as(u64, 0x0a), regs.lastWrite(0x20).?);
}

test "sf32lb52 USART: frame, flow control, interrupts, and DMA" {
    var regs = fake.Sparse{};
    var usart = try sf32lb52_usart.bind(regs.mmio(), .{
        .clock_hz = 48_000_000,
        .baud = 6_000_000,
        .data_bits = .seven,
        .parity = .odd,
        .stop_bits = .two,
        .flow_control = .rts_cts,
    });

    // Seven data bits plus parity selects an eight-bit packet (M=2).
    try std.testing.expectEqual(@as(u64, (2 << 27) | (1 << 14) | (1 << 10) | (1 << 9) | 0x0d), regs.lastWrite(0x00).?);
    try std.testing.expectEqual(@as(u64, 2 << 12), regs.lastWrite(0x04).?);
    try std.testing.expectEqual(@as(u64, (1 << 8) | (1 << 9)), regs.lastWrite(0x08).?);
    try std.testing.expectEqual(@as(u64, 16), regs.lastWrite(0x0c).?);

    usart.enableRxInterrupt(true);
    usart.enableTxEmptyInterrupt(true);
    try std.testing.expect(regs.lastWrite(0x00).? & 0xa0 == 0xa0);
    usart.configureDma(true, true);
    try std.testing.expectEqual(@as(u64, 0x3c0), regs.lastWrite(0x08).?);
}

test "sf32lb52 hpsys cfg: UART and I2C signal routing" {
    var regs = fake.Sparse{};
    const cfg = sf32lb52_hpsys_cfg.bind(regs.mmio());

    // TX/RX routing must not silently connect omitted RTS/CTS signals to PA0.
    regs.setRead(0x58, 7 << 16 | 8 << 24);
    cfg.routeUart(.uart1, .{ .tx = 19, .rx = 18 });
    try std.testing.expectEqual(@as(u64, 19 | (18 << 8) | (7 << 16) | (8 << 24)), regs.lastWrite(0x58).?);

    cfg.routeUart(.uart3, .{ .tx = 42, .rx = 41, .rts = 40, .cts = 39 });
    const uart3: u32 = 42 | (41 << 8) | (40 << 16) | (39 << 24);
    try std.testing.expectEqual(@as(u64, uart3), regs.lastWrite(0x60).?);

    cfg.routeI2c(.i2c1, .{ .scl = 10, .sda = 11 });
    try std.testing.expectEqual(@as(u64, 10 | (11 << 8)), regs.lastWrite(0x48).?);
    cfg.routeI2c(.i2c4, .{ .scl = 43, .sda = 44 });
    try std.testing.expectEqual(@as(u64, 43 | (44 << 8)), regs.lastWrite(0x54).?);
}

test "sf32lb52 gpio: atomic GPIO operations span both register banks" {
    var regs = fake.Sparse{};
    var dev = sf32lb52_gpio.bind(regs.mmio());
    const gpio = dev.gpio();

    gpio.direction(3, .output);
    try std.testing.expectEqual(@as(u64, 1 << 3), regs.lastWrite(0x14).?);
    gpio.set(3, true);
    try std.testing.expectEqual(@as(u64, 1 << 3), regs.lastWrite(0x08).?);
    gpio.set(3, false);
    try std.testing.expectEqual(@as(u64, 1 << 3), regs.lastWrite(0x0c).?);

    // PA37 is bank 1, bit 5. This is the Pebble Time 2 up button.
    gpio.direction(37, .input);
    try std.testing.expectEqual(@as(u64, 1 << 5), regs.lastWrite(0x98).?);
    regs.setRead(0x80, 1 << 5);
    try std.testing.expect(gpio.get(37));
}

test "sf32lb52 gpio: both-edge interrupt uses set/clear aliases and W1C" {
    var regs = fake.Sparse{};
    const dev = sf32lb52_gpio.bind(regs.mmio());

    dev.configureInterrupt(34, .both_edges); // bank 1, bit 2
    try std.testing.expectEqual(@as(u64, 1 << 2), regs.lastWrite(0xac).?); // edge
    try std.testing.expectEqual(@as(u64, 1 << 2), regs.lastWrite(0xb8).?); // rising
    try std.testing.expectEqual(@as(u64, 1 << 2), regs.lastWrite(0xc4).?); // falling
    try std.testing.expectEqual(@as(u64, 1 << 2), regs.lastWrite(0xa0).?); // enabled

    regs.setRead(0xcc, 1 << 2);
    try std.testing.expect(dev.interruptPending(34));
    dev.clearInterrupt(34);
    try std.testing.expectEqual(@as(u64, 1 << 2), regs.lastWrite(0xcc).?);
    dev.disableInterrupt(34);
    try std.testing.expectEqual(@as(u64, 1 << 2), regs.lastWrite(0xa4).?);
}

test "sf32lb52 pinmux: pad function and electrical controls" {
    var regs = fake.Sparse{};
    const mux = sf32lb52_pinmux.bind(regs.mmio());

    mux.configure(37, .{
        .function = .gpio,
        .pull = .up,
        .input_enable = true,
        .schmitt = true,
        .slow_slew = true,
        .drive_strength = 2,
    });
    const expected: u32 = (1 << 4) | (1 << 5) | (1 << 6) | (1 << 7) |
        (1 << 8) | (2 << 9);
    try std.testing.expectEqual(@as(u64, expected), regs.lastWrite(0x34 + 37 * 4).?);

    mux.configure(18, .{ .function = .uart_i2c, .pull = .none });
    try std.testing.expectEqual(@as(u64, 4 | (1 << 6)), regs.lastWrite(0x34 + 18 * 4).?);
}
