const std = @import("std");
const svd2zig = @import("svd2zig");

pub fn build(b: *std.Build) void {
    const target = b.standardTargetOptions(.{});
    const optimize = b.standardOptimizeOption(.{});
    const docs = b.option(bool, "docs", "install documentation") orelse true;
    const resource_cap = b.option(usize, "resource-cap", "max resources held inline per device node") orelse 8;
    const want_dtree = b.option(bool, "dtree", "build the device-tree backend") orelse true;
    const want_almanac = b.option(bool, "almanac", "build the ACPI (almanac) backend") orelse true;
    const want_pci = b.option(bool, "pci", "build the PCI backend (/sys on Linux, EFI_PCI_IO on UEFI)") orelse true;
    const want_sf32lb52 = b.option(bool, "sf32lb52", "generate the SF32LB52 registers and build its drivers") orelse true;

    // These are intentionally eager dependencies. Besides avoiding Zig lazy
    // dependency retries under Nix, this guarantees that every generated PAC
    // comes from the SVD pinned in build.zig.zon.
    const sifli_pac = b.dependency("sifli_pac", .{});
    const svd2zig_dep = b.dependency("svd2zig", .{
        .target = b.graph.host,
        .optimize = .ReleaseSafe,
    });
    const sf32lb52_regs = if (want_sf32lb52) svd2zig.addGenerate(b, svd2zig_dep, .{
        .svd = sifli_pac.path("svd/SF32LB52x.svd"),
        .style = .consts,
        .name = "sf32lb52_regs",
    }) else null;

    const options = b.addOptions();
    options.addOption(usize, "resource_cap", resource_cap);
    options.addOption(bool, "have_dtree", want_dtree);
    options.addOption(bool, "have_almanac", want_almanac);
    options.addOption(bool, "have_pci", want_pci);
    options.addOption(bool, "have_sf32lb52", want_sf32lb52);

    const dtree_dep = if (want_dtree) b.dependency("dtree", .{
        .target = target,
        .optimize = optimize,
    }) else null;
    const almanac_dep = if (want_almanac) b.dependency("almanac", .{
        .target = target,
        .optimize = optimize,
    }) else null;

    const conduit = b.addModule("conduit", .{
        .root_source_file = b.path("conduit.zig"),
        .target = target,
        .optimize = optimize,
    });
    conduit.addOptions("build_options", options);
    if (sf32lb52_regs) |regs| conduit.addImport("sf32lb52_regs", regs);
    if (dtree_dep) |d| conduit.addImport("dtree", d.module("dtree"));
    if (almanac_dep) |a| conduit.addImport("almanac", a.module("almanac"));

    const step_test = b.step("test", "Run all unit tests");

    const unit_tests = b.addTest(.{
        .root_module = b.createModule(.{
            .root_source_file = b.path("conduit.zig"),
            .target = target,
            .optimize = optimize,
        }),
    });
    unit_tests.root_module.addOptions("build_options", options);
    if (sf32lb52_regs) |regs| unit_tests.root_module.addImport("sf32lb52_regs", regs);
    if (dtree_dep) |d| unit_tests.root_module.addImport("dtree", d.module("dtree"));
    if (almanac_dep) |a| unit_tests.root_module.addImport("almanac", a.module("almanac"));

    const run_unit_tests = b.addRunArtifact(unit_tests);
    step_test.dependOn(&run_unit_tests.step);

    // Integration tests drive conduit through its public module.
    const integration_tests = b.addTest(.{
        .name = "integration-test",
        .root_module = b.createModule(.{
            .root_source_file = b.path("test/root.zig"),
            .target = target,
            .optimize = optimize,
        }),
    });
    integration_tests.root_module.addImport("conduit", conduit);
    if (dtree_dep) |d| integration_tests.root_module.addImport("dtree", d.module("dtree"));
    if (almanac_dep) |a| integration_tests.root_module.addImport("almanac", a.module("almanac"));

    const run_integration_tests = b.addRunArtifact(integration_tests);
    step_test.dependOn(&run_integration_tests.step);

    if (docs) {
        const install_docs = b.addInstallDirectory(.{
            .source_dir = unit_tests.getEmittedDocs(),
            .install_dir = .prefix,
            .install_subdir = "docs",
        });
        b.getInstallStep().dependOn(&install_docs.step);
    }

    // The discovery example needs the device-tree backend.
    if (dtree_dep) |d| {
        const exe_example = b.addExecutable(.{
            .name = "example",
            .root_module = b.createModule(.{
                .root_source_file = b.path("example.zig"),
                .target = target,
                .optimize = optimize,
                .imports = &.{
                    .{ .name = "conduit", .module = conduit },
                    .{ .name = "dtree", .module = d.module("dtree") },
                },
            }),
        });
        b.installArtifact(exe_example);

        const run_example = b.addRunArtifact(exe_example);
        const run_step = b.step("run", "Run the discovery example");
        run_step.dependOn(&run_example.step);
    }
}
