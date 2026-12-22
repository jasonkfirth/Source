#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# RenkuOS MMC, storage_test.py
# Compile production PCI, SDHCI and eMMC methods with simulated registers
# and card responses. Both address widths run on the host without a disk.
import os
from pathlib import Path
import subprocess
import tempfile


def section(source, start, end):
    index = source.index(start)
    return source[index:source.index(end, index)]


def function(source, signature):
    return section(source, signature + "(", "\n}") + "\n}\n"


def main():
    tests = Path(__file__).resolve().parent
    kernel = tests.parents[4] / "add-ons/kernel"
    mmc = kernel / "busses/mmc"
    host = (mmc / "sdhci.cpp").read_text(encoding="utf-8")
    pci = (mmc / "sdhci_pci.cpp").read_text(encoding="utf-8")
    card = (kernel / "drivers/disk/mmc/mmc_disk.cpp").read_text(encoding="utf-8")
    header = (mmc / "sdhci.h").read_text(encoding="utf-8")
    timer, = (line for line in header.splitlines() if " RetuningTimerCount()" in line)
    fields = section(card, "// EXT_CSD byte offsets", "static float\nmmc_disk_supports_device")
    # Model the controller registers separately from the command fixtures.
    controller = [
        section(header, "enum sdhci_controller :", "class SdhciBus {"),
        section(header, "class PowerControl {", "class SoftwareReset {"),
        section(header, "class Capabilities\n", "\n} __attribute__((packed));")
        + "\n} __attribute__((packed));",
        function(pci, "static sdhci_controller\nsdhci_pci_controller"),
    ]
    methods = [
        function(pci, "static status_t\nsdhci_pci_register_range"),
        function(card, "static bool\nmmc_disk_transfers_work"),
        function(card, "static status_t\nmmc_disk_read_ext_csd_checked"),
        function(card, "static status_t\nmmc_disk_setup_cache"),
        section(host, "static const uint16 kModeAndVoltage", "/*!\tConfigures the controller side"),
        function(host, "status_t\nSdhciBus::_TransferBlocks"),
        function(host, "static bool\nsdhci_valid_io_range"),
        function(card, "static void\nmmc_disk_cap_byte_addressed"),
        function(card, "static status_t\nmmc_disk_get_emmc_geometry"),
    ]
    with tempfile.TemporaryDirectory() as directory:
        path = Path(directory)
        (path / "controller.inc").write_text("\n".join(controller), encoding="utf-8")
        (path / "clock.inc").write_text(
            function(host, "status_t\nSdhciBus::SetClock"), encoding="utf-8")
        (path / "fields.inc").write_text(fields, encoding="utf-8")
        (path / "methods.inc").write_text("\n".join(methods), encoding="utf-8")
        (path / "timer.inc").write_text(timer, encoding="utf-8")
        binary = path / ("storage.exe" if os.name == "nt" else "storage")
        for width in ("32", "64"):
            subprocess.run([os.environ.get("CXX", "c++"), "-std=c++17", "-O2",
                            "-Wall", "-Wextra", "-Werror", "-Wshadow", "-Wformat=2",
                            "-DPHYS_BITS=" + width, "-I", directory,
                            str(tests / "storage_test.cpp"), "-o", str(binary)],
                           check=True)
            subprocess.run([str(binary)], check=True, timeout=15)


if __name__ == "__main__":
    main()

# end of storage_test.py
