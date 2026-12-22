/*
 * SPDX-License-Identifier: MIT
 * RenkuOS MMC, storage_test.cpp. Simulate register and card responses for the
 * production range, geometry and retuning methods. No device access.
 */
#ifdef NDEBUG
#error Storage checks require assertions
#endif

#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <type_traits>

using uint8 = uint8_t;
using uint16 = uint16_t;
using uint32 = uint32_t;
using uint64 = uint64_t;
using generic_size_t = uint64_t;
using bigtime_t = int64_t;
using status_t = int;
#if PHYS_BITS == 32
using phys_addr_t = uint32_t;
#else
using phys_addr_t = uint64_t;
#endif
#define ERROR(...) ((void)0)
#define TRACE(...) ((void)0)

enum {
	B_OK,
	B_BAD_VALUE,
	B_TIMED_OUT,
	B_BAD_TYPE,
	B_BAD_DATA,
	B_ERROR,
	B_IO_ERROR,
	B_NO_MEMORY,
	B_DISK,
	PCI_header_type_mask = 127,
	PCI_header_type_generic = 0,
	PCI_address_type = 6,
	PCI_address_type_64 = 4,
	PCI_address_space = 1,
	kBlockSize = 512,
	kIoCommandOffsetAsSectors = 1,
	SDHCI_INT_RETUNING = 4096,
	SD_READ_SINGLE_BLOCK = 17,
	SD_WRITE_SINGLE_BLOCK = 24,
	SD_READ_MULTIPLE_BLOCKS = 18,
	SD_WRITE_MULTIPLE_BLOCKS = 25,
	SET_BLOCK_COUNT = 23,
	kStopModeSingle = 1,
	kStopModeCmd23 = 2,
	kCardStatusErrorBits = 1 << 22 // R1 ILLEGAL_COMMAND
};

#include "fields.inc"

// The slot stride is the size of the simulated SDHCI register bank.
struct pci_info {
	uint8 header_type;
	struct {
		struct {
			uint32 base_registers[6], base_register_sizes[6];
			uint8 base_register_flags[6];
		} h0;
	} u;
};


struct HostControl {
	static const uint8 kHighSpeed = 4;
	uint8 bits = kHighSpeed;

	uint8 Bits() const
	{
		return bits;
	}
};


struct Clock {
	uint16 bits = 7;

	uint16 Bits() const
	{
		return bits;
	}
};


// Interrupt status is write-one-to-clear.
struct Status {
	uint32 value = 0;

	void operator=(uint32 clear)
	{
		value &= ~clear;
	}
	operator uint32() const
	{
		return value;
	}
};


struct Cap {
	uint64 fBits = 0;
#include "timer.inc"
};


// Model the 256-byte BAR window. Member offsets are never used for MMIO.
struct registers {
	uint16 host_control_2 = 0xb; // 1.8 V and SDR104 signaling
	Clock clock_control;
	HostControl host_control;
	Status interrupt_status;
	Cap capabilities;
	uint8 padding[232] = {};
};
static_assert(sizeof(registers) == 256);


// The retuning clock advances independently of host scheduling.
static bigtime_t sNow = 1;


static bigtime_t
system_time()
{
	return sNow;
}


static void
snooze(bigtime_t t)
{
	sNow += t;
}


enum TuningFault { kNone, kCommandError, kMissingTunedClock, kClockStopped, kRetuningPending };

struct SdhciBus {
	registers backing = {};
	registers* fRegisters = &backing;
	uint16 fHs200Control = 0xb; // 1.8 V and SDR104 signaling
	bigtime_t fLastTuning = 0;
	int tunes = 0, chunks = 0, cmds = 0;
	TuningFault fault = kNone;
	int transientErrors = 0;
	bool present = true;
	bool event = false;

	bool _IsCardPresent() const { return present; }
	status_t countStatus = B_OK;
	uint32 countResponse = 0;
	status_t chunkStatus = B_OK;

	bool _TuningModeValid(uint16 control);
	status_t _CheckTuning();

	status_t _ExecuteTuning()
	{
		tunes++;
		if (fault == kCommandError || tunes <= transientErrors)
			return B_ERROR;
		if (fault != kMissingTunedClock)
			backing.host_control_2 |= 1 << 7; // Tuned clock selected
		if (fault == kClockStopped)
			backing.clock_control.bits = 0;
		if (fault == kRetuningPending)
			backing.interrupt_status.value = SDHCI_INT_RETUNING;
		return B_OK;
	}

	status_t ExecuteCommand(uint8 command, uint32 count, uint32* response)
	{
		assert(command == SET_BLOCK_COUNT && count == 3);
		cmds++;
		*response = countResponse;
		return countStatus;
	}

	static void _LogCardStatus(const char*, uint32)
	{
	}

	status_t _TransferChunk(
		uint8 cmd, uint32, uint32, uint32, bool write, int, int, phys_addr_t, uint8*, bigtime_t)
	{
		assert(write && (cmd == SD_WRITE_SINGLE_BLOCK || cmd == SD_WRITE_MULTIPLE_BLOCKS));
		chunks++;
		if (event)
			backing.interrupt_status.value = SDHCI_INT_RETUNING;
		return chunkStatus;
	}

	status_t _TransferBlocks(bool isWrite, uint32 argument, uint32 argumentStep,
		uint32 blockCount, int dataMode, int stopMode, phys_addr_t physical,
		uint8* buffer, bigtime_t timeout);

	status_t send(int stop = kStopModeCmd23)
	{
		return _TransferBlocks(true, 0, 1, 3, 1, stop, 0, nullptr, 50);
	}
};


struct mmc_disk_csd {
	uint64 bits[2] = {};

	uint64 capacity = 4096;

	uint64 mmc_capacity() const
	{
		return capacity;
	}
};


struct device_geometry {
	uint32 bytes_per_sector, bytes_per_physical_sector, sectors_per_track, cylinder_count,
		head_count, device_type;
	bool removable, read_only, write_once;
};


struct mmc_disk_driver_info {
	uint8 raw[kExtCsdSize] = {};
	uint32 flags = kIoCommandOffsetAsSectors;
	int reads = 0, badAfter = INT32_MAX, flipCache = 0;
	bool fail = false, readOnly = false, wantCache = true, cacheEnabled = false;
	int busWidth = 1, timing = 0;
};


static status_t
mmc_disk_read_ext_csd(mmc_disk_driver_info* info, uint8* data)
{
	if (info->fail)
		return B_IO_ERROR;
	memcpy(data, info->raw, kExtCsdSize);
	if (++info->reads >= info->badAfter)
		data[kExtCsdPartitionConfig] = 1;
	if (info->reads == info->flipCache)
		data[kExtCsdCacheControl] ^= 1;
	return B_OK;
}


static status_t
mmc_disk_switch(mmc_disk_driver_info* info, uint8 index, uint8 val)
{
	// A lost response does not prove that the card ignored SWITCH.
	info->raw[index] = val;
	return B_IO_ERROR;
}


static void
mmc_disk_select_bus_width(mmc_disk_driver_info*, const uint8*)
{
}


static void
mmc_disk_select_speed(mmc_disk_driver_info*, const uint8*)
{
}

static void
ignore(...)
{
}
#define TRACE_ALWAYS(...) ignore(__VA_ARGS__)
#define B_PRIu32 "u"
#define B_PRIu64 "llu"
static const char*
mmc_timing_name(int)
{
	return "test";
}
// Haiku disk offsets are 64-bit even on a 32-bit host.
#if defined(_WIN32)
#	define off_t int64_t
#endif
#include "methods.inc"


namespace controller_test {

static void spin(bigtime_t delay);
#include "controller.inc"

static unsigned sResetDelays;
static PowerControl* sPower;


static void
spin(bigtime_t delay)
{
	if (sPower != NULL) {
		// Supply and power-enable bits must survive both reset edges.
		assert(sResetDelays < 2);
		assert(delay == (sResetDelays == 0 ? 10 : 300));
		assert(sPower->Bits() == (sResetDelays == 0 ? 0x1b : 0x0b));
		sResetDelays++;
	}
	sNow += delay;
}


// Load an MMIO register image without aliasing the backing integer.
template<typename Register, typename Bits>
static void
load_register(Register& reg, Bits bits)
{
	static_assert(std::is_trivially_copyable<Register>::value);
	static_assert(sizeof(Register) == sizeof(bits));
	memcpy(static_cast<void*>(&reg), &bits, sizeof(bits));
}


struct SdhciBus {
	struct {
		struct {
			uint8 specVersion = 2;
		} host_controller_version;
		ClockControl clock_control = {};
		Capabilities capabilities = {};
		uint16 host_control_2 = 0;
	} registers = {};
	decltype(registers)* fRegisters = &registers;

	status_t SetClock(uint32 kilohertz, bool allowAuto);
};


#include "clock.inc"


static void
test_braswell()
{
	const sdhci_controller emmc = sdhci_pci_controller(0x8086, 0x2294);
	assert(emmc == kBraswellEMMC);
	assert(sdhci_pci_controller(0x8086, 0x2296) == kStandardSDHCI);
	assert(sdhci_pci_controller(0x1234, 0x2294) == kStandardSDHCI);

	// Capability registers recorded on Terra at PCI 00:10.0, offsets 40/44.
	const uint64 bits = 0x00000807446cc8b2ULL;
	SdhciBus bus;
	auto& caps = bus.registers.capabilities;
	status_t status = bus.SetClock(400, false);
	assert(status == B_BAD_DATA);
	load_register(caps, bits);
	assert(caps.SlotType() == 1 && caps.Embedded8Bit());
	assert(caps.BaseClockFrequency() == 200);
	assert(caps.SDR104Support() && !caps.IntelHS400Support());
	assert(caps.TimeoutClockFrequency(kStandardSDHCI) == 50000);
	assert(caps.TimeoutClockFrequency(emmc) == 1000);

	PowerControl power = {};
	power.SetVoltage(PowerControl::k1v8);
	sPower = &power;
	power.ResetEMMC();
	assert(sResetDelays == 2 && power.Bits() == 0x0b);
	sPower = NULL;

	ClockControl& clock = bus.registers.clock_control;
	const bigtime_t start = sNow;
	status = bus.SetClock(400, false);
	assert(status == B_TIMED_OUT);
	assert(sNow - start == 150000 && !clock.SDEnabled());
	const uint16 stable = 2;
	load_register(clock, stable);
	status = bus.SetClock(400, false);
	assert(status == B_OK && clock.SDEnabled());
	assert((clock.Bits() >> 8) == 250);
	status = bus.SetClock(0, false);
	assert(status == B_BAD_VALUE && clock.SDEnabled());
	status = bus.SetClock(1, false);
	assert(status == B_BAD_VALUE && clock.SDEnabled());
	status = bus.SetClock(52000, false);
	assert(status == B_OK && (clock.Bits() >> 8) == 2);
	for (uint16 d = 1; d <= 2046; d++) {
		uint16 actual = clock.SetDivider(d);
		uint16 half = (clock.Bits() >> 8) | ((clock.Bits() & 0xc0) << 2);
		assert(actual == (half == 0 ? 1 : 2 * half));
		assert(actual >= d && actual <= d + 1);
	}
}

} // namespace controller_test

static void
test_registers()
{
	pci_info p = {};
	phys_addr_t addr = 0;
	size_t size = 0;
	auto& bar = p.u.h0;
	for (int i = 0; i < 6; i++) {
		bar.base_registers[i] = 0x1000U * (i + 1);
		bar.base_register_sizes[i] = 4096;
	}
	auto range = [&](uint8 index, uint8 slot) {
		return sdhci_pci_register_range(p, index, slot, addr, size);
	};
	// The recorded Braswell eMMC window is one 4 KiB memory BAR.
	bar.base_registers[0] = 0x9131c000;
	assert(range(0, 0) == B_OK && addr == 0x9131c000
		&& size == sizeof(registers));
	bar.base_registers[0] = 0x1000;
	p.header_type = 1; // PCI bridge
	assert(range(0, 0) == B_BAD_TYPE);
	p.header_type = PCI_header_type_generic;
	for (int idx = 0; idx < 256; idx++) {
		for (int slot = 0; slot < 256; slot++)
			assert((range(static_cast<uint8>(idx), static_cast<uint8>(slot)) == B_OK)
			       == (idx + slot < 6));
	}
	bar.base_register_flags[0] = PCI_address_type_64;
	bar.base_registers[1] = 1;
	assert(range(0, 1) == B_OK && addr == 0x3000);
	assert((range(0, 0) == B_OK) == (PHYS_BITS == 64));
	bar.base_register_flags[5] = PCI_address_type_64;
	assert(range(0, 4) != B_OK && range(5, 0) != B_OK);
	bar.base_register_flags[0] = PCI_address_space;
	assert(range(0, 1) != B_OK);
	bar.base_register_flags[0] = PCI_address_type;
	assert(range(0, 0) != B_OK);
	bar.base_register_flags[0] = PCI_address_type_64;
	bar.base_registers[1] = UINT32_MAX;
	bar.base_registers[0] = 0xfffffff0;
	assert(range(0, 0) != B_OK);
	bar.base_register_sizes[2] = 64;
	assert(range(2, 0) != B_OK);
}


static void
test_retuning()
{
	for (int count = 0; count < 16; count++) {
		SdhciBus bus;
		bus.backing.capabilities.fBits = static_cast<uint64>(count) << 40;
		assert(bus.backing.capabilities.RetuningTimerCount() == count);
		assert(bus.send() == B_OK && bus.tunes == 1 && bus.cmds == 1);
		sNow += count == 0 ? 1000000 : ((int64_t(1) << (count - 1)) * 1000000 - 1);
		assert(bus.send() == B_OK && bus.tunes == 1);
		sNow++;
		assert(bus.send() == B_OK && bus.tunes == (count == 0 ? 1 : 2));
	}
	SdhciBus host;
	// Full capabilities word from the target, including unrelated bits.
	host.backing.capabilities.fBits = 0x00000807446cc8b2ULL;
	assert(host.backing.capabilities.RetuningTimerCount() == 8);
	host.event = true;
	assert(host.send(kStopModeSingle) == B_OK && host.tunes == 3 && host.chunks == 3);
	host.backing.host_control_2 = 3;
	assert(host.send() != B_OK && host.chunks == 3 && host.cmds == 0);
	const TuningFault faults[]
		= {kCommandError, kMissingTunedClock, kClockStopped};
	for (TuningFault fault : faults) {
		SdhciBus bus;
		bus.fault = fault;
		assert(bus.send() != B_OK && bus.cmds == 0 && bus.chunks == 0);
		assert(bus.tunes == (fault == kClockStopped ? 1 : 3));
	}

	SdhciBus retry;
	retry.transientErrors = 2;
	assert(retry.send() == B_OK && retry.tunes == 3 && retry.cmds == 1);
	SdhciBus pending;
	pending.fault = kRetuningPending;
	assert(pending.send() == B_OK && pending.tunes == 1 && pending.cmds == 1);
	pending.fault = kNone;
	assert(pending.send() == B_OK && pending.tunes == 2 && pending.cmds == 2);
	assert(pending.send() == B_OK && pending.tunes == 2 && pending.cmds == 3);
	SdhciBus removed;
	removed.present = false;
	assert(removed.send() != B_OK && removed.tunes == 0 && removed.cmds == 0);

	// The transport can complete normally even if R1 reports refusal.
	SdhciBus rejected;
	rejected.countStatus = B_IO_ERROR;
	assert(rejected.send() == B_IO_ERROR && rejected.chunks == 0);
	rejected.countStatus = B_OK;
	rejected.countResponse = kCardStatusErrorBits;
	assert(rejected.send() == B_IO_ERROR && rejected.chunks == 0);

	SdhciBus interrupted;
	interrupted.chunkStatus = B_IO_ERROR;
	assert(interrupted.send(kStopModeSingle) == B_IO_ERROR && interrupted.chunks == 1);

	SdhciBus other;
	other.fHs200Control = 0;
	assert(other.send() == B_OK && other.tunes == 0);
}


static void
test_user_area()
{
	for (int rev = 0; rev <= 8; rev++) {
		for (int a = 0; a <= 255; a++) {
			uint8 data[kExtCsdSize] = {};
			data[kExtCsdRevision] = static_cast<uint8>(rev);
			data[kExtCsdPartitionConfig] = static_cast<uint8>(a);
			assert(ext_csd_user_area_supported(data) == (rev < 3 || (a & 7) == 0));
			data[kExtCsdPartitionConfig] = 0;
			data[kExtCsdDataSectorSize] = static_cast<uint8>(a);
			assert(ext_csd_user_area_supported(data) == (rev < 6 || a == 0));
			data[kExtCsdDataSectorSize] = 0;
			data[kExtCsdCommandQueueMode] = static_cast<uint8>(a);
			assert(ext_csd_user_area_supported(data) == (rev < 8 || (a & 1) == 0));
		}
	}
}


static void
test_address_limits()
{
	for (int i = 0; i < 2; i++) {
		bool sectors = i != 0;
		const int64_t unit = sectors ? kBlockSize : 1;
		const int64_t limit = (int64_t(1) << 32) * unit;
		assert(sdhci_valid_io_range(limit - kBlockSize, kBlockSize, sectors));
		assert(!sdhci_valid_io_range(limit - kBlockSize, 2ULL * kBlockSize, sectors));
		assert(!sdhci_valid_io_range(limit, kBlockSize, sectors));
		assert(!sdhci_valid_io_range(-kBlockSize, kBlockSize, sectors));
		// An unchecked end calculation would wrap to zero.
		assert(!sdhci_valid_io_range(kBlockSize, UINT64_MAX - kBlockSize + 1, sectors));
		assert(!sdhci_valid_io_range(1, kBlockSize, sectors));
		assert(!sdhci_valid_io_range(0, kBlockSize + 1, sectors));
	}
}


static void
test_geometry()
{
	device_geometry geometry = {};
	mmc_disk_csd csd;
	mmc_disk_driver_info info;
	info.fail = true;
	auto get = [&]() { return mmc_disk_get_emmc_geometry(&info, csd, &geometry); };
	assert(get() == B_OK && geometry.cylinder_count == 8);
	csd.capacity = 0;
	assert(get() != B_OK);
	csd.capacity = uint64(4) * 1024 * 1024 * 1024;
	assert(get() != B_OK);
	csd.capacity = 4096;
	info.fail = false;
	info.raw[kExtCsdRevision] = 8;
	info.raw[kExtCsdPartitionConfig] = 1;
	assert(get() != B_OK);
	info.raw[kExtCsdPartitionConfig] = 0;
	info.fail = true;
	csd.bits[0] = uint64(0x3ff) << 54;
	csd.bits[1] = 3 | (uint64(4) << 50);
	assert(get() != B_OK);
	info.fail = false;
	info.raw[kExtCsdRevision] = 8;
	info.raw[kExtCsdSecCount + 3] = 1;
	info.raw[kExtCsdCacheSize] = 4;
	assert(get() == B_OK && info.cacheEnabled && geometry.cylinder_count == 0x1000000);
	assert(geometry.bytes_per_sector == kBlockSize
		&& geometry.bytes_per_physical_sector == kBlockSize);
	assert(geometry.sectors_per_track == 1 && geometry.head_count == 1);
	assert(geometry.device_type == B_DISK && !geometry.removable
		&& !geometry.read_only && !geometry.write_once);
	// Byte addressing caps the same 8 GiB card at 4 GiB.
	info.flags = 0;
	assert(get() == B_OK && geometry.cylinder_count == 0x800000);
	info.flags = kIoCommandOffsetAsSectors;
	info.reads = 0;
	// Two discovery reads and three transfer checks precede SWITCH.
	info.flipCache = 7;
	info.wantCache = false;
	assert(get() != B_OK);
	info.flipCache = 0;
	info.wantCache = true;
	info.reads = 0;
	info.badAfter = 3;
	assert(get() != B_OK);
	info.reads = 0;
	info.badAfter = 6;
	info.wantCache = true;
	assert(get() != B_OK);

	// Even with no SWITCH requested, a final inconsistent cache bit
	// would let the disk report that dirty blocks need no flush.
	info.reads = 0;
	info.badAfter = INT32_MAX;
	info.wantCache = false;
	info.raw[kExtCsdCacheControl] = 1;
	info.flipCache = 5;
	assert(get() != B_OK);
}


int
main()
{
	controller_test::test_braswell();
	test_registers();
	test_retuning();
	test_user_area();
	test_address_limits();
	test_geometry();
	printf("PASS %d-bit PCI, Braswell reset and clocks, retuning, commands, "
		"geometry and cache\n", PHYS_BITS);
}
/* end of storage_test.cpp */
