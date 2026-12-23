/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* TB710FU touchscreen (Novatek NT36532 over QUPv3 GENI SPI) and PMIC keys.
 *
 * This file is the only part that touches IOKit. Every decision it makes is
 * implemented in the C layer next to it and host-tested:
 *   Tb710fuGeni.c        SE register model and FIFO transfer
 *   Tb710fuNvt.c         NT36532 framing, chip id, 60x40 decode
 *   Tb710fuTracker.c     stable contact identifiers and clamping
 *   Tb710fuHid.c         descriptors and report packing
 *   Tb710fuKeys.c        PON/GPIO key policy
 *   Tb710fuSpmi.c        arbiter v7 observer reads
 *
 * IOKit-side facts that are not negotiable on macOS 27.3 arm64e:
 *
 *   - IOHIDDevice belongs to a prelinked Apple kext. Naming it in C++ would
 *     create link symbols this fileset does not export, so the device is
 *     allocated by the live metaclass (`OSMetaClass::allocClassWithName`, which
 *     runs the class's own constructor and field initialisers) and its vtable
 *     is adopted: every entry is copied, re-signed for the new slot address
 *     with the diversity the shipped table carries, and exactly one slot
 *     (newReportDescriptor, 284) is replaced. The table and the named slots
 *     come from this board's prelinked kernel, see Tb710fuInputHidSlots.h.
 *   - the vptr itself is signed with ptrauth_key_cxx_vtable_pointer and the
 *     OSMetaClassBase diversity 0xcda1 blended with the object address, the
 *     same convention package/Tb710fuEthernet.cpp uses.
 *   - MMIO is mapped through IODeviceMemory and touched only through the
 *     aligned 32-bit helpers in Tb710fuMem.h: no memcpy/memset over a mapping
 *     (ESR 0x96000061 on SM8650) and no volatile++ arithmetic.
 */
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOMessage.h>
#include "ArmCpuSleep.h"
#include "Tb710fuStandby.h"
#include "Tb710fuTouchPacing.h"
#include "../Tb710fuPowerPolicy.h"
#include "Opd2515TouchProto.h"
#include "Opd2515TouchGesture.h"
#include "Opd2515KbdProto.h"

extern "C" int armcpu_sleep_register(const struct armcpu_sleep_board *);
extern "C" volatile struct armcpu_sleep_stats armcpu_sleep_stats;
extern "C" void tb710fu_cdc_sleep_suspend(void) __attribute__((weak_import));
extern "C" void tb710fu_cdc_sleep_resume(void) __attribute__((weak_import));
extern "C" unsigned int tb710fu_wake_ready;
#include <IOKit/IOLocks.h>
extern "C" IOLock *tb710fu_rpmh_tcs2_lock(void) __attribute__((weak_import));
extern "C" uint32_t tb710fu_rpmh_irq_update(uintptr_t address, uint32_t mask, uint32_t value) __attribute__((weak_import));
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IORegistryEntry.h>
#include <IOKit/IOService.h>
#include <IOKit/pwr_mgt/RootDomain.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/OSKextLib.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSMetaClass.h>
#include <libkern/c++/OSSymbol.h>
#include <libkern/libkern.h>
#include <mach/kmod.h>
#include <pexpert/pexpert.h>
#include <string.h>
#include <sys/errno.h>

extern "C" {
#include "Tb710fuGeni.h"
#include "Tb710fuHid.h"
#include "Tb710fuInput.h"
#include "Tb710fuInputConfig.h"
#include "Tb710fuInputHardware.h"
#include "Tb710fuInputHidSlots.h"
#include "Tb710fuKeys.h"
#include "Tb710fuMem.h"
#include "Tb710fuNvt.h"
#include "Tb710fuNvtFirmware.h"
#include "Tb710fuSpmi.h"
#include "Tb710fuTracker.h"

int tb710fu_fw_open_addon_path(const char *path, void **handle, uint64_t *size) __attribute__((weak_import));
int tb710fu_fw_read(void *handle, uint64_t offset, void *to, size_t length) __attribute__((weak_import));
void tb710fu_fw_close(void *handle) __attribute__((weak_import));
}

#if defined(__arm64e__)
#include <ptrauth.h>
#else
#error "TB710FU input targets arm64e: pointer authentication is part of the ABI"
#endif

#define TB710FU_LOG(fmt, ...) IOLog("TB710FU input: " fmt, ##__VA_ARGS__)

/* Must have external linkage: it is the kernel's own kmod_info, resolved at
 * link time against the fileset. Declaring it inside the anonymous namespace
 * below gives it internal linkage and fails -Wundefined-internal. */
extern kmod_info_t g_kernel_kmod_info;

namespace {

/* ---- mapping ---- */

/* Plain data so the file has no static constructors: every global below is
 * trivially initialised and nothing runs before the service list calls in. */
struct Region {
    IOMemoryMap *keep;
    uintptr_t va;
};

bool map_region(uint64_t phys, uint64_t length, Region &region)
{
    IODeviceMemory *memory = IODeviceMemory::withRange((IOPhysicalAddress)phys, (IOByteCount)length);

    if (!memory) return false;
    region.keep = memory->map(kIOMapAnywhere | kIOMapInhibitCache);
    memory->release();
    region.va = region.keep ? (uintptr_t)region.keep->getVirtualAddress() : 0;
    return region.va != 0;
}

inline uint32_t rd32(const Region &region, uint32_t offset)
{
    return tb710fu_mmio_read32((const void *)region.va, offset);
}

inline void wr32(const Region &region, uint32_t offset, uint32_t value)
{
    tb710fu_mmio_write32((void *)region.va, offset, value);
    tb710fu_mmio_fence();
}

#include "Tb710fuPogo.h"

/* ---- state ---- */

Region gSe;
Region gWrap;
Region gSpiPins;
Region gSpmiCore;
Region gSpmiObs;
Region gSpmiCnfg;
Region gCoverPin;
Region gFlashCh;
int gFlashApid = -1;
IOLock *gTorchLock = nullptr;
Region gQupVote;
IOLock *gQupVoteLock = nullptr;
bool gUseGpioSpi = false;

struct tb710fu_geni_spi gGeni;
struct tb710fu_nvt_bus gNvtBus;
struct tb710fu_nvt_chip gChip;
struct tb710fu_tracker gTracker;
struct tb710fu_spmi gSpmi;
struct tb710fu_keys gKeys;
struct tb710fu_key_filter gKeyFilter;
struct tb710fu_input_options gOptions;

enum HidDeviceKind {
    kHidTouch = 0,
    kHidKeys = 1,
    kHidPointer = 2,
    kHidKeyboard = 3,
    kHidAls = 4,
    kHidAccel = 5,
    kHidPen = 6,
    kHidPogoMouse = 7,
    kHidTrackpad = 8,
    kHidTouchCtrl = 9,
};

struct InputBuffers {
    struct tb710fu_nvt_core core;
    uint8_t scratch[TB710FU_NVT_READ_MAX];
    uint8_t rx[TB710FU_NVT_READ_MAX];
    uint8_t frame[TB710FU_NVT_READ_BYTES];
    uint64_t touchVtable[TB710FU_HID_VTABLE_SLOTS];
    uint64_t keysVtable[TB710FU_HID_VTABLE_SLOTS];
    uint64_t pointerVtable[TB710FU_HID_VTABLE_SLOTS];
    uint64_t keyboardVtable[TB710FU_HID_VTABLE_SLOTS];
    uint64_t alsVtable[TB710FU_HID_VTABLE_SLOTS];
    uint64_t accelVtable[TB710FU_HID_VTABLE_SLOTS];
    uint64_t penVtable[TB710FU_HID_VTABLE_SLOTS];
    uint64_t pogoMouseVtable[TB710FU_HID_VTABLE_SLOTS];
    uint64_t trackpadVtable[TB710FU_HID_VTABLE_SLOTS];
    uint64_t touchCtrlVtable[TB710FU_HID_VTABLE_SLOTS];
    opd2515_touch::TouchGestureEngine gesture;
    opd2515_touch::GestureConfig activeCfg;
    opd2515_kbd::KbdTouchSplitState kbdSplit;
};
InputBuffers *gBuf = nullptr;

::IOService *gTouchDevice = nullptr;
::IOService *gKeysDevice = nullptr;
::IOService *gPointerDevice = nullptr;
::IOService *gKeyboardDevice = nullptr;
::IOService *gAlsDevice = nullptr;
::IOService *gAccelDevice = nullptr;
::IOService *gPenDevice = nullptr;
::IOService *gPogoMouseDevice = nullptr;
::IOService *gTrackpadDevice = nullptr;
::IOService *gTouchCtrlDevice = nullptr;
::IOService *gHidResource = nullptr;

bool gTouchVtableReady = false;
bool gKeysVtableReady = false;
bool gPointerVtableReady = false;
bool gKeyboardVtableReady = false;
bool gAlsVtableReady = false;
bool gAccelVtableReady = false;
bool gPenVtableReady = false;
bool gPogoMouseVtableReady = false;
bool gTrackpadVtableReady = false;
bool gTouchCtrlVtableReady = false;
bool gHidMetaAttempted = false;
bool gTouchReportSent = false;
bool gKeysReportSent = false;
bool gPointerReportSent = false;
bool gPenReportSent = false;
bool gPenActive = false;
volatile uint32_t gAlsReady = 0u;
volatile uint32_t gAccelReady = 0u;
IOLock *gSensorHidLock = nullptr;

thread_t gTouchThread = nullptr;
thread_t gKeysThread = nullptr;
thread_t gPogoThread = nullptr;
int gStop = 0;

IOBufferMemoryDescriptor *gTouchReport = nullptr;
IOBufferMemoryDescriptor *gKeysReport = nullptr;
IOBufferMemoryDescriptor *gPointerReport = nullptr;
IOBufferMemoryDescriptor *gKeyboardReport = nullptr;
IOBufferMemoryDescriptor *gAlsReport = nullptr;
IOBufferMemoryDescriptor *gAccelReport = nullptr;
IOBufferMemoryDescriptor *gPenReport = nullptr;
IOBufferMemoryDescriptor *gPogoMouseReport = nullptr;
IOBufferMemoryDescriptor *gTrackpadReport = nullptr;

/* OPD Touch Control / Gesture / 6KRO Virtual Keyboard state */
volatile uint32_t gTouchActiveMode = opd2515_touch::kModeTouch;
volatile uint32_t gTouchModeSeq = 1u;
volatile uint32_t gTouchCfgSeq = 1u;
uint32_t gTouchAppliedCfgSeq = 0u;
volatile uint32_t gTouchActionSeq = 0u;
volatile uint32_t gTouchSmartZoomed = 0u;
volatile uint32_t gKbdActiveMods = 0u;
volatile uint64_t gKbdActiveKeysPacked = 0ULL;
volatile uint64_t gKbdDirectRectPacked = 0ULL;
volatile uint64_t gKbdDirectRect2Packed = 0ULL;
volatile uint32_t gKbdInjectCount = 0u;
IOLock *gKbdQueueLock = nullptr;

struct KbdInjectItem {
    uint8_t type; /* 0 = key tap (mod+usage), 4 = publish mode, 5 = gesture action, 6 = 6KRO set state, 7 = clear all */
    uint8_t mods;
    uint16_t usage;
    uint8_t keys[6];
};
constexpr unsigned kKbdQueueCap = 64u;
KbdInjectItem gKbdQueue[kKbdQueueCap];
unsigned gKbdQueueHead = 0u;
unsigned gKbdQueueTail = 0u;
thread_t gKbdInjectThread = nullptr;

void kbd_enqueue_item(const KbdInjectItem &item)
{
    if (!gKbdQueueLock) return;
    IOLockLock(gKbdQueueLock);
    const unsigned next = (gKbdQueueHead + 1u) % kKbdQueueCap;
    if (next != gKbdQueueTail) {
        gKbdQueue[gKbdQueueHead] = item;
        gKbdQueueHead = next;
        IOLockWakeup(gKbdQueueLock, &gKbdQueueHead, true);
    }
    IOLockUnlock(gKbdQueueLock);
}

void kbd_enqueue_tap(uint8_t mods, uint16_t usage)
{
    KbdInjectItem it = {};
    it.type = 0u;
    it.mods = mods;
    it.usage = usage;
    kbd_enqueue_item(it);
}

void kbd_enqueue_event(uint8_t type, uint8_t mods, uint16_t usage)
{
    KbdInjectItem it = {};
    it.type = type;
    it.mods = mods;
    it.usage = usage;
    kbd_enqueue_item(it);
}

void kbd_enqueue_6kro(uint8_t mods, const uint8_t keys[6])
{
    KbdInjectItem it = {};
    it.type = 6u;
    it.mods = mods;
    if (keys) memcpy(it.keys, keys, 6u);
    kbd_enqueue_item(it);
}
uint8_t gLastTouch[TB710FU_HID_TOUCH_BYTES];
uint8_t gLastKeys[TB710FU_HID_KEY_BYTES];
uint8_t gLastPointer[TB710FU_HID_POINTER_BYTES];
uint8_t gLastPen[TB710FU_HID_PEN_BYTES];

volatile int32_t gPenEnabled = 1;
volatile uint32_t gPenDirty = 0u;
volatile int32_t gPenLastCmdRc = -1;
volatile uint32_t gPenFrames = 0u;
volatile int32_t gPogoEnabled = 1;
struct tb710fu_pogo_state gPogoState;

/* Diagnostic counters for COM5 `input` command */
volatile uint32_t gTouchFrames = 0u;
volatile uint32_t gTouchErrors = 0u;
volatile uint32_t gTouchContacts = 0u;
volatile uint32_t gTouchActiveReports = 0u;
volatile uint32_t gTouchReportFailures = 0u;
volatile uint32_t gTouchLastX = 0u;
volatile uint32_t gTouchLastY = 0u;
volatile uint32_t gPointerReports = 0u;
volatile uint32_t gKeyPowerPresses = 0u;
volatile uint32_t gKeyVolUpPresses = 0u;
volatile uint32_t gKeyVolDownPresses = 0u;
volatile uint32_t gKeyWakes = 0u;
volatile uint32_t gKeySleeps = 0u;
volatile int32_t  gCoverClosed = -1;
volatile uint32_t gCoverCloses = 0u;
volatile uint32_t gCoverOpens = 0u;
volatile int32_t  gTorchMa = 0;
volatile uint64_t gTorchDeadlineNs = 0u;
volatile int32_t  gDtwEnabled = 0;
volatile int32_t  gNoSleepEnabled = 0;
volatile uint32_t gDtwWakes = 0u;
volatile uint32_t gTouchReady = 0u;
volatile uint32_t gKeysReady = 0u;
volatile uint32_t gTouchSpiMode = 0u;
volatile uint32_t gTouchFwVer = 0u;
uint8_t *gTouchFw = nullptr;
size_t gTouchFwBytes = 0u;
int gTouchFwAddonRc = -1;

uint64_t now_ns(void)
{
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns;
}

void compute_display_container_uuid(char out[37])
{
    /* Exact FNV-1a v5 UUID used by NativeLegacyDisplay::containerID() so
     * WindowServer binds our touch digitizer to the 3200x2000 display. */
    uint64_t seed = 0;
    if (IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane)) {
        OSData *id = OSDynamicCast(OSData, chosen->getProperty("unique-chip-id"));
        if (id && id->getLength() >= sizeof(seed)) {
            memcpy(&seed, id->getBytesNoCopy(), sizeof(seed));
        }
        chosen->release();
    }
    static const char label[] = "builtin-display-container";
    uint64_t h = 0xcbf29ce484222325ull;
    uint8_t u[16];
    for (unsigned i = 0; i < 8u; ++i) {
        h = (h ^ ((seed >> (8u * i)) & 0xffu)) * 0x100000001b3ull;
    }
    for (unsigned half = 0; half < 2u; ++half) {
        for (const char *c = label; *c; ++c) {
            h = (h ^ (uint8_t)*c) * 0x100000001b3ull;
        }
        h = (h ^ half) * 0x100000001b3ull;
        for (unsigned i = 0; i < 8u; ++i) {
            u[half * 8u + i] = (uint8_t)(h >> (8u * i));
        }
    }
    u[6] = (uint8_t)((u[6] & 0x0fu) | 0x50u);
    u[8] = (uint8_t)((u[8] & 0x3fu) | 0x80u);
    snprintf(out, 37,
             "%02X%02X%02X%02X-%02X%02X-%02X%02X-%02X%02X-%02X%02X%02X%02X%02X%02X",
             u[0], u[1], u[2], u[3], u[4], u[5], u[6], u[7],
             u[8], u[9], u[10], u[11], u[12], u[13], u[14], u[15]);
}

/* ---- GENI callbacks ---- */

uint32_t geni_read(void *, uint32_t offset)
{
    return rd32(gSe, offset);
}

void geni_write(void *, uint32_t offset, uint32_t value)
{
    wr32(gSe, offset, value);
}

uint32_t geni_read_wrapper(void *, uint32_t offset)
{
    return rd32(gWrap, offset);
}

void geni_delay_us(void *, unsigned microseconds)
{
    IODelay(microseconds);
}

/* ---- SPMI callbacks: `window` is the Region the probe registered ---- */

uint32_t spmi_read(void *, void *window, uint32_t offset)
{
    return rd32(*(const Region *)window, offset);
}

void spmi_write(void *, void *window, uint32_t offset, uint32_t value)
{
    wr32(*(const Region *)window, offset, value);
}

void spmi_barrier(void *)
{
    tb710fu_mmio_fence();
}

/* ---- NT36532 bus callback: GENI SPI FIFO or TLMM GPIO bit-bang SPI Mode 0 ---- */

inline void gpio_spi_pin(unsigned pinIdx, bool high)
{
    wr32(gSpiPins, pinIdx * TB710FU_TLMM_GPIO_STRIDE + 4u, high ? 2u : 0u);
}

inline void gpio_spi_half_period(void)
{
    uint64_t start = 0, now = 0;
    __asm__ volatile("isb\n\tmrs %0, cntpct_el0" : "=r"(start));
    do {
        __asm__ volatile("isb\n\tmrs %0, cntpct_el0" : "=r"(now));
    } while ((now - start) < 6ull);
}

void touch_setup_pins_geni(void)
{
    if (!gSpiPins.va) return;
    /* sm8650.dtsi qup_spi4_data_clk + qup_spi4_cs: func=1 (qup1_se4), 6 mA (2<<6), bias-disable */
    const uint32_t cfg = (TB710FU_FUNC_QUP1_SE4 << TB710FU_TLMM_MUX_SHIFT) | (2u << 6);
    for (unsigned i = 0; i < 4u; ++i) {
        wr32(gSpiPins, i * TB710FU_TLMM_GPIO_STRIDE, cfg);
    }
    TB710FU_LOG("touch: muxed pins 48..51 -> qup1_se4 (%04x/%04x/%04x/%04x)\n",
                rd32(gSpiPins, 0u), rd32(gSpiPins, 0x1000u),
                rd32(gSpiPins, 0x2000u), rd32(gSpiPins, 0x3000u));
}

void touch_setup_pins_gpio(void)
{
    if (!gSpiPins.va) return;
    /* GPIO mode 0 bit-bang: MISO(0)=input 6mA, MOSI(1)/CLK(2)/CS(3)=output 6mA, CS idle HIGH */
    wr32(gSpiPins, 0u * TB710FU_TLMM_GPIO_STRIDE, (2u << 6));
    gpio_spi_pin(3u, true);
    gpio_spi_pin(2u, false);
    gpio_spi_pin(1u, false);
    const uint32_t outCfg = (2u << 6) | (1u << 9);
    wr32(gSpiPins, 3u * TB710FU_TLMM_GPIO_STRIDE, outCfg);
    wr32(gSpiPins, 2u * TB710FU_TLMM_GPIO_STRIDE, outCfg);
    wr32(gSpiPins, 1u * TB710FU_TLMM_GPIO_STRIDE, outCfg);
    gUseGpioSpi = true;
    TB710FU_LOG("touch: switched pins 48..51 -> GPIO bit-bang SPI mode 0\n");
}

int gpio_spi_xfer(const uint8_t *tx, uint8_t *rx, size_t len)
{
    if (!gSpiPins.va || !tx || len == 0u) return -1;
    gpio_spi_pin(3u, false);
    IODelay(1);
    for (size_t n = 0; n < len; ++n) {
        uint8_t inByte = 0u;
        const uint8_t outByte = tx[n];
        for (unsigned bit = 0; bit < 8u; ++bit) {
            gpio_spi_pin(1u, (outByte & (0x80u >> bit)) != 0u);
            gpio_spi_half_period();
            gpio_spi_pin(2u, true);
            gpio_spi_half_period();
            if (rx) {
                inByte = (uint8_t)((inByte << 1) | (rd32(gSpiPins, 4u) & 1u));
            }
            gpio_spi_pin(2u, false);
        }
        if (rx) rx[n] = inByte;
    }
    IODelay(1);
    gpio_spi_pin(3u, true);
    IODelay(1);
    return 0;
}

int nvt_bus_xfer(void *, const uint8_t *tx, uint8_t *rx, size_t len)
{
    if (gUseGpioSpi) {
        return gpio_spi_xfer(tx, rx, len);
    }
    return tb710fu_geni_transfer(&gGeni, tx, rx, len, 0) == TB710FU_GENI_OK ? 0 : -1;
}

/* ---- HID adoption ---- */

constexpr uint16_t kMetaClassBaseDiversity = 0xcda1; /* "_ZTV15OSMetaClassBase" */

bool is_kernel_pointer(const void *pointer)
{
    const uintptr_t value = (uintptr_t)pointer;

    /* Kernel text and data are canonical addresses above 0xfffff00000000000;
     * an authentication failure leaves a poisoned pointer outside that range. */
    return value >= (uintptr_t)0xfffff00000000000ULL && value != (uintptr_t)~0ULL;
}

/* IOHIDDevice vtable slots verified against tb710fu_hid_slot_diversity[] via
 * clang ptrauth_string_discriminator: 278=_ZNK11IOHIDDevice17newVendorIDNumberEv
 * (0x4897), 279=_ZNK11IOHIDDevice18newProductIDNumberEv (0x01c8),
 * 286=_ZN11IOHIDDevice9getReportEP18IOMemoryDescriptor15IOHIDReportTypej (0x9296),
 * 287=_ZN11IOHIDDevice9setReportEP18IOMemoryDescriptor15IOHIDReportTypej (0xad83). */
constexpr unsigned kHidSlotNewVendorId  = 278u;
constexpr unsigned kHidSlotNewProductId = 279u;
constexpr unsigned kHidSlotGetReport    = 286u;
constexpr unsigned kHidSlotSetReport    = 287u;

uint32_t gAlsLastMlux = 50000u;
uint32_t gAlsReportIntervalMs = 200u;

IOReturn hid_new_report_descriptor(const void *self, IOMemoryDescriptor **out);
const OSMetaClass *hid_get_meta_class(const void *self);
OSNumber *hid_new_vendor_id_number(const void *self);
OSNumber *hid_new_product_id_number(const void *self);
IOReturn hid_get_report(const void *self, IOMemoryDescriptor *report, uint32_t reportType, uint32_t options);
IOReturn hid_set_report(const void *self, IOMemoryDescriptor *report, uint32_t reportType, uint32_t options);

/* Defined further down with the rest of the family plumbing; the runtime
 * metaclass needs both before then. */
const OSMetaClass *find_meta_class(const char *name);
bool ensure_hid_family(void);

void install_hid_override(uint64_t *table, unsigned slot, void *function)
{
    void *raw = ptrauth_strip(function, ptrauth_key_function_pointer);
    table[slot] = (uint64_t)(uintptr_t)ptrauth_sign_unauthenticated(
        raw, ptrauth_key_function_pointer,
        ptrauth_blend_discriminator(&table[slot], tb710fu_hid_slot_diversity[slot]));
}

bool adopt_vtable(::IOService *device, uint64_t *table, HidDeviceKind kind)
{
    /* The live object's vptr is signed with the C++ vtable key; strip it before
     * treating the result as a table of function pointers. */
    void *live = ptrauth_strip(*(void **)(void *)device, ptrauth_key_cxx_vtable_pointer);
    unsigned index;

    if (!live || !is_kernel_pointer(live)) {
        TB710FU_LOG("hid: live vtable pointer unusable\n");
        return false;
    }
    for (index = 0u; index < TB710FU_HID_VTABLE_SLOTS; ++index) {
        const uint64_t entry = ((const uint64_t *)live)[index];
        const void *raw = ptrauth_strip((const void *)(uintptr_t)entry,
                                        ptrauth_key_function_pointer);

        if (!entry || !is_kernel_pointer(raw)) {
            TB710FU_LOG("hid: slot %u does not strip to kernel text\n", index);
            return false;
        }
        table[index] = (uint64_t)(uintptr_t)ptrauth_sign_unauthenticated(
            (void *)raw, ptrauth_key_function_pointer,
            ptrauth_blend_discriminator((void *)&table[index],
                                        tb710fu_hid_slot_diversity[index]));
    }
    /* Expose the runtime metaclass and replace the family's pure virtual
     * newReportDescriptor with the implementation for this probe. */
    install_hid_override(table, TB710FU_HID_SLOT_GET_META_CLASS, (void *)&hid_get_meta_class);
    install_hid_override(table, TB710FU_HID_SLOT_NEW_REPORT_DESC, (void *)&hid_new_report_descriptor);
    install_hid_override(table, kHidSlotNewVendorId, (void *)&hid_new_vendor_id_number);
    install_hid_override(table, kHidSlotNewProductId, (void *)&hid_new_product_id_number);
    if (kind == kHidAls || kind == kHidTrackpad || kind == kHidTouchCtrl) {
        install_hid_override(table, kHidSlotGetReport, (void *)&hid_get_report);
        install_hid_override(table, kHidSlotSetReport, (void *)&hid_set_report);
    }
    {
        void *vptr = ptrauth_sign_unauthenticated(
            (void *)table, ptrauth_key_cxx_vtable_pointer,
            ptrauth_blend_discriminator((void *)device, kMetaClassBaseDiversity));

        *(void **)(void *)device = vptr;
    }
    if (kind == kHidTouch) {
        gTouchVtableReady = true;
    } else if (kind == kHidPointer) {
        gPointerVtableReady = true;
    } else if (kind == kHidKeyboard) {
        gKeyboardVtableReady = true;
    } else if (kind == kHidAls) {
        gAlsVtableReady = true;
    } else if (kind == kHidAccel) {
        gAccelVtableReady = true;
    } else if (kind == kHidPen) {
        gPenVtableReady = true;
    } else if (kind == kHidPogoMouse) {
        gPogoMouseVtableReady = true;
    } else if (kind == kHidTrackpad) {
        gTrackpadVtableReady = true;
    } else if (kind == kHidTouchCtrl) {
        gTouchCtrlVtableReady = true;
    } else {
        gKeysVtableReady = true;
    }
    return true;
}

typedef IOReturn (*HidReportFunction)(::IOService *, IOMemoryDescriptor *, uint32_t, uint32_t);

IOReturn submit_report(::IOService *device, uint64_t *table, IOBufferMemoryDescriptor *report,
                       const uint8_t *bytes, unsigned length)
{
    const unsigned slot = TB710FU_HID_SLOT_HANDLE_REPORT;
    void *function;

    if (!device || !table || !report || !bytes || length == 0u) return kIOReturnBadArgument;
    report->setLength(length);
    if (report->writeBytes(0, bytes, length) != length) return kIOReturnNoSpace;
    function = ptrauth_auth_and_resign(
        (void *)(uintptr_t)table[slot], ptrauth_key_function_pointer,
        ptrauth_blend_discriminator(&table[slot], tb710fu_hid_slot_diversity[slot]),
        ptrauth_key_function_pointer, 0);
    if (!function) return kIOReturnNotPermitted;
    return ((HidReportFunction)function)(device, report, 0u /* kIOHIDReportTypeInput */, 0u);
}

/* Standard 8-byte USB HID Boot Keyboard descriptor (modifier + reserved + 6 keys). */
const uint8_t kKeyboardReportDescriptor[] = {
    0x05u, 0x01u, /* Usage Page (Generic Desktop) */
    0x09u, 0x06u, /* Usage (Keyboard) */
    0xA1u, 0x01u, /* Collection (Application) */
    0x05u, 0x07u, /*   Usage Page (Keyboard/Keypad) */
    0x19u, 0xE0u, /*   Usage Minimum (Left Control) */
    0x29u, 0xE7u, /*   Usage Maximum (Right GUI) */
    0x15u, 0x00u, /*   Logical Minimum (0) */
    0x25u, 0x01u, /*   Logical Maximum (1) */
    0x75u, 0x01u, /*   Report Size (1) */
    0x95u, 0x08u, /*   Report Count (8) */
    0x81u, 0x02u, /*   Input (Data, Var, Abs) */
    0x95u, 0x01u, /*   Report Count (1) */
    0x75u, 0x08u, /*   Report Size (8) */
    0x81u, 0x01u, /*   Input (Const) */
    0x95u, 0x06u, /*   Report Count (6) */
    0x75u, 0x08u, /*   Report Size (8) */
    0x15u, 0x00u, /*   Logical Minimum (0) */
    0x26u, 0xFFu, 0x00u, /* Logical Maximum (255) */
    0x05u, 0x07u, /*   Usage Page (Keyboard/Keypad) */
    0x19u, 0x00u, /*   Usage Minimum (0) */
    0x2Au, 0xFFu, 0x00u, /* Usage Maximum (255) */
    0x81u, 0x00u, /*   Input (Data, Array) */
    0xC0u         /* End Collection */
};

const uint8_t kRelTrackpadDescriptor[] = {
    OPD2515_REL_TRACKPAD_DESC
};

const uint8_t kVendorCtrlDescriptor[] = {
    OPD2515_VENDOR_CTRL_WITH_KBD_DESC
};

/* USB HID Sensor Page (0x20) Ambient Light (0x41):
 * - Input (4 bytes): 32-bit unsigned Illuminance (0x04D1), Unit Exponent -3 (mlux -> lux).
 * - Feature (5 bytes): Connection Type PC Integrated (0x0830 = 1 -> Built-In) +
 *   Report Interval (0x030E, 32-bit ms) so AppleHIDALS.plugin marks Built-In=1
 *   and CoreBrightness CBAutoBrightnessModuleSKL enables native auto-brightness. */
const uint8_t kAlsReportDescriptor[] = {
    0x05u, 0x20u,                   /* Usage Page (Sensor) */
    0x09u, 0x41u,                   /* Usage (Light: Ambient Light) */
    0xA1u, 0x01u,                   /* Collection (Application) */
    0x0Au, 0xD1u, 0x04u,            /*   Usage (Data Field: Light Illuminance) */
    0x15u, 0x00u,                   /*   Logical Minimum (0) */
    0x27u, 0x00u, 0xE1u, 0xF5u, 0x05u, /* Logical Maximum (100000000 mlux) */
    0x55u, 0x0Du,                   /*   Unit Exponent (-3) */
    0x75u, 0x20u,                   /*   Report Size (32) */
    0x95u, 0x01u,                   /*   Report Count (1) */
    0x81u, 0x02u,                   /*   Input (Data, Var, Abs) */
    0x0Au, 0x30u, 0x08u,            /*   Usage (Connection Type: PC Integrated) */
    0x15u, 0x00u,                   /*   Logical Minimum (0) */
    0x25u, 0x01u,                   /*   Logical Maximum (1) */
    0x55u, 0x00u,                   /*   Unit Exponent (0) */
    0x75u, 0x08u,                   /*   Report Size (8) */
    0x95u, 0x01u,                   /*   Report Count (1) */
    0xB1u, 0x02u,                   /*   Feature (Data, Var, Abs) */
    0x0Au, 0x0Eu, 0x03u,            /*   Usage (Property: Report Interval) */
    0x15u, 0x00u,                   /*   Logical Minimum (0) */
    0x27u, 0xFFu, 0xFFu, 0x00u, 0x00u, /* Logical Maximum (65535 ms) */
    0x75u, 0x20u,                   /*   Report Size (32) */
    0x95u, 0x01u,                   /*   Report Count (1) */
    0xB1u, 0x02u,                   /*   Feature (Data, Var, Abs) */
    0xC0u                           /* End Collection */
};

/* USB HID Sensor Page (0x20) 3D Accelerometer (0x73): 3x 16-bit signed axes
 * (0x0453 X, 0x0454 Y, 0x0455 Z) with Unit Exponent -3 (milli-G). */
const uint8_t kAccelReportDescriptor[] = {
    0x05u, 0x20u,                   /* Usage Page (Sensor) */
    0x09u, 0x73u,                   /* Usage (Motion: Accelerometer 3D) */
    0xA1u, 0x01u,                   /* Collection (Application) */
    0x0Au, 0x53u, 0x04u,            /*   Usage (Acceleration Axis X) */
    0x0Au, 0x54u, 0x04u,            /*   Usage (Acceleration Axis Y) */
    0x0Au, 0x55u, 0x04u,            /*   Usage (Acceleration Axis Z) */
    0x16u, 0x00u, 0x80u,            /*   Logical Minimum (-32768) */
    0x26u, 0xFFu, 0x7Fu,            /*   Logical Maximum (32767) */
    0x55u, 0x0Du,                   /*   Unit Exponent (-3, milli-G) */
    0x75u, 0x10u,                   /*   Report Size (16) */
    0x95u, 0x03u,                   /*   Report Count (3) */
    0x81u, 0x02u,                   /*   Input (Data, Var, Abs) */
    0xC0u                           /* End Collection */
};

/* The family calls this through the adopted table; `self` is the IOHIDDevice
 * instance, which is how the descriptors are told apart. */
IOReturn hid_new_report_descriptor(const void *self, IOMemoryDescriptor **out)
{
    const uint8_t *descriptor;
    unsigned length;

    if (!out) return kIOReturnBadArgument;
    if ((const void *)self == (const void *)gTouchDevice) {
        descriptor = tb710fu_hid_touch_descriptor;
        length = tb710fu_hid_touch_descriptor_bytes;
    } else if ((const void *)self == (const void *)gPointerDevice) {
        descriptor = tb710fu_hid_pointer_descriptor;
        length = tb710fu_hid_pointer_descriptor_bytes;
    } else if ((const void *)self == (const void *)gKeysDevice) {
        descriptor = tb710fu_hid_keys_descriptor;
        length = tb710fu_hid_keys_descriptor_bytes;
    } else if ((const void *)self == (const void *)gKeyboardDevice) {
        descriptor = kKeyboardReportDescriptor;
        length = (unsigned)sizeof(kKeyboardReportDescriptor);
    } else if ((const void *)self == (const void *)gAlsDevice) {
        descriptor = kAlsReportDescriptor;
        length = (unsigned)sizeof(kAlsReportDescriptor);
    } else if ((const void *)self == (const void *)gAccelDevice) {
        descriptor = kAccelReportDescriptor;
        length = (unsigned)sizeof(kAccelReportDescriptor);
    } else if ((const void *)self == (const void *)gPenDevice) {
        descriptor = tb710fu_hid_pen_descriptor;
        length = tb710fu_hid_pen_descriptor_bytes;
    } else if ((const void *)self == (const void *)gPogoMouseDevice) {
        descriptor = tb710fu_hid_pogo_mouse_descriptor;
        length = tb710fu_hid_pogo_mouse_descriptor_bytes;
    } else if ((const void *)self == (const void *)gTrackpadDevice) {
        descriptor = kRelTrackpadDescriptor;
        length = (unsigned)sizeof(kRelTrackpadDescriptor);
    } else if ((const void *)self == (const void *)gTouchCtrlDevice) {
        descriptor = kVendorCtrlDescriptor;
        length = (unsigned)sizeof(kVendorCtrlDescriptor);
    } else {
        return kIOReturnNotAttached;
    }
    *out = IOBufferMemoryDescriptor::withBytes(descriptor, length, kIODirectionNone);
    return *out ? kIOReturnSuccess : kIOReturnNoMemory;
}

OSNumber *hid_new_vendor_id_number(const void *self)
{
    uint32_t vid = 0x17EFu;
    if ((const void *)self == (const void *)gAlsDevice) {
        vid = 0x05ACu;
    } else if ((const void *)self == (const void *)gTrackpadDevice ||
               (const void *)self == (const void *)gTouchCtrlDevice) {
        vid = 0x27C6u;
    }
    return OSNumber::withNumber(vid, 32);
}

void touch_apply_mode_change(uint32_t mode, const char *source);

IOReturn hid_get_report(const void *self, IOMemoryDescriptor *report, uint32_t reportType, uint32_t options)
{
    if (!report) return kIOReturnBadArgument;
    if ((const void *)self == (const void *)gTrackpadDevice ||
        (const void *)self == (const void *)gTouchCtrlDevice) {
        if (reportType != 2u /* kIOHIDReportTypeFeature */) return kIOReturnUnsupported;
        const uint8_t id = (uint8_t)(options & 0xffu);
        if (id == opd2515_touch::kTouchCtrlReportId && gBuf) {
            uint8_t pkt[opd2515_touch::kTouchCtrlReportLen] = {};
            const uint32_t mode = __atomic_load_n(&gTouchActiveMode, __ATOMIC_ACQUIRE);
            const uint32_t seq  = __atomic_load_n(&gTouchModeSeq, __ATOMIC_ACQUIRE);
            opd2515_touch::GestureConfig cfg = gBuf->activeCfg;
            cfg.imuValid = false;
            cfg.imuOrient = 0u;
            opd2515_touch::encodeTouchControlReport(
                mode, seq, cfg,
                opd2515_touch::kCtrlApplyMode | opd2515_touch::kCtrlApplyConfig | opd2515_touch::kCtrlApplyRotation,
                pkt);
            const IOByteCount cap = report->getLength();
            if (cap >= sizeof(pkt)) {
                return report->writeBytes(0, pkt, sizeof(pkt)) == sizeof(pkt) ? kIOReturnSuccess : kIOReturnNoSpace;
            }
            if (cap == sizeof(pkt) - 1u) {
                return report->writeBytes(0, pkt + 1, sizeof(pkt) - 1u) == sizeof(pkt) - 1u ? kIOReturnSuccess : kIOReturnNoSpace;
            }
            return kIOReturnNoSpace;
        }
        if ((const void *)self == (const void *)gTouchCtrlDevice && id == opd2515_kbd::kKbdInjectReportId) {
            uint8_t pkt[opd2515_kbd::kKbdInjectReportLen] = {};
            uint8_t keys[opd2515_kbd::kKbdMaxKeys] = {};
            const uint8_t mods = (uint8_t)(__atomic_load_n(&gKbdActiveMods, __ATOMIC_ACQUIRE) & 0xffu);
            opd2515_kbd::unpackKeys6(__atomic_load_n(&gKbdActiveKeysPacked, __ATOMIC_ACQUIRE), keys);
            opd2515_kbd::encodeKbdSetKeyState(mods, keys, opd2515_kbd::kKbdMaxKeys, pkt);
            const IOByteCount cap = report->getLength();
            if (cap >= sizeof(pkt)) {
                return report->writeBytes(0, pkt, sizeof(pkt)) == sizeof(pkt) ? kIOReturnSuccess : kIOReturnNoSpace;
            }
            if (cap == sizeof(pkt) - 1u) {
                return report->writeBytes(0, pkt + 1, sizeof(pkt) - 1u) == sizeof(pkt) - 1u ? kIOReturnSuccess : kIOReturnNoSpace;
            }
            return kIOReturnNoSpace;
        }
        return kIOReturnUnsupported;
    }
    if ((const void *)self != (const void *)gAlsDevice) return kIOReturnUnsupported;
    if (reportType == 2u /* kIOHIDReportTypeFeature */) {
        const uint32_t iv = __atomic_load_n(&gAlsReportIntervalMs, __ATOMIC_ACQUIRE);
        const uint8_t feat[5] = {
            1u, /* Connection Type: PC Integrated (0x0830) -> Built-In = true */
            (uint8_t)(iv & 0xffu),
            (uint8_t)((iv >> 8) & 0xffu),
            (uint8_t)((iv >> 16) & 0xffu),
            (uint8_t)((iv >> 24) & 0xffu),
        };
        const IOByteCount n = report->getLength() < sizeof(feat) ? report->getLength() : sizeof(feat);
        return report->writeBytes(0, feat, n) == n ? kIOReturnSuccess : kIOReturnNoSpace;
    }
    if (reportType == 0u /* kIOHIDReportTypeInput */) {
        const uint32_t mlux = __atomic_load_n(&gAlsLastMlux, __ATOMIC_ACQUIRE);
        const uint8_t pkt[4] = {
            (uint8_t)(mlux & 0xffu),
            (uint8_t)((mlux >> 8) & 0xffu),
            (uint8_t)((mlux >> 16) & 0xffu),
            (uint8_t)((mlux >> 24) & 0xffu),
        };
        const IOByteCount n = report->getLength() < sizeof(pkt) ? report->getLength() : sizeof(pkt);
        return report->writeBytes(0, pkt, n) == n ? kIOReturnSuccess : kIOReturnNoSpace;
    }
    return kIOReturnUnsupported;
}

IOReturn hid_set_report(const void *self, IOMemoryDescriptor *report, uint32_t reportType, uint32_t options)
{
    if ((const void *)self == (const void *)gTrackpadDevice ||
        (const void *)self == (const void *)gTouchCtrlDevice) {
        if (!report || reportType != 2u /* kIOHIDReportTypeFeature */) return kIOReturnUnsupported;
        const uint8_t id = (uint8_t)(options & 0xffu);
        if ((const void *)self == (const void *)gTouchCtrlDevice && id == opd2515_kbd::kKbdInjectReportId) {
            uint8_t pkt[opd2515_kbd::kKbdInjectReportLen] = {};
            const IOByteCount len = report->getLength();
            if (len >= sizeof(pkt)) {
                if (report->readBytes(0, pkt, sizeof(pkt)) != sizeof(pkt)) return kIOReturnBadArgument;
            } else if (len == sizeof(pkt) - 1u) {
                pkt[0] = opd2515_kbd::kKbdInjectReportId;
                if (report->readBytes(0, pkt + 1, sizeof(pkt) - 1u) != sizeof(pkt) - 1u) return kIOReturnBadArgument;
            } else {
                return kIOReturnBadArgument;
            }
            opd2515_kbd::KbdInjectDecoded dec = {};
            if (!opd2515_kbd::decodeKbdInjectReport(pkt, dec)) return kIOReturnBadArgument;
            __atomic_add_fetch(&gKbdInjectCount, 1u, __ATOMIC_RELAXED);
            switch (dec.op) {
                case opd2515_kbd::kKbdOpSetKeyState:
                    kbd_enqueue_6kro(dec.mods, dec.keys);
                    return kIOReturnSuccess;
                case opd2515_kbd::kKbdOpClearAll:
                    kbd_enqueue_event(7u, 0u, 0u);
                    return kIOReturnSuccess;
                case opd2515_kbd::kKbdOpSetDirectRect: {
                    const uint64_t packed = opd2515_kbd::packDirectRect(dec.rect);
                    if (dec.rectFlags & opd2515_kbd::kKbdRectFlagSecondary) {
                        __atomic_store_n(&gKbdDirectRect2Packed, packed, __ATOMIC_RELEASE);
                    } else {
                        __atomic_store_n(&gKbdDirectRectPacked, packed, __ATOMIC_RELEASE);
                        if (packed == 0ULL) __atomic_store_n(&gKbdDirectRect2Packed, 0ULL, __ATOMIC_RELEASE);
                    }
                    return kIOReturnSuccess;
                }
                case opd2515_kbd::kKbdOpConsumerTap:
                    return kIOReturnSuccess;
                default:
                    return kIOReturnBadArgument;
            }
        }
        if (id == opd2515_touch::kTouchCtrlReportId && gBuf) {
            uint8_t pkt[opd2515_touch::kTouchCtrlReportLen] = {};
            const IOByteCount len = report->getLength();
            if (len >= sizeof(pkt)) {
                if (report->readBytes(0, pkt, sizeof(pkt)) != sizeof(pkt)) return kIOReturnBadArgument;
            } else if (len == sizeof(pkt) - 1u) {
                pkt[0] = opd2515_touch::kTouchCtrlReportId;
                if (report->readBytes(0, pkt + 1, sizeof(pkt) - 1u) != sizeof(pkt) - 1u) return kIOReturnBadArgument;
            } else {
                return kIOReturnBadArgument;
            }
            opd2515_touch::TouchControlDecoded dec = {};
            if (!opd2515_touch::decodeTouchControlReport(pkt, gBuf->activeCfg, dec)) return kIOReturnBadArgument;
            if ((dec.applyMask & (opd2515_touch::kCtrlApplyConfig | opd2515_touch::kCtrlApplyRotation)) != 0u) {
                gBuf->activeCfg = dec.cfg;
                __atomic_add_fetch(&gTouchCfgSeq, 1u, __ATOMIC_RELEASE);
                if ((dec.applyMask & opd2515_touch::kCtrlApplyRotation) != 0u && gTouchCtrlDevice) {
                    gTouchCtrlDevice->setProperty("Opd2515DisplayRotation", (unsigned long long)(dec.cfg.displayRotation & 3u), 32);
                }
            }
            if ((dec.applyMask & opd2515_touch::kCtrlApplyMode) != 0u) {
                touch_apply_mode_change(dec.mode, "hid");
            }
            return kIOReturnSuccess;
        }
        return kIOReturnUnsupported;
    }
    if ((const void *)self != (const void *)gAlsDevice) return kIOReturnUnsupported;
    if (report && reportType == 2u /* kIOHIDReportTypeFeature */ && report->getLength() >= 5u) {
        uint8_t feat[5] = {};
        if (report->readBytes(0, feat, sizeof(feat)) == sizeof(feat)) {
            const uint32_t iv = (uint32_t)feat[1] | ((uint32_t)feat[2] << 8) |
                                ((uint32_t)feat[3] << 16) | ((uint32_t)feat[4] << 24);
            if (iv > 0u) __atomic_store_n(&gAlsReportIntervalMs, iv, __ATOMIC_RELEASE);
        }
    }
    return kIOReturnSuccess;
}

OSNumber *hid_new_product_id_number(const void *self)
{
    uint32_t pid = 0x0001u;
    if ((const void *)self == (const void *)gTouchDevice) {
        pid = 0x0001u;
    } else if ((const void *)self == (const void *)gKeysDevice) {
        pid = 0x0002u;
    } else if ((const void *)self == (const void *)gPointerDevice) {
        pid = 0x0003u;
    } else if ((const void *)self == (const void *)gKeyboardDevice) {
        pid = 0x0004u;
    } else if ((const void *)self == (const void *)gAlsDevice) {
        pid = 0x8262u;
    } else if ((const void *)self == (const void *)gAccelDevice) {
        pid = 0x0006u;
    } else if ((const void *)self == (const void *)gPenDevice) {
        pid = 0x0007u;
    } else if ((const void *)self == (const void *)gPogoMouseDevice) {
        pid = 0x61BAu;
    } else if ((const void *)self == (const void *)gTrackpadDevice) {
        pid = 0x9968u;
    } else if ((const void *)self == (const void *)gTouchCtrlDevice) {
        pid = 0x9969u;
    }
    return OSNumber::withNumber(pid, 32);
}

/* ---- HID device construction ---- */

/* 26C5035r facts, read out of .local/prelink-kernel.macho and asserted by
 * scripts/build-tb710fu-input.py: IOHIDDevice is abstract (its metaclass
 * reports instanceSize 0xd0 but alloc() is absent), so allocClassWithName()
 * returns NULL. The same problem Tb710fuEthernet.cpp solved for
 * IOEthernetController applies here: register a runtime OSMetaClass derived
 * from the *live* IOHIDDevice metaclass, then run the family's real C2 with
 * that metaclass so the object's vptr is the family's own table. */
constexpr uintptr_t kIohidDeviceMetaClassVA = 0xfffffff00cc24958ULL; /* __ZN11IOHIDDevice10gMetaClassE */
constexpr uintptr_t kIohidDeviceC2VA = 0xfffffff00ab353f0ULL;        /* __ZN11IOHIDDeviceC2EPK11OSMetaClass */
constexpr unsigned kIohidDeviceInstanceBytes = TB710FU_HID_INSTANCE_BYTES; /* 0xd0 */

/* The probe's storage is exactly the family instance: IOHIDDevice's
 * instanceSize is 0xd0 on 26C5035r and its state lives inside it. */
struct Tb710fuHidObj {
    uint8_t familyStorage[kIohidDeviceInstanceBytes];
};

static_assert(sizeof(Tb710fuHidObj) == kIohidDeviceInstanceBytes,
              "HID storage must match the 26C5035r IOHIDDevice instance size");

class Tb710fuHidMetaClass final : public OSMetaClass {
public:
    static void *operator new(size_t, void *p) noexcept { return p; }
    Tb710fuHidMetaClass(const char *name, const OSMetaClass *superClass, unsigned int size)
        : OSMetaClass(name, superClass, size) {}
    /* Allocation stays with the probe so the object is zeroed and the vtable
     * is adopted before any family code runs. */
    OSObject *alloc() const override { return nullptr; }
};

alignas(Tb710fuHidMetaClass) unsigned char gHidMetaStorage[sizeof(Tb710fuHidMetaClass)];
const OSMetaClass *gHidMetaClass = nullptr;

const OSMetaClass *hid_get_meta_class(const void *)
{
    return gHidMetaClass;
}

uintptr_t kernel_slide()
{
    const uintptr_t metaAddr = (uintptr_t)find_meta_class("IOHIDDevice");

    return metaAddr ? (metaAddr - kIohidDeviceMetaClassVA) : 0;
}

/* Register the runtime subclass exactly once; both the touch and the key
 * device share it. Returns NULL when the family is absent or the slide is not
 * page aligned, which means the pinned profile no longer matches. */
const OSMetaClass *ensure_hid_metaclass()
{
    if (gHidMetaClass) return gHidMetaClass;
    if (gHidMetaAttempted) return nullptr;
    gHidMetaAttempted = true;

    const OSMetaClass *super = find_meta_class("IOHIDDevice");
    if (!super) {
        TB710FU_LOG("hid: IOHIDDevice metaclass absent\n");
        return nullptr;
    }
    if (super->getClassSize() != kIohidDeviceInstanceBytes) {
        TB710FU_LOG("hid: IOHIDDevice extent 0x%x, expected 0x%x\n",
                    (unsigned)super->getClassSize(), (unsigned)kIohidDeviceInstanceBytes);
        return nullptr;
    }
    if ((kernel_slide() & 0x3fffull) != 0) {
        TB710FU_LOG("hid: unaligned kernel slide, refusing the runtime metaclass\n");
        return nullptr;
    }
    void *modHandle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!modHandle) {
        TB710FU_LOG("hid: preModLoad failed for runtime metaclass\n");
        return nullptr;
    }
    Tb710fuHidMetaClass *meta = new (gHidMetaStorage) Tb710fuHidMetaClass(
        "Tb710fuHidDevice", super, (unsigned int)sizeof(Tb710fuHidObj));
    const OSReturn status = OSMetaClass::postModLoad(modHandle);
    TB710FU_LOG("hid: runtime metaclass=%p super=%p size=0x%x postModLoad=%x\n",
                (const void *)meta, (const void *)super,
                (unsigned)sizeof(Tb710fuHidObj), (unsigned)status);
    if (status != kOSReturnSuccess) {
        TB710FU_LOG("hid: runtime metaclass registration failed, refusing devices\n");
        return nullptr;
    }
    gHidMetaClass = meta;
    return meta;
}

::IOService *create_hid_device(const char *product, unsigned usage_page, unsigned usage,
                               unsigned vendor, unsigned product_id, uint64_t *table,
                               HidDeviceKind kind)
{
    const OSMetaClass *meta;
    ::IOService *device;

    if (!ensure_hid_family()) return nullptr;
    meta = ensure_hid_metaclass();
    if (!meta) return nullptr;

    /* The family constructor, not OSObject::operator new + init(): C2 installs
     * the IOHIDDevice vptr and the metaclass back-pointer the family's own
     * methods authenticate against. */
    Tb710fuHidObj *object = (Tb710fuHidObj *)OSObject::operator new(sizeof(Tb710fuHidObj));
    if (!object) {
        TB710FU_LOG("hid: allocation failed (%s)\n", product);
        return nullptr;
    }
    memset(object, 0, sizeof(Tb710fuHidObj));

    {
        const uintptr_t c2Addr = kIohidDeviceC2VA + kernel_slide();
        typedef void (*C2Fn)(void *, const OSMetaClass *);
        C2Fn c2 = reinterpret_cast<C2Fn>(ptrauth_sign_unauthenticated(
            (void *)c2Addr, ptrauth_key_function_pointer, 0));

        c2(object, meta);
    }
    device = reinterpret_cast<::IOService *>(object);
    if (!adopt_vtable(device, table, kind)) {
        device->release();
        return nullptr;
    }
    if (!device->init()) {
        TB710FU_LOG("hid: init failed (%s)\n", product);
        device->release();
        return nullptr;
    }

    /* Property keys are the literal HID property names; the family's own
     * constants live in headers this fileset does not export. */
    device->setProperty("Product", product);
    device->setProperty("VendorID", vendor, 32);
    device->setProperty("ProductID", product_id, 32);
    device->setProperty("VersionNumber", 0x0100, 32);
    device->setProperty("Transport",
                        kind == kHidKeys ? "SPMI"
                        : (kind == kHidAls || kind == kHidAccel) ? "ADSP" : "SPI");
    if (kind == kHidTouch || kind == kHidPen) {
        char uuid[37];
        compute_display_container_uuid(uuid);
        device->setProperty("kUSBContainerID", uuid);
        device->setProperty("displayUUID", uuid);
        device->setProperty("DisplayIntegrated", kOSBooleanTrue);
        device->setProperty("DigitizerCollectionDispatch", kOSBooleanTrue);
    }
    device->setProperty("PrimaryUsagePage", usage_page, 32);
    device->setProperty("PrimaryUsage", usage, 32);
    device->setProperty("Built-In", kOSBooleanTrue);
    /* The generic event personality: without it the family creates the
     * interface but no event service, and nothing reaches WindowServer.
     * Omit on ALS so AppleUSBALSService (AppleHIDALSService.kext) claims it. */
    if (kind != kHidAls && kind != kHidTouchCtrl) {
        device->setProperty("HIDDefaultBehavior", kOSBooleanTrue);
    }
    return device;
}

::IOService *wait_for_hid_resource(unsigned timeout_ms)
{
    ::IOService *resource = ::IOService::getResourceService();

    /* macOS 27.3: IOHIDResource is gated by IOResourceMatch=IOBSD and is only
     * the virtual-HID nub; kernel transport IOHIDDevices attach to IOResources
     * directly (as AppleKeyStore and SoftwareAES do in the same boot list). */
    while (!resource && !gStop && timeout_ms >= 10u) {
        IOSleep(10);
        timeout_ms -= 10u;
        resource = ::IOService::getResourceService();
    }
    return resource;
}

bool start_hid_device(::IOService *device, const char *product)
{
    if (!device) return false;
    if (!gHidResource) {
        TB710FU_LOG("hid: no IOResources provider (%s)\n", product);
        return false;
    }
    if (!device->attach(gHidResource)) {
        TB710FU_LOG("hid: attach failed (%s)\n", product);
        return false;
    }
    if (!device->start(gHidResource)) {
        TB710FU_LOG("hid: start failed (%s)\n", product);
        device->detach(gHidResource);
        return false;
    }
    device->registerService();
    TB710FU_LOG("%s started\n", product);
    return true;
}

const OSMetaClass *find_meta_class(const char *name)
{
    const OSSymbol *symbol = OSSymbol::withCString(name);
    const OSMetaClass *meta = nullptr;

    if (!symbol) return nullptr;
    meta = OSMetaClass::getMetaClassWithName(symbol);
    symbol->release();
    return meta;
}

bool ensure_hid_family(void)
{
    const OSMetaClass *meta = find_meta_class("IOHIDDevice");

    /* IOHIDFamily is prelinked in this fileset; loading it explicitly is a
     * no-op when present and makes an absent kext a clear log line instead of
     * a link-time surprise. The class lookup below is the authority. */
    if (!meta) {
        (void)OSKextLoadKextWithIdentifier("com.apple.iokit.IOHIDFamily");
        meta = find_meta_class("IOHIDDevice");
    }
    if (!meta) {
        TB710FU_LOG("hid: IOHIDDevice metaclass absent\n");
        return false;
    }
    if (meta->getClassSize() != TB710FU_HID_INSTANCE_BYTES) {
        TB710FU_LOG("hid: IOHIDDevice extent 0x%x, expected 0x%x\n",
                    (unsigned)meta->getClassSize(), TB710FU_HID_INSTANCE_BYTES);
        return false;
    }
    return true;
}

/* ---- touch path ---- */

void touch_loop(void);

void touch_thread_entry(void *, wait_result_t)
{
    touch_loop();
}

bool touch_vote_clocks(void)
{
    Region wrapCbcr{};
    Region seCbcr{};
    if (!map_region(TB710FU_GCC_WRAP1_CBCR_BASE, 0x1000u, wrapCbcr) ||
        !map_region(TB710FU_GCC_SE_CBCR_BASE, 0x1000u, seCbcr)) {
        if (wrapCbcr.keep) wrapCbcr.keep->release();
        if (seCbcr.keep) seCbcr.keep->release();
        TB710FU_LOG("touch: GCC CBCR windows did not map\n");
        return false;
    }

    const uint32_t wanted = TB710FU_GCC_WRAP1_COMMON | TB710FU_GCC_SE4_VOTE_MASK;
    const uint32_t before = tb710fu_qup1_vote_update(wanted, wanted);
    const uint32_t held = tb710fu_qup1_vote_update(0u, 0u);
    if (before == UINT32_MAX || held == UINT32_MAX) {
        wrapCbcr.keep->release();
        seCbcr.keep->release();
        TB710FU_LOG("touch: GCC QUP1 vote register unusable\n");
        return false;
    }

    const uint32_t wrapOffs[4] = {0x154u, 0x144u, 0x13Cu, 0x140u};
    uint32_t branches[5] = {};
    bool running = false;
    for (unsigned retry = 0; retry < 25u; ++retry) {
        for (unsigned i = 0; i < 4u; ++i) {
            branches[i] = rd32(wrapCbcr, wrapOffs[i]);
        }
        branches[4] = rd32(seCbcr, TB710FU_GCC_SE4_CBCR - 0x18000u);
        running = ((held & wanted) == wanted);
        for (unsigned i = 0; i < 5u; ++i) {
            const uint32_t cb = branches[i];
            const bool ahbHwGate = (i == 2u || i == 3u) && ((cb & 2u) != 0u);
            if (cb == UINT32_MAX || ((cb & TB710FU_GCC_BRANCH_OFF) && !ahbHwGate)) {
                running = false;
            }
        }
        if (running) break;
        IOSleep(1);
    }
    wrapCbcr.keep->release();
    seCbcr.keep->release();
    TB710FU_LOG("touch: GCC vote=%08x->%08x wrap=%x/%x/%x/%x se4=%x running=%u\n",
                before, held, branches[0], branches[1], branches[2], branches[3],
                branches[4], running ? 1u : 0u);
    return running;
}

bool touch_prepare(void)
{
    /* Vote SM8650 GCC QUP1 wrapper + SE4 clocks before touching 0xac0000 / 0xa90000:
     * reading an unclocked QUPv3 SE window causes a synchronous SError bus abort. */
    if (!touch_vote_clocks()) {
        TB710FU_LOG("touch: SE4 clocks did not start; skipping GENI MMIO\n");
        return false;
    }

    if (!map_region(TB710FU_TLMM_BASE + TB710FU_GPIO_SPI_MISO * TB710FU_TLMM_GPIO_STRIDE,
                    4u * TB710FU_TLMM_GPIO_STRIDE, gSpiPins)) {
        TB710FU_LOG("touch: TLMM SPI pins window did not map\n");
        return false;
    }
    {
        uint32_t p[4];
        for (unsigned i = 0; i < 4u; ++i) {
            p[i] = rd32(gSpiPins, i * TB710FU_TLMM_GPIO_STRIDE);
        }
        TB710FU_LOG("touch: TLMM pins 48..51=%04x/%04x/%04x/%04x (mux=%u/%u/%u/%u)\n",
                    p[0], p[1], p[2], p[3],
                    (p[0] >> TB710FU_TLMM_MUX_SHIFT) & TB710FU_TLMM_MUX_MASK,
                    (p[1] >> TB710FU_TLMM_MUX_SHIFT) & TB710FU_TLMM_MUX_MASK,
                    (p[2] >> TB710FU_TLMM_MUX_SHIFT) & TB710FU_TLMM_MUX_MASK,
                    (p[3] >> TB710FU_TLMM_MUX_SHIFT) & TB710FU_TLMM_MUX_MASK);
    }
    {
        Region irqPin{}, rstPin{};
        uint32_t irqCfg = 0, irqAfter = 0, irqIo = 0, rstCfg = 0, rstIo = 0;
        if (map_region(TB710FU_TLMM_BASE + TB710FU_GPIO_TS_IRQ * TB710FU_TLMM_GPIO_STRIDE,
                       TB710FU_TLMM_GPIO_STRIDE, irqPin)) {
            irqCfg = rd32(irqPin, 0u);
            /* DTS irq-gpios = <&tlmm 162 0x2001> (ACTIVE_LOW | PULL_UP). UEFI leaves
             * pull-down (0x0001) which holds active-low IRQ low; switch to input +
             * pull-up (3) + 8 mA (3<<6). */
            const uint32_t wantIrq = (irqCfg & ~(3u | (15u << 2) | (7u << 6) | (1u << 9))) |
                                     3u | (3u << 6);
            wr32(irqPin, 0u, wantIrq);
            irqAfter = rd32(irqPin, 0u);
            irqIo = rd32(irqPin, 4u);
            irqPin.keep->release();
        }
        if (map_region(TB710FU_TLMM_BASE + TB710FU_GPIO_PANEL_RESET * TB710FU_TLMM_GPIO_STRIDE,
                       TB710FU_TLMM_GPIO_STRIDE, rstPin)) {
            rstCfg = rd32(rstPin, 0u);
            rstIo = rd32(rstPin, 4u);
            rstPin.keep->release();
        }
        TB710FU_LOG("touch: TLMM irq162=%04x->%04x/%x rst133=%04x/%x\n",
                    irqCfg, irqAfter, irqIo, rstCfg, rstIo);
    }

    if (!map_region(TB710FU_SE4_BASE, TB710FU_SE4_BYTES, gSe)) {
        TB710FU_LOG("touch: SE4 window did not map\n");
        return false;
    }
    if (!map_region(TB710FU_QUP_WRAP1_BASE, TB710FU_QUP_WRAP1_BYTES, gWrap)) {
        TB710FU_LOG("touch: QUP wrapper window did not map\n");
        return false;
    }
    gGeni.io.read = geni_read;
    gGeni.io.write = geni_write;
    gGeni.io.read_wrapper = geni_read_wrapper;
    gGeni.io.delay_us = geni_delay_us;
    gGeni.io.ctx = nullptr;
    gGeni.poll_only = gOptions.use_irq ? 0 : 1;
    gGeni.poll_limit = 200000u;
    gGeni.state = TB710FU_GENI_RESET;
    gUseGpioSpi = false;

    {
        /* Always inspect IF_DISABLE now that SE4 GCC clocks are verified ON. */
        int result = tb710fu_geni_read_info(&gGeni, 1);

        if (result != TB710FU_GENI_OK) {
            TB710FU_LOG("touch: SE4 identity failed (%d): falling back to GPIO SPI\n", result);
            gUseGpioSpi = true;
            return true;
        }
    }
    TB710FU_LOG("touch: SE4 geni-fw=0x%08x proto=%u qup-hw=0x%08x fifo=%u/%u status=0x%08x if_disable=0x%08x\n",
                gGeni.info.fw_revision, gGeni.info.protocol, gGeni.info.qup_hw_version,
                gGeni.info.tx_fifo_depth, gGeni.info.fifo_width_bits, gGeni.info.geni_status,
                gGeni.info.if_disable);
    if (gGeni.info.fifo_disabled) {
        TB710FU_LOG("touch: SE4 FIFO disabled by hardware; selecting GPIO bit-bang SPI\n");
        gUseGpioSpi = true;
    }
    return true;
}

bool touch_engine(void)
{
    if (gUseGpioSpi) {
        touch_setup_pins_gpio();
        return true;
    }
    touch_setup_pins_geni();
    int result = tb710fu_geni_init(&gGeni);

    if (result != TB710FU_GENI_OK) {
        TB710FU_LOG("touch: GENI init failed (%d) state=%s; falling back to GPIO SPI\n",
                    result, tb710fu_geni_state_name(gGeni.state));
        touch_setup_pins_gpio();
        return true;
    }
    /* Start in SPI mode 0 (CPOL=0, CPHA=0) as NT36532 DTS declares; touch_start()
     * also retries mode 3 and GPIO bit-bang SPI if identification does not answer. */
    result = tb710fu_geni_setup(&gGeni, 0u, TB710FU_TS_CS);
    if (result != TB710FU_GENI_OK) {
        TB710FU_LOG("touch: GENI setup failed (%d); falling back to GPIO SPI\n", result);
        touch_setup_pins_gpio();
        return true;
    }
    /* The SE parent is the 19.2 MHz TCXO: 9.6 MHz divides it by two exactly,
     * and unlike GPLL0 it is guaranteed on for a QUP the firmware handed over. */
    result = tb710fu_geni_set_clock(&gGeni, TB710FU_TOUCH_SPI_HZ, 19200000u, 0u);
    if (result != TB710FU_GENI_OK) {
        TB710FU_LOG("touch: clock programming failed (%d); falling back to GPIO SPI\n", result);
        touch_setup_pins_gpio();
        return true;
    }
    TB710FU_LOG("touch: engine idle, spi=%u Hz\n", gGeni.cur_speed_hz);
    return true;
}

void pointer_submit(int down, uint16_t x, uint16_t y)
{
    uint8_t report[TB710FU_HID_POINTER_BYTES];
    unsigned length;

    if (!gPointerReport || !gPointerVtableReady || !gPointerDevice) return;
    length = tb710fu_hid_pointer_report(down, x, y, report, sizeof(report));
    if (length == 0u) return;
    if (gPointerReportSent && memcmp(report, gLastPointer, length) == 0) return;
    if (submit_report(gPointerDevice, gBuf->pointerVtable, gPointerReport, report, length) !=
        kIOReturnSuccess) {
        return;
    }
    memcpy(gLastPointer, report, length);
    gPointerReportSent = true;
    __atomic_add_fetch(&gPointerReports, 1u, __ATOMIC_RELAXED);
}

void pen_submit(int in_range, int tip, int barrel1, int barrel2,
                uint16_t x, uint16_t y, uint16_t pressure,
                int8_t tilt_x, int8_t tilt_y)
{
    uint8_t report[TB710FU_HID_PEN_BYTES];
    unsigned length;

    if (!gPenReport || !gPenVtableReady || !gPenDevice) return;
    length = tb710fu_hid_pen_report(in_range, tip, barrel1, barrel2,
                                    x, y, pressure, tilt_x, tilt_y,
                                    report, sizeof(report));
    if (length == 0u) return;
    if (gPenReportSent && memcmp(report, gLastPen, length) == 0) return;
    if (submit_report(gPenDevice, gBuf->penVtable, gPenReport, report, length) !=
        kIOReturnSuccess) {
        return;
    }
    memcpy(gLastPen, report, length);
    gPenReportSent = true;
    if (in_range) __atomic_add_fetch(&gPenFrames, 1u, __ATOMIC_RELAXED);
}

void pogo_mouse_submit(uint8_t buttons, int8_t dx, int8_t dy, int8_t wheel)
{
    uint8_t report[TB710FU_HID_POGO_MOUSE_BYTES];
    if (!gPogoMouseReport || !gPogoMouseVtableReady || !gPogoMouseDevice) return;
    if (tb710fu_hid_pogo_mouse_report(buttons, dx, dy, wheel, report, sizeof(report)) == 0u) return;
    (void)submit_report(gPogoMouseDevice, gBuf->pogoMouseVtable, gPogoMouseReport, report, sizeof(report));
}

IOLock *gKeyboardLock = nullptr;

void pogo_keyboard_submit(const uint8_t report[8])
{
    if (!gKeyboardDevice || !gKeyboardVtableReady || !gKeyboardReport || !report) return;
    IOLock *lock = __atomic_load_n(&gKeyboardLock, __ATOMIC_ACQUIRE);
    if (!lock) {
        IOLock *fresh = IOLockAlloc();
        if (fresh) {
            IOLock *expected = nullptr;
            if (__atomic_compare_exchange_n(&gKeyboardLock, &expected, fresh, false,
                                            __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
                lock = fresh;
            } else {
                IOLockFree(fresh);
                lock = expected;
            }
        }
    }
    if (lock) IOLockLock(lock);
    (void)submit_report(gKeyboardDevice, gBuf->keyboardVtable, gKeyboardReport, report, 8u);
    if (lock) IOLockUnlock(lock);
}

extern "C" unsigned native_legacy_vblank_hz(void) __attribute__((weak_import));

uint8_t gPrevTouchIds[TB710FU_HID_TOUCH_MAX_CONTACTS];
uint16_t gPrevTouchX[TB710FU_HID_TOUCH_MAX_CONTACTS];
uint16_t gPrevTouchY[TB710FU_HID_TOUCH_MAX_CONTACTS];
unsigned gPrevTouchCount = 0u;
TbTouchPacing gTouchPacing = {};
TbTouchPacing gPointerPacing = {};

inline uint64_t dynamic_touch_pace_ticks(void)
{
    unsigned hz = native_legacy_vblank_hz ? native_legacy_vblank_hz() : 0u;
    if (hz < 30u || hz > 480u) hz = 120u;
    uint64_t ticks = 0u;
    nanoseconds_to_absolutetime(1000000000ull / hz, &ticks);
    return ticks;
}

inline uint16_t norm_touch_coord(int32_t value, uint32_t logicalMax)
{
    if (value <= 0) return 0u;
    if ((uint32_t)value >= logicalMax) return TB710FU_HID_TOUCH_NORM_MAX;
    return (uint16_t)(((uint64_t)(uint32_t)value * TB710FU_HID_TOUCH_NORM_MAX) / logicalMax);
}

void touch_submit(const struct tb710fu_track_point *points, int count)
{
    struct tb710fu_hid_contact contacts[TB710FU_HID_TOUCH_MAX_CONTACTS];
    uint8_t report[TB710FU_HID_TOUCH_BYTES];
    uint8_t nextIds[TB710FU_HID_TOUCH_MAX_CONTACTS];
    uint16_t nextX[TB710FU_HID_TOUCH_MAX_CONTACTS];
    uint16_t nextY[TB710FU_HID_TOUCH_MAX_CONTACTS];
    unsigned slot = 0u;
    unsigned downCount = 0u;
    unsigned length;

    if (!gTouchReport || !gTouchVtableReady || !gTouchDevice) return;
    memset(contacts, 0, sizeof(contacts));

    for (int i = 0; i < count && slot < TB710FU_HID_TOUCH_MAX_CONTACTS; ++i) {
        const uint8_t id = (uint8_t)(points[i].id & 0xFFu);
        const uint16_t nx = norm_touch_coord(points[i].x, TB710FU_HID_TOUCH_LOGICAL_X);
        const uint16_t ny = norm_touch_coord(points[i].y, TB710FU_HID_TOUCH_LOGICAL_Y);
        contacts[slot].id = id;
        contacts[slot].active = 1;
        contacts[slot].x = nx;
        contacts[slot].y = ny;
        nextIds[slot] = id;
        nextX[slot] = nx;
        nextY[slot] = ny;
        ++slot;
    }
    downCount = slot;

    /* Emit explicit tip-up (Tip=0, TouchValid=1) for every previously active
     * contact ID that vanished in this frame, matching NativeHidInput.cpp. */
    for (unsigned j = 0u; j < gPrevTouchCount && slot < TB710FU_HID_TOUCH_MAX_CONTACTS; ++j) {
        const uint8_t prevId = gPrevTouchIds[j];
        bool stillDown = false;
        for (unsigned i = 0u; i < downCount; ++i) {
            if (nextIds[i] == prevId) {
                stillDown = true;
                break;
            }
        }
        if (!stillDown) {
            contacts[slot].id = prevId;
            contacts[slot].active = 0;
            contacts[slot].x = gPrevTouchX[j];
            contacts[slot].y = gPrevTouchY[j];
            ++slot;
        }
    }

    /* When no fingers are down and none just lifted, do not flood idle reports. */
    if (slot == 0u && gTouchReportSent) return;

    /* Dynamically pace continuous drag HID reports to the live panel refresh rate
     * (e.g. 60/120/144 Hz) so Catalyst/AppKit does not burn main-thread CPU on
     * redundant sub-frame touch events, while keeping all touch-down/touch-up
     * transitions immediate (zero tap/lift latency). */
    bool topologyChanged = (downCount != gPrevTouchCount) || (slot != downCount);
    if (!topologyChanged) {
        for (unsigned i = 0u; i < downCount; ++i) {
            bool found = false;
            for (unsigned j = 0u; j < gPrevTouchCount; ++j) {
                if (gPrevTouchIds[j] == nextIds[i]) {
                    found = true;
                    break;
                }
            }
            if (!found) {
                topologyChanged = true;
                break;
            }
        }
    }
    const uint64_t submitNow = mach_absolute_time();
    const uint64_t paceTicks = dynamic_touch_pace_ticks();
    if (!topologyChanged && downCount && gTouchReportSent && !gTouchPacing.due(submitNow, paceTicks)) return;

    length = tb710fu_hid_touch_report(contacts, slot, report, sizeof(report));
    if (length == 0u) return;
    if (gTouchReportSent && memcmp(report, gLastTouch, length) == 0) return;
    if (submit_report(gTouchDevice, gBuf->touchVtable, gTouchReport, report, length) != kIOReturnSuccess) {
        const uint32_t failures = __atomic_add_fetch(&gTouchReportFailures, 1u, __ATOMIC_RELAXED);
        if (failures == 1u || failures % 100u == 0u) {
            TB710FU_LOG("touch: report rejected (%u)\n", failures);
        }
        return;
    }
    // Track the contacts accepted by HID so a failed tip-up is retried on the next poll.
    gPrevTouchCount = downCount;
    for (unsigned j = 0u; j < downCount; ++j) {
        gPrevTouchIds[j] = nextIds[j];
        gPrevTouchX[j] = nextX[j];
        gPrevTouchY[j] = nextY[j];
    }
    if (downCount) __atomic_add_fetch(&gTouchActiveReports, 1u, __ATOMIC_RELAXED);
    gTouchPacing.sent(submitNow, paceTicks, topologyChanged);
    memcpy(gLastTouch, report, length);
    gTouchReportSent = true;
}

static volatile uint64_t gTouchLastMach = 0;

extern "C" uint64_t tb710fu_touch_last_mach(void)
{
    return __atomic_load_n(&gTouchLastMach, __ATOMIC_RELAXED);
}

void trackpad_submit(uint8_t buttons, int16_t dx, int16_t dy, int8_t scrollV, int8_t scrollH)
{
    uint8_t report[opd2515_touch::kTrackpadReportLen];
    if (!gTrackpadReport || !gTrackpadVtableReady || !gTrackpadDevice || !gBuf) return;
    opd2515_touch::encodeTrackpadReport((uint8_t)(buttons & 0x07u), dx, dy, scrollV, scrollH, report);
    (void)submit_report(gTrackpadDevice, gBuf->trackpadVtable, gTrackpadReport, report, sizeof(report));
}

void touch_apply_mode_change(uint32_t mode, const char *source)
{
    if (mode < 1u || mode > 4u) mode = opd2515_touch::kModeTouch;
    const uint32_t prev = __atomic_exchange_n(&gTouchActiveMode, mode, __ATOMIC_ACQ_REL);
    const uint32_t seq  = __atomic_add_fetch(&gTouchModeSeq, 1u, __ATOMIC_ACQ_REL);
    if (gBuf) {
        opd2515_touch::resetGestureSession(gBuf->gesture);
        opd2515_kbd::resetKbdTouchSplitContacts(gBuf->kbdSplit);
    }
    trackpad_submit(0u, 0, 0, 0, 0);
    kbd_enqueue_event(4u, (uint8_t)(mode & 0xffu), 0u);
    if (prev != mode) {
        TB710FU_LOG("touch: mode %u -> %u via %s seq=%u\n", prev, mode, source ? source : "?", seq);
    }
}

void apply_gesture_output(const opd2515_touch::GestureOutput &go)
{
    if (go.emitTrackpad) {
        trackpad_submit(go.buttons, go.relX, go.relY, go.scrollV, go.scrollH);
    }
    switch (go.keyAction) {
        case opd2515_touch::kGestKeyMissionControl:
            kbd_enqueue_tap(0x01u, 0x52u); /* Ctrl + Up */
            break;
        case opd2515_touch::kGestKeyAppExpose:
            kbd_enqueue_tap(0x01u, 0x51u); /* Ctrl + Down */
            break;
        case opd2515_touch::kGestKeySpaceLeft:
            kbd_enqueue_tap(0x01u, 0x50u); /* Ctrl + Left */
            break;
        case opd2515_touch::kGestKeySpaceRight:
            kbd_enqueue_tap(0x01u, 0x4fu); /* Ctrl + Right */
            break;
        case opd2515_touch::kGestKeyDockToggle:
            kbd_enqueue_tap(0x0cu, 0x07u); /* Cmd + Opt + D */
            break;
        case opd2515_touch::kGestKeyLookup:
            kbd_enqueue_tap(0x09u, 0x07u); /* Ctrl + Cmd + D */
            break;
        case opd2515_touch::kGestKeyZoomIn:
            kbd_enqueue_tap(0x08u, 0x2eu); /* Cmd + = */
            break;
        case opd2515_touch::kGestKeyZoomOut:
            kbd_enqueue_tap(0x08u, 0x2du); /* Cmd + - */
            break;
        case opd2515_touch::kGestKeyNavBack:
            kbd_enqueue_tap(0x08u, 0x2fu); /* Cmd + [ */
            break;
        case opd2515_touch::kGestKeyNavForward:
            kbd_enqueue_tap(0x08u, 0x30u); /* Cmd + ] */
            break;
        case opd2515_touch::kGestKeyNotifCenter:
        case opd2515_touch::kGestKeyShowDesktop:
        case opd2515_touch::kGestKeyLaunchpad:
        case opd2515_touch::kGestKeyToggleKeyboard:
        case opd2515_touch::kGestKeyControlCenter:
            kbd_enqueue_event(5u, (uint8_t)go.keyAction, 0u);
            break;
        case opd2515_touch::kGestKeySwitchAppNext:
            kbd_enqueue_tap(0x08u, 0x2bu); /* Cmd + Tab */
            break;
        case opd2515_touch::kGestKeySwitchAppPrev:
            kbd_enqueue_tap(0x0au, 0x2bu); /* Shift + Cmd + Tab */
            break;
        case opd2515_touch::kGestKeyScreenshot:
            kbd_enqueue_tap(0x0au, 0x21u); /* Shift + Cmd + 4 */
            break;
        case opd2515_touch::kGestKeyUndo:
            kbd_enqueue_tap(0x08u, 0x1du); /* Cmd + Z */
            break;
        case opd2515_touch::kGestKeyRedo:
            kbd_enqueue_tap(0x0au, 0x1du); /* Shift + Cmd + Z */
            break;
        case opd2515_touch::kGestKeyCopy:
            kbd_enqueue_tap(0x08u, 0x06u); /* Cmd + C */
            break;
        case opd2515_touch::kGestKeyPaste:
            kbd_enqueue_tap(0x08u, 0x19u); /* Cmd + V */
            break;
        case opd2515_touch::kGestKeySmartZoom: {
            if (gBuf && gBuf->gesture.cfg.enableTwoFingerRightClick) {
                kbd_enqueue_tap(0x00u, 0x29u); /* Esc */
            }
            const uint32_t z = __atomic_exchange_n(
                &gTouchSmartZoomed,
                __atomic_load_n(&gTouchSmartZoomed, __ATOMIC_RELAXED) ? 0u : 1u,
                __ATOMIC_ACQ_REL);
            if (z == 0u) {
                kbd_enqueue_tap(0x08u, 0x2eu);
                kbd_enqueue_tap(0x08u, 0x2eu);
            } else {
                kbd_enqueue_tap(0x08u, 0x27u);
            }
            break;
        }
        case opd2515_touch::kGestKeyToggleMode: {
            const uint32_t cur = __atomic_load_n(&gTouchActiveMode, __ATOMIC_ACQUIRE);
            const uint32_t nxt = (cur == opd2515_touch::kModeTrackpad)
                                     ? opd2515_touch::kModeTouch
                                     : opd2515_touch::kModeTrackpad;
            touch_apply_mode_change(nxt, "4f-tap");
            break;
        }
        default:
            break;
    }
}

void kbd_inject_thread_entry(void *, wait_result_t)
{
    while (!gStop) {
        KbdInjectItem item = {};
        bool have = false;
        if (gKbdQueueLock) {
            IOLockLock(gKbdQueueLock);
            while (gKbdQueueTail == gKbdQueueHead && !gStop) {
                IOLockSleep(gKbdQueueLock, &gKbdQueueHead, THREAD_UNINT);
            }
            if (gKbdQueueTail != gKbdQueueHead) {
                item = gKbdQueue[gKbdQueueTail];
                gKbdQueueTail = (gKbdQueueTail + 1u) % kKbdQueueCap;
                have = true;
            }
            IOLockUnlock(gKbdQueueLock);
        }
        if (!have) {
            if (!gStop) IOSleep(4);
            continue;
        }
        if (item.type == 0u) {
            uint8_t down[8] = {item.mods, 0u, (uint8_t)(item.usage & 0xffu), 0u, 0u, 0u, 0u, 0u};
            uint8_t up[8]   = {};
            pogo_keyboard_submit(down);
            IOSleep(12);
            pogo_keyboard_submit(up);
            IOSleep(10);
        } else if (item.type == 6u) {
            uint8_t rep[8] = {item.mods, 0u, item.keys[0], item.keys[1], item.keys[2],
                              item.keys[3], item.keys[4], item.keys[5]};
            __atomic_store_n(&gKbdActiveMods, (uint32_t)item.mods, __ATOMIC_RELEASE);
            __atomic_store_n(&gKbdActiveKeysPacked, opd2515_kbd::packKeys6(item.keys), __ATOMIC_RELEASE);
            pogo_keyboard_submit(rep);
        } else if (item.type == 7u) {
            uint8_t empty[8] = {};
            __atomic_store_n(&gKbdActiveMods, 0u, __ATOMIC_RELEASE);
            __atomic_store_n(&gKbdActiveKeysPacked, 0ULL, __ATOMIC_RELEASE);
            pogo_keyboard_submit(empty);
        } else if (item.type == 4u) {
            const uint32_t seq = __atomic_load_n(&gTouchModeSeq, __ATOMIC_ACQUIRE);
            if (gTouchCtrlDevice) {
                gTouchCtrlDevice->setProperty("Opd2515TouchMode", (unsigned long long)item.mods, 32);
                gTouchCtrlDevice->setProperty("Opd2515TouchModeSeq", (unsigned long long)seq, 32);
            }
            if (gTrackpadDevice) {
                gTrackpadDevice->setProperty("Opd2515TouchMode", (unsigned long long)item.mods, 32);
                gTrackpadDevice->setProperty("Opd2515TouchModeSeq", (unsigned long long)seq, 32);
            }
        } else if (item.type == 5u) {
            const uint32_t aseq = __atomic_add_fetch(&gTouchActionSeq, 1u, __ATOMIC_ACQ_REL);
            if (gTouchCtrlDevice) {
                gTouchCtrlDevice->setProperty("Opd2515GestureAction", (unsigned long long)item.mods, 32);
                gTouchCtrlDevice->setProperty("Opd2515GestureActionSeq", (unsigned long long)aseq, 32);
            }
        }
    }
    thread_terminate(current_thread());
}

void touch_dispatch_frame(const struct tb710fu_track_point *points, int clampedCount)
{
    if (!gBuf) {
        touch_submit(points, clampedCount);
        return;
    }
    const uint32_t cfgSeq = __atomic_load_n(&gTouchCfgSeq, __ATOMIC_ACQUIRE);
    if (cfgSeq != gTouchAppliedCfgSeq) {
        gBuf->gesture.cfg = gBuf->activeCfg;
        gTouchAppliedCfgSeq = cfgSeq;
    }
    const uint32_t mode = __atomic_load_n(&gTouchActiveMode, __ATOMIC_ACQUIRE);
    const uint32_t nowMs = (uint32_t)(now_ns() / 1000000ull);
    int32_t xs[opd2515_touch::kMaxContacts] = {};
    int32_t ys[opd2515_touch::kMaxContacts] = {};
    int32_t ids[opd2515_touch::kMaxContacts] = {};
    int32_t ws[opd2515_touch::kMaxContacts] = {};
    const uint32_t n = (clampedCount > (int)opd2515_touch::kMaxContacts)
                           ? opd2515_touch::kMaxContacts
                           : (clampedCount > 0 ? (uint32_t)clampedCount : 0u);
    for (uint32_t i = 0u; i < n; ++i) {
        xs[i] = points[i].x;
        ys[i] = points[i].y;
        ids[i] = (int32_t)points[i].id;
        ws[i] = points[i].pressure;
    }

    if (mode == opd2515_touch::kModeTrackpad) {
        const opd2515_kbd::KbdDirectRect rect1 = opd2515_kbd::unpackDirectRect(
            __atomic_load_n(&gKbdDirectRectPacked, __ATOMIC_ACQUIRE));
        const opd2515_kbd::KbdDirectRect rect2 = opd2515_kbd::unpackDirectRect(
            __atomic_load_n(&gKbdDirectRect2Packed, __ATOMIC_ACQUIRE));
        const opd2515_kbd::KbdTouchSplitResult split = opd2515_kbd::splitTrackpadTouchesForDirectRects(
            gBuf->kbdSplit, rect1, rect2, n, xs, ys, ids, ws);
        if (split.emitDirectTouch) {
            struct tb710fu_track_point dpts[opd2515_touch::kMaxContacts] = {};
            for (uint32_t i = 0u; i < split.directCount && i < opd2515_touch::kMaxContacts; ++i) {
                dpts[i].id = (uint8_t)(split.directIds[i] & 0xff);
                dpts[i].x = split.directXs[i];
                dpts[i].y = split.directYs[i];
                dpts[i].pressure = split.directWs[i];
            }
            touch_submit(dpts, (int)split.directCount);
        } else if (gPrevTouchCount != 0u) {
            touch_submit(nullptr, 0);
        }
        if (split.emitTrackpadFrame) {
            opd2515_touch::GestureOutput go = opd2515_touch::processGestureFrame(
                gBuf->gesture, mode, split.tpCount, split.tpXs, split.tpYs, split.tpIds, nowMs);
            apply_gesture_output(go);
        }
    } else {
        opd2515_touch::GestureOutput go = opd2515_touch::processGestureFrame(
            gBuf->gesture, mode, n, xs, ys, ids, nowMs);
        if (go.cancelDirectTouch || go.suppressDirectTouch) {
            touch_submit(nullptr, 0);
        } else if (go.edgeDropMask != 0u) {
            struct tb710fu_track_point fpts[opd2515_touch::kMaxContacts] = {};
            int fn = 0;
            for (uint32_t i = 0u; i < n; ++i) {
                const uint32_t sl = (uint32_t)(ids[i] >= 0 ? ids[i] : (int32_t)i) % opd2515_touch::kMaxContacts;
                if ((go.edgeDropMask & (1u << sl)) != 0u) continue;
                fpts[fn++] = points[i];
            }
            touch_submit(fpts, fn);
        } else {
            touch_submit(points, clampedCount);
        }
        apply_gesture_output(go);
    }
}

void touch_loop(void)
{
    unsigned frames = 0u;
    unsigned errors = 0u;
    bool firstContactLogged = false;
    bool firstRawLogged = false;
    bool waitForLift = false;
    uint8_t pointerId = 0u;
    uint16_t pointerX = 0u;
    uint16_t pointerY = 0u;
    uint8_t reportBuf[TB710FU_NVT_POINT_REPORT_BYTES];
    uint64_t warmPollTicks = 0, lastContact = 0;
    uint64_t recoveryCooldownTicks = 0, lastRecoveryMach = 0;
    unsigned watchdogStreak = 0u;
    bool dtwDown = false;
    uint64_t dtwDownNs = 0u;
    uint16_t dtwDownX = 0u, dtwDownY = 0u;
    bool dtwHaveFirst = false;
    uint64_t dtwFirstUpNs = 0u;
    uint16_t dtwFirstX = 0u, dtwFirstY = 0u;
    nanoseconds_to_absolutetime(250000000ull, &warmPollTicks);
    nanoseconds_to_absolutetime(2000000000ull, &recoveryCooldownTicks);

    while (!gStop) {
        if (tb710fu_backlight_is_off()) {
            if (pointerId != 0u) {
                pointer_submit(0, pointerX, pointerY);
                pointerId = 0u;
            }
            if (gPrevTouchCount != 0u) {
                touch_submit(nullptr, 0);
            }
            lastContact = 0;
            if (!__atomic_load_n(&gDtwEnabled, __ATOMIC_RELAXED) ||
                tb710fu_cover_is_closed() == 1) {
                dtwDown = false;
                dtwHaveFirst = false;
                waitForLift = false;
                IOSleep(500);
                continue;
            }
            struct tb710fu_nvt_point dtwPts[TB710FU_NVT_MAX_CONTACTS];
            if (tb710fu_nvt_read(&gChip, gChip.event_buf, reportBuf, sizeof(reportBuf)) !=
                TB710FU_NVT_OK) {
                if (!gUseGpioSpi) (void)tb710fu_geni_recover(&gGeni);
                dtwDown = false;
                dtwHaveFirst = false;
                IOSleep(40);
                continue;
            }
            const int dtwCount = tb710fu_nvt_decode_points(reportBuf, sizeof(reportBuf),
                                                           TB710FU_PANEL_WIDTH, TB710FU_PANEL_HEIGHT,
                                                           dtwPts, TB710FU_NVT_MAX_CONTACTS);
            const uint64_t tNow = now_ns();
            if (dtwCount == 1) {
                if (!dtwDown) {
                    dtwDown = true;
                    dtwDownNs = tNow;
                    dtwDownX = dtwPts[0].x;
                    dtwDownY = dtwPts[0].y;
                } else if (dtwDownNs != 0u) {
                    const uint32_t dx = dtwPts[0].x > dtwDownX ? (dtwPts[0].x - dtwDownX) : (dtwDownX - dtwPts[0].x);
                    const uint32_t dy = dtwPts[0].y > dtwDownY ? (dtwPts[0].y - dtwDownY) : (dtwDownY - dtwPts[0].y);
                    if (dx > 160u || dy > 160u) {
                        dtwDownNs = 0u;
                    }
                }
            } else if (dtwCount > 1) {
                dtwDown = false;
                dtwDownNs = 0u;
                dtwHaveFirst = false;
            } else if (dtwCount == 0) {
                if (dtwDown) {
                    dtwDown = false;
                    if (dtwDownNs != 0u && tNow >= dtwDownNs && (tNow - dtwDownNs) <= 280000000ull) {
                        bool secondMatch = false;
                        if (dtwHaveFirst && tNow >= dtwFirstUpNs && (tNow - dtwFirstUpNs) <= 450000000ull) {
                            const uint32_t dx = dtwDownX > dtwFirstX ? (dtwDownX - dtwFirstX) : (dtwFirstX - dtwDownX);
                            const uint32_t dy = dtwDownY > dtwFirstY ? (dtwDownY - dtwFirstY) : (dtwFirstY - dtwDownY);
                            if (dx <= 240u && dy <= 240u) {
                                secondMatch = true;
                            }
                        }
                        if (secondMatch) {
                            dtwHaveFirst = false;
                            waitForLift = true;
                            const uint32_t wakes = __atomic_add_fetch(&gDtwWakes, 1u, __ATOMIC_RELAXED);
                            (void)tb710fu_backlight_power(true);
                            if (IOPMrootDomain *root = ::IOService::getPMRootDomain()) {
                                root->requestUserActive(gKeysDevice, "DoubleTap");
                            }
                            TB710FU_LOG("touch: double-tap wake at (%u,%u) wakes=%u\n",
                                        (unsigned)dtwDownX, (unsigned)dtwDownY, wakes);
                        } else {
                            dtwHaveFirst = true;
                            dtwFirstUpNs = tNow;
                            dtwFirstX = dtwDownX;
                            dtwFirstY = dtwDownY;
                        }
                    } else {
                        dtwHaveFirst = false;
                    }
                } else if (dtwHaveFirst && tNow >= dtwFirstUpNs && (tNow - dtwFirstUpNs) > 450000000ull) {
                    dtwHaveFirst = false;
                }
            }
            IOSleep((dtwDown || dtwHaveFirst) ? 20 : 45);
            continue;
        }
        dtwDown = false;
        dtwHaveFirst = false;
        struct tb710fu_nvt_point rawPoints[TB710FU_NVT_MAX_CONTACTS];
        struct tb710fu_track_point points[TB710FU_TRACK_SLOTS];
        int count;
        int i;

        if (tb710fu_nvt_read(&gChip, gChip.event_buf, reportBuf, sizeof(reportBuf)) !=
            TB710FU_NVT_OK) {
            errors++;
            __atomic_store_n(&gTouchErrors, errors, __ATOMIC_RELAXED);
            if (errors == 1u || (errors % 100u) == 0u)
                TB710FU_LOG("touch: point report read failed (%u)\n", errors);
            if (!gUseGpioSpi) (void)tb710fu_geni_recover(&gGeni);
            IOSleep(20);
            continue;
        }
        if (!firstRawLogged) {
            bool allSame = true;
            for (unsigned k = 1u; k < 6u; ++k) {
                if (reportBuf[k] != reportBuf[0]) { allSame = false; break; }
            }
            if (!(allSame && (reportBuf[0] == 0x00u || reportBuf[0] == 0xFFu || reportBuf[0] == 0x77u))) {
                firstRawLogged = true;
                TB710FU_LOG("touch: first non-idle pkt: %02x %02x %02x %02x %02x %02x | %02x %02x %02x %02x %02x %02x\n",
                            reportBuf[0], reportBuf[1], reportBuf[2], reportBuf[3], reportBuf[4], reportBuf[5],
                            reportBuf[6], reportBuf[7], reportBuf[8], reportBuf[9], reportBuf[10], reportBuf[11]);
            }
        }
        count = tb710fu_nvt_decode_points(reportBuf, sizeof(reportBuf),
                                          TB710FU_PANEL_WIDTH, TB710FU_PANEL_HEIGHT,
                                          rawPoints, TB710FU_NVT_MAX_CONTACTS);
        if (count == TB710FU_NVT_ERR_FRAME) {
            if (reportBuf[0] == 0x77u) {
                IOSleep(10);
                continue;
            }
            errors++;
            watchdogStreak++;
            __atomic_store_n(&gTouchErrors, errors, __ATOMIC_RELAXED);
            if (errors == 1u || (errors % 100u) == 0u)
                TB710FU_LOG("touch: controller recovery/watchdog report (%u) byte0=0x%02x\n",
                            errors, reportBuf[0]);
            if (watchdogStreak >= 10u && gTouchFw && gTouchFwBytes > 0u) {
                const uint64_t now = mach_absolute_time();
                if (lastRecoveryMach == 0u || now < lastRecoveryMach ||
                    (now - lastRecoveryMach) >= recoveryCooldownTicks) {
                    lastRecoveryMach = now;
                    watchdogStreak = 0u;
                    if (pointerId != 0u) {
                        pointer_submit(0, pointerX, pointerY);
                        pointerId = 0u;
                    }
                    if (gPrevTouchCount != 0u) {
                        touch_submit(nullptr, 0);
                    }
                    waitForLift = false;
                    struct tb710fu_nvt_dl_diag diag{};
                    const int dlRc = tb710fu_nvt_download_firmware(&gChip, gTouchFw, gTouchFwBytes, &diag);
                    struct tb710fu_nvt_fw_info fwInfo{};
                    const uint32_t altBuf = (gChip.event_buf == TB710FU_NVT_EVENT_BUF_E)
                                                ? TB710FU_NVT_EVENT_BUF
                                                : TB710FU_NVT_EVENT_BUF_E;
                    bool ok = (dlRc == TB710FU_NVT_OK) &&
                              (tb710fu_nvt_read_fw_info(&gChip, gChip.event_buf, &fwInfo) == TB710FU_NVT_OK);
                    if (!ok && dlRc == TB710FU_NVT_OK &&
                        tb710fu_nvt_read_fw_info(&gChip, altBuf, &fwInfo) == TB710FU_NVT_OK) {
                        gChip.event_buf = altBuf;
                        ok = true;
                    }
                    if (ok) {
                        __atomic_store_n(&gTouchFwVer, (uint32_t)fwInfo.fw_ver, __ATOMIC_RELAXED);
                        const int penEn = __atomic_load_n(&gPenEnabled, __ATOMIC_ACQUIRE) ? 1 : 0;
                        const int penRc = tb710fu_nvt_set_pen_support(&gChip, penEn);
                        __atomic_store_n(&gPenLastCmdRc, penRc, __ATOMIC_RELEASE);
                    }
                    TB710FU_LOG("touch: watchdog fw reload rc=%d ok=%d fw=0x%02x buf=0x%06x rst=%02x %02x\n",
                                dlRc, ok ? 1 : 0, ok ? fwInfo.fw_ver : 0u, gChip.event_buf,
                                diag.reset_state[0], diag.reset_state[1]);
                    continue;
                }
            }
            IOSleep(16);
            continue;
        }
        if (count < 0) continue;
        watchdogStreak = 0u;

        if (__atomic_exchange_n(&gPenDirty, 0u, __ATOMIC_ACQ_REL)) {
            const int penEn = __atomic_load_n(&gPenEnabled, __ATOMIC_ACQUIRE) ? 1 : 0;
            const int penRc = tb710fu_nvt_set_pen_support(&gChip, penEn);
            __atomic_store_n(&gPenLastCmdRc, penRc, __ATOMIC_RELEASE);
            TB710FU_LOG("touch: pen support %s rc=%d\n", penEn ? "on" : "off", penRc);
            if (!penEn && gPenActive) {
                pen_submit(0, 0, 0, 0, 0u, 0u, 0u, 0, 0);
                gPenActive = false;
            }
        }

        /* Do not wake on touch while the panel is off; only the Power button wakes. */
        if (tb710fu_backlight_is_off()) {
            IOSleep(100);
            continue;
        }
        if (__atomic_load_n(&gPenEnabled, __ATOMIC_ACQUIRE)) {
            struct tb710fu_nvt_pen pen{};
            if (tb710fu_nvt_decode_pen(reportBuf, sizeof(reportBuf), &pen) == 1) {
                pen_submit(1, pen.pressure > 0u, pen.btn1, pen.btn2,
                           pen.x, pen.y, pen.pressure, pen.tilt_x, pen.tilt_y);
                gPenActive = true;
            } else if (gPenActive) {
                pen_submit(0, 0, 0, 0, 0u, 0u, 0u, 0, 0);
                gPenActive = false;
            }
        }
        if (count > 0) {
            const uint64_t contactTime = mach_absolute_time();
            __atomic_store_n(&gTouchLastMach, contactTime, __ATOMIC_RELAXED);
            if (!gPrevTouchCount) tb710fu_interaction_started(contactTime);
            __atomic_add_fetch(&gTouchContacts, 1u, __ATOMIC_RELAXED);
            __atomic_store_n(&gTouchLastX, (uint32_t)rawPoints[0].x, __ATOMIC_RELAXED);
            __atomic_store_n(&gTouchLastY, (uint32_t)rawPoints[0].y, __ATOMIC_RELAXED);
            if (!firstContactLogged) {
                firstContactLogged = true;
                TB710FU_LOG("touch: first contact count=%d id=%u x=%u y=%u\n",
                            count, (unsigned)rawPoints[0].id,
                            (unsigned)rawPoints[0].x, (unsigned)rawPoints[0].y);
            }
        }

        const int clampedCount = count > (int)TB710FU_TRACK_SLOTS ? (int)TB710FU_TRACK_SLOTS : count;
        for (i = 0; i < clampedCount; ++i) {
            points[i].id = rawPoints[i].id;
            points[i].x = (int32_t)rawPoints[i].x;
            points[i].y = (int32_t)rawPoints[i].y;
            points[i].pressure = 1;
        }
        touch_dispatch_frame(points, clampedCount);

        /* Keep mouse button sequencing independent of native multitouch.
         * Lifting one finger must not suppress the others or the final up. */
        if (waitForLift) {
            waitForLift = clampedCount != 0;
        } else if (pointerId != 0u) {
            int slot = -1;
            for (i = 0; i < clampedCount; ++i) {
                if (rawPoints[i].id == pointerId) {
                    slot = i;
                    break;
                }
            }
            if (slot < 0) {
                pointer_submit(0, pointerX, pointerY);
                pointerId = 0u;
                waitForLift = (clampedCount != 0);
            } else {
                const uint16_t px = (uint16_t)(((uint32_t)rawPoints[slot].x * TB710FU_HID_POINTER_MAX) /
                                               TB710FU_HID_TOUCH_LOGICAL_X);
                const uint16_t py = (uint16_t)(((uint32_t)rawPoints[slot].y * TB710FU_HID_POINTER_MAX) /
                                               TB710FU_HID_TOUCH_LOGICAL_Y);
                if (px != pointerX || py != pointerY) {
                    const uint64_t pNow = mach_absolute_time();
                    const uint64_t pPace = dynamic_touch_pace_ticks();
                    if (gPointerPacing.due(pNow, pPace)) {
                        pointerX = px;
                        pointerY = py;
                        pointer_submit(1, pointerX, pointerY);
                        gPointerPacing.sent(pNow, pPace, false);
                    }
                }
            }
        } else if (clampedCount > 0 && gPointerDevice && gPointerVtableReady && gPointerReport) {
            const uint16_t px = (uint16_t)(((uint32_t)rawPoints[0].x * TB710FU_HID_POINTER_MAX) /
                                           TB710FU_HID_TOUCH_LOGICAL_X);
            const uint16_t py = (uint16_t)(((uint32_t)rawPoints[0].y * TB710FU_HID_POINTER_MAX) /
                                           TB710FU_HID_TOUCH_LOGICAL_Y);
            pointerX = px;
            pointerY = py;
            /* Place cursor first, then assert button 1 after 1 ms so WindowServer
             * keeps move and click distinct. */
            pointer_submit(0, pointerX, pointerY);
            IOSleep(1);
            pointer_submit(1, pointerX, pointerY);
            gPointerPacing.sent(mach_absolute_time(), dynamic_touch_pace_ticks(), true);
            pointerId = rawPoints[0].id;
        }

        frames++;
        __atomic_store_n(&gTouchFrames, frames, __ATOMIC_RELAXED);
        if (gOptions.frame_limit && frames >= (unsigned)gOptions.frame_limit) {
            TB710FU_LOG("touch: frame limit %u reached, stopping the loop\n", frames);
            break;
        }
        if (gOptions.verbose && (frames <= 3u || (frames % 250u) == 0u)) {
            TB710FU_LOG("touch: frame %u contacts=%d hdr=%02x %02x %02x %02x %02x %02x\n",
                        frames, count, reportBuf[0], reportBuf[1], reportBuf[2],
                        reportBuf[3], reportBuf[4], reportBuf[5]);
        }
        const uint64_t now = mach_absolute_time();
        if (count > 0) {
            lastContact = now;
            IOSleep(2);
        } else {
            // A following tap can arrive before the next display frame. Return to the
            // ordinary idle poll after the gesture burst ends.
            IOSleep(lastContact && now - lastContact < warmPollTicks ? 8 : 16);
        }
    }
    TB710FU_LOG("touch: loop ended\n");
    thread_terminate(current_thread());
}

void touch_start(void)
{
    gNvtBus.xfer = nvt_bus_xfer;
    gNvtBus.delay_ms = [](void *, unsigned ms) { IOSleep(ms); };
    gNvtBus.ctx = nullptr;
    if (tb710fu_nvt_chip_init(&gChip, &gNvtBus, gBuf->scratch, sizeof(gBuf->scratch), gBuf->rx, sizeof(gBuf->rx)) !=
        TB710FU_NVT_OK) {
        TB710FU_LOG("touch: chip context rejected\n");
        return;
    }
    unsigned activeMode = 0u;
    bool identified = (tb710fu_nvt_identify(&gChip, 0) == TB710FU_NVT_OK);
    if (!identified && !gUseGpioSpi) {
        TB710FU_LOG("touch: geni mode 0 id mismatch (%02x %02x %02x %02x %02x %02x), retrying mode 3\n",
                    gChip.id[0], gChip.id[1], gChip.id[2], gChip.id[3], gChip.id[4], gChip.id[5]);
        activeMode = TB710FU_SPI_MODE_CPOL | TB710FU_SPI_MODE_CPHA;
        (void)tb710fu_geni_setup(&gGeni, activeMode, TB710FU_TS_CS);
        identified = (tb710fu_nvt_identify(&gChip, 0) == TB710FU_NVT_OK);
    }
    if (!identified && !gUseGpioSpi) {
        TB710FU_LOG("touch: geni mode 3 id mismatch (%02x %02x %02x %02x %02x %02x), trying GPIO SPI mode 0\n",
                    gChip.id[0], gChip.id[1], gChip.id[2], gChip.id[3], gChip.id[4], gChip.id[5]);
        activeMode = 0u;
        touch_setup_pins_gpio();
        identified = (tb710fu_nvt_identify(&gChip, 0) == TB710FU_NVT_OK);
    }
    if (!identified) {
        TB710FU_LOG("touch: app-mode id mismatch (%02x %02x %02x %02x %02x %02x), trying bootloader-style identify\n",
                    gChip.id[0], gChip.id[1], gChip.id[2], gChip.id[3], gChip.id[4], gChip.id[5]);
        identified = (tb710fu_nvt_identify(&gChip, 1) == TB710FU_NVT_OK);
    }
    if (!identified) {
        TB710FU_LOG("touch: NT36532 did not answer at 0x%06x via %s (id %02x %02x %02x %02x %02x %02x)\n",
                    TB710FU_NVT_CHIP_VER_TRIM, gUseGpioSpi ? "gpio" : "geni",
                    gChip.id[0], gChip.id[1], gChip.id[2], gChip.id[3],
                    gChip.id[4], gChip.id[5]);
        return;
    }
    __atomic_store_n(&gTouchSpiMode, (gUseGpioSpi ? 10u : 0u) + (activeMode ? 3u : 0u), __ATOMIC_RELAXED);
    TB710FU_LOG("touch: NT36532 via %s mode=%u id %02x %02x %02x %02x %02x %02x buffer=0x%06x\n",
                gUseGpioSpi ? "gpio" : "geni", activeMode ? 3u : 0u,
                gChip.id[0], gChip.id[1], gChip.id[2], gChip.id[3],
                gChip.id[4], gChip.id[5], gChip.event_buf);
    {
        struct tb710fu_nvt_fw_info fwInfo{};
        const uint32_t altBuf = (gChip.event_buf == TB710FU_NVT_EVENT_BUF_E)
                                    ? TB710FU_NVT_EVENT_BUF
                                    : TB710FU_NVT_EVENT_BUF_E;
        bool running = (tb710fu_nvt_read_fw_info(&gChip, gChip.event_buf, &fwInfo) == TB710FU_NVT_OK);
        if (!running && tb710fu_nvt_read_fw_info(&gChip, altBuf, &fwInfo) == TB710FU_NVT_OK) {
            gChip.event_buf = altBuf;
            running = true;
        }
        if (!running && gTouchFw && gTouchFwBytes > 0u) {
            struct tb710fu_nvt_dl_diag diag{};
            const int dlRc = tb710fu_nvt_download_firmware(&gChip, gTouchFw, gTouchFwBytes, &diag);
            TB710FU_LOG("touch: fw download rc=%d attempt=%u stage=%u parts=%u casc2=%d buf=0x%06x "
                        "rst=%02x %02x crc_flags=0x%02x ilm=%08x/%08x dlm=%08x/%08x\n",
                        dlRc, diag.attempt, diag.stage, diag.partitions, diag.cascade_2nd_header,
                        diag.event_buf, diag.reset_state[0], diag.reset_state[1], diag.crc_flags,
                        diag.g_ilm_crc, diag.r_ilm_crc, diag.g_dlm_crc, diag.r_dlm_crc);
            if (dlRc == TB710FU_NVT_OK) {
                running = (tb710fu_nvt_read_fw_info(&gChip, gChip.event_buf, &fwInfo) == TB710FU_NVT_OK);
                if (!running && tb710fu_nvt_read_fw_info(&gChip, altBuf, &fwInfo) == TB710FU_NVT_OK) {
                    gChip.event_buf = altBuf;
                    running = true;
                }
            }
        } else if (!running) {
            TB710FU_LOG("touch: controller has no running firmware and addon image absent (rc=%d)\n",
                        gTouchFwAddonRc);
        }
        if (running) {
            __atomic_store_n(&gTouchFwVer, (uint32_t)fwInfo.fw_ver, __ATOMIC_RELAXED);
            TB710FU_LOG("touch: fw active buf=0x%06x ver=0x%02x/0x%02x grid=%ux%u abs=%ux%u pid=0x%04x proto=0x%02x type=0x%02x\n",
                        gChip.event_buf, fwInfo.fw_ver, fwInfo.fw_ver_bar,
                        fwInfo.x_num, fwInfo.y_num, fwInfo.abs_x_max, fwInfo.abs_y_max,
                        fwInfo.pid, fwInfo.proto, fwInfo.fw_type);
            const int penEn = __atomic_load_n(&gPenEnabled, __ATOMIC_ACQUIRE) ? 1 : 0;
            const int penRc = tb710fu_nvt_set_pen_support(&gChip, penEn);
            __atomic_store_n(&gPenLastCmdRc, penRc, __ATOMIC_RELEASE);
            TB710FU_LOG("touch: pen support %s rc=%d\n", penEn ? "on" : "off", penRc);
        } else {
            uint8_t p1[8] = {}, p2[8] = {};
            const int r1 = tb710fu_nvt_read(&gChip, TB710FU_NVT_EVENT_BUF_E, p1, sizeof(p1));
            const int r2 = tb710fu_nvt_read(&gChip, TB710FU_NVT_EVENT_BUF, p2, sizeof(p2));
            TB710FU_LOG("touch: fw inactive peek 11c400(rc=%d)=%02x %02x %02x %02x 125800(rc=%d)=%02x %02x %02x %02x\n",
                        r1, p1[0], p1[1], p1[2], p1[3], r2, p2[0], p2[1], p2[2], p2[3]);
        }
    }

    if (!ensure_hid_family()) return;
    gHidResource = wait_for_hid_resource(5000u);
    if (!gHidResource) {
        TB710FU_LOG("touch: IOResources absent\n");
        return;
    }
    gTouchDevice = create_hid_device("TB710FU Touchscreen", 0x0Du, 0x04u, 0x17EFu, 0x0001u,
                                     gBuf->touchVtable, kHidTouch);
    if (!gTouchDevice) return;
    if (!start_hid_device(gTouchDevice, "TB710FU Touchscreen")) {
        gTouchDevice->release();
        gTouchDevice = nullptr;
        return;
    }
    gTouchReport = IOBufferMemoryDescriptor::withCapacity(TB710FU_HID_TOUCH_BYTES,
                                                        kIODirectionNone);
    if (!gTouchReport) {
        TB710FU_LOG("touch: report buffer allocation failed\n");
        return;
    }

    gPenDevice = create_hid_device("TB710FU Stylus", 0x0Du, 0x02u, 0x17EFu, 0x0007u,
                                   gBuf->penVtable, kHidPen);
    if (gPenDevice) {
        if (start_hid_device(gPenDevice, "TB710FU Stylus")) {
            gPenReport = IOBufferMemoryDescriptor::withCapacity(TB710FU_HID_PEN_BYTES, kIODirectionNone);
            memset(gLastPen, 0, sizeof(gLastPen));
            gPenReportSent = false;
            gPenActive = false;
            TB710FU_LOG("touch: stylus HID device ready (%p)\n", (void *)gPenDevice);
        } else {
            gPenDevice->release();
            gPenDevice = nullptr;
        }
    }

    /* Optional absolute mouse pointer fallback (off by default on macOS 27.3 so
     * native IOHIDEventDriver touchscreen does not show a mouse cursor; pass
     * tb710fu-touch-pointer=1 to re-enable pointer emulation). */
    int enablePointer = 0;
    PE_parse_boot_argn("tb710fu-touch-pointer", &enablePointer, sizeof(enablePointer));
    if (enablePointer != 0) {
        gPointerDevice = create_hid_device("TB710FU Pointer", 0x01u, 0x02u, 0x17EFu, 0x0003u,
                                           gBuf->pointerVtable, kHidPointer);
        if (gPointerDevice) {
            if (start_hid_device(gPointerDevice, "TB710FU Pointer")) {
                gPointerReport = IOBufferMemoryDescriptor::withCapacity(TB710FU_HID_POINTER_BYTES,
                                                                        kIODirectionNone);
                memset(gLastPointer, 0, sizeof(gLastPointer));
                gPointerReportSent = false;
            } else {
                gPointerDevice->release();
                gPointerDevice = nullptr;
            }
        }
    }

    gBuf->activeCfg = opd2515_touch::defaultGestureConfig();
    gBuf->gesture.cfg = gBuf->activeCfg;
    gTouchAppliedCfgSeq = __atomic_load_n(&gTouchCfgSeq, __ATOMIC_ACQUIRE);
    if (!gKbdQueueLock) gKbdQueueLock = IOLockAlloc();

    gTrackpadDevice = create_hid_device("OPD2515 GT9966 VirtualTrackpad", 0x01u, 0x02u, 0x27C6u, 0x9968u,
                                        gBuf->trackpadVtable, kHidTrackpad);
    if (gTrackpadDevice) {
        if (start_hid_device(gTrackpadDevice, "OPD2515 GT9966 VirtualTrackpad")) {
            gTrackpadReport = IOBufferMemoryDescriptor::withCapacity(opd2515_touch::kTrackpadReportLen,
                                                                     kIODirectionNone);
            gTrackpadDevice->setProperty("Opd2515TouchMode", (unsigned long long)gTouchActiveMode, 32);
            gTrackpadDevice->setProperty("Opd2515TouchModeSeq", (unsigned long long)gTouchModeSeq, 32);
            TB710FU_LOG("touch: virtual trackpad HID ready (%p)\n", (void *)gTrackpadDevice);
        } else {
            gTrackpadDevice->release();
            gTrackpadDevice = nullptr;
        }
    }

    gTouchCtrlDevice = create_hid_device("OPD2515 Touch Control", 0xFF00u, 0x01u, 0x27C6u, 0x9969u,
                                         gBuf->touchCtrlVtable, kHidTouchCtrl);
    if (gTouchCtrlDevice) {
        if (start_hid_device(gTouchCtrlDevice, "OPD2515 Touch Control")) {
            gTouchCtrlDevice->setProperty("Opd2515TouchMode", (unsigned long long)gTouchActiveMode, 32);
            gTouchCtrlDevice->setProperty("Opd2515TouchModeSeq", (unsigned long long)gTouchModeSeq, 32);
            gTouchCtrlDevice->setProperty("Opd2515DisplayRotation", 0ULL, 32);
            gTouchCtrlDevice->setProperty("Opd2515GestureAction", 0ULL, 32);
            gTouchCtrlDevice->setProperty("Opd2515GestureActionSeq", 0ULL, 32);
            TB710FU_LOG("touch: control & kbd-inject HID ready (%p)\n", (void *)gTouchCtrlDevice);
        } else {
            gTouchCtrlDevice->release();
            gTouchCtrlDevice = nullptr;
        }
    }

    if (kernel_thread_start(kbd_inject_thread_entry, nullptr, &gKbdInjectThread) == KERN_SUCCESS) {
        thread_deallocate(gKbdInjectThread);
        gKbdInjectThread = nullptr;
    }

    tb710fu_nvt_core_reset(&gBuf->core);
    tb710fu_tracker_init(&gTracker, (int32_t)TB710FU_HID_TOUCH_LOGICAL_X,
                         (int32_t)TB710FU_HID_TOUCH_LOGICAL_Y);
    memset(gLastTouch, 0, sizeof(gLastTouch));
    gPrevTouchCount = 0u;
    gTouchReportSent = false;
    /* One empty report so the system knows the digitizer is live before the
     * first finger arrives. */
    touch_submit(nullptr, 0);

    if (kernel_thread_start(touch_thread_entry, nullptr, &gTouchThread) != KERN_SUCCESS) {
        TB710FU_LOG("touch: frame thread did not start\n");
        return;
    }
    /* Drop the creation reference; the running thread holds its own and ends
     * itself with thread_terminate(). */
    thread_deallocate(gTouchThread);
    gTouchThread = nullptr;
    __atomic_store_n(&gTouchReady, 1u, __ATOMIC_RELEASE);
    TB710FU_LOG("touch: point-report thread running (pointer=%u)\n",
                gPointerDevice ? 1u : 0u);
}

/* ---- key path ---- */

// TB710FU Ubuntu DT: PMK8550 PON 0x13 bit 7. PDC pin 1 / INTID 513
// is shared by the PMIC arbiter. Do not consume or clear other APIDs.
// Only the boot CPU runs in the wait. Use the bounded SPMI observer
// already mapped for keys. No sleeping, logging or HID calls in this path.
Tb710fuWakeFilter gWakeFilter;
uint32_t gKeyResume;
uint32_t gWakeByPower;
uint32_t gWakeByCover;
bool gStandbyCoverClosed;
uint32_t gStandbyCoverOpenCnt;

void prepareStandby()
{
    gWakeFilter = {};
    __atomic_store_n(&gWakeByPower, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gWakeByCover, 0u, __ATOMIC_RELEASE);
    gStandbyCoverOpenCnt = 0u;
    gStandbyCoverClosed = (gCoverPin.va != 0u) &&
                          ((tb710fu_mmio_read32((const void *)gCoverPin.va, 4u) & 1u) == 0u);
}

int checkStandbyPower(uint32_t intid)
{
    if (intid != 27u) return 0; // ArmCpu virtual timer PPI
    if (gStandbyCoverClosed && gCoverPin.va != 0u) {
        if ((tb710fu_mmio_read32((const void *)gCoverPin.va, 4u) & 1u) != 0u) {
            if (++gStandbyCoverOpenCnt >= 2u) {
                __atomic_store_n(&gWakeByCover, 1u, __ATOMIC_RELEASE);
                return 1;
            }
        } else {
            gStandbyCoverOpenCnt = 0u;
        }
    }
    uint8_t value = 0;
    const int rc = tb710fu_spmi_read8(&gSpmi, gKeys.pon_apid, TB710FU_PON_RT_STS, &value);
    if (!gWakeFilter.sample(rc == 0, (value & TB710FU_PON_GEN3_KPDPWR) != 0)) return 0;
    __atomic_store_n(&gWakeByPower, 1u, __ATOMIC_RELEASE);
    return 1;
}

void restoreStandby()
{
    // Consumed by the normal poller before it can submit another HID report.
    __atomic_store_n(&gKeyResume, 1u, __ATOMIC_RELEASE);
}

const armcpu_sleep_board gStandbyBoard = {
    prepareStandby, checkStandbyPower, restoreStandby, nullptr, 0, nullptr, 0
};

IOReturn standbyNotice(void *, void *, natural_t message, ::IOService *, void *, vm_size_t)
{
    auto *root = ::IOService::getPMRootDomain();
    const bool power = __atomic_load_n(&gWakeByPower, __ATOMIC_ACQUIRE);
    const bool cover = __atomic_load_n(&gWakeByCover, __ATOMIC_ACQUIRE);
    if (message == kIOMessageSystemWillSleep) {
        (void)tb710fu_backlight_power(false);
        if (tb710fu_cdc_sleep_suspend) tb710fu_cdc_sleep_suspend();
        TB710FU_LOG("standby: system will sleep (entries=%u cover=%d)\n",
                    armcpu_sleep_stats.entries,
                    (int)__atomic_load_n(&gCoverClosed, __ATOMIC_RELAXED));
    } else if (message == kIOMessageSystemWillNotSleep) {
        if (tb710fu_cdc_sleep_resume) tb710fu_cdc_sleep_resume();
    } else if (message == kIOMessageSystemWillPowerOn && root) {
        const char *why = cover ? "TB710FU hall cover"
                                : (power ? "TB710FU power key" : "TB710FU standby wake");
        root->claimSystemWakeEvent(root, 1u, why);
    } else if (message == kIOMessageSystemHasPoweredOn) {
        if (tb710fu_cdc_sleep_resume) tb710fu_cdc_sleep_resume();
        const auto &st = armcpu_sleep_stats;
        uint64_t hz = 0;
        __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(hz));
        const uint64_t asleepMs = hz ? ((st.asleep_ticks * 1000ull) / hz) : 0ull;
        TB710FU_LOG("resume entries=%u reason=%u intid=%u power=%u cover=%u ticks=%u asleep_ms=%llu spurious=%u masked=%u cpu_off_failures=%u\n",
                    st.entries, st.last_reason, st.last_intid, power ? 1u : 0u, cover ? 1u : 0u,
                    st.ticks, (unsigned long long)asleepMs, st.spurious, st.masked,
                    st.cpu_off_failures);
        const bool coverClosedNow = (gCoverPin.va != 0u) &&
                                    ((tb710fu_mmio_read32((const void *)gCoverPin.va, 4u) & 1u) == 0u);
        if ((power || cover || st.last_reason == ArmcpuWakeSource) && !coverClosedNow && root) {
            (void)tb710fu_backlight_power(true);
            root->requestUserActive(gKeysDevice, cover ? "HallCover" : "PowerButton");
        }
    }
    return kIOReturnSuccess;
}

int32_t gStandbyFail = 0;

void registerStandby()
{
    unsigned enable = 1;
    (void)PE_parse_boot_argn("platform-sleep", &enable, sizeof(enable));
    if (enable == 0) {
        __atomic_store_n(&gStandbyFail, 1, __ATOMIC_RELEASE);
        TB710FU_LOG("standby disabled by boot-arg platform-sleep=0\n");
        return;
    }
    if (!gKeys.have_pon) {
        __atomic_store_n(&gStandbyFail, 2, __ATOMIC_RELEASE);
        TB710FU_LOG("standby unavailable (no PON), retaining sleep-disabled\n");
        return;
    }
    uint8_t sample = 0;
    const int spmiRc = tb710fu_spmi_read8(&gSpmi, gKeys.pon_apid, TB710FU_PON_RT_STS, &sample);
    if (spmiRc != 0) {
        __atomic_store_n(&gStandbyFail, 3, __ATOMIC_RELEASE);
        TB710FU_LOG("standby unavailable (spmi rc=%d), retaining sleep-disabled\n", spmiRc);
        return;
    }
    ::IOPMrootDomain *root = ::IOService::getPMRootDomain();
    for (unsigned wait = 0; !root && wait < 20u; ++wait) {
        IOSleep(100);
        root = ::IOService::getPMRootDomain();
    }
    if (!root) {
        __atomic_store_n(&gStandbyFail, 4, __ATOMIC_RELEASE);
        TB710FU_LOG("standby unavailable (no PMRootDomain), retaining sleep-disabled\n");
        return;
    }
    const int armRc = armcpu_sleep_register(&gStandbyBoard);
    if (armRc != 0) {
        __atomic_store_n(&gStandbyFail, 5, __ATOMIC_RELEASE);
        TB710FU_LOG("standby unavailable (armcpu rc=%d), retaining sleep-disabled\n", armRc);
        return;
    }
    if (!registerSleepWakeInterest(standbyNotice, nullptr, nullptr)) {
        __atomic_store_n(&gStandbyFail, 6, __ATOMIC_RELEASE);
        TB710FU_LOG("standby unavailable (interest failed), retaining sleep-disabled\n");
        return;
    }
    __atomic_store_n(&gStandbyFail, 0, __ATOMIC_RELEASE);
    __atomic_store_n(&tb710fu_wake_ready, 1u, __ATOMIC_RELEASE);
    TB710FU_LOG("standby ready: PON + Hall cover (platform-sleep=1)\n");
}

void keys_loop(void);

void keys_thread_entry(void *, wait_result_t)
{
    keys_loop();
}

void keys_submit(unsigned keys)
{
    uint8_t report[TB710FU_HID_KEY_BYTES];

    if (!gKeysReport || !gKeysVtableReady || !gKeysDevice) return;
    if (tb710fu_hid_key_report(keys, report, sizeof(report)) == 0u) return;
    if (gKeysReportSent && memcmp(report, gLastKeys, sizeof(gLastKeys)) == 0) return;
    if (submit_report(gKeysDevice, gBuf->keysVtable, gKeysReport, report, sizeof(report)) !=
        kIOReturnSuccess) {
        TB710FU_LOG("keys: report rejected\n");
        return;
    }
    memcpy(gLastKeys, report, sizeof(gLastKeys));
    gKeysReportSent = true;
}

void keys_loop(void)
{
    uint8_t prevStable = 0u;
    uint64_t pwrDownNs = 0u;
    uint64_t pwrSleepDeadlineNs = 0u;
    uint64_t sysSleepDeadlineNs = 0u;
    uint64_t wakePromoteRetryNs = 0u;
    const char *wakePromoteReason = nullptr;
    bool pwrSwallowed = false;
    bool releasingWake = false;
    uint64_t holdUntilNs = 0;

    while (!gStop) {
        uint8_t pressed = 0u;
        const uint64_t now = now_ns();

        if (__atomic_exchange_n(&gKeyResume, 0u, __ATOMIC_ACQ_REL)) {
            if (tb710fu_cdc_sleep_resume) tb710fu_cdc_sleep_resume();
            pwrSleepDeadlineNs = sysSleepDeadlineNs = pwrDownNs = holdUntilNs = 0;
            wakePromoteRetryNs = 0u;
            wakePromoteReason = nullptr;
            prevStable = 0;
            pwrSwallowed = false;
            releasingWake = true;
            tb710fu_key_filter_reset(&gKeyFilter);
            keys_submit(0);
            /* IOPMrootDomain resumes from SLEEP_STATE into DarkWake (0->9) and
             * withholds kIOMessageSystemHasPoweredOn from registerSleepWakeInterest
             * until FullWake. Promote DarkWake->FullWake and light the panel here
             * immediately on a user wake (PON key or Hall cover) so one press wakes. */
            const bool power = __atomic_load_n(&gWakeByPower, __ATOMIC_ACQUIRE) != 0u;
            const bool cover = __atomic_load_n(&gWakeByCover, __ATOMIC_ACQUIRE) != 0u;
            const auto &st = armcpu_sleep_stats;
            const bool coverClosedNow = (gCoverPin.va != 0u) &&
                                        ((tb710fu_mmio_read32((const void *)gCoverPin.va, 4u) & 1u) == 0u);
            if ((power || cover || st.last_reason == ArmcpuWakeSource) && !coverClosedNow) {
                const char *reason = cover ? "HallCover" : "PowerButton";
                TB710FU_LOG("standby: resume wake (%s, reason=%u) -> UserActive + backlight ON\n",
                            reason, st.last_reason);
                if (auto *root = ::IOService::getPMRootDomain()) {
                    root->requestUserActive(gKeysDevice, reason);
                }
                (void)tb710fu_backlight_power(true);
                if (cover) __atomic_add_fetch(&gCoverOpens, 1u, __ATOMIC_RELAXED);
                else __atomic_add_fetch(&gKeyWakes, 1u, __ATOMIC_RELAXED);
                /* Retry requestUserActive once after 200 ms in case IOPMrootDomain
                 * was still finishing SLEEP_STATE->ON_STATE (0->9) on the first call. */
                wakePromoteReason = reason;
                wakePromoteRetryNs = now + 200000000ull;
            }
        }
        if (wakePromoteRetryNs != 0u && now >= wakePromoteRetryNs) {
            wakePromoteRetryNs = 0u;
            const char *reason = wakePromoteReason ? wakePromoteReason : "PowerButton";
            wakePromoteReason = nullptr;
            const bool coverClosedNow = (gCoverPin.va != 0u) &&
                                        ((tb710fu_mmio_read32((const void *)gCoverPin.va, 4u) & 1u) == 0u);
            if (!coverClosedNow) {
                if (auto *root = ::IOService::getPMRootDomain()) {
                    root->requestUserActive(gKeysDevice, reason);
                }
                (void)tb710fu_backlight_power(true);
            }
        }
        if (pwrSleepDeadlineNs != 0u && now >= pwrSleepDeadlineNs) {
            pwrSleepDeadlineNs = 0u;
            if (!tb710fu_backlight_is_off()) {
                const bool noSleep = __atomic_load_n(&gNoSleepEnabled, __ATOMIC_ACQUIRE) != 0;
                TB710FU_LOG("keys: power short-press -> backlight OFF (no_sleep=%u)\n", noSleep ? 1u : 0u);
                if (tb710fu_backlight_power(false)) {
                    __atomic_add_fetch(&gKeySleeps, 1u, __ATOMIC_RELAXED);
                    if (!noSleep && __atomic_load_n(&tb710fu_wake_ready, __ATOMIC_ACQUIRE)) {
                        sysSleepDeadlineNs = now + 1500000000ull;
                    }
                }
            }
        }
        if (sysSleepDeadlineNs != 0u && now >= sysSleepDeadlineNs) {
            sysSleepDeadlineNs = 0u;
            if (tb710fu_backlight_is_off() &&
                !__atomic_load_n(&gNoSleepEnabled, __ATOMIC_ACQUIRE) &&
                __atomic_load_n(&tb710fu_wake_ready, __ATOMIC_ACQUIRE)) {
                if (auto *root = ::IOService::getPMRootDomain()) {
                    TB710FU_LOG("standby: requesting IOPMrootDomain sleep (kIOPMSleepNow)\n");
                    (void)root->receivePowerNotification(kIOPMSleepNow);
                }
            }
        }

        if (tb710fu_keys_sample(&gSpmi, &gKeys, &pressed) == 0) {
            if (releasingWake) {
                releasingWake = (pressed & TB710FU_KEY_SAMPLE_POWER) != 0;
                pressed &= (uint8_t)~TB710FU_KEY_SAMPLE_POWER;
            }
            /* Two identical 10 ms samples cover the 15 ms debounce the board
             * DTS declares. Repeat is left to macOS: the HID event driver
             * generates it while a Consumer usage stays set. */
            (void)tb710fu_key_filter_step(&gKeyFilter, pressed, 0u, 0u);
            const uint8_t cur = gKeyFilter.stable;
            const uint8_t rising = (uint8_t)(cur & ~prevStable);
            const uint8_t falling = (uint8_t)(prevStable & ~cur);

            if (rising & TB710FU_KEY_SAMPLE_VOLUME_UP) {
                __atomic_add_fetch(&gKeyVolUpPresses, 1u, __ATOMIC_RELAXED);
                TB710FU_LOG("keys: vol_up down\n");
            }
            if (rising & TB710FU_KEY_SAMPLE_VOLUME_DOWN) {
                __atomic_add_fetch(&gKeyVolDownPresses, 1u, __ATOMIC_RELAXED);
                TB710FU_LOG("keys: vol_down down\n");
            }
            if (rising & TB710FU_KEY_SAMPLE_POWER) {
                __atomic_add_fetch(&gKeyPowerPresses, 1u, __ATOMIC_RELAXED);
                pwrSleepDeadlineNs = 0u;
                sysSleepDeadlineNs = 0u;
                wakePromoteRetryNs = 0u;
                wakePromoteReason = nullptr;
                if (tb710fu_backlight_is_off()) {
                    pwrSwallowed = true;
                    TB710FU_LOG("keys: power down (asleep) -> wake + backlight ON\n");
                    (void)tb710fu_backlight_power(true);
                    if (auto *root = ::IOService::getPMRootDomain()) {
                        root->requestUserActive(gKeysDevice, "PowerButton");
                    }
                    __atomic_add_fetch(&gKeyWakes, 1u, __ATOMIC_RELAXED);
                } else {
                    pwrSwallowed = false;
                    pwrDownNs = now;
                    // macOS debounces Consumer Power for 350 ms. Keep short
                    // taps visible to loginwindow only when resume is armed and
                    // keep-awake (no_sleep) is not active.
                    if (__atomic_load_n(&tb710fu_wake_ready, __ATOMIC_ACQUIRE) &&
                        !__atomic_load_n(&gNoSleepEnabled, __ATOMIC_ACQUIRE))
                        holdUntilNs = now + 420000000ull;
                    TB710FU_LOG("keys: power down (awake)\n");
                }
            }
            if (falling & TB710FU_KEY_SAMPLE_POWER) {
                const uint64_t heldMs = pwrDownNs ? ((now - pwrDownNs) / 1000000ull) : 0ull;
                TB710FU_LOG("keys: power up held=%llums swallowed=%u bl_off=%u\n",
                            (unsigned long long)heldMs, pwrSwallowed ? 1u : 0u,
                            tb710fu_backlight_is_off() ? 1u : 0u);
                if (!pwrSwallowed && heldMs > 0ull && heldMs < 1500ull && !tb710fu_backlight_is_off()) {
                    /* When no_sleep is enabled, extinguish backlight immediately without
                     * forwarding CONSUMER_POWER to loginwindow (keeps Wi-Fi/SSH/CDC online).
                     * Otherwise give macOS 600 ms to act on CONSUMER_POWER via Display PM. */
                    const bool noSleep = __atomic_load_n(&gNoSleepEnabled, __ATOMIC_ACQUIRE) != 0;
                    pwrSleepDeadlineNs = now + (noSleep ? 50000000ull : 600000000ull);
                }
                pwrSwallowed = false;
                pwrDownNs = 0u;
            }

            uint8_t hidSample = cur;
            if (now < holdUntilNs && !pwrSwallowed) hidSample |= TB710FU_KEY_SAMPLE_POWER;
            if (pwrSwallowed ||
                (__atomic_load_n(&gNoSleepEnabled, __ATOMIC_ACQUIRE) != 0 &&
                 pwrDownNs != 0u && (now - pwrDownNs) < 1500000000ull)) {
                hidSample = (uint8_t)(hidSample & ~TB710FU_KEY_SAMPLE_POWER);
            }
            keys_submit(tb710fu_keys_hid_bits(hidSample));
            prevStable = cur;
        }

        /* Flip-cover Hall sensor (TLMM GPIO66: active-low + pull-up, 60 ms debounce) */
        if (gCoverPin.va != 0) {
            static int32_t sCoverRaw = -1;
            static uint32_t sCoverCount = 0u;
            const int32_t rawClosed = ((rd32(gCoverPin, 0x0004u) & 1u) == 0u) ? 1 : 0;
            if (rawClosed == sCoverRaw) {
                if (sCoverCount < TB710FU_COVER_DEBOUNCE_TICKS) ++sCoverCount;
            } else {
                sCoverRaw = rawClosed;
                sCoverCount = 1u;
            }
            if (sCoverCount >= TB710FU_COVER_DEBOUNCE_TICKS) {
                const int32_t prevClosed = __atomic_load_n(&gCoverClosed, __ATOMIC_RELAXED);
                if (prevClosed != rawClosed) {
                    __atomic_store_n(&gCoverClosed, rawClosed, __ATOMIC_RELEASE);
                    if (prevClosed >= 0) {
                        if (rawClosed) {
                            pwrSleepDeadlineNs = 0u;
                            wakePromoteRetryNs = 0u;
                            wakePromoteReason = nullptr;
                            if (!tb710fu_backlight_is_off()) {
                                TB710FU_LOG("cover: closed (GPIO66=0) -> backlight OFF\n");
                                if (tb710fu_backlight_power(false)) {
                                    __atomic_add_fetch(&gCoverCloses, 1u, __ATOMIC_RELAXED);
                                }
                            }
                            if (!__atomic_load_n(&gNoSleepEnabled, __ATOMIC_ACQUIRE) &&
                                __atomic_load_n(&tb710fu_wake_ready, __ATOMIC_ACQUIRE)) {
                                sysSleepDeadlineNs = now + 1500000000ull;
                            }
                        } else {
                            pwrSleepDeadlineNs = 0u;
                            sysSleepDeadlineNs = 0u;
                            if (tb710fu_backlight_is_off()) {
                                TB710FU_LOG("cover: open (GPIO66=1) -> wake + backlight ON\n");
                                (void)tb710fu_backlight_power(true);
                                if (auto *root = ::IOService::getPMRootDomain()) {
                                    root->requestUserActive(gKeysDevice, "HallCover");
                                }
                                __atomic_add_fetch(&gCoverOpens, 1u, __ATOMIC_RELAXED);
                            }
                        }
                    }
                }
            }
        }

        /* Rear torch 60 s thermal/safety auto-off */
        if (__atomic_load_n(&gTorchMa, __ATOMIC_RELAXED) > 0) {
            const uint64_t dl = __atomic_load_n(&gTorchDeadlineNs, __ATOMIC_ACQUIRE);
            if (dl != 0u && now >= dl) {
                TB710FU_LOG("torch: 60s auto-off\n");
                (void)tb710fu_torch_set_ma(0);
            }
        }

        IOSleep(TB710FU_KEY_POLL_MS);
    }
    TB710FU_LOG("keys: loop ended\n");
    thread_terminate(current_thread());
}

void keys_start(void)
{
    if (!map_region(TB710FU_SPMI_CORE_BASE, TB710FU_SPMI_CORE_BYTES, gSpmiCore) ||
        !map_region(TB710FU_SPMI_OBS_BASE, TB710FU_SPMI_OBS_BYTES, gSpmiObs) ||
        !map_region(TB710FU_SPMI_CNFG_BASE, TB710FU_SPMI_CNFG_BYTES, gSpmiCnfg)) {
        TB710FU_LOG("keys: SPMI windows did not map\n");
        return;
    }
    gSpmi.core = &gSpmiCore;
    gSpmi.obs = &gSpmiObs;
    gSpmi.cnfg = &gSpmiCnfg;
    gSpmi.ee = TB710FU_SPMI_EE;
    gSpmi.read32 = spmi_read;
    gSpmi.write32 = spmi_write;
    gSpmi.barrier = spmi_barrier;
    gSpmi.ctx = nullptr;

    {
        int result = tb710fu_keys_open(&gSpmi, &gKeys);

        if (result != 0) {
            TB710FU_LOG("keys: arbiter unusable (%d)\n", result);
            return;
        }
    }
    TB710FU_LOG("keys: PON apid=%d PM8550-GPIO6 apid=%d\n", gKeys.pon_apid, gKeys.gpio_apid);

    /* Flip-cover Hall sensor: TLMM GPIO66 (ACTIVE_LOW | PULL_UP) */
    if (map_region(TB710FU_TLMM_BASE + (uint64_t)TB710FU_GPIO_COVER_HALL * TB710FU_TLMM_GPIO_STRIDE,
                   TB710FU_TLMM_GPIO_STRIDE, gCoverPin)) {
        wr32(gCoverPin, 0x0000u, 3u); /* func=0 (GPIO), OE=0 (input), pull-up=3 */
        const int32_t initClosed = ((rd32(gCoverPin, 0x0004u) & 1u) == 0u) ? 1 : 0;
        __atomic_store_n(&gCoverClosed, initClosed, __ATOMIC_RELEASE);
        TB710FU_LOG("cover: GPIO66 mapped (initial=%s)\n", initClosed ? "closed" : "open");
    }

    /* Rear Flash/Torch LED: PM8550 MVFLASH 4-ch (SID=1, PID=0xEE, channels 1 & 4) */
    {
        int fApid = -1;
        if (tb710fu_spmi_find_apid(&gSpmi, TB710FU_PM8550_FLASH_PPID, &fApid) == 0 && fApid >= 0) {
            const uint32_t owner = rd32(gSpmiCnfg, TB710FU_SPMI_CNFG_OWNER + 4u * (uint32_t)fApid) & 7u;
            uint8_t fType = 0u, fSub = 0u;
            if (owner == TB710FU_SPMI_EE &&
                tb710fu_spmi_read8(&gSpmi, fApid, 0x04u, &fType) == 0 &&
                tb710fu_spmi_read8(&gSpmi, fApid, 0x05u, &fSub) == 0 &&
                fType == 0x18u && fSub == 0x07u) {
                if (map_region(TB710FU_SPMI_CHNLS_BASE + (uint64_t)fApid * TB710FU_SPMI_CHNLS_STRIDE,
                               TB710FU_SPMI_CHNLS_STRIDE, gFlashCh)) {
                    gFlashApid = fApid;
                    gTorchLock = IOLockAlloc();
                    TB710FU_LOG("torch: PM8550 MVFLASH 4ch apid=%d ready\n", gFlashApid);
                }
            } else {
                TB710FU_LOG("torch: PM8550 0x1ee skipped (apid=%d owner=%u type=0x%02x sub=0x%02x)\n",
                            fApid, owner, fType, fSub);
            }
        }
    }

    if (!ensure_hid_family()) return;
    if (!gHidResource) gHidResource = wait_for_hid_resource(5000u);
    if (!gHidResource) {
        TB710FU_LOG("keys: IOResources absent\n");
        return;
    }
    gKeysDevice = create_hid_device("TB710FU Keys", 0x01u, 0x06u, 0x17EFu, 0x0002u, gBuf->keysVtable,
                                    kHidKeys);
    if (!gKeysDevice) return;
    if (!start_hid_device(gKeysDevice, "TB710FU Keys")) {
        gKeysDevice->release();
        gKeysDevice = nullptr;
        return;
    }
    gKeysReport = IOBufferMemoryDescriptor::withCapacity(TB710FU_HID_KEY_BYTES, kIODirectionNone);
    if (!gKeysReport) {
        TB710FU_LOG("keys: report buffer allocation failed\n");
        return;
    }
    tb710fu_key_filter_reset(&gKeyFilter);
    memset(gLastKeys, 0, sizeof(gLastKeys));
    gKeysReportSent = false;

    registerStandby();
    if (kernel_thread_start(keys_thread_entry, nullptr, &gKeysThread) != KERN_SUCCESS) {
        TB710FU_LOG("keys: poll thread did not start\n");
        return;
    }
    thread_deallocate(gKeysThread);
    gKeysThread = nullptr;
    __atomic_store_n(&gKeysReady, 1u, __ATOMIC_RELEASE);
    TB710FU_LOG("keys: poll thread running\n");

    gKeyboardDevice = create_hid_device("TB710FU Keyboard", 0x01u, 0x06u, 0x17EFu, 0x0004u,
                                        gBuf->keyboardVtable, kHidKeyboard);
    if (gKeyboardDevice) {
        if (start_hid_device(gKeyboardDevice, "TB710FU Keyboard")) {
            gKeyboardReport = IOBufferMemoryDescriptor::withCapacity(8u, kIODirectionNone);
            TB710FU_LOG("keyboard: virtual HID keyboard ready (%p)\n", (void *)gKeyboardDevice);
        } else {
            gKeyboardDevice->release();
            gKeyboardDevice = nullptr;
        }
    }

    gPogoMouseDevice = create_hid_device("TB710FU Pogo Touchpad", 0x01u, 0x02u, 0x17EFu, 0x61BAu,
                                         gBuf->pogoMouseVtable, kHidPogoMouse);
    if (gPogoMouseDevice) {
        if (start_hid_device(gPogoMouseDevice, "TB710FU Pogo Touchpad")) {
            gPogoMouseReport = IOBufferMemoryDescriptor::withCapacity(TB710FU_HID_POGO_MOUSE_BYTES, kIODirectionNone);
            TB710FU_LOG("pogo: touchpad HID mouse ready (%p)\n", (void *)gPogoMouseDevice);
        } else {
            gPogoMouseDevice->release();
            gPogoMouseDevice = nullptr;
        }
    }

    if (pogo_init(&gPogoState)) {
        auto pogoEntry = [](void *, wait_result_t) {
            bool wasAttached = false;
            bool firstAttachDone = false;
            bool connected = false;
            uint32_t attachRxFrames = 0u;
            uint32_t retryCount = 0u;
            uint64_t lastKickNs = 0u;

            auto emitKb = [&](bool force) {
                uint8_t rep[8] = {};
                unsigned n = 0u;
                auto addUsage = [&](uint8_t u) {
                    if (!u || n >= 6u) return;
                    for (unsigned i = 0u; i < n; ++i) if (rep[2u + i] == u) return;
                    rep[2u + n++] = u;
                };
                rep[0] = gPogoState.kbModifiers;
                for (unsigned i = 0u; i < 6u; ++i) {
                    uint8_t k = gPogoState.kbKeys[i];
                    if (!k) continue;
                    if (gPogoState.fnMode && k == 0x46u) k = 0x40u;
                    addUsage(k);
                }
                for (unsigned i = 0u; i < 2u; ++i) {
                    const uint16_t u = gPogoState.mmUsage[i];
                    if (!u || u == 0x0398u || u == 0x0392u) continue;
                    if (gPogoState.fnMode) {
                        uint8_t fn = 0u;
                        if (u == 0x00E2u) fn = 0x3Au;
                        else if (u == 0x00EAu) fn = 0x3Bu;
                        else if (u == 0x00E9u) fn = 0x3Cu;
                        else if (u == 0x0391u) fn = 0x3Du;
                        else if (u == 0x0070u) fn = 0x3Eu;
                        else if (u == 0x006Fu) fn = 0x3Fu;
                        else if (u == 0x0394u) fn = 0x41u;
                        else if (u == 0x0395u) fn = 0x42u;
                        addUsage(fn);
                    } else if (u == 0x00E2u) { addUsage(0x7Fu); }
                    else if (u == 0x00E9u) { addUsage(0x80u); }
                    else if (u == 0x00EAu) { addUsage(0x81u); }
                    else if (u == 0x0070u) { addUsage(0x69u); }
                    else if (u == 0x006Fu) { addUsage(0x6Au); }
                    else if (u == 0x0393u) { rep[0] |= 0x08u; addUsage(0x2Cu); }
                    else if (u == 0x038Eu) { rep[0] |= 0x09u; addUsage(0x14u); }
                }
                if (force || memcmp(rep, gPogoState.lastKbReport, 8u) != 0) {
                    memcpy(gPogoState.lastKbReport, rep, 8u);
                    pogo_keyboard_submit(rep);
                }
            };

            auto resetSession = [&]() {
                connected = false;
                gPogoState.parseState = 0u;
                gPogoState.rxRawLen = 0u;
                gPogoState.kbModifiers = 0u;
                memset(gPogoState.kbKeys, 0, sizeof(gPogoState.kbKeys));
                memset(gPogoState.mmUsage, 0, sizeof(gPogoState.mmUsage));
                memset(gPogoState.lastKbReport, 0, sizeof(gPogoState.lastKbReport));
                gPogoState.trackId = -1;
                gPogoState.touchHavePrev = false;
                gPogoState.accX = gPogoState.accY = 0;
                gPogoState.scrollValid = false;
                gPogoState.accScrollY = 0;
                gPogoState.btnRaw = gPogoState.btnRawCount = gPogoState.btnCommitted = 0u;
                gPogoState.physClickIsRight = false;
                gPogoState.prevTouchButtons = 0u;
                gPogoState.prevActiveCount = 0u;
                gPogoState.tapPendingBtn = 0u;
                gPogoState.tapReleaseNs = 0u;
            };

            while (!gStop) {
                if (!__atomic_load_n(&gPogoEnabled, __ATOMIC_ACQUIRE) || !gPogoState.mapped) {
                    IOSleep(100);
                    continue;
                }
                bool nowAttached = (rd32(gPogoState.plugPin, 0x0004u) & 1u) == 0u;
                if (!nowAttached && wasAttached) {
                    IOSleep(30);
                    nowAttached = (rd32(gPogoState.plugPin, 0x0004u) & 1u) == 0u;
                }
                gPogoState.attached = nowAttached;
                const uint64_t now = now_ns();
                if (nowAttached && !wasAttached) {
                    wasAttached = true;
                    resetSession();
                    attachRxFrames = gPogoState.rxFrames;
                    retryCount = 0u;
                    lastKickNs = now;
                    if (firstAttachDone) {
                        (void)pogo_vote_vrm_rails(&gPogoState);
                        IOSleep(40);
                    }
                    firstAttachDone = true;
                    TB710FU_LOG("pogo: keyboard attached (GPIO81=0 uart=%u rails=%u)\n",
                                gPogoState.uartReady ? 1u : 0u, gPogoState.railsVoted ? 1u : 0u);
                    if (gPogoState.uartReady) {
                        if ((rd32(gPogoState.se7, TB710FU_GENI_STATUS) & TB710FU_GENI_S_STATUS_ACTIVE) == 0u) {
                            pogo_se_arm_rx(&gPogoState);
                        }
                        pogo_send_enable_seq(&gPogoState, true);
                    }
                } else if (!nowAttached && wasAttached) {
                    wasAttached = false;
                    resetSession();
                    uint8_t emptyKb[8] = {};
                    pogo_keyboard_submit(emptyKb);
                    pogo_mouse_submit(0u, 0, 0, 0);
                    TB710FU_LOG("pogo: keyboard detached (GPIO81=1)\n");
                }
                if (!nowAttached || !gPogoState.uartReady) {
                    IOSleep(50);
                    continue;
                }

                uint8_t chunk[64];
                const size_t n = pogo_uart_read_bytes(&gPogoState, chunk, sizeof(chunk));
                for (size_t i = 0u; i < n; ++i) {
                    const uint8_t b = chunk[i];
                    if (gPogoState.parseState == 0u) {
                        if (b == TB710FU_POGO_PPP_FLAG1) {
                            gPogoState.parseState = 1u;
                            gPogoState.rxRawLen = 0u;
                            gPogoState.rxRaw[gPogoState.rxRawLen++] = b;
                        }
                    } else if (gPogoState.parseState == 1u) {
                        if (b == TB710FU_POGO_PPP_FLAG2) {
                            gPogoState.parseState = 2u;
                            gPogoState.rxRaw[gPogoState.rxRawLen++] = b;
                        } else if (b != TB710FU_POGO_PPP_FLAG1) {
                            gPogoState.parseState = 0u;
                            gPogoState.rxRawLen = 0u;
                        }
                    } else {
                        if (b == TB710FU_POGO_PPP_FLAG1) {
                            if (gPogoState.rxRawLen < 4u) {
                                gPogoState.parseState = 1u;
                                gPogoState.rxRawLen = 1u;
                                gPogoState.rxRaw[0] = TB710FU_POGO_PPP_FLAG1;
                            } else {
                                if (gPogoState.rxRawLen < sizeof(gPogoState.rxRaw)) {
                                    gPogoState.rxRaw[gPogoState.rxRawLen++] = b;
                                }
                                uint8_t pay[128];
                                const int plen = pogo_ppp_decode_frame(gPogoState.rxRaw, gPogoState.rxRawLen, pay, sizeof(pay));
                                gPogoState.parseState = 0u;
                                gPogoState.rxRawLen = 0u;
                                if (plen <= 0) {
                                    ++gPogoState.rxErrors;
                                    continue;
                                }
                                const uint8_t evt = pay[0];
                                if (evt == TB710FU_POGO_EVT_HOST_CMD_ECHO) {
                                    ++gPogoState.echoFrames;
                                    continue;
                                }
                                ++gPogoState.rxFrames;
                                if (evt == TB710FU_POGO_EVT_KEYPRESS && plen >= 9) {
                                    gPogoState.kbModifiers = pay[2];
                                    memcpy(gPogoState.kbKeys, &pay[3], 6u);
                                    emitKb(false);
                                } else if (evt == TB710FU_POGO_EVT_MMKEY && plen >= 6) {
                                    const uint16_t oldU[2] = { gPogoState.mmUsage[0], gPogoState.mmUsage[1] };
                                    const uint16_t newU[2] = {
                                        (uint16_t)(pay[2] | (pay[3] << 8)),
                                        (uint16_t)(pay[4] | (pay[5] << 8)),
                                    };
                                    for (unsigned k = 0u; k < 2u; ++k) {
                                        const uint16_t u = newU[k];
                                        if (!u || u == oldU[0] || u == oldU[1]) continue;
                                        if (u == 0x0398u) {
                                            gPogoState.fnMode = !gPogoState.fnMode;
                                            TB710FU_LOG("pogo: fnMode=%u\n", gPogoState.fnMode ? 1u : 0u);
                                        } else if (u == 0x0392u) {
                                            gPogoState.tpDisabled = !gPogoState.tpDisabled;
                                            TB710FU_LOG("pogo: touchpad disabled=%u\n", gPogoState.tpDisabled ? 1u : 0u);
                                        }
                                    }
                                    gPogoState.mmUsage[0] = newU[0];
                                    gPogoState.mmUsage[1] = newU[1];
                                    emitKb(false);
                                } else if (evt == TB710FU_POGO_EVT_SYNC_UPLINK) {
                                    if (!connected) {
                                        connected = true;
                                        TB710FU_LOG("pogo: uplink sync (0x16) -> connected\n");
                                        pogo_send_enable_seq(&gPogoState, false);
                                    }
                                } else if (evt == TB710FU_POGO_EVT_TOUCH && plen >= 3 && !gPogoState.tpDisabled) {
                                    const uint8_t rawButtons = pay[2] & 0x03u;
                                    const unsigned fingers = (pay[1] > 1u) ? ((unsigned)(pay[1] - 1u) / 5u) : 0u;
                                    if (fingers <= 4u && (size_t)plen >= 3u + 5u * fingers) {
                                        int8_t actId[4];
                                        int32_t actX[4], actY[4];
                                        unsigned activeCount = 0u;
                                        for (unsigned f = 0u; f < fingers; ++f) {
                                            const size_t off = 3u + 5u * f;
                                            if ((pay[off] & 0x01u) != 0u) {
                                                actId[activeCount] = (int8_t)((pay[off] >> 4) & 0x0Fu);
                                                actX[activeCount] = (int32_t)(pay[off + 1u] | (pay[off + 2u] << 8));
                                                actY[activeCount] = (int32_t)(pay[off + 3u] | (pay[off + 4u] << 8));
                                                ++activeCount;
                                            }
                                        }
                                        if (rawButtons == gPogoState.btnRaw) {
                                            if (gPogoState.btnRawCount < 2u) ++gPogoState.btnRawCount;
                                        } else {
                                            gPogoState.btnRaw = rawButtons;
                                            gPogoState.btnRawCount = 1u;
                                        }
                                        if (gPogoState.btnRawCount >= 2u && gPogoState.btnCommitted != gPogoState.btnRaw) {
                                            const uint8_t prevB = gPogoState.btnCommitted;
                                            gPogoState.btnCommitted = gPogoState.btnRaw;
                                            if (prevB == 0u && gPogoState.btnCommitted == 1u && activeCount >= 2u)
                                                gPogoState.physClickIsRight = true;
                                            else if (gPogoState.btnCommitted == 0u)
                                                gPogoState.physClickIsRight = false;
                                        }
                                        uint8_t outButtons = gPogoState.btnCommitted;
                                        if (outButtons == 1u && gPogoState.physClickIsRight) outButtons = 2u;
                                        if (outButtons != 0u) {
                                            gPogoState.tapPendingBtn = 0u;
                                            gPogoState.tapReleaseNs = 0u;
                                        }
                                        auto abs32 = [](int32_t v) { return v < 0 ? -v : v; };
                                        if (activeCount > 0u && gPogoState.prevActiveCount == 0u) {
                                            gPogoState.tapStartNs = now;
                                            gPogoState.tapMaxFingers = (uint8_t)activeCount;
                                            gPogoState.tapStartX = actX[0];
                                            gPogoState.tapStartY = actY[0];
                                            gPogoState.tapMoved = false;
                                            gPogoState.tapPhysClicked = (rawButtons != 0u);
                                        } else if (activeCount > 0u) {
                                            if (activeCount > gPogoState.tapMaxFingers) gPogoState.tapMaxFingers = (uint8_t)activeCount;
                                            if (rawButtons != 0u) gPogoState.tapPhysClicked = true;
                                            if (activeCount == 1u &&
                                                (abs32(actX[0] - gPogoState.tapStartX) > 95 || abs32(actY[0] - gPogoState.tapStartY) > 95))
                                                gPogoState.tapMoved = true;
                                        } else if (activeCount == 0u && gPogoState.prevActiveCount > 0u) {
                                            const uint64_t ms = (now >= gPogoState.tapStartNs) ? ((now - gPogoState.tapStartNs) / 1000000ull) : 999ull;
                                            if (!gPogoState.tapMoved && !gPogoState.tapPhysClicked && outButtons == 0u && ms >= 12ull && ms <= 260ull) {
                                                if (gPogoState.tapMaxFingers == 1u || gPogoState.tapMaxFingers == 2u) {
                                                    gPogoState.tapPendingBtn = gPogoState.tapMaxFingers;
                                                    gPogoState.tapReleaseNs = now + 20000000ull;
                                                }
                                            }
                                        }
                                        gPogoState.prevActiveCount = (uint8_t)activeCount;

                                        int8_t dx = 0, dy = 0, wheel = 0;
                                        auto clamp8 = [](int32_t v) -> int8_t { return v > 127 ? 127 : (v < -127 ? -127 : (int8_t)v); };
                                        if (activeCount == 1u) {
                                            gPogoState.scrollValid = false;
                                            gPogoState.accScrollY = 0;
                                            if (gPogoState.touchHavePrev && gPogoState.trackId == actId[0]) {
                                                const int32_t rdx = actX[0] - gPogoState.touchPrevX;
                                                const int32_t rdy = actY[0] - gPogoState.touchPrevY;
                                                if (abs32(rdx) <= 450 && abs32(rdy) <= 450) {
                                                    const int32_t sx = gPogoState.accX + rdx * 2;
                                                    const int32_t sy = gPogoState.accY + rdy * 2;
                                                    const int32_t ox = sx / 3;
                                                    const int32_t oy = sy / 3;
                                                    gPogoState.accX = sx - ox * 3;
                                                    gPogoState.accY = sy - oy * 3;
                                                    dx = clamp8(ox);
                                                    dy = clamp8(oy);
                                                } else {
                                                    gPogoState.accX = gPogoState.accY = 0;
                                                }
                                            } else {
                                                gPogoState.accX = gPogoState.accY = 0;
                                            }
                                            gPogoState.trackId = actId[0];
                                            gPogoState.touchPrevX = actX[0];
                                            gPogoState.touchPrevY = actY[0];
                                            gPogoState.touchHavePrev = true;
                                        } else if (activeCount >= 2u) {
                                            gPogoState.touchHavePrev = false;
                                            gPogoState.accX = gPogoState.accY = 0;
                                            const int32_t midY = (actY[0] + actY[1]) / 2;
                                            if (gPogoState.scrollValid) {
                                                const int32_t dsy = midY - gPogoState.scrollPrevY;
                                                if (abs32(dsy) <= 450) {
                                                    gPogoState.accScrollY += dsy;
                                                    int32_t ticks = 0;
                                                    while (gPogoState.accScrollY >= 28) { --ticks; gPogoState.accScrollY -= 28; }
                                                    while (gPogoState.accScrollY <= -28) { ++ticks; gPogoState.accScrollY += 28; }
                                                    if (ticks != 0) { gPogoState.tapMoved = true; wheel = clamp8(ticks); }
                                                }
                                            } else {
                                                gPogoState.accScrollY = 0;
                                            }
                                            gPogoState.scrollPrevY = midY;
                                            gPogoState.scrollValid = true;
                                        } else {
                                            gPogoState.touchHavePrev = false;
                                            gPogoState.trackId = -1;
                                            gPogoState.accX = gPogoState.accY = 0;
                                            gPogoState.scrollValid = false;
                                            gPogoState.accScrollY = 0;
                                        }
                                        const uint8_t finalBtn = outButtons ? outButtons : gPogoState.tapPendingBtn;
                                        if (finalBtn != gPogoState.prevTouchButtons || dx != 0 || dy != 0 || wheel != 0) {
                                            gPogoState.prevTouchButtons = finalBtn;
                                            pogo_mouse_submit(finalBtn, dx, dy, wheel);
                                        }
                                    }
                                }
                            }
                        } else if (gPogoState.rxRawLen < sizeof(gPogoState.rxRaw)) {
                            gPogoState.rxRaw[gPogoState.rxRawLen++] = b;
                        } else {
                            ++gPogoState.rxErrors;
                            gPogoState.parseState = 0u;
                            gPogoState.rxRawLen = 0u;
                        }
                    }
                }
                if (gPogoState.tapPendingBtn != 0u && now >= gPogoState.tapReleaseNs) {
                    gPogoState.tapPendingBtn = 0u;
                    gPogoState.tapReleaseNs = 0u;
                    uint8_t outBtn = gPogoState.btnCommitted;
                    if (outBtn == 1u && gPogoState.physClickIsRight) outBtn = 2u;
                    if (outBtn != gPogoState.prevTouchButtons) {
                        gPogoState.prevTouchButtons = outBtn;
                        pogo_mouse_submit(outBtn, 0, 0, 0);
                    }
                }
                if (gPogoState.rxFrames == attachRxFrames && retryCount < 6u &&
                    now >= lastKickNs && (now - lastKickNs) >= 1500000000ull) {
                    ++retryCount;
                    lastKickNs = now;
                    pogo_send_enable_seq(&gPogoState, true);
                }
                IOSleep(2);
            }
            thread_terminate(current_thread());
        };
        if (kernel_thread_start(pogoEntry, nullptr, &gPogoThread) == KERN_SUCCESS) {
            thread_deallocate(gPogoThread);
            gPogoThread = nullptr;
        }
    }
}

} /* namespace */

extern "C" uint32_t tb710fu_qup1_vote_update(uint32_t mask, uint32_t value)
{
    IOLock *lock = __atomic_load_n(&gQupVoteLock, __ATOMIC_ACQUIRE);
    if (!lock) {
        IOLock *fresh = IOLockAlloc();
        if (!fresh) return UINT32_MAX;
        IOLock *expected = nullptr;
        if (__atomic_compare_exchange_n(&gQupVoteLock, &expected, fresh, false, __ATOMIC_ACQ_REL,
                                        __ATOMIC_ACQUIRE)) {
            lock = fresh;
        } else {
            IOLockFree(fresh);
            lock = expected;
        }
    }
    IOLockLock(lock);
    if (!gQupVote.va && !map_region(TB710FU_GCC_QUP1_VOTE_BASE, 0x1000u, gQupVote)) {
        IOLockUnlock(lock);
        return UINT32_MAX;
    }
    const uint32_t prev = rd32(gQupVote, TB710FU_GCC_QUP1_VOTE_OFF);
    if (mask != 0u && prev != UINT32_MAX) {
        const uint32_t next = (prev & ~mask) | (value & mask);
        if (next != prev) {
            wr32(gQupVote, TB710FU_GCC_QUP1_VOTE_OFF, next);
        }
    }
    IOLockUnlock(lock);
    return prev;
}

extern "C" void tb710fu_input_type(const char *text)
{
    if (!gKeyboardDevice || !gKeyboardVtableReady || !gKeyboardReport || !gBuf) {
        printf("TB710FU Keyboard: unavailable\n");
        return;
    }
    auto sendKey = [](uint8_t mod, uint8_t code) {
        uint8_t rep[8] = {mod, 0u, code, 0u, 0u, 0u, 0u, 0u};
        (void)submit_report(gKeyboardDevice, gBuf->keyboardVtable, gKeyboardReport, rep, 8u);
        IOSleep(30);
        uint8_t up[8] = {0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u};
        (void)submit_report(gKeyboardDevice, gBuf->keyboardVtable, gKeyboardReport, up, 8u);
        IOSleep(30);
    };
    unsigned sent = 0u;
    if (text) {
        for (const char *p = text; *p != '\0'; ++p) {
            const char c = *p;
            uint8_t mod = 0u;
            uint8_t code = 0u;
            if (c >= 'a' && c <= 'z') {
                code = (uint8_t)(0x04u + (c - 'a'));
            } else if (c >= 'A' && c <= 'Z') {
                mod = 0x02u;
                code = (uint8_t)(0x04u + (c - 'A'));
            } else if (c >= '1' && c <= '9') {
                code = (uint8_t)(0x1Eu + (c - '1'));
            } else if (c == '0') {
                code = 0x27u;
            } else if (c == ' ') {
                code = 0x2Cu;
            } else if (c == '-') {
                code = 0x2Du;
            } else if (c == '_') {
                mod = 0x02u; code = 0x2Du;
            } else if (c == '.') {
                code = 0x37u;
            } else if (c == '/') {
                code = 0x38u;
            } else if (c == '=') {
                code = 0x2Eu;
            } else if (c == '+') {
                mod = 0x02u; code = 0x2Eu;
            } else if (c == ';') {
                code = 0x33u;
            } else if (c == ':') {
                mod = 0x02u; code = 0x33u;
            } else if (c == '\'') {
                code = 0x34u;
            } else if (c == '"') {
                mod = 0x02u; code = 0x34u;
            } else if (c == '~') {
                mod = 0x02u; code = 0x35u;
            } else if (c == '|') {
                mod = 0x02u; code = 0x31u;
            } else if (c == '@') {
                mod = 0x02u; code = 0x1Fu;
            } else if (c == '!') {
                mod = 0x02u; code = 0x1Eu;
            }
            if (code) {
                sendKey(mod, code);
                ++sent;
            }
        }
    }
    sendKey(0u, 0x28u); /* Return / Enter */
    printf("TB710FU Keyboard: typed %u chars + Enter\n", sent);
}

static int flash_spmi_write8(uint8_t reg, uint8_t value)
{
    if (gFlashCh.va == 0) return -1;
    wr32(gFlashCh, 0x10u, (uint32_t)value); /* WDATA0 */
    wr32(gFlashCh, TB710FU_SPMI_CMD, ((uint32_t)reg << 4)); /* OP_EXT_WRITEL = 0 */
    for (unsigned poll = 0u; poll < TB710FU_SPMI_POLLS; ++poll) {
        const uint32_t status = rd32(gFlashCh, TB710FU_SPMI_STATUS);
        if ((status & TB710FU_SPMI_STATUS_DONE) != 0u) {
            return (status & TB710FU_SPMI_STATUS_ERRORS) != 0u ? -2 : 0;
        }
    }
    return -3;
}

extern "C" int tb710fu_cover_is_closed(void)
{
    return (int)__atomic_load_n(&gCoverClosed, __ATOMIC_ACQUIRE);
}

extern "C" int tb710fu_double_tap_wake_get(void)
{
    return __atomic_load_n(&gDtwEnabled, __ATOMIC_ACQUIRE) ? 1 : 0;
}

extern "C" void tb710fu_double_tap_wake_set(int enabled)
{
    __atomic_store_n(&gDtwEnabled, enabled ? 1 : 0, __ATOMIC_RELEASE);
}

extern "C" int tb710fu_no_sleep_get(void)
{
    return __atomic_load_n(&gNoSleepEnabled, __ATOMIC_ACQUIRE) ? 1 : 0;
}

extern "C" void tb710fu_no_sleep_set(int enabled)
{
    __atomic_store_n(&gNoSleepEnabled, enabled ? 1 : 0, __ATOMIC_RELEASE);
}

extern "C" int tb710fu_pen_get(void)
{
    return __atomic_load_n(&gPenEnabled, __ATOMIC_ACQUIRE) ? 1 : 0;
}

extern "C" void tb710fu_pen_set(int enabled)
{
    const int val = enabled ? 1 : 0;
    const int prev = __atomic_exchange_n(&gPenEnabled, val, __ATOMIC_ACQ_REL);
    if (prev != val) __atomic_store_n(&gPenDirty, 1u, __ATOMIC_RELEASE);
}

extern "C" int tb710fu_pogo_get(void)
{
    return __atomic_load_n(&gPogoEnabled, __ATOMIC_ACQUIRE) ? 1 : 0;
}

extern "C" void tb710fu_pogo_set(int enabled)
{
    __atomic_store_n(&gPogoEnabled, enabled ? 1 : 0, __ATOMIC_RELEASE);
}

extern "C" int tb710fu_pogo_attached_get(void)
{
    if (!gPogoState.mapped) return -1;
    return (rd32(gPogoState.plugPin, 0x0004u) & 1u) == 0u ? 1 : 0;
}

extern "C" int tb710fu_torch_get_ma(void)
{
    return (int)__atomic_load_n(&gTorchMa, __ATOMIC_ACQUIRE);
}

extern "C" int tb710fu_torch_set_ma(int ma)
{
    if (gFlashApid < 0 || gFlashCh.va == 0 || !gTorchLock) return ENODEV;
    if (ma < 0) ma = 0;
    if (ma > TB710FU_TORCH_MAX_MA) ma = TB710FU_TORCH_MAX_MA;

    /* TB710FU rear flash uses channels 1 & 4 (0-based indices 0 and 3, mask 0x09)
     * on PM8550 MVFLASH 4-ch (leds-qcom-flash.c mvflash_4ch_regs). */
    constexpr uint8_t kChanMask = (1u << 0) | (1u << 3);
    constexpr uint8_t kRegChanTimer0 = 0x3Eu;
    constexpr uint8_t kRegITarget0   = 0x42u;
    constexpr uint8_t kRegModuleEn   = 0x46u;
    constexpr uint8_t kRegIRes       = 0x49u;
    constexpr uint8_t kRegStrobe0    = 0x4Au;
    constexpr uint8_t kRegChanEn     = 0x4Eu;

    IOLockLock(gTorchLock);
    uint8_t curChanEn = 0u;
    (void)tb710fu_spmi_read8(&gSpmi, gFlashApid, kRegChanEn, &curChanEn);

    /* Always turn off channels + module first before reconfiguring */
    (void)flash_spmi_write8(kRegChanEn, (uint8_t)(curChanEn & ~kChanMask));
    (void)flash_spmi_write8(kRegModuleEn, 0x00u);

    if (ma == 0) {
        __atomic_store_n(&gTorchMa, 0, __ATOMIC_RELEASE);
        __atomic_store_n(&gTorchDeadlineNs, 0u, __ATOMIC_RELEASE);
        IOLockUnlock(gTorchLock);
        return 0;
    }

    /* Split total current across 2 channels with 5 mA/step torch resolution */
    const uint32_t perChUa = ((uint32_t)ma * 1000u) / 2u + 1u;
    uint8_t itarget = (perChUa > 5000u) ? (uint8_t)((perChUa / 5000u) - 1u) : 0u;
    if (itarget > 0x7Fu) itarget = 0x7Fu;

    uint8_t ires = 0u;
    (void)tb710fu_spmi_read8(&gSpmi, gFlashApid, kRegIRes, &ires);
    ires |= kChanMask; /* 1 = 5 mA/step torch mode on 4-ch MVFLASH */

    int rc = 0;
    rc |= flash_spmi_write8(kRegITarget0 + 0u, itarget);
    rc |= flash_spmi_write8(kRegITarget0 + 3u, itarget);
    rc |= flash_spmi_write8(kRegIRes, ires);
    rc |= flash_spmi_write8(kRegChanTimer0 + 0u, 0x00u); /* disable flash timeout for torch */
    rc |= flash_spmi_write8(kRegChanTimer0 + 3u, 0x00u);
    rc |= flash_spmi_write8(kRegModuleEn, 0x80u);        /* MODULE_EN bit 7 */
    rc |= flash_spmi_write8(kRegStrobe0 + 0u, 0x01u);    /* SW_STROBE | LEVEL | ACTIVE_HIGH */
    rc |= flash_spmi_write8(kRegStrobe0 + 3u, 0x01u);
    rc |= flash_spmi_write8(kRegChanEn, (uint8_t)(curChanEn | kChanMask));

    if (rc == 0) {
        __atomic_store_n(&gTorchMa, ma, __ATOMIC_RELEASE);
        __atomic_store_n(&gTorchDeadlineNs, now_ns() + TB710FU_TORCH_AUTO_OFF_NS, __ATOMIC_RELEASE);
    } else {
        (void)flash_spmi_write8(kRegChanEn, (uint8_t)(curChanEn & ~kChanMask));
        (void)flash_spmi_write8(kRegModuleEn, 0x00u);
        __atomic_store_n(&gTorchMa, 0, __ATOMIC_RELEASE);
        __atomic_store_n(&gTorchDeadlineNs, 0u, __ATOMIC_RELEASE);
    }
    IOLockUnlock(gTorchLock);
    return rc == 0 ? 0 : EIO;
}

extern "C" void tb710fu_input_report(void)
{
    printf("TB710FU Input: touch_ready=%u mode=%u fw=0x%02x buf=0x%06x frames=%u errors=%u contacts=%u last=%u,%u ptr=%u "
           "keys_ready=%u pwr=%u wakes=%u sleeps=%u vol_up=%u vol_down=%u bl_off=%u touch_hid=%u touch_hid_fail=%u "
           "cover=%d(%u/%u) torch=%dmA dtw=%d(%u) pen=%d(rc=%d,f=%u) pogo=%d(att=%d,uart=%u,rx=%u/%u)\n",
           __atomic_load_n(&gTouchReady, __ATOMIC_RELAXED),
           __atomic_load_n(&gTouchSpiMode, __ATOMIC_RELAXED),
           __atomic_load_n(&gTouchFwVer, __ATOMIC_RELAXED),
           gChip.event_buf,
           __atomic_load_n(&gTouchFrames, __ATOMIC_RELAXED),
           __atomic_load_n(&gTouchErrors, __ATOMIC_RELAXED),
           __atomic_load_n(&gTouchContacts, __ATOMIC_RELAXED),
           __atomic_load_n(&gTouchLastX, __ATOMIC_RELAXED),
           __atomic_load_n(&gTouchLastY, __ATOMIC_RELAXED),
           __atomic_load_n(&gPointerReports, __ATOMIC_RELAXED),
           __atomic_load_n(&gKeysReady, __ATOMIC_RELAXED),
           __atomic_load_n(&gKeyPowerPresses, __ATOMIC_RELAXED),
           __atomic_load_n(&gKeyWakes, __ATOMIC_RELAXED),
           __atomic_load_n(&gKeySleeps, __ATOMIC_RELAXED),
           __atomic_load_n(&gKeyVolUpPresses, __ATOMIC_RELAXED),
           __atomic_load_n(&gKeyVolDownPresses, __ATOMIC_RELAXED),
           tb710fu_backlight_is_off() ? 1u : 0u,
           __atomic_load_n(&gTouchActiveReports, __ATOMIC_RELAXED),
           __atomic_load_n(&gTouchReportFailures, __ATOMIC_RELAXED),
           (int)__atomic_load_n(&gCoverClosed, __ATOMIC_RELAXED),
           __atomic_load_n(&gCoverCloses, __ATOMIC_RELAXED),
           __atomic_load_n(&gCoverOpens, __ATOMIC_RELAXED),
           (int)__atomic_load_n(&gTorchMa, __ATOMIC_RELAXED),
           (int)__atomic_load_n(&gDtwEnabled, __ATOMIC_RELAXED),
           __atomic_load_n(&gDtwWakes, __ATOMIC_RELAXED),
           (int)__atomic_load_n(&gPenEnabled, __ATOMIC_RELAXED),
           (int)__atomic_load_n(&gPenLastCmdRc, __ATOMIC_RELAXED),
           __atomic_load_n(&gPenFrames, __ATOMIC_RELAXED),
           (int)__atomic_load_n(&gPogoEnabled, __ATOMIC_RELAXED),
           tb710fu_pogo_attached_get(),
           gPogoState.uartReady ? 1u : 0u,
           gPogoState.rxFrames,
           gPogoState.rxErrors);
    printf("TB710FU Standby: ready=%u fail=%d entries=%u phase=%u reason=%u intid=%u ticks=%u sp=%u masked=%u cf=%u\n",
           __atomic_load_n(&tb710fu_wake_ready, __ATOMIC_RELAXED),
           (int)__atomic_load_n(&gStandbyFail, __ATOMIC_RELAXED),
           armcpu_sleep_stats.entries,
           armcpu_sleep_stats.phase,
           armcpu_sleep_stats.last_reason,
           armcpu_sleep_stats.last_intid,
           armcpu_sleep_stats.ticks,
           armcpu_sleep_stats.spurious,
           armcpu_sleep_stats.masked,
           armcpu_sleep_stats.cpu_off_failures);
}

/* ---- entry point used by the boot-time service list ---- */

/* Everything below the argument parse is deferred to a worker thread.
 *
 * It must be: tb710fu_input_start() is called on the boot path, before the root
 * volume is mounted. OSMetaClass::preModLoad/postModLoad, the IOHIDDevice C2
 * construction and IOResources waits all take IOKit locks that are not
 * available that early, so doing them inline stalled the boot at the Apple
 * progress bar with the root volume never mounted (pl97b, keys=1).
 * Tb710fuEthernet.cpp has always worked this way for the same reason:
 * tb710fu_ethernet_probe() only spawns ethernetWorker(). */
void input_worker(void *, wait_result_t)
{
    /* Brief settle so IOKit root/resources initialize before probing QUP1/SPMI/I2C. */
    IOSleep(500);

    tb710fu_backlight_init();

    if (gOptions.touch_stage != (int)TB710FU_TOUCH_OFF) {
        if (!touch_prepare()) {
            TB710FU_LOG("touch: stopped at stage %d (snapshot)\n", gOptions.touch_stage);
        } else if (gOptions.touch_stage == (int)TB710FU_TOUCH_SNAPSHOT) {
            TB710FU_LOG("touch: snapshot stage complete (no writes performed)\n");
        } else if (!touch_engine()) {
            TB710FU_LOG("touch: stopped at stage %d (engine)\n", gOptions.touch_stage);
        } else if (gOptions.touch_stage == (int)TB710FU_TOUCH_ENGINE) {
            TB710FU_LOG("touch: engine stage complete (no controller traffic)\n");
        } else {
            touch_start();
        }
    }

    if (gOptions.keys_stage == (int)TB710FU_KEYS_ON) keys_start();

    /* Native HID bridges for ADSP sensors (ALS + 3D Accelerometer) when tb710fu-als=1. */
    unsigned alsEnabled = 0;
    if (PE_parse_boot_argn("tb710fu-als", &alsEnabled, sizeof(alsEnabled)) && alsEnabled) {
        if (!gHidResource) gHidResource = wait_for_hid_resource(10000u);
        if (!gSensorHidLock) gSensorHidLock = IOLockAlloc();
        if (gHidResource && gBuf) {
            gAlsDevice = create_hid_device("TB710FU Ambient Light Sensor",
                                           0x20u /* Sensor */, 0x41u /* Ambient Light */,
                                           0x05acu /* AppleHIDALSService VendorID */, 0x8262u,
                                           gBuf->alsVtable, kHidAls);
            gAlsReport = IOBufferMemoryDescriptor::withCapacity(4u, kIODirectionNone);
            if (gAlsDevice && gAlsReport && start_hid_device(gAlsDevice, "TB710FU Ambient Light Sensor")) {
                __atomic_store_n(&gAlsReady, 1u, __ATOMIC_RELEASE);
            }
            gAccelDevice = create_hid_device("TB710FU Accelerometer",
                                             0x20u /* Sensor */, 0x73u /* Accelerometer 3D */,
                                             0x17efu, 0x0006u,
                                             gBuf->accelVtable, kHidAccel);
            gAccelReport = IOBufferMemoryDescriptor::withCapacity(6u, kIODirectionNone);
            if (gAccelDevice && gAccelReport && start_hid_device(gAccelDevice, "TB710FU Accelerometer")) {
                __atomic_store_n(&gAccelReady, 1u, __ATOMIC_RELEASE);
            }
        }
    }

    TB710FU_LOG("input: worker done\n");
    thread_terminate(current_thread());
}

extern "C" bool tb710fu_hid_als_ready(void)
{
    return __atomic_load_n(&gAlsReady, __ATOMIC_ACQUIRE) != 0u;
}

extern "C" void tb710fu_hid_als_report(uint32_t milli_lux)
{
    if (milli_lux > 100000000u) milli_lux = 100000000u;
    __atomic_store_n(&gAlsLastMlux, milli_lux, __ATOMIC_RELEASE);
    if (!__atomic_load_n(&gAlsReady, __ATOMIC_ACQUIRE) || !gAlsDevice || !gAlsReport || !gBuf)
        return;
    uint8_t pkt[4] = {
        (uint8_t)(milli_lux & 0xffu),
        (uint8_t)((milli_lux >> 8) & 0xffu),
        (uint8_t)((milli_lux >> 16) & 0xffu),
        (uint8_t)((milli_lux >> 24) & 0xffu),
    };
    if (gSensorHidLock) IOLockLock(gSensorHidLock);
    (void)submit_report(gAlsDevice, gBuf->alsVtable, gAlsReport, pkt, sizeof(pkt));
    if (gSensorHidLock) IOLockUnlock(gSensorHidLock);
}

extern "C" bool tb710fu_hid_accel_ready(void)
{
    return __atomic_load_n(&gAccelReady, __ATOMIC_ACQUIRE) != 0u;
}

extern "C" void tb710fu_hid_accel_report(int16_t gx_mg, int16_t gy_mg, int16_t gz_mg)
{
    if (!__atomic_load_n(&gAccelReady, __ATOMIC_ACQUIRE) || !gAccelDevice || !gAccelReport || !gBuf)
        return;
    const uint16_t ux = (uint16_t)gx_mg;
    const uint16_t uy = (uint16_t)gy_mg;
    const uint16_t uz = (uint16_t)gz_mg;
    uint8_t pkt[6] = {
        (uint8_t)(ux & 0xffu), (uint8_t)(ux >> 8),
        (uint8_t)(uy & 0xffu), (uint8_t)(uy >> 8),
        (uint8_t)(uz & 0xffu), (uint8_t)(uz >> 8),
    };
    if (gSensorHidLock) IOLockLock(gSensorHidLock);
    (void)submit_report(gAccelDevice, gBuf->accelVtable, gAccelReport, pkt, sizeof(pkt));
    if (gSensorHidLock) IOLockUnlock(gSensorHidLock);
}

extern "C" int tb710fu_input_start(void)
{
    const char *boot;
    const char *error = nullptr;
    thread_t thread = nullptr;
    int blEnabled = 1;

    tb710fu_input_options_default(&gOptions);
    gStop = 0;
    PE_parse_boot_argn("tb710fu-backlight", &blEnabled, sizeof(blEnabled));
    boot = PE_boot_args();
    if (boot && boot[0]) {
        tb710fu_input_bootargs(boot, &gOptions, &error);
        if (error) TB710FU_LOG("boot args: %s\n", error);
    } else {
        /* No textual boot args exposed: read the two levels directly so the
         * subsystem still needs an explicit switch. */
        int touch = 0;
        int keys = 0;
        int value = 0;

        if (PE_parse_boot_argn("tb710fu-touch", &touch, sizeof(touch)) && touch >= 0 &&
            touch <= (int)TB710FU_TOUCH_FULL)
            gOptions.touch_stage = touch;
        if (PE_parse_boot_argn("tb710fu-keys", &keys, sizeof(keys)) && keys >= 0 &&
            keys <= (int)TB710FU_KEYS_ON)
            gOptions.keys_stage = keys;
        if (PE_parse_boot_argn("tb710fu-touch-fuse", &value, sizeof(value)) &&
            (value == 0 || value == 1))
            gOptions.fuse_probe = value;
        if (PE_parse_boot_argn("tb710fu-touch-irq", &value, sizeof(value)) &&
            (value == 0 || value == 1))
            gOptions.use_irq = value;
        if (PE_parse_boot_argn("tb710fu-input-verbose", &value, sizeof(value)) &&
            (value == 0 || value == 1))
            gOptions.verbose = value;
        if (PE_parse_boot_argn("tb710fu-input-frames", &value, sizeof(value)) && value >= 0)
            gOptions.frame_limit = value > 100000 ? 100000 : value;
    }

    TB710FU_LOG("options touch=%d keys=%d backlight=%d fuse=%d irq=%d verbose=%d frames=%d\n",
                gOptions.touch_stage, gOptions.keys_stage, blEnabled, gOptions.fuse_probe,
                gOptions.use_irq, gOptions.verbose, gOptions.frame_limit);

    if (gOptions.touch_stage == (int)TB710FU_TOUCH_OFF &&
        gOptions.keys_stage == (int)TB710FU_KEYS_OFF &&
        blEnabled == 0) {
        TB710FU_LOG("disabled (boot with tb710fu-touch=1..3 / tb710fu-keys=1 / tb710fu-backlight=1)\n");
        return 0;
    }

    /* Extract novatek_nt36532_fw.bin synchronously from NGPUADD2 BEFORE launchd
     * exec releases the RAM addon (same window as A750 and ADSP firmware prep). */
    if (gOptions.touch_stage == (int)TB710FU_TOUCH_FULL && !gTouchFw &&
        tb710fu_fw_open_addon_path && tb710fu_fw_read && tb710fu_fw_close) {
        void *handle = nullptr;
        uint64_t sz = 0u;
        gTouchFwAddonRc = tb710fu_fw_open_addon_path(
            "EFI/UniXNU/firmware/Touch/novatek_nt36532_fw.bin", &handle, &sz);
        if (gTouchFwAddonRc == 0 && handle &&
            sz >= TB710FU_NVT_FW_MIN_BYTES && sz <= TB710FU_NVT_FW_MAX_BYTES) {
            uint8_t *buf = (uint8_t *)IOMallocData((vm_size_t)sz);
            if (buf && tb710fu_fw_read(handle, 0u, buf, (size_t)sz) == 0) {
                struct tb710fu_nvt_firmware parsed{};
                if (tb710fu_nvt_firmware_parse(buf, (size_t)sz, &parsed) == TB710FU_NVT_OK &&
                    parsed.dlm_crc_valid) {
                    gTouchFw = buf;
                    gTouchFwBytes = (size_t)sz;
                    TB710FU_LOG("firmware: staged %zu bytes from addon (ilm=0x%x+%u dlm=0x%x+%u)\n",
                                gTouchFwBytes, parsed.ilm_address, parsed.ilm_bytes,
                                parsed.dlm_address, parsed.dlm_bytes);
                } else {
                    TB710FU_LOG("firmware: addon image rejected (%llu bytes)\n",
                                (unsigned long long)sz);
                    IOFreeData(buf, (vm_size_t)sz);
                    gTouchFwAddonRc = -42;
                }
            } else if (buf) {
                IOFreeData(buf, (vm_size_t)sz);
                gTouchFwAddonRc = -5;
            }
        }
        if (handle) tb710fu_fw_close(handle);
    }

    if (!gBuf) {
        gBuf = (InputBuffers *)IOMallocData(sizeof(InputBuffers));
        if (!gBuf) {
            TB710FU_LOG("input: failed to allocate InputBuffers (%zu bytes)\n", sizeof(InputBuffers));
            return -1;
        }
        memset(gBuf, 0, sizeof(InputBuffers));
    }

    if (kernel_thread_start(input_worker, nullptr, &thread) != KERN_SUCCESS) {
        TB710FU_LOG("input: worker spawn failed\n");
        return -1;
    }
    /* Drop the creation reference; the worker ends itself with
     * thread_terminate(), exactly as the Ethernet probe does. */
    thread_deallocate(thread);
    TB710FU_LOG("input: worker started\n");
    return 0;
}

/* Quiesce both workers. Terminal: the loops call thread_terminate() on exit,
 * so a stopped subsystem cannot be restarted in the same boot. */
extern "C" void tb710fu_input_stop(void)
{
    __atomic_store_n(&tb710fu_wake_ready, 0u, __ATOMIC_RELEASE);
    gStop = 1;
    if (gKbdQueueLock) {
        IOLockLock(gKbdQueueLock);
        IOLockWakeup(gKbdQueueLock, &gKbdQueueHead, false);
        IOLockUnlock(gKbdQueueLock);
    }
    TB710FU_LOG("stop requested\n");
}

/* Firmware image check. The blob is optional and never uploaded: when the
 * merge packs novatek/novatek_nt36532_fw.bin into an addon entry this
 * validates and fingerprints it. Without it the driver runs on the firmware
 * the controller already has, which is the safe default. */
extern "C" int tb710fu_input_firmware_check(const void *image, unsigned bytes)
{
    struct tb710fu_nvt_firmware firmware;
    int result = tb710fu_nvt_firmware_parse((const uint8_t *)image, bytes, &firmware);

    if (result != TB710FU_NVT_OK) {
        TB710FU_LOG("firmware: image rejected (%u bytes)\n", bytes);
        return -1;
    }
    TB710FU_LOG("firmware: ilm=0x%06x+%u sram=0x%06x dlm=0x%06x+%u sram=0x%06x crc=%s bytes=%u\n",
                firmware.ilm_address, firmware.ilm_bytes, firmware.ilm_sram,
                firmware.dlm_address, firmware.dlm_bytes, firmware.dlm_sram,
                firmware.dlm_crc_valid ? "ok" : "MISMATCH", firmware.image_bytes);
    return 0;
}
