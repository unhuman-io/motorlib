module;
#include <cstdint>
#include "stm32g474xx.h"

export module device.system;

export {
// Resets, the watchdog and the hand over to the can bootloader
// (obot3/bootloader, or the earlier motorlib/bootloader/stm32g4) for an stm32g4
// application.
//
// That bootloader starts the independent watchdog before it jumps to the
// application: 0.5 s until the reset, and a watchdog reset stays in the
// bootloader. An application behind it has to call watchdog_kick() more often
// than that; one that stops, on purpose or not, ends up in the bootloader.
// Without the bootloader the watchdog does not run and the kick does nothing.

// Where that bootloader ends and the application's vector table starts
inline constexpr uint32_t application_address = 0x08002000;

// What the bootloader does first: the independent watchdog at its reset
// prescaler and reload, 0.5 s, and stopped while a debugger has the cpu halted
inline void watchdog_start() {
    DBGMCU->APB1FZR1 |= DBGMCU_APB1FZR1_DBG_IWDG_STOP | DBGMCU_APB1FZR1_DBG_WWDG_STOP;
    IWDG->KR = 0xCCCC;
}

inline void watchdog_kick() {
    IWDG->KR = 0xAAAA;
}

[[noreturn]] inline void system_reset() {
    SCB->AIRCR = 0x5FAu << SCB_AIRCR_VECTKEY_Pos | SCB_AIRCR_SYSRESETREQ_Msk;
    while (true) __asm__ volatile("");
}

// The bootloader stays in control after a software reset if it finds a value
// in its flag. Both are the linker script's (stm32g474.ld): _bootloader_flag,
// the first word of the ram, which is kept free of the application's and the
// bootloader's variables, and _bootloader_flag_value, a number that the
// script gives a name, which makes it the address of that symbol.
extern "C" volatile uint32_t _bootloader_flag;
extern "C" const uint8_t _bootloader_flag_value[];
inline volatile uint32_t& bootloader_flag() { return _bootloader_flag; }
inline uint32_t bootloader_flag_value() { return reinterpret_cast<uint32_t>(_bootloader_flag_value); }

[[noreturn]] inline void system_reset_to_bootloader() {
    bootloader_flag() = bootloader_flag_value();
    system_reset();
}

// The same request in an application that is at the start of the flash, without
// that bootloader in front of it, goes to the processor's own, which loads
// flash over USB (dfu-util) among others. system_start() is the first thing of
// such an application out of reset, before its variables are set up. It goes there
//   - after system_reset_to_bootloader()
//   - after a reset by the watchdog: an application that stops ends up there
// A start that is not a reset is that bootloader's, which leaves its clocks and
// peripherals as they are: it is made one.
inline void system_start() {
    constexpr uint32_t rom = 0x1FFF0000;
    const uint32_t reset_flags = RCC->CSR;
    constexpr uint32_t any_reset = RCC_CSR_LPWRRSTF | RCC_CSR_WWDGRSTF | RCC_CSR_IWDGRSTF | RCC_CSR_SFTRSTF |
                                   RCC_CSR_BORRSTF | RCC_CSR_PINRSTF | RCC_CSR_OBLRSTF;
    RCC->CSR = reset_flags | RCC_CSR_RMVF;
    volatile uint32_t& flag = bootloader_flag();
    const bool requested = (reset_flags & RCC_CSR_SFTRSTF) && flag == bootloader_flag_value();
    flag = 0;
    if ((reset_flags & any_reset) == 0) system_reset();
    if (!requested && !(reset_flags & (RCC_CSR_IWDGRSTF | RCC_CSR_WWDGRSTF))) return;

    RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;
    (void)RCC->APB2ENR;                             // until the clock is on
    SYSCFG->MEMRMP = 1;                             // the system memory at address 0, where its vectors are looked for
    __asm__ volatile("dsb\nisb");
    const uint32_t* vectors = reinterpret_cast<const uint32_t*>(rom);
    const uint32_t stack = vectors[0], entry = vectors[1];
    __asm__ volatile("msr msp, %0\n bx %1" : : "r"(stack), "r"(entry));
    __builtin_unreachable();
}

// A load or store at an address that may have nothing behind it, for a
// debugger's memory access. Bus faults of data accesses are ignored for its
// duration, which needs the faults and with them every interrupt masked: about
// 30 cpu cycles. False if the access faulted.
template <typename Access>
inline bool memory_access(Access access) {
    constexpr uint32_t bus_faults = SCB_CFSR_BUSFAULTSR_Msk;
    __asm__ volatile("cpsid f");
    SCB->CFSR = bus_faults;                         // flags of the past
    SCB->CCR |= SCB_CCR_BFHFNMIGN_Msk;
    access();
    __asm__ volatile("dsb\nisb");                   // a fault of a buffered write arrives here
    const bool fault = (SCB->CFSR & bus_faults) != 0;
    SCB->CFSR = bus_faults;
    SCB->CCR &= ~SCB_CCR_BFHFNMIGN_Msk;
    __asm__ volatile("cpsie f");
    return !fault;
}

// A block in the widest accesses that fit: a byte and a half word up to a
// word boundary, words, then a half word and a byte for what is left. A word
// that is read or written as one stays whole next to an interrupt, and a
// peripheral register gets the access it expects when the block is that
// register. Both return the bytes done before a fault.
constexpr uint32_t memory_access_size(uint32_t address, uint32_t left) {
    return (address & 1) || left < 2 ? 1 : (address & 2) || left < 4 ? 2
                                                                     : 4;
}
static_assert(memory_access_size(0, 8) == 4 && memory_access_size(4, 4) == 4 && memory_access_size(2, 6) == 2 &&
              memory_access_size(4, 3) == 2 && memory_access_size(1, 7) == 1 && memory_access_size(6, 1) == 1);

template <typename T>
inline bool memory_read_one(uint32_t address, uint8_t* data) {
    T value{};
    if (!memory_access([&] { value = *reinterpret_cast<const volatile T*>(address); })) return false;
    for (uint32_t byte = 0; byte < sizeof(T); byte++) data[byte] = static_cast<uint8_t>(value >> (8 * byte));
    return true;
}
inline uint32_t memory_read(uint32_t address, uint8_t* data, uint32_t length) {
    uint32_t done = 0;
    while (done < length) {
        const uint32_t size = memory_access_size(address + done, length - done);
        const bool ok = size == 4 ? memory_read_one<uint32_t>(address + done, data + done) : size == 2 ? memory_read_one<uint16_t>(address + done, data + done)
                                                                                                       : memory_read_one<uint8_t>(address + done, data + done);
        if (!ok) break;
        done += size;
    }
    return done;
}

template <typename T>
inline bool memory_write_one(uint32_t address, const uint8_t* data) {
    T value = 0;
    for (uint32_t byte = 0; byte < sizeof(T); byte++) value |= static_cast<T>(data[byte]) << (8 * byte);
    return memory_access([&] { *reinterpret_cast<volatile T*>(address) = value; });
}
inline uint32_t memory_write(uint32_t address, const uint8_t* data, uint32_t length) {
    uint32_t done = 0;
    while (done < length) {
        const uint32_t size = memory_access_size(address + done, length - done);
        const bool ok = size == 4 ? memory_write_one<uint32_t>(address + done, data + done) : size == 2 ? memory_write_one<uint16_t>(address + done, data + done)
                                                                                                        : memory_write_one<uint8_t>(address + done, data + done);
        if (!ok) break;
        done += size;
    }
    return done;
}

// The 96 bit unique device id as the 6 bytes that are the serial number:
// printed in this order as 12 hex digits it is what the bootloader and the
// obot_g474 firmware report
inline void system_serial_bytes(uint8_t serial[6]) {
    const uint32_t* uid = reinterpret_cast<const uint32_t*>(UID_BASE);
    const uint32_t word0 = uid[0] + uid[2];
    const uint32_t word1 = uid[1];
    for (int i = 0; i < 4; i++) serial[i] = word0 >> (24 - 8 * i);
    for (int i = 0; i < 2; i++) serial[4 + i] = word1 >> (24 - 8 * i);
}
inline void system_serial_number(char serial[13]) {
    constexpr char hex[] = "0123456789abcdef";
    uint8_t bytes[6];
    system_serial_bytes(bytes);
    for (int i = 0; i < 6; i++) {
        serial[2 * i] = hex[bytes[i] >> 4];
        serial[2 * i + 1] = hex[bytes[i] & 0xF];
    }
    serial[12] = 0;
}
}
