module;
#include <cstddef>
#include <cstdint>
#include "chrono_types.h"
#include "stm32g474xx.h"

export module device.usb;

export {
// The USB full speed device peripheral of an stm32g4 by its registers: the
// endpoints and the packet memory. What the packets mean is not in here, see
// obot3/usb/usb_device.cppm, which takes USBPort as its port.
//
// Every endpoint below usb_endpoints is open in both directions with packets
// of up to 64 bytes. A direction belongs to one context: the interrupt, or
// what starts the transmissions. The two can work on one endpoint at the same
// time without a lock, because the state bits of an endpoint register only
// change where a 1 is written: each context writes zeros for the other's.

inline constexpr int usb_endpoints = 3;
inline constexpr uint32_t usb_packet_size = 64;

enum class USBEndpointType : uint16_t {
    BULK      = USB_EP_BULK,
    CONTROL   = USB_EP_CONTROL,
    INTERRUPT = USB_EP_INTERRUPT,
};

// The packet memory: 1 KB in half words, addressed by the peripheral in bytes
// from its start. Transmissions have two buffers, so that the next packet can
// be put in place while the last one is on the bus. A receive buffer has room
// for the 2 bytes of the CRC, and its size goes in blocks of 32.
struct USBPacketMemory {
    struct {
        volatile uint16_t address_tx, count_tx, address_rx, count_rx;
    } table[8];
    struct {
        volatile uint16_t tx[2][usb_packet_size / 2];
        volatile uint16_t rx[96 / 2];
    } endpoint[usb_endpoints];
};
static_assert(sizeof(USBPacketMemory) <= 1024);
inline USBPacketMemory& usb_memory() { return *reinterpret_cast<USBPacketMemory*>(USB_PMAADDR); }

inline volatile uint16_t& usb_endpoint_register(int endpoint) {
    return *reinterpret_cast<volatile uint16_t*>(USB_BASE + 4 * endpoint);
}

// What a project can choose about its port
struct USBPortConfig {
    // tx_newest looks at the time, and leaves the waiting packet as it is within
    // packet_time of the last change. Without this a caller that comes closer than
    // that can send a packet that is half the next one; one that never does saves a few cycles.
    bool check_newest_time = true;
};

// The cycle counter as a std::chrono clock, for times below 25 s: its
// differences are right across the counter's end
struct USBCycleClock {
    using rep = uint32_t;
    using period = std::ratio<1, 170'000'000>;
    using duration = std::chrono::duration<rep, period>;
    using time_point = std::chrono::time_point<USBCycleClock>;
    static constexpr bool is_steady = true;
    static time_point now() noexcept { return time_point(duration(DWT->CYCCNT)); }
};

// Clock: a steady std::chrono clock for check_newest_time. With gcc a file that uses the port has
// to include chrono_types.h itself: chrono's operators do not come with the import
template <USBPortConfig config = USBPortConfig{}, typename Clock = USBCycleClock>
struct BasicUSBPort {
    static_assert(Clock::is_steady);
    static constexpr uint32_t packet_size = usb_packet_size;
    static constexpr USBEndpointType bulk = USBEndpointType::BULK, control = USBEndpointType::CONTROL;
    static constexpr uint32_t rx_blocks = USB_COUNT0_RX_BLSIZE | 2 << USB_COUNT0_RX_NUM_BLOCK_Pos;     // 96 bytes
    // A packet of 64 bytes is 45 us on the bus, with its token and handshake under 50
    static constexpr std::chrono::microseconds packet_time{60};
    static constexpr uint32_t packet_time_us = packet_time.count();

    static inline uint8_t next_buffer[usb_endpoints];       // of tx, the one that is not in use
    static inline volatile uint32_t errors, resets;

    // Sets the bits of mask to value: they are toggle bits. The two flags of a
    // finished transfer are cleared by a 0, so they are written as 1.
    static void toggle(int endpoint, uint16_t mask, uint16_t value) {
        volatile uint16_t& r = usb_endpoint_register(endpoint);
        const uint16_t now = r;
        r = (now & (USB_EP_T_FIELD | USB_EP_KIND | USB_EPADDR_FIELD)) | USB_EP_CTR_RX | USB_EP_CTR_TX | ((now ^ value) & mask);
    }
    static void clear_flag(int endpoint, uint16_t flag) {
        volatile uint16_t& r = usb_endpoint_register(endpoint);
        r = (r & (USB_EP_T_FIELD | USB_EP_KIND | USB_EPADDR_FIELD)) | ((USB_EP_CTR_RX | USB_EP_CTR_TX) & ~flag);
    }

    // The clocks of the USB and the CRS are on. Not on the bus until connect().
    static void start() {
        // the 48 MHz oscillator, trimmed to the host's 1 ms frames
        RCC->CCIPR &= ~RCC_CCIPR_CLK48SEL_Msk;
        CRS->CFGR = 2 << CRS_CFGR_SYNCSRC_Pos | 34 << CRS_CFGR_FELIM_Pos | (48'000 - 1) << CRS_CFGR_RELOAD_Pos;
        CRS->CR |= CRS_CR_AUTOTRIMEN | CRS_CR_CEN;

        USB->CNTR = USB_CNTR_FRES;                          // out of power down, still in reset
        const uint32_t start = DWT->CYCCNT;
        while (DWT->CYCCNT - start < 2 * 170);              // 1 us for the transceiver
        USB->CNTR = 0;
        USB->ISTR = 0;
        USB->BTABLE = 0;
        USB->DADDR = 0;
        USB->CNTR = USB_CNTR_RESETM | USB_CNTR_CTRM | USB_CNTR_ERRM;
    }
    static void connect() { USB->BCDR |= USB_BCDR_DPPU; }
    static void disconnect() { USB->BCDR &= ~USB_BCDR_DPPU; }

    static void set_address(uint8_t address) { USB->DADDR = USB_DADDR_EF | address; }

    // Ready to receive and with nothing to send
    static void open(int endpoint, USBEndpointType type) {
        auto& entry = usb_memory().table[endpoint];
        auto& buffer = usb_memory().endpoint[endpoint];
        toggle(endpoint, USB_EPTX_STAT | USB_EPRX_STAT, USB_EP_TX_DIS | USB_EP_RX_DIS);
        usb_endpoint_register(endpoint) = static_cast<uint16_t>(type) | endpoint;     // the flags too
        entry.address_tx = memory_address(buffer.tx[0]);
        entry.count_tx = 0;
        entry.address_rx = memory_address(buffer.rx);
        entry.count_rx = rx_blocks;
        next_buffer[endpoint] = 1;
        toggle(endpoint, USB_EPTX_STAT | USB_EP_DTOG_TX | USB_EPRX_STAT | USB_EP_DTOG_RX, USB_EP_TX_NAK | USB_EP_RX_VALID);
    }
    static void close(int endpoint) { toggle(endpoint, USB_EPTX_STAT | USB_EPRX_STAT, USB_EP_TX_DIS | USB_EP_RX_DIS); }

    // A packet waits for the host, or is on the bus
    static bool tx_busy(int endpoint) { return (usb_endpoint_register(endpoint) & USB_EPTX_STAT) == USB_EP_TX_VALID; }
    static bool tx_open(int endpoint) { return (usb_endpoint_register(endpoint) & USB_EPTX_STAT) == USB_EP_TX_NAK; }

    // The endpoint is not busy
    static void tx_start(int endpoint, const uint8_t* data, uint32_t length) {
        const int n = next_buffer[endpoint];
        write(usb_memory().endpoint[endpoint].tx[n], data, length);
        auto& entry = usb_memory().table[endpoint];
        entry.address_tx = memory_address(usb_memory().endpoint[endpoint].tx[n]);
        entry.count_tx = length;
        next_buffer[endpoint] = n ^ 1;
        toggle(endpoint, USB_EPTX_STAT, USB_EP_TX_VALID);
    }

    // The newest packet takes the place of one that the host has not asked
    // for. The peripheral reads the buffer's address when the host's request
    // comes in, so a packet that is on the bus is finished from its own
    // buffer, and the change is a single store. Nothing is cancelled and
    // nothing is waited for. For packets that all have the same length. Within
    // packet_time of the last change the one before that can still be on the
    // bus, from the buffer that would be written now: the packet that waits
    // stays then, or with check_newest_time off the caller sees to that. False
    // if the endpoint is not open.
    static bool tx_newest(int endpoint, const uint8_t* data, uint32_t length) {
        if (!tx_busy(endpoint)) {
            if (!tx_open(endpoint)) return false;
            tx_start(endpoint, data, length);
            return true;
        }
        if constexpr (config.check_newest_time) {
            constexpr typename Clock::duration gap = packet_time;
            const auto now = Clock::now();
            if (now - last_change[endpoint] < gap) return true;
            last_change[endpoint] = now;
        }
        const int n = next_buffer[endpoint];
        write(usb_memory().endpoint[endpoint].tx[n], data, length);
        usb_memory().table[endpoint].address_tx = memory_address(usb_memory().endpoint[endpoint].tx[n]);
        next_buffer[endpoint] = n ^ 1;
        // the host has taken the other one in between: this one has to be offered
        if (tx_open(endpoint)) toggle(endpoint, USB_EPTX_STAT, USB_EP_TX_VALID);
        return true;
    }

    // Takes back a packet that the host has not asked for. It may be on the
    // bus just now, and its end changes the state bits again: call this again
    // after packet_time_us, until it returns true without having had to do anything.
    static bool tx_cancel(int endpoint) {
        if (!tx_busy(endpoint)) return true;
        toggle(endpoint, USB_EPTX_STAT, USB_EP_TX_NAK);
        return false;
    }

    // Received: the packet's length, its bytes, and ready for the next one
    static uint32_t rx_length(int endpoint) { return usb_memory().table[endpoint].count_rx & USB_COUNT0_RX_COUNT0_RX; }
    static void rx_read(int endpoint, uint8_t* data, uint32_t length) {
        const volatile uint16_t* from = usb_memory().endpoint[endpoint].rx;
        for (uint32_t i = 0; i + 1 < length; i += 2) {
            const uint16_t word = *from++;
            data[i] = word;
            data[i + 1] = word >> 8;
        }
        if (length & 1) data[length - 1] = *from;
    }
    static void rx_accept(int endpoint) { toggle(endpoint, USB_EPRX_STAT, USB_EP_RX_VALID); }

    static void tx_stall(int endpoint) { toggle(endpoint, USB_EPTX_STAT, USB_EP_TX_STALL); }
    static void rx_stall(int endpoint) { toggle(endpoint, USB_EPRX_STAT, USB_EP_RX_STALL); }
    static bool tx_stalled(int endpoint) { return (usb_endpoint_register(endpoint) & USB_EPTX_STAT) == USB_EP_TX_STALL; }
    static bool rx_stalled(int endpoint) { return (usb_endpoint_register(endpoint) & USB_EPRX_STAT) == USB_EP_RX_STALL; }
    // The end of a stall also starts the data toggle over
    static void tx_restart(int endpoint) { toggle(endpoint, USB_EPTX_STAT | USB_EP_DTOG_TX, USB_EP_TX_NAK); }
    static void rx_restart(int endpoint) { toggle(endpoint, USB_EPRX_STAT | USB_EP_DTOG_RX, USB_EP_RX_VALID); }

    // Everything that has happened, for the USB_LP interrupt:
    //   device.reset()                 the host has reset the bus
    //   device.received(endpoint, setup)
    //   device.sent(endpoint)
    template <typename Device>
    static void interrupt(Device& device) {
        // The flags are cleared by writing 0 to them alone. A read, change
        // and write would also clear one that comes up in between.
        uint32_t status = USB->ISTR;
        if (status & USB_ISTR_ERR) {
            USB->ISTR = static_cast<uint16_t>(~USB_ISTR_ERR);
            errors = errors + 1;                            // the peripheral repeats the packet itself
        }
        if (status & USB_ISTR_RESET) {
            USB->ISTR = static_cast<uint16_t>(~USB_ISTR_RESET);
            resets = resets + 1;
            device.reset();
            return;
        }
        while ((status = USB->ISTR) & USB_ISTR_CTR) {
            const int endpoint = status & USB_ISTR_EP_ID;
            const uint16_t state = usb_endpoint_register(endpoint);
            if (state & USB_EP_CTR_TX) {                    // before what was received: that comes after it on endpoint 0
                clear_flag(endpoint, USB_EP_CTR_TX);
                device.sent(endpoint);
            }
            if (state & USB_EP_CTR_RX) {
                clear_flag(endpoint, USB_EP_CTR_RX);
                device.received(endpoint, (state & USB_EP_SETUP) != 0);
            }
        }
    }

 private:
    static inline typename Clock::time_point last_change[usb_endpoints];        // for check_newest_time

    static uint16_t memory_address(const volatile uint16_t* p) {
        return reinterpret_cast<uint32_t>(p) - USB_PMAADDR;
    }
    static void write(volatile uint16_t* to, const uint8_t* data, uint32_t length) {
        for (uint32_t i = 0; i < length; i += 2) {
            *to++ = static_cast<uint16_t>(data[i] | (i + 1 < length ? data[i + 1] << 8 : 0));
        }
    }
};
using USBPort = BasicUSBPort<>;
}
