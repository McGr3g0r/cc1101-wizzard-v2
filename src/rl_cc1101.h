//------------------------------------------------------------------------------------------------------------------
// Author: Grzegorz Rajtar
// e-mail: mcgregor@blackmesaeast.com.pl
// (c) 2026
// Modified: 2026-11-25
//------------------------------------------------------------------------------------------------------------------
#ifndef __RL_CC1101_H__
#define __RL_CC1101_H__
//------------------------------------------------------------------------------------------------------------------
// Flat C-style shim over RadioLib's CC1101 driver.
//
// RadioLib defines a class named CC1101 in the global namespace, which clashes
// with this firmware's own CC1101 wrapper class. To avoid the clash, RadioLib
// is included ONLY in rl_cc1101.cpp (its own translation unit); the rest of the
// firmware talks to it exclusively through these plain functions, which expose
// no RadioLib types. The CC1101 wrapper (cc1101.ino) calls these.
//------------------------------------------------------------------------------------------------------------------
#include <stdint.h>
#include <stddef.h>   // size_t
//------------------------------------------------------------------------------------------------------------------
// lifecycle
bool rl_begin(int csPin, int gdo0Pin, int gdo2Pin,
              float freqMhz, float brKbps, float devKhz, float rxbwKhz,
              int pwrDbm, int preambleBits);
void rl_reset(void);
bool rl_present(void);
int  rl_begin_status(void);   // RadioLib begin() return code (diagnostic)
int  rl_version(void);
int  rl_partnum(void);
int  rl_get_reg(int addr);            // read one CC1101 config register (diagnostic)
void rl_get_patable(uint8_t* out2);   // read PATABLE[0] and PATABLE[1]
int  rl_set_ook_patable(int powerByte); // IDLE->write FREND0+PATABLE{0,byte}->read back [1] (diagnostic)
// Map a dBm value to the CC1101 PATABLE power byte for the CURRENT frequency
// band, using the TI/ELECHOUSE recommended tables (so OOK output matches the
// old ELECHOUSE build). Band is picked from the last frequency set.
uint8_t rl_power_byte_for_dbm(int dbm);
// Arm the chip for clean 100% OOK before a GDO0-driven direct transmit:
// IDLE -> force ASK/OOK mod format -> FREND0=0x11 (PA_POWER=1) ->
// PATABLE={0x00, byte(dbm)}. Space = carrier fully off, mark = full power.
// This reproduces what the ELECHOUSE setCCMode(0)/setModulation path did
// implicitly before every transmit. Leaves the chip in standby.
void rl_arm_ook_tx(int dbm);
//------------------------------------------------------------------------------------------------------------------
// parameters (high-level, handled by RadioLib)
void rl_set_freq_mhz(float mhz);
// Ported from ELECHOUSE's Calibrate()/setMHZ(): sets the FSCTRL0 frequency-trim
// register (RadioLib's setFrequency() never touches it, so it stays 0) and
// applies CC1101's documented above-threshold TEST0/FSCAL2 VCO calibration
// workaround for the upper part of each ISM sub-band. Called automatically by
// rl_set_freq_mhz(); exposed in case a caller needs to reapply it explicitly.
void rl_apply_freq_calibration(float mhz);
void rl_set_bitrate_kbps(float kbps);
void rl_set_dev_khz(float khz);
void rl_set_rxbw_khz(float khz);
void rl_set_power_dbm(int dbm);
void rl_set_syncword(uint8_t hi, uint8_t lo);
void rl_set_ook(bool en);
//------------------------------------------------------------------------------------------------------------------
// parameters (raw CC1101 registers, to preserve the firmware's full control)
void rl_set_modformat(int modIndex);   // 0=2FSK 1=GFSK 3=4FSK 4=MSK (OOK uses rl_set_ook)
void rl_set_channel(int ch);
void rl_set_chanspc_hz(long hz);
void rl_set_whitening(bool en);
void rl_set_manchester(bool en);
void rl_set_fec(bool en);
void rl_set_sync_mode(int mode0_7);
void rl_set_pktformat(int fmt0_3);
void rl_set_pktlenmode(int mode0_3);
void rl_set_pktlen(int len);
void rl_set_crc(bool en);
void rl_set_crc_autoflush(bool en);
void rl_set_dcfilt_off(bool off);
void rl_set_num_preamble(int idx0_7);
void rl_set_pqt(int pqt0_7);
void rl_set_append_status(bool en);
void rl_set_addr(int addr);
void rl_set_addr_chk(int chk0_3);
//------------------------------------------------------------------------------------------------------------------
// status
float rl_get_rssi(void);
int   rl_get_lqi(void);
//------------------------------------------------------------------------------------------------------------------
// RX/TX state
void rl_set_rx_plain(void);    // plain RX strobe for framings the packet engine does not handle
void rl_set_rx_direct(void);   // async direct RX, raw data on GDO0 (for OOK pulse capture)
void rl_set_tx_direct(void);   // async direct TX, data driven on GDO0
// Wait (bounded by timeoutUs) until MARCSTATE reports TX, i.e. the frequency
// synthesizer calibration triggered by STX (FS_AUTOCAL = IDLE->RX/TX, ~800us)
// has finished and the PA is actually keyed by GDO0. Returns true if TX was
// reached, false on timeout.
bool rl_wait_tx_ready(uint32_t timeoutUs);
void rl_idle(void);            // standby
//------------------------------------------------------------------------------------------------------------------
// data
int  rl_transmit(const uint8_t* buf, int len);           // blocking RadioLib packet transmit, 0 = ok (used by 'jam')
// Hardware-clocked raw bitstream TX via continuous FIFO refill, no 255B cap,
// no preamble/sync framing - see the implementation comment for details.
// Caller must have already called rl_arm_ook_tx()/armOokTx() for OOK.
// Returns 0 on success, -1 bad args, -2 underrun/stall, -4 chip never reached
// IDLE before transmit.
int  rl_transmit_raw_bits(const uint8_t* data, size_t nbytes);
//------------------------------------------------------------------------------------------------------------------
// Hardware packet engine (CC1101 packet handler + 64-byte FIFOs).
//
// Uses the chip's own framing: preamble, sync word, optional length byte,
// optional address byte, payload, optional CRC-16 (plus whitening, Manchester
// and FEC if enabled), and on RX the optional appended status bytes
// (RSSI, LQI|CRC_OK). The caller only supplies/receives the payload.
//
// The framing configuration is read back from the chip registers (PKTCTRL0,
// PKTCTRL1, PKTLEN) at the start of every TX and on every RX arm, so it can
// never disagree with what the hardware actually does. RadioLib's own
// transmit()/readData() are NOT used: they keep a cached copy of the length
// mode and CRC setting that goes stale when the firmware writes those
// registers directly, and their RX path only handles packets that fit into
// the 64-byte FIFO in one go. Both TX and RX here refill/drain the FIFO while
// the packet is on air, so packets up to the 255-byte length limit work.
//
// Supported: PKT_FORMAT = normal (FIFO), LENGTH_CONFIG = fixed or variable.
// Infinite length is the unframed raw-bitstream path (rl_transmit_raw_bits).
//------------------------------------------------------------------------------------------------------------------
#define RL_PKT_MAX_PAYLOAD 255
//------------------------------------------------------------------------------------------------------------------
// rl_pkt_tx() / rl_pkt_rx_start() result codes
#define RL_PKT_OK              0
#define RL_PKT_ERR_NO_RADIO   -1
#define RL_PKT_ERR_FORMAT     -2   // PKT_FORMAT is not normal/FIFO, or length mode is infinite
#define RL_PKT_ERR_LENGTH     -3   // payload length does not fit the configured framing
#define RL_PKT_ERR_TIMEOUT    -4   // chip did not finish transmitting in time
#define RL_PKT_ERR_UNDERFLOW  -5   // TX FIFO ran empty mid-packet (SPI could not keep up)
#define RL_PKT_ERR_CALIB      -6   // synthesizer never reached TX after STX
//------------------------------------------------------------------------------------------------------------------
// rl_pkt_rx_poll() result codes
#define RL_PKT_RX_NONE         0   // nothing finished yet
#define RL_PKT_RX_PACKET       1   // a complete packet was copied to *out
#define RL_PKT_RX_OVERFLOW    -1   // RX FIFO overflowed (MCU drained too slowly), packet lost
#define RL_PKT_RX_DROPPED     -2   // packet started but was not completed (filtered by
                                   // the chip: address/length/CRC auto-flush, or stalled)
//------------------------------------------------------------------------------------------------------------------
typedef struct
{
   uint8_t lenMode;     // 0 fixed, 1 variable, 2 infinite (PKTCTRL0.LENGTH_CONFIG)
   uint8_t pktFormat;   // 0 normal/FIFO, 1 sync serial, 2 random, 3 async serial
   uint8_t pktLen;      // PKTLEN: fixed length, or max length in variable mode
   bool    crcEn;
   bool    crcAutoflush;
   bool    whitening;
   bool    appendStatus;
   uint8_t addrChk;     // 0 none, 1 addr, 2 addr+0x00, 3 addr+0x00+0xFF
   uint8_t addr;
   uint8_t syncMode;    // MDMCFG2.SYNC_MODE
   uint8_t sync1;
   uint8_t sync0;
   bool    manchester;
   bool    fec;
   uint8_t numPreamble; // MDMCFG1.NUM_PREAMBLE index (0..7 = 2,3,4,6,8,12,16,24 bytes)
   uint8_t pqt;
} rl_pkt_cfg_t;
//------------------------------------------------------------------------------------------------------------------
typedef struct
{
   uint8_t  data[RL_PKT_MAX_PAYLOAD];
   int      len;        // payload length (without length/address/status bytes)
   int      addr;       // address byte, or -1 when address check is off
   int      rssi;       // dBm
   int      lqi;        // 0..127
   bool     crcEn;      // CRC was enabled for this packet
   bool     crcOk;      // CRC_OK flag (only meaningful when crcEn)
   uint32_t tsMs;       // millis() when the packet was completed
} rl_pkt_t;
//------------------------------------------------------------------------------------------------------------------
void rl_pkt_get_cfg(rl_pkt_cfg_t* cfg);     // read the framing straight from the chip registers
// Blocking packet transmit of 'len' payload bytes. 'addr' is the address
// byte to put in the frame when address check is enabled (ignored otherwise).
// Leaves the chip in IDLE. Returns RL_PKT_OK or RL_PKT_ERR_*.
int  rl_pkt_tx(const uint8_t* payload, int len, uint8_t addr);
int  rl_pkt_rx_start(void);                 // arm packet RX; RL_PKT_OK or RL_PKT_ERR_*
void rl_pkt_rx_stop(void);                  // disarm and go to IDLE
bool rl_pkt_rx_armed(void);
// Non-blocking: drain the RX FIFO and return RL_PKT_RX_*. Call it often (at
// least once per ~60 byte-times on air) while a packet may be arriving.
int  rl_pkt_rx_poll(rl_pkt_t* out);
//------------------------------------------------------------------------------------------------------------------
// Spectrum sweep primitives (driven by radio_sweep.ino).
//
// The synthesizer is calibrated ONCE per sweep point and the result (FSCAL3,
// FSCAL2, FSCAL1) is stored with the point; while sweeping, every hop just
// writes the frequency + stored calibration and strobes RX with automatic
// calibration disabled (MCSM0.FS_AUTOCAL = 0). That cuts a hop from ~800 us
// (IDLE->RX with calibration) to ~75 us (IDLE->RX without). This is the
// "calibrate each channel once, store FSCAL3..1" scheme from the CC1101
// datasheet's frequency-hopping section. Each point also carries the same
// per-frequency FSCTRL0 / TEST0 trim rl_set_freq_mhz() applies.
//------------------------------------------------------------------------------------------------------------------
typedef struct
{
   uint8_t fsctrl0, freq2, freq1, freq0;   // REG 0x0C..0x0F, written in one burst
   uint8_t test0;
   uint8_t fscal3, fscal2, fscal1;         // REG 0x23..0x25, filled by calibration
} rl_sweep_pt_t;
//------------------------------------------------------------------------------------------------------------------
// 0 = Hz outside 300-348 / 387-464 / 779-928 MHz, else band 1..3 (both sweep
// ends must be in the same band: the VCO cannot be calibrated across bands).
int     rl_sweep_band(uint32_t hz);
bool    rl_sweep_begin(void);                         // idle, disarm packet RX, GDO0 hi-Z, FS_AUTOCAL off
void    rl_sweep_end(void);                           // idle, restore MCSM0 / TEST0 / FSCTRL0
void    rl_sweep_prepare(rl_sweep_pt_t* p, uint32_t hz);   // fill frequency + trims (no SPI)
void    rl_sweep_cal_start(const rl_sweep_pt_t* p);   // IDLE, write freq + trims, SCAL (~720 us)
bool    rl_sweep_cal_poll(rl_sweep_pt_t* p);          // true once calibration finished; stores FSCAL3..1
void    rl_sweep_tune(const rl_sweep_pt_t* p);        // IDLE, write freq + trims + FSCAL3..1, SRX (no calibration)
uint8_t rl_sweep_rssi_raw(void);                      // RSSI register, raw two's complement
//------------------------------------------------------------------------------------------------------------------
#endif// __RL_CC1101_H__
//------------------------------------------------------------------------------------------------------------------
