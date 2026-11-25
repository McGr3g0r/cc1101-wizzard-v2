//------------------------------------------------------------------------------------------------------------------
// Author: Grzegorz Rajtar
// e-mail: mcgregor@blackmesaeast.com.pl
// (c) 2026
// Modified: 2026-11-25
//------------------------------------------------------------------------------------------------------------------
// RadioLib shim - the ONLY translation unit that includes RadioLib. See rl_cc1101.h.
//------------------------------------------------------------------------------------------------------------------
#include <Arduino.h>
#include <SPI.h>
#include <RadioLib.h>
#include "rl_cc1101.h"
//------------------------------------------------------------------------------------------------------------------
// RadioLib's SPIsetRegValue/SPIgetRegValue are 'protected'. Subclass to expose
// them so the shim can do raw CC1101 register access for parameters that have
// no high-level RadioLib setter.
class RLCC1101 : public CC1101 {
  public:
    RLCC1101(Module* m) : CC1101(m) {}
    using CC1101::SPIsetRegValue;
    using CC1101::SPIgetRegValue;
    using CC1101::getMod;
};
//------------------------------------------------------------------------------------------------------------------
static Module*   s_mod    = nullptr;
static RLCC1101* s_radio  = nullptr;   // RadioLib's CC1101 (not the firmware's wrapper)
static bool     s_ok     = false;
static int      s_beginSt = 0;         // RadioLib begin() return code (diagnostic)
static float    s_freqMhz = 433.92f;   // last frequency set; picks the PA band table
static float    s_brKbps  = 9.6f;      // last bit rate set; sizes the packet engine timeouts
// Packet engine RX state (see the "Hardware packet engine" section at the end).
// Declared up here so every function that takes the chip out of packet RX
// (direct modes, raw-bits TX, packet TX, idle) can disarm it.
static struct
{
   bool     armed;
   uint8_t  lenMode;      // 0 fixed, 1 variable
   uint8_t  addrChk;      // PKTCTRL1.ADR_CHK
   uint8_t  pktLen;       // PKTLEN
   bool     append;       // PKTCTRL1.APPEND_STATUS
   bool     crcEn;        // PKTCTRL0.CRC_EN
   bool     hasSync;      // SYNC_MODE uses a sync word (PKTSTATUS.SFD is meaningful)
   uint8_t  noSync;       // consecutive polls in RX, mid-packet, with SFD = 0
   int      body;         // [address] + payload byte count of the current packet, -1 = not known yet
   int      need;         // body + status bytes, -1 = not known yet
   int      got;          // bytes already drained into buf
   uint32_t lastMs;       // millis() of the last FIFO progress
   uint32_t stallMs;      // max silence inside a packet before it is declared dropped
   uint8_t  buf[1 + RL_PKT_MAX_PAYLOAD + 2];   // [address] payload [RSSI LQI|CRC_OK]
} s_rx;
//------------------------------------------------------------------------------------------------------------------
// CC1101::SPIwriteRegisterBurst()/SPIreadRegisterBurst() are 'protected' (same
// situation as SPIsetRegValue/SPIgetRegValue above, and as SPIsendCommand used
// by rl_strobe() further down) - not reachable from this free function. Their
// own bodies just OR in RADIOLIB_CC1101_CMD_BURST and forward to the PUBLIC
// Module-level method of the same name, so that is replicated here directly.
// This must NOT be replaced with a plain call to the public Module method
// without the OR: that omits the burst bit, which is not a valid multi-byte
// burst access on real CC1101 silicon (confirmed the hard way - see the
// playfifo debugging history for rl_transmit_raw_bits() further down).
static void rl_burst_write(uint8_t reg, const uint8_t* data, size_t len)
{
   s_radio->getMod()->SPIwriteRegisterBurst((uint8_t)(reg | RADIOLIB_CC1101_CMD_BURST), data, len);
}
static void rl_burst_read(uint8_t reg, uint8_t numBytes, uint8_t* inBytes)
{
   s_radio->getMod()->SPIreadRegisterBurst((uint8_t)(reg | RADIOLIB_CC1101_CMD_BURST), numBytes, inBytes);
}
//------------------------------------------------------------------------------------------------------------------
static bool rl_known_version(int v)
{
   // accept any CC1101 version RadioLib recognises (incl. clones)
   return v == 0x14 || v == 0x04 || v == 0x17 || v == 0x03;
}
//------------------------------------------------------------------------------------------------------------------
bool rl_begin(int csPin, int gdo0Pin, int gdo2Pin,
              float freqMhz, float brKbps, float devKhz, float rxbwKhz,
              int pwrDbm, int preambleBits)
{
   if (s_radio == nullptr)
   {
      s_mod   = new Module((uint32_t)csPin, (uint32_t)gdo0Pin, RADIOLIB_NC, (uint32_t)gdo2Pin, SPI);
      s_radio = new RLCC1101(s_mod);
   }
   s_freqMhz = freqMhz;
   s_brKbps  = brKbps;
   s_beginSt = s_radio->begin(freqMhz, brKbps, devKhz, rxbwKhz, (int8_t)pwrDbm, (uint8_t)preambleBits);
   // "present" means a CC1101 actually answered on SPI with a valid chip
   // version. begin() can still return a non-fatal error from one of its
   // range-checked setters even though the chip is there and config() ran;
   // default_init() reapplies the full configuration afterwards.
   int ver = s_radio->SPIgetRegValue(RADIOLIB_CC1101_REG_VERSION);
   s_ok = rl_known_version(ver);
   return s_ok;
}
//------------------------------------------------------------------------------------------------------------------
void rl_reset(void)    { if (s_radio) s_radio->reset(); }
bool rl_present(void)  { return s_ok; }
int  rl_begin_status(void) { return s_beginSt; }
int  rl_version(void)  { return s_radio ? s_radio->SPIgetRegValue(RADIOLIB_CC1101_REG_VERSION) : 0; }
int  rl_partnum(void)  { return s_radio ? s_radio->SPIgetRegValue(RADIOLIB_CC1101_REG_PARTNUM) : 0; }
//------------------------------------------------------------------------------------------------------------------
// Diagnostics: read a single config register, and the two OOK PATABLE entries.
int  rl_get_reg(int addr) { return s_radio ? (int)s_radio->SPIgetRegValue((uint8_t)addr) : -1; }
void rl_get_patable(uint8_t* out2)
{
   out2[0] = 0; out2[1] = 0;
   if (!s_radio) return;
   uint8_t t[8] = {0};
   // PATABLE is a special 8-byte register at 0x3E; burst-read it
   rl_burst_read(RADIOLIB_CC1101_REG_PATABLE, 8, t);
   out2[0] = t[0];
   out2[1] = t[1];
}
// Diagnostic: force IDLE, set FREND0=0x11 and PATABLE={0x00, powerByte}, then
// read PATABLE back and return entry [1], so we can tell if the write sticks.
int rl_set_ook_patable(int powerByte)
{
   if (!s_radio) return -1;
   s_radio->standby();
   s_radio->SPIsetRegValue(RADIOLIB_CC1101_REG_FREND0, 0x11);
   uint8_t pa[2] = { 0x00, (uint8_t)powerByte };
   rl_burst_write(RADIOLIB_CC1101_REG_PATABLE, pa, 2);
   uint8_t t[8] = {0};
   rl_burst_read(RADIOLIB_CC1101_REG_PATABLE, 8, t);
   return t[1];
}
//------------------------------------------------------------------------------------------------------------------
// TI/ELECHOUSE recommended PATABLE power bytes, per band. Index order matches
// the dBm breakpoints used in rl_power_byte_for_dbm() below. These are the same
// values the old ELECHOUSE build used, so OOK output level is preserved.
//                              -30   -20   -15   -10    0     5     7    >7
static const uint8_t PA_315[8] = {0x12,0x0D,0x1C,0x34,0x51,0x85,0xCB,0xC2};
static const uint8_t PA_433[8] = {0x12,0x0E,0x1D,0x34,0x60,0x84,0xC8,0xC0};
//                              -30   -20   -15   -10   -6    0     5     7    10   >10
static const uint8_t PA_868[10]= {0x03,0x17,0x1D,0x26,0x37,0x50,0x86,0xCD,0xC5,0xC0};
static const uint8_t PA_915[10]= {0x03,0x0E,0x1E,0x27,0x38,0x8E,0x84,0xCC,0xC3,0xC0};
//------------------------------------------------------------------------------------------------------------------
uint8_t rl_power_byte_for_dbm(int dbm)
{
   float f = s_freqMhz;
   // 300-348 and 387-464 MHz bands: 8-entry tables, coarse steps
   if (f <= 348.0f || (f >= 378.0f && f <= 464.0f))
   {
      const uint8_t* t = (f <= 348.0f) ? PA_315 : PA_433;
      int i;
      if      (dbm <= -30) i = 0;
      else if (dbm <= -20) i = 1;
      else if (dbm <= -15) i = 2;
      else if (dbm <= -10) i = 3;
      else if (dbm <=   0) i = 4;
      else if (dbm <=   5) i = 5;
      else if (dbm <=   7) i = 6;
      else                 i = 7;
      return t[i];
   }
   // 779-928 MHz: 10-entry tables, finer steps (split 868 vs 915 at 900 MHz)
   const uint8_t* t = (f < 900.0f) ? PA_868 : PA_915;
   int i;
   if      (dbm <= -30) i = 0;
   else if (dbm <= -20) i = 1;
   else if (dbm <= -15) i = 2;
   else if (dbm <= -10) i = 3;
   else if (dbm <=  -6) i = 4;
   else if (dbm <=   0) i = 5;
   else if (dbm <=   5) i = 6;
   else if (dbm <=   7) i = 7;
   else if (dbm <=  10) i = 8;
   else                 i = 9;
   return t[i];
}
//------------------------------------------------------------------------------------------------------------------
void rl_arm_ook_tx(int dbm)
{
   if (!s_radio) return;
   s_radio->standby();
   // force ASK/OOK modulation format (MDMCFG2[6:4]) in case something changed it
   s_radio->SPIsetRegValue(RADIOLIB_CC1101_REG_MDMCFG2,
                           RADIOLIB_CC1101_MOD_FORMAT_ASK_OOK, 6, 4);
   // FREND0.PA_POWER=1 so the modulator keys between PATABLE[0] and PATABLE[1]
   s_radio->SPIsetRegValue(RADIOLIB_CC1101_REG_FREND0, 0x11);
   // two-level OOK table: space = 0x00 (carrier off), mark = band power byte
   uint8_t pa[2] = { 0x00, rl_power_byte_for_dbm(dbm) };
   rl_burst_write(RADIOLIB_CC1101_REG_PATABLE, pa, 2);
}
//------------------------------------------------------------------------------------------------------------------
// ELECHOUSE's per-band FSCTRL0 trim table (SmartRC_CC1101.h clb1..clb4 defaults).
// Index 0=315MHz band, 1=433MHz band, 2=868MHz band, 3=915MHz band.
static const uint8_t FSCTRL0_TRIM[4][2] = { {24,28}, {31,38}, {65,76}, {77,79} };
//------------------------------------------------------------------------------------------------------------------
static uint8_t rl_map_u8(long x, long inMin, long inMax, long outMin, long outMax)
{
   // Integer map(), matching Arduino's map() exactly (including the implicit
   // float->long truncation ELECHOUSE's setMHZ(float) applies to its MHz
   // argument before interpolating - replicated here via the (long) cast at
   // the call site, not inside this helper).
   return (uint8_t)((x - inMin) * (outMax - outMin) / (inMax - inMin) + outMin);
}
//------------------------------------------------------------------------------------------------------------------
// Per-frequency trim values (shared by rl_apply_freq_calibration() and the
// spectrum sweep). Returns false when 'mhz' is in none of the trim bands.
// *test0 = -1 means "leave TEST0 as it is" (868/915 below the threshold).
static bool rl_freq_trim(float mhz, uint8_t* fsctrl0Out, int* test0Out, bool* aboveOut)
{
   long f = (long)mhz;   // ELECHOUSE's setMHZ() truncates the same way via map(int,...)
   uint8_t fsctrl0;
   bool aboveThresh;
   int band;   // 0=315, 1=433, 2=868, 3=915
   if      (mhz >= 300.0f && mhz <= 348.0f)   { band = 0; fsctrl0 = rl_map_u8(f, 300, 348, FSCTRL0_TRIM[0][0], FSCTRL0_TRIM[0][1]); aboveThresh = (mhz >= 322.88f); }
   else if (mhz >= 378.0f && mhz <= 464.0f)   { band = 1; fsctrl0 = rl_map_u8(f, 378, 464, FSCTRL0_TRIM[1][0], FSCTRL0_TRIM[1][1]); aboveThresh = (mhz >= 430.5f);  }
   else if (mhz >= 779.0f && mhz <= 899.99f)  { band = 2; fsctrl0 = rl_map_u8(f, 779, 899, FSCTRL0_TRIM[2][0], FSCTRL0_TRIM[2][1]); aboveThresh = (mhz >= 861.0f);  }
   else if (mhz >= 900.0f && mhz <= 928.0f)   { band = 3; fsctrl0 = rl_map_u8(f, 900, 928, FSCTRL0_TRIM[3][0], FSCTRL0_TRIM[3][1]); aboveThresh = true; }
   else return false;
   *fsctrl0Out = fsctrl0;
   *aboveOut   = aboveThresh;
   *test0Out   = aboveThresh ? 0x09 : ((band == 0 || band == 1) ? 0x0B : -1);
   return true;
}
//------------------------------------------------------------------------------------------------------------------
void rl_apply_freq_calibration(float mhz)
{
   if (!s_radio) return;
   uint8_t fsctrl0;
   int test0;
   bool aboveThresh;
   if (!rl_freq_trim(mhz, &fsctrl0, &test0, &aboveThresh)) return;   // out of range, nothing to apply

   // FSCTRL0: manual frequency-offset trim. Auto-calibration never touches this
   // register, so without this write it silently stays at the chip's reset
   // value (0) under RadioLib - a fixed, uncorrected offset versus the old
   // ELECHOUSE build, on the order of tens of kHz depending on band/frequency.
   s_radio->SPIsetRegValue(RADIOLIB_CC1101_REG_FSCTRL0, fsctrl0);

   // documented CC1101 VCO/charge-pump calibration workaround for the upper
   // portion of each sub-band (315/433 bands have a below-threshold branch too)
   if (test0 >= 0) s_radio->SPIsetRegValue(RADIOLIB_CC1101_REG_TEST0, (uint8_t)test0);
   if (aboveThresh)
   {
      uint8_t cur = (uint8_t)s_radio->SPIgetRegValue(RADIOLIB_CC1101_REG_FSCAL2);
      if (cur < 32) s_radio->SPIsetRegValue(RADIOLIB_CC1101_REG_FSCAL2, (uint8_t)(cur + 32));
   }
}
//------------------------------------------------------------------------------------------------------------------
void rl_set_freq_mhz(float mhz)
{
   s_freqMhz = mhz;
   if (!s_radio) return;
   s_radio->setFrequency(mhz);
   rl_apply_freq_calibration(mhz);
}
void rl_set_bitrate_kbps(float k)   { if (k > 0.0f) s_brKbps = k; if (s_radio) s_radio->setBitRate(k); }
void rl_set_dev_khz(float k)        { if (s_radio) s_radio->setFrequencyDeviation(k); }
void rl_set_rxbw_khz(float k)       { if (s_radio) s_radio->setRxBandwidth(k); }
void rl_set_power_dbm(int d)        { if (s_radio) s_radio->setOutputPower((int8_t)d); }
// Written straight to SYNC1/SYNC0. RadioLib's setSyncWord() is NOT used: it
// also forces MDMCFG2.SYNC_MODE to 16/16 (overriding 'syncmode') and rejects
// any sync word containing a 0x00 byte, which the CC1101 itself allows.
void rl_set_syncword(uint8_t h, uint8_t l)
{
   if (!s_radio) return;
   s_radio->SPIsetRegValue(RADIOLIB_CC1101_REG_SYNC1, h);
   s_radio->SPIsetRegValue(RADIOLIB_CC1101_REG_SYNC0, l);
}
void rl_set_ook(bool en)            { if (s_radio) s_radio->setOOK(en); }
//------------------------------------------------------------------------------------------------------------------
void rl_set_modformat(int modIndex)
{
   if (!s_radio) return;
   uint8_t v = RADIOLIB_CC1101_MOD_FORMAT_2_FSK;
   switch (modIndex)
   {
      case 0: v = RADIOLIB_CC1101_MOD_FORMAT_2_FSK; break;
      case 1: v = RADIOLIB_CC1101_MOD_FORMAT_GFSK;  break;
      case 3: v = RADIOLIB_CC1101_MOD_FORMAT_4_FSK; break;
      case 4: v = RADIOLIB_CC1101_MOD_FORMAT_MFSK;  break;  // CC1101 "MSK"
      default: v = RADIOLIB_CC1101_MOD_FORMAT_2_FSK; break;
   }
   s_radio->SPIsetRegValue(RADIOLIB_CC1101_REG_MDMCFG2, v, 6, 4);
}
//------------------------------------------------------------------------------------------------------------------
void rl_set_channel(int ch)         { if (s_radio) s_radio->SPIsetRegValue(RADIOLIB_CC1101_REG_CHANNR, (uint8_t)ch); }
void rl_set_whitening(bool en)      { if (s_radio) s_radio->SPIsetRegValue(RADIOLIB_CC1101_REG_PKTCTRL0, en ? RADIOLIB_CC1101_WHITE_DATA_ON : RADIOLIB_CC1101_WHITE_DATA_OFF, 6, 6); }
void rl_set_manchester(bool en)     { if (s_radio) s_radio->SPIsetRegValue(RADIOLIB_CC1101_REG_MDMCFG2, en ? RADIOLIB_CC1101_MANCHESTER_EN_ON : RADIOLIB_CC1101_MANCHESTER_EN_OFF, 3, 3); }
void rl_set_fec(bool en)            { if (s_radio) s_radio->SPIsetRegValue(RADIOLIB_CC1101_REG_MDMCFG1, en ? RADIOLIB_CC1101_FEC_ON : RADIOLIB_CC1101_FEC_OFF, 7, 7); }
void rl_set_sync_mode(int m)        { if (s_radio) s_radio->SPIsetRegValue(RADIOLIB_CC1101_REG_MDMCFG2, (uint8_t)(m & 0x07), 2, 0); }
void rl_set_pktformat(int f)        { if (s_radio) s_radio->SPIsetRegValue(RADIOLIB_CC1101_REG_PKTCTRL0, (uint8_t)((f & 0x03) << 4), 5, 4); }
void rl_set_pktlenmode(int m)       { if (s_radio) s_radio->SPIsetRegValue(RADIOLIB_CC1101_REG_PKTCTRL0, (uint8_t)(m & 0x03), 1, 0); }
void rl_set_pktlen(int len)         { if (s_radio) s_radio->SPIsetRegValue(RADIOLIB_CC1101_REG_PKTLEN, (uint8_t)len); }
void rl_set_crc(bool en)            { if (s_radio) s_radio->SPIsetRegValue(RADIOLIB_CC1101_REG_PKTCTRL0, en ? RADIOLIB_CC1101_CRC_ON : RADIOLIB_CC1101_CRC_OFF, 2, 2); }
void rl_set_crc_autoflush(bool en)  { if (s_radio) s_radio->SPIsetRegValue(RADIOLIB_CC1101_REG_PKTCTRL1, en ? RADIOLIB_CC1101_CRC_AUTOFLUSH_ON : RADIOLIB_CC1101_CRC_AUTOFLUSH_OFF, 3, 3); }
void rl_set_dcfilt_off(bool off)    { if (s_radio) s_radio->SPIsetRegValue(RADIOLIB_CC1101_REG_MDMCFG2, off ? RADIOLIB_CC1101_DEM_DCFILT_OFF : RADIOLIB_CC1101_DEM_DCFILT_ON, 7, 7); }
void rl_set_num_preamble(int idx)   { if (s_radio) s_radio->SPIsetRegValue(RADIOLIB_CC1101_REG_MDMCFG1, (uint8_t)((idx & 0x07) << 4), 6, 4); }
void rl_set_pqt(int pqt)            { if (s_radio) s_radio->SPIsetRegValue(RADIOLIB_CC1101_REG_PKTCTRL1, (uint8_t)((pqt & 0x07) << 5), 7, 5); }
void rl_set_append_status(bool en)  { if (s_radio) s_radio->SPIsetRegValue(RADIOLIB_CC1101_REG_PKTCTRL1, en ? RADIOLIB_CC1101_APPEND_STATUS_ON : RADIOLIB_CC1101_APPEND_STATUS_OFF, 2, 2); }
void rl_set_addr(int addr)          { if (s_radio) s_radio->SPIsetRegValue(RADIOLIB_CC1101_REG_ADDR, (uint8_t)addr); }
void rl_set_addr_chk(int chk)       { if (s_radio) s_radio->SPIsetRegValue(RADIOLIB_CC1101_REG_PKTCTRL1, (uint8_t)(chk & 0x03), 1, 0); }
//------------------------------------------------------------------------------------------------------------------
void rl_set_chanspc_hz(long hz)
{
   if (!s_radio) return;
   // CHANSPC: df = (Fxosc / 2^18) * (256 + M) * 2^E,  Fxosc = 26 MHz
   const double FXOSC = 26000000.0;
   for (int e = 0; e <= 3; e++)
   {
      double m = ((double)hz * 262144.0) / (FXOSC * (double)(1UL << e)) - 256.0;
      long mi = (long)(m + 0.5);
      if (mi >= 0 && mi <= 255)
      {
         s_radio->SPIsetRegValue(RADIOLIB_CC1101_REG_MDMCFG1, (uint8_t)e, 1, 0);
         s_radio->SPIsetRegValue(RADIOLIB_CC1101_REG_MDMCFG0, (uint8_t)mi, 7, 0);
         return;
      }
   }
}
//------------------------------------------------------------------------------------------------------------------
// Live values straight from the RSSI / LQI status registers. RadioLib's
// getRSSI()/getLQI() are NOT used: outside its direct mode they return the
// values cached from the last packet RadioLib itself read, not the channel.
static int rl_rssi_dbm(uint8_t raw);   // defined with the packet engine below
float rl_get_rssi(void) { return s_radio ? (float)rl_rssi_dbm((uint8_t)s_radio->SPIgetRegValue(RADIOLIB_CC1101_REG_RSSI)) : -128.0f; }
int   rl_get_lqi(void)  { return s_radio ? (int)(s_radio->SPIgetRegValue(RADIOLIB_CC1101_REG_LQI) & 0x7F) : 0; }
//------------------------------------------------------------------------------------------------------------------
// RadioLib's receiveDirect() switches the modem to "promiscuous" (sync word
// detection off, PQT 0, CRC off) only the FIRST time: it caches the flag and
// skips the writes afterwards. The packet paths (packet engine, setRX in
// packet mode, e.g. at the end of 'pulses play') restore the configured
// framing - sync mode 16/16 by default - so the next direct session would run
// with sync detection on (MDMCFG2 0x32 instead of 0x30) and the OOK monitor
// stopped catching anything. Force the promiscuous state on every entry, the
// same writes RadioLib does, so direct mode never depends on that cache.
static void rl_direct_promiscuous(void)
{
   s_radio->standby();
   s_radio->setPreambleLength(16, 0);          // also sets PQT = 0
   s_radio->disableSyncWordFiltering(false);   // SYNC_MODE = 0 (no preamble/sync)
   s_radio->setCrcFiltering(false);
}
//------------------------------------------------------------------------------------------------------------------
void rl_set_rx_direct(void)
{
   s_rx.armed = false;
   if (!s_radio) return;
   s_radio->clearPacketReceivedAction();
   rl_direct_promiscuous();
   s_radio->receiveDirectAsync();    // async, raw demod data on GDO0
}
//------------------------------------------------------------------------------------------------------------------
void rl_set_tx_direct(void)
{
   s_rx.armed = false;
   if (!s_radio) return;
   s_radio->clearPacketReceivedAction();
   rl_direct_promiscuous();          // same as RX: no preamble/sync insertion, regardless of RadioLib's cache
   s_radio->transmitDirectAsync();   // async, GDO0 driven by the MCU
}
//------------------------------------------------------------------------------------------------------------------
static uint8_t rl_marcstate(void)
{
   return (uint8_t)s_radio->SPIgetRegValue(RADIOLIB_CC1101_REG_MARCSTATE, 4, 0);
}
//------------------------------------------------------------------------------------------------------------------
bool rl_wait_tx_ready(uint32_t timeoutUs)
{
   if (!s_radio) return false;
   uint32_t start = micros();
   while (rl_marcstate() != RADIOLIB_CC1101_MARC_STATE_TX)
   {
      if ((uint32_t)(micros() - start) > timeoutUs) return false;
   }
   return true;
}
//------------------------------------------------------------------------------------------------------------------
void rl_idle(void) { s_rx.armed = false; if (s_radio) s_radio->standby(); }
//------------------------------------------------------------------------------------------------------------------
int rl_transmit(const uint8_t* buf, int len)
{
   s_rx.armed = false;
   if (!s_radio) return -1;
   return s_radio->transmit(buf, (size_t)len);
}
//------------------------------------------------------------------------------------------------------------------
// Stream an arbitrary-length raw bitstream through the TX FIFO, with every bit
// clocked out by the chip's own bit-rate generator (hardware timing, no MCU
// busy-wait jitter) - unlike the GDO0 direct-mode path in radio_pulses.ino.
//
// RadioLib's own transmit()/startTransmit() refuse anything over 255 bytes
// (RADIOLIB_CC1101_MAX_PACKET_LENGTH), so this bypasses them and refills the
// FIFO continuously from 'data' instead, using the same low-level SPI
// primitives as rl_arm_ook_tx()/rl_apply_freq_calibration() above.
//
// Framing is turned off entirely so the bytes given go out completely
// unframed - bit for bit what the caller put in, nothing prepended and
// nothing appended:
//   - PKTCTRL0.LENGTH_CONFIG = INFINITE (no length byte, no 255B cap)
//   - PKTCTRL0.PKT_FORMAT    = NORMAL (FIFO-fed, as opposed to GDO0 async)
//   - MDMCFG2.SYNC_MODE      = NONE (CC1101 normally auto-inserts a hardware
//     preamble + sync word before FIFO data in this format; NONE is the one
//     setting documented to suppress both, so our bytes are not preceded by
//     anything we did not put there ourselves)
// The caller's own packet-mode config (sync word, CRC, length mode, etc.) is
// saved and restored exactly, so this is a self-contained burst, not a
// lasting mode switch - callers using normal packet TX elsewhere are
// unaffected. FREND0/PATABLE OOK arming is unrelated to framing and must
// still be done by the caller (same armOokTx() as the GDO0 path) before TX.
//
// CC1101::SPIsendCommand() is protected (not reachable from this free
// function); it only forwards to Module::SPItransferStream(), which IS
// public, so strobe commands here go through that directly - same call RadioLib
// itself makes internally (verified in CC1101::SPIsendCommand's own body).
static void rl_strobe(uint8_t cmd)
{
   s_radio->getMod()->SPItransferStream(&cmd, 1, true, NULL, NULL, 0, false);
}
//------------------------------------------------------------------------------------------------------------------

// A single read of TXBYTES can be unreliable on real CC1101 silicon (a known
// errata - RadioLib's own startTransmit() works around it the same way, with
// the same comment): read it twice and retry until two consecutive reads
// agree, instead of trusting one read. Skipping this can under- or over-fill
// the TX FIFO on a glitched read, which stalls or truncates the transmission
// - a very plausible reason for "nothing coherent goes out at all".
static uint8_t rl_read_txbytes(void)
{
   uint8_t a, b;
   do
   {
      a = (uint8_t)s_radio->SPIgetRegValue(RADIOLIB_CC1101_REG_TXBYTES, 6, 0);
      b = (uint8_t)s_radio->SPIgetRegValue(RADIOLIB_CC1101_REG_TXBYTES, 6, 0);
   } while (a != b);
   return a;
}
//------------------------------------------------------------------------------------------------------------------
// TXBYTES is read through rl_read_txbytes() (double-read-until-stable, per a
// documented CC1101 errata - RadioLib's own startTransmit() does the same)
// rather than a single SPIgetRegValue() call, since a glitched single read
// can under/overfill the FIFO and silently stall the transmission.
// Returns 0 on success, -1 on bad args, -2 on a FIFO underrun/stall timeout,
// -4 if the chip never reached IDLE before transmit.
int rl_transmit_raw_bits(const uint8_t* data, size_t nbytes)
{
   if (!s_radio || data == NULL || nbytes == 0) return -1;
   s_rx.armed = false;

   if (s_radio->standby() != RADIOLIB_ERR_NONE) return -4;   // chip never reached IDLE

   uint8_t savedPktctrl0 = (uint8_t)s_radio->SPIgetRegValue(RADIOLIB_CC1101_REG_PKTCTRL0);
   uint8_t savedMdmcfg2  = (uint8_t)s_radio->SPIgetRegValue(RADIOLIB_CC1101_REG_MDMCFG2);

   s_radio->SPIsetRegValue(RADIOLIB_CC1101_REG_PKTCTRL0, RADIOLIB_CC1101_LENGTH_CONFIG_INFINITE, 1, 0);
   s_radio->SPIsetRegValue(RADIOLIB_CC1101_REG_PKTCTRL0, RADIOLIB_CC1101_PKT_FORMAT_NORMAL, 5, 4);
   s_radio->SPIsetRegValue(RADIOLIB_CC1101_REG_MDMCFG2, RADIOLIB_CC1101_SYNC_MODE_NONE, 2, 0);

   rl_strobe(RADIOLIB_CC1101_CMD_FLUSH_TX);

   // IMPORTANT: fill the FIFO through rl_burst_write() (near the top of this
   // file), never with a plain s_radio->getMod()->SPIwriteRegisterBurst() call.
   // CC1101's own SPIwriteRegisterBurst() ORs in RADIOLIB_CC1101_CMD_BURST
   // before forwarding to Module, but that method is protected on CC1101; a
   // bare Module-level call does not set that bit at all, and a multi-byte
   // FIFO write without it is not a valid burst write on real CC1101 silicon.
   size_t sent    = (nbytes < RADIOLIB_CC1101_FIFO_SIZE) ? nbytes : RADIOLIB_CC1101_FIFO_SIZE;
   rl_burst_write(RADIOLIB_CC1101_REG_FIFO, data, sent);

   rl_strobe(RADIOLIB_CC1101_CMD_TX);

   int ret = 0;
   uint32_t start = millis();
   while (sent < nbytes)
   {
      uint8_t txbytes = rl_read_txbytes();
      size_t  freeSp  = (txbytes < RADIOLIB_CC1101_FIFO_SIZE) ? (RADIOLIB_CC1101_FIFO_SIZE - txbytes) : 0;
      size_t  chunk   = nbytes - sent;
      if (chunk > freeSp) chunk = freeSp;
      if (chunk > 0)
      {
         rl_burst_write(RADIOLIB_CC1101_REG_FIFO, &data[sent], chunk);
         sent += chunk;
      }
      if (millis() - start > 2000) { ret = -2; break; }   // underrun/stall guard
   }

   if (ret == 0)
   {
      // Infinite-length mode never ends the packet by itself: wait for the
      // FIFO to actually drain to the modulator before leaving TX.
      start = millis();
      while (rl_read_txbytes() != 0)
      {
         if (millis() - start > 2000) { ret = -2; break; }
      }
   }

   if (ret == 0)
   {
      // TXBYTES == 0 only means the LAST byte has been moved from the FIFO
      // into the modulator's shift register - its 8 bits are still being
      // clocked out. Strobing IDLE at this point truncates the tail of the
      // frame (up to 8 bit periods = 8 * unitUs, i.e. the last pulse(s) come
      // out shorter or are lost). In infinite-length mode the chip enters
      // TXFIFO_UNDERFLOW exactly when the shift register needs a new byte and
      // the FIFO is empty, i.e. right after the final bit has left - so that
      // state is the precise "everything is on air" marker.
      start = millis();
      while (rl_marcstate() != RADIOLIB_CC1101_MARC_STATE_TXFIFO_UNDERFLOW)
      {
         if (millis() - start > 2000) { ret = -2; break; }
      }
   }

   // SFTX is the documented way out of TXFIFO_UNDERFLOW. It is only valid in
   // IDLE or TXFIFO_UNDERFLOW, so it is issued before SIDLE only when the
   // underflow state was actually reached; after standby() (IDLE) it is
   // always valid and leaves an empty FIFO for the next transmit.
   if (ret == 0) rl_strobe(RADIOLIB_CC1101_CMD_FLUSH_TX);
   s_radio->standby();
   rl_strobe(RADIOLIB_CC1101_CMD_FLUSH_TX);
   s_radio->SPIsetRegValue(RADIOLIB_CC1101_REG_PKTCTRL0, savedPktctrl0);
   s_radio->SPIsetRegValue(RADIOLIB_CC1101_REG_MDMCFG2, savedMdmcfg2);

   return ret;
}
//------------------------------------------------------------------------------------------------------------------
//------------------------------------------------------------------------------------------------------------------
// Hardware packet engine - see rl_cc1101.h for the overview.
//
// Everything is polled over SPI (MARCSTATE, TXBYTES/RXBYTES, FIFO); no GDO
// line or interrupt is used, so it does not depend on how GDO0/GDO2 are wired
// or what the MCU-side pin mode currently is (radio_pulses may leave GDO0 as
// an OUTPUT). GDO0 is tri-stated while the engine owns the chip for that
// reason.
//
// MCSM1 is set to RXOFF_MODE = TXOFF_MODE = IDLE, so the end of a packet is
// visible as MARCSTATE returning to IDLE.
//------------------------------------------------------------------------------------------------------------------
#define RL_FIFO_SIZE 64
//------------------------------------------------------------------------------------------------------------------
// Worst-case on-air time of 'bytes' bytes in ms. Factor 4 covers Manchester
// (x2) and FEC (x2); 'bytes' callers add preamble/sync/CRC overhead themselves.
static uint32_t rl_air_ms(int bytes)
{
   float br = (s_brKbps > 0.1f) ? s_brKbps : 0.1f;
   return (uint32_t)(((float)bytes * 8.0f * 4.0f) / br) + 1;
}
//------------------------------------------------------------------------------------------------------------------
static bool rl_wait_marc(uint8_t state, uint32_t timeoutUs)
{
   uint32_t start = micros();
   while (rl_marcstate() != state)
   {
      if ((uint32_t)(micros() - start) > timeoutUs) return false;
   }
   return true;
}
//------------------------------------------------------------------------------------------------------------------
// RXBYTES: bit 7 = RX FIFO overflow, bits 6:0 = byte count. Double-read until
// stable, same errata workaround as rl_read_txbytes().
static uint8_t rl_read_rxbytes(void)
{
   uint8_t a, b;
   do
   {
      a = (uint8_t)s_radio->SPIgetRegValue(RADIOLIB_CC1101_REG_RXBYTES);
      b = (uint8_t)s_radio->SPIgetRegValue(RADIOLIB_CC1101_REG_RXBYTES);
   } while (a != b);
   return a;
}
//------------------------------------------------------------------------------------------------------------------
// CC1101 RSSI register / appended RSSI byte -> dBm (datasheet DN505, offset 74)
static int rl_rssi_dbm(uint8_t raw)
{
   int r = (raw >= 128) ? ((int)raw - 256) : (int)raw;
   return r / 2 - 74;
}
//------------------------------------------------------------------------------------------------------------------
// Put the chip in IDLE with RXOFF_MODE/TXOFF_MODE = IDLE and GDO0 tri-stated.
static void rl_pkt_take_chip(void)
{
   if (rl_marcstate() == RADIOLIB_CC1101_MARC_STATE_RXFIFO_OVERFLOW) rl_strobe(RADIOLIB_CC1101_CMD_FLUSH_RX);
   if (rl_marcstate() == RADIOLIB_CC1101_MARC_STATE_TXFIFO_UNDERFLOW) rl_strobe(RADIOLIB_CC1101_CMD_FLUSH_TX);
   rl_strobe(RADIOLIB_CC1101_CMD_IDLE);
   rl_wait_marc(RADIOLIB_CC1101_MARC_STATE_IDLE, 2000);
   s_radio->clearPacketReceivedAction();
   s_radio->SPIsetRegValue(RADIOLIB_CC1101_REG_IOCFG0, RADIOLIB_CC1101_GDOX_HIGH_Z, 5, 0);
   s_radio->SPIsetRegValue(RADIOLIB_CC1101_REG_MCSM1, 0x00, 3, 0);
}
//------------------------------------------------------------------------------------------------------------------
void rl_pkt_get_cfg(rl_pkt_cfg_t* c)
{
   memset(c, 0, sizeof(*c));
   if (!s_radio) return;
   uint8_t p0 = (uint8_t)s_radio->SPIgetRegValue(RADIOLIB_CC1101_REG_PKTCTRL0);
   uint8_t p1 = (uint8_t)s_radio->SPIgetRegValue(RADIOLIB_CC1101_REG_PKTCTRL1);
   uint8_t m2 = (uint8_t)s_radio->SPIgetRegValue(RADIOLIB_CC1101_REG_MDMCFG2);
   uint8_t m1 = (uint8_t)s_radio->SPIgetRegValue(RADIOLIB_CC1101_REG_MDMCFG1);
   c->whitening    = (p0 >> 6) & 0x01;
   c->pktFormat    = (p0 >> 4) & 0x03;
   c->crcEn        = (p0 >> 2) & 0x01;
   c->lenMode      =  p0       & 0x03;
   c->pqt          = (p1 >> 5) & 0x07;
   c->crcAutoflush = (p1 >> 3) & 0x01;
   c->appendStatus = (p1 >> 2) & 0x01;
   c->addrChk      =  p1       & 0x03;
   c->pktLen       = (uint8_t)s_radio->SPIgetRegValue(RADIOLIB_CC1101_REG_PKTLEN);
   c->addr         = (uint8_t)s_radio->SPIgetRegValue(RADIOLIB_CC1101_REG_ADDR);
   c->sync1        = (uint8_t)s_radio->SPIgetRegValue(RADIOLIB_CC1101_REG_SYNC1);
   c->sync0        = (uint8_t)s_radio->SPIgetRegValue(RADIOLIB_CC1101_REG_SYNC0);
   c->syncMode     =  m2       & 0x07;
   c->manchester   = (m2 >> 3) & 0x01;
   c->fec          = (m1 >> 7) & 0x01;
   c->numPreamble  = (m1 >> 4) & 0x07;
}
//------------------------------------------------------------------------------------------------------------------
static uint8_t s_txFrame[1 + 1 + RL_PKT_MAX_PAYLOAD];   // [length] [address] payload
//------------------------------------------------------------------------------------------------------------------
int rl_pkt_tx(const uint8_t* payload, int len, uint8_t addr)
{
   if (!s_radio) return RL_PKT_ERR_NO_RADIO;
   if (len < 0 || len > RL_PKT_MAX_PAYLOAD || (len > 0 && payload == NULL)) return RL_PKT_ERR_LENGTH;
   s_rx.armed = false;

   rl_pkt_cfg_t c;
   rl_pkt_get_cfg(&c);
   if (c.pktFormat != 0 || c.lenMode > 1) return RL_PKT_ERR_FORMAT;

   // Build the part of the frame that goes through the FIFO. Preamble, sync
   // word and CRC are generated by the chip itself.
   int body = len + (c.addrChk ? 1 : 0);   // the length byte counts the address byte too
   int n = 0;
   if (c.lenMode == 1)
   {
      if (body > 255) return RL_PKT_ERR_LENGTH;
      s_txFrame[n++] = (uint8_t)body;
   }
   else if (c.pktLen == 0 || body != c.pktLen)
      return RL_PKT_ERR_LENGTH;   // fixed length: [address +] payload must equal PKTLEN
   if (c.addrChk) s_txFrame[n++] = addr;
   if (len > 0) memcpy(&s_txFrame[n], payload, len);
   n += len;

   rl_pkt_take_chip();
   rl_strobe(RADIOLIB_CC1101_CMD_FLUSH_TX);

   int sent = (n < RL_FIFO_SIZE) ? n : RL_FIFO_SIZE;
   rl_burst_write(RADIOLIB_CC1101_REG_FIFO, s_txFrame, sent);
   rl_strobe(RADIOLIB_CC1101_CMD_TX);

   // preamble (max 24 B) + sync (max 4 B) + CRC (2 B) on top of the FIFO bytes
   uint32_t timeoutMs = rl_air_ms(n + 30) + 50;
   uint32_t start = millis();
   int ret = RL_PKT_OK;
   bool sawActive = false;

   // keep the FIFO topped up until the whole frame has been handed over
   while (sent < n)
   {
      uint8_t st = rl_marcstate();
      if (st == RADIOLIB_CC1101_MARC_STATE_TXFIFO_UNDERFLOW) { ret = RL_PKT_ERR_UNDERFLOW; break; }
      if (st != RADIOLIB_CC1101_MARC_STATE_IDLE) sawActive = true;
      uint8_t txb = rl_read_txbytes();
      int space = (txb < RL_FIFO_SIZE) ? (RL_FIFO_SIZE - txb) : 0;
      int chunk = n - sent;
      if (chunk > space) chunk = space;
      if (chunk > 0)
      {
         rl_burst_write(RADIOLIB_CC1101_REG_FIFO, &s_txFrame[sent], chunk);
         sent += chunk;
      }
      if (millis() - start > timeoutMs) { ret = RL_PKT_ERR_TIMEOUT; break; }
   }

   // wait for the end of the packet: TXOFF_MODE = IDLE, so the chip drops back
   // to IDLE once the last bit (incl. CRC) has left the modulator
   while (ret == RL_PKT_OK)
   {
      uint8_t st = rl_marcstate();
      if (st == RADIOLIB_CC1101_MARC_STATE_TXFIFO_UNDERFLOW) { ret = RL_PKT_ERR_UNDERFLOW; break; }
      if (st != RADIOLIB_CC1101_MARC_STATE_IDLE) sawActive = true;
      else if (rl_read_txbytes() == 0) break;   // done (also covers a frame so short the TX state was never seen)
      else if (!sawActive && millis() - start > 5) { ret = RL_PKT_ERR_CALIB; break; }   // STX never took effect
      if (millis() - start > timeoutMs) { ret = RL_PKT_ERR_TIMEOUT; break; }
   }

   if (rl_marcstate() == RADIOLIB_CC1101_MARC_STATE_TXFIFO_UNDERFLOW) rl_strobe(RADIOLIB_CC1101_CMD_FLUSH_TX);
   rl_strobe(RADIOLIB_CC1101_CMD_IDLE);
   rl_wait_marc(RADIOLIB_CC1101_MARC_STATE_IDLE, 2000);
   rl_strobe(RADIOLIB_CC1101_CMD_FLUSH_TX);
   return ret;
}
//------------------------------------------------------------------------------------------------------------------
static void rl_pkt_rx_rearm(void)
{
   if (rl_marcstate() == RADIOLIB_CC1101_MARC_STATE_RXFIFO_OVERFLOW) rl_strobe(RADIOLIB_CC1101_CMD_FLUSH_RX);
   rl_strobe(RADIOLIB_CC1101_CMD_IDLE);
   rl_wait_marc(RADIOLIB_CC1101_MARC_STATE_IDLE, 2000);
   rl_strobe(RADIOLIB_CC1101_CMD_FLUSH_RX);
   s_rx.body   = -1;
   s_rx.need   = -1;
   s_rx.got    = 0;
   s_rx.noSync = 0;
   rl_strobe(RADIOLIB_CC1101_CMD_RX);
}
//------------------------------------------------------------------------------------------------------------------
int rl_pkt_rx_start(void)
{
   s_rx.armed = false;
   if (!s_radio) return RL_PKT_ERR_NO_RADIO;

   rl_pkt_take_chip();

   rl_pkt_cfg_t c;
   rl_pkt_get_cfg(&c);
   if (c.pktFormat != 0 || c.lenMode > 1) return RL_PKT_ERR_FORMAT;
   if (c.lenMode == 0 && c.pktLen == 0) return RL_PKT_ERR_LENGTH;   // fixed length 0 is not a packet

   s_rx.lenMode = c.lenMode;
   s_rx.addrChk = c.addrChk;
   s_rx.pktLen  = c.pktLen;
   s_rx.append  = c.appendStatus;
   s_rx.crcEn   = c.crcEn;
   s_rx.hasSync = (c.syncMode & 0x03) != 0;
   s_rx.stallMs = rl_air_ms(16) + 20;
   s_rx.armed   = true;
   rl_pkt_rx_rearm();
   return RL_PKT_OK;
}
//------------------------------------------------------------------------------------------------------------------
void rl_pkt_rx_stop(void)
{
   s_rx.armed = false;
   if (!s_radio) return;
   rl_pkt_take_chip();
   rl_strobe(RADIOLIB_CC1101_CMD_FLUSH_RX);
}
//------------------------------------------------------------------------------------------------------------------
bool rl_pkt_rx_armed(void) { return s_rx.armed; }
//------------------------------------------------------------------------------------------------------------------
int rl_pkt_rx_poll(rl_pkt_t* out)
{
   if (!s_radio || !s_rx.armed) return RL_PKT_RX_NONE;

   // MARCSTATE first: if it already says IDLE, the FIFO content read right
   // after is final. If it says anything else the chip may still be adding
   // bytes, so the last byte in the FIFO is left alone (CC1101 errata: the RX
   // FIFO must not be emptied while bytes are still arriving).
   // PKTSTATUS is read BEFORE MARCSTATE: SFD drops at the end of a normal
   // packet too, but the chip then leaves RX at once (RXOFF_MODE = IDLE), so
   // "SFD = 0 and still in RX" seen afterwards means the packet was discarded
   // by the address/length filter and the chip silently restarted RX.
   uint8_t ps = (s_rx.need >= 0) ? (uint8_t)s_radio->SPIgetRegValue(RADIOLIB_CC1101_REG_PKTSTATUS) : 0xFF;
   uint8_t st = rl_marcstate();
   if (st == RADIOLIB_CC1101_MARC_STATE_RXFIFO_OVERFLOW) { rl_pkt_rx_rearm(); return RL_PKT_RX_OVERFLOW; }

   uint8_t rb = rl_read_rxbytes();
   if (rb & 0x80) { rl_pkt_rx_rearm(); return RL_PKT_RX_OVERFLOW; }
   int  n        = rb & 0x7F;
   bool chipDone = (st == RADIOLIB_CC1101_MARC_STATE_IDLE);
   int  avail    = chipDone ? n : (n > 0 ? n - 1 : 0);

   if (s_rx.need < 0 && n == 0)
   {
      // no packet in progress; if the chip fell back to IDLE on its own
      // (e.g. CRC auto-flush, or a filtered packet), restart RX
      if (chipDone) rl_pkt_rx_rearm();
      return RL_PKT_RX_NONE;
   }

   if (s_rx.need < 0)
   {
      // first bytes of a new packet: learn its size
      if (s_rx.lenMode == 1)
      {
         if (avail < 1)
         {
            if (chipDone) { rl_pkt_rx_rearm(); return RL_PKT_RX_DROPPED; }
            return RL_PKT_RX_NONE;
         }
         uint8_t l = 0;
         rl_burst_read(RADIOLIB_CC1101_REG_FIFO, 1, &l);
         avail--;
         s_rx.body = l;
      }
      else
         s_rx.body = s_rx.pktLen;
      s_rx.need   = s_rx.body + (s_rx.append ? 2 : 0);
      s_rx.got    = 0;
      s_rx.noSync = 0;
      s_rx.lastMs = millis();
   }

   int want = s_rx.need - s_rx.got;
   int take = (avail < want) ? avail : want;
   if (take > 0)
   {
      rl_burst_read(RADIOLIB_CC1101_REG_FIFO, (uint8_t)take, &s_rx.buf[s_rx.got]);
      s_rx.got   += take;
      s_rx.lastMs = millis();
   }

   if (s_rx.got >= s_rx.need && chipDone)
   {
      // complete packet: [address] payload [RSSI LQI|CRC_OK]
      int off  = 0;
      int body = s_rx.body;
      out->addr = -1;
      if (s_rx.addrChk)
      {
         if (body < 1) { rl_pkt_rx_rearm(); return RL_PKT_RX_DROPPED; }
         out->addr = s_rx.buf[0];
         off = 1;
      }
      out->len = body - off;
      memcpy(out->data, &s_rx.buf[off], out->len);
      out->crcEn = s_rx.crcEn;
      uint8_t lq;
      if (s_rx.append)
      {
         out->rssi = rl_rssi_dbm(s_rx.buf[body]);
         lq = s_rx.buf[body + 1];
      }
      else
      {
         // no appended status: take the status registers before RX restarts
         // (re-entering RX clears CRC_OK and restarts the RSSI estimate)
         out->rssi = rl_rssi_dbm((uint8_t)s_radio->SPIgetRegValue(RADIOLIB_CC1101_REG_RSSI));
         lq = (uint8_t)s_radio->SPIgetRegValue(RADIOLIB_CC1101_REG_LQI);
      }
      out->lqi   = lq & 0x7F;
      out->crcOk = s_rx.crcEn && ((lq & 0x80) != 0);
      out->tsMs  = millis();
      rl_pkt_rx_rearm();
      return RL_PKT_RX_PACKET;
   }

   if (chipDone)
   {
      // the chip has finished but the packet is short: the rest was flushed
      // (CRC auto-flush) or the packet was filtered (address/length)
      rl_pkt_rx_rearm();
      return RL_PKT_RX_DROPPED;
   }

   // discarded by the chip's address/length filter (see the PKTSTATUS note
   // above); require two consecutive observations to rule out read races.
   // Dropping here also keeps the start of the NEXT packet from being glued
   // onto the discarded one.
   if (s_rx.hasSync && st == RADIOLIB_CC1101_MARC_STATE_RX && s_rx.got < s_rx.need && !(ps & 0x08))
   {
      if (++s_rx.noSync >= 2) { rl_pkt_rx_rearm(); return RL_PKT_RX_DROPPED; }
   }
   else
      s_rx.noSync = 0;

   if (millis() - s_rx.lastMs > s_rx.stallMs)
   {
      // no progress inside a packet: the chip dropped it and restarted RX
      rl_pkt_rx_rearm();
      return RL_PKT_RX_DROPPED;
   }
   return RL_PKT_RX_NONE;
}
//------------------------------------------------------------------------------------------------------------------
// Plain RX for framings the packet engine does not handle (infinite length,
// synchronous serial, random): IDLE -> flush -> RX, nothing is drained.
void rl_set_rx_plain(void)
{
   s_rx.armed = false;
   if (!s_radio) return;
   s_radio->clearPacketReceivedAction();
   rl_strobe(RADIOLIB_CC1101_CMD_IDLE);
   rl_wait_marc(RADIOLIB_CC1101_MARC_STATE_IDLE, 2000);
   rl_strobe(RADIOLIB_CC1101_CMD_FLUSH_RX);
   rl_strobe(RADIOLIB_CC1101_CMD_RX);
}
//------------------------------------------------------------------------------------------------------------------
//------------------------------------------------------------------------------------------------------------------
// Spectrum sweep primitives - see rl_cc1101.h. All register writes are raw
// bursts (no RadioLib read-back verification) to keep a hop short.
//------------------------------------------------------------------------------------------------------------------
#define RL_FXOSC_HZ 26000000ULL
//------------------------------------------------------------------------------------------------------------------
static uint8_t s_swMcsm0   = 0x18;
static uint8_t s_swTest0   = 0x09;
static uint8_t s_swFsctrl0 = 0x00;
static bool    s_swActive  = false;
//------------------------------------------------------------------------------------------------------------------
int rl_sweep_band(uint32_t hz)
{
   if (hz >= 300000000UL && hz <= 348000000UL) return 1;
   if (hz >= 387000000UL && hz <= 464000000UL) return 2;
   if (hz >= 779000000UL && hz <= 928000000UL) return 3;
   return 0;
}
//------------------------------------------------------------------------------------------------------------------
bool rl_sweep_begin(void)
{
   if (!s_radio) return false;
   s_rx.armed = false;
   rl_pkt_take_chip();   // IDLE, no IRQ action, GDO0 tri-stated, RXOFF/TXOFF = IDLE
   s_swMcsm0   = (uint8_t)s_radio->SPIgetRegValue(RADIOLIB_CC1101_REG_MCSM0);
   s_swTest0   = (uint8_t)s_radio->SPIgetRegValue(RADIOLIB_CC1101_REG_TEST0);
   s_swFsctrl0 = (uint8_t)s_radio->SPIgetRegValue(RADIOLIB_CC1101_REG_FSCTRL0);
   // FS_AUTOCAL (bits 5:4) = 0: never calibrate on its own, the stored values are used
   s_radio->SPIsetRegValue(RADIOLIB_CC1101_REG_MCSM0, 0x00, 5, 4);
   s_swActive = true;
   return true;
}
//------------------------------------------------------------------------------------------------------------------
void rl_sweep_end(void)
{
   if (!s_radio || !s_swActive) return;
   s_swActive = false;
   rl_strobe(RADIOLIB_CC1101_CMD_IDLE);
   rl_wait_marc(RADIOLIB_CC1101_MARC_STATE_IDLE, 2000);
   s_radio->SPIsetRegValue(RADIOLIB_CC1101_REG_MCSM0, s_swMcsm0);
   s_radio->SPIsetRegValue(RADIOLIB_CC1101_REG_TEST0, s_swTest0);
   s_radio->SPIsetRegValue(RADIOLIB_CC1101_REG_FSCTRL0, s_swFsctrl0);
}
//------------------------------------------------------------------------------------------------------------------
void rl_sweep_prepare(rl_sweep_pt_t* p, uint32_t hz)
{
   // FREQ = f * 2^16 / f_XOSC, rounded (same formula RadioLib's setFrequency uses)
   uint32_t w = (uint32_t)((((uint64_t)hz << 16) + RL_FXOSC_HZ / 2) / RL_FXOSC_HZ);
   p->freq2 = (uint8_t)(w >> 16);
   p->freq1 = (uint8_t)(w >> 8);
   p->freq0 = (uint8_t)w;
   uint8_t fs = s_swFsctrl0;
   int t0 = -1;
   bool above;
   if (!rl_freq_trim((float)hz / 1.0e6f, &fs, &t0, &above)) fs = s_swFsctrl0;
   p->fsctrl0 = fs;
   p->test0   = (t0 < 0) ? s_swTest0 : (uint8_t)t0;
   p->fscal3 = p->fscal2 = p->fscal1 = 0;
}
//------------------------------------------------------------------------------------------------------------------
static void rl_sweep_write_freq(const rl_sweep_pt_t* p)
{
   uint8_t f[4] = { p->fsctrl0, p->freq2, p->freq1, p->freq0 };
   rl_burst_write(RADIOLIB_CC1101_REG_FSCTRL0, f, 4);   // 0x0C..0x0F
   uint8_t t = p->test0;
   rl_burst_write(RADIOLIB_CC1101_REG_TEST0, &t, 1);
}
//------------------------------------------------------------------------------------------------------------------
void rl_sweep_cal_start(const rl_sweep_pt_t* p)
{
   if (!s_radio) return;
   rl_strobe(RADIOLIB_CC1101_CMD_IDLE);
   rl_sweep_write_freq(p);
   rl_strobe(RADIOLIB_CC1101_CMD_CAL);
}
//------------------------------------------------------------------------------------------------------------------
bool rl_sweep_cal_poll(rl_sweep_pt_t* p)
{
   if (!s_radio) return true;
   if (rl_marcstate() != RADIOLIB_CC1101_MARC_STATE_IDLE) return false;   // SCAL returns to IDLE when done
   uint8_t c[3];
   rl_burst_read(RADIOLIB_CC1101_REG_FSCAL3, 3, c);   // 0x23..0x25
   p->fscal3 = c[0];
   p->fscal2 = c[1];
   p->fscal1 = c[2];
   return true;
}
//------------------------------------------------------------------------------------------------------------------
void rl_sweep_tune(const rl_sweep_pt_t* p)
{
   if (!s_radio) return;
   rl_strobe(RADIOLIB_CC1101_CMD_IDLE);
   rl_sweep_write_freq(p);
   uint8_t c[3] = { p->fscal3, p->fscal2, p->fscal1 };
   rl_burst_write(RADIOLIB_CC1101_REG_FSCAL3, c, 3);
   rl_strobe(RADIOLIB_CC1101_CMD_RX);
}
//------------------------------------------------------------------------------------------------------------------
uint8_t rl_sweep_rssi_raw(void)
{
   return s_radio ? (uint8_t)s_radio->SPIgetRegValue(RADIOLIB_CC1101_REG_RSSI) : 0x80;
}
//------------------------------------------------------------------------------------------------------------------
