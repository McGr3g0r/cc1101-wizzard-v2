//------------------------------------------------------------------------------------------------------------------
// Author: Grzegorz Rajtar
// e-mail: mcgregor@blackmesaeast.com.pl
// (c) 2026
// Modified: 2026-11-24
//------------------------------------------------------------------------------------------------------------------
#ifndef __CC1101_H__
#define __CC1101_H__
//------------------------------------------------------------------------------------------------------------------
#include "rl_cc1101.h"   // rl_pkt_t (plain C types only, no RadioLib)
//------------------------------------------------------------------------------------------------------------------
class RadioDev {
    public:
        RadioDev(void);
        void init(void);
        bool check(void);
        void setFreq(int khz);
        int getFreq(void);
        void setModulation(int mod);
        int getModulation(void);
        void setDeviation(int dev);
        int getDeviation(void);
        void setChan(int chan);
        int getChan(void);

        void setChanSpaceing(int space);
        int getChanSpaceing(void);

        void setRxBw(int val);
        int getRxBw(void);

        void setDataRate(int val);
        int getDataRate(void);
        // See fifoDrateCalPermille above.
        void setFifoDrateCal(int permille);
        int getFifoDrateCal(void);

        void setPA(int pa);
        int getPA(void);

        void setSyncMode(int val);
        int getSyncMode(void);

        void setSyncWord(int low, int high);
        int getSyncWordHigh(void);
        int getSyncWordLow(void);
        void setAddressCheck(int chk);
        int getAddressCheck(void);

        void setAddress(int addr);
        int getAddress(void);

        
        void setDataWhitening(int wdata);
        int getDataWhitening(void);

        void setPacketFormat(int pktfmt);
        int getPacketFormat(void);

        void setPacketLengthMode(int mode);
        int getPacketLengthMode(void);
        void setPacketLength(int len);
        int getPacketLength(void);  

        void setCrcEnable(int enable);
        int getCrcEnable(void);  

        void setCrcAf(int af);
        int getCrcAf(void); 

        void setDCFilterOff(int off);
        int getDCFilterOff(void);

        void setManchester(int enable);
        int getManchester(void);

        void setFEC(int enable);
        int getFEC(void);

        void setPQT(int pqt);
        int getPQT(void);

        void setPreambleLen(int len);
        int getPreambleLen(void);

        void setAppendStatus(int enable);
        int getAppendStatus(void);

        int getRSSI(void);
        int getLQI(void);

        void setRX();
        int getRX(void);
        void setTX();
        int getTX(void);

        // Arm a clean two-level OOK PA table (FREND0=0x11, PATABLE={0x00,power})
        // right before a GDO0-driven direct transmit. No-op unless modulation is
        // OOK. Call after setCCMode(0)/setPacketFormat(3) and before setTX().
        void armOokTx(void);

        // After setTX() in direct (GDO0) mode: block until the chip is really
        // in TX (synthesizer calibration done, PA keyed by GDO0), bounded by
        // timeoutUs. Returns false on timeout.
        bool waitTxReady(uint32_t timeoutUs);

        static String modulation(int mod);

        void setCCMode(int mode);
        int getCCMode(void);

        void sendData(uint8_t* data, int len);

        // Hardware-clocked alternative to the GDO0 bit-bang path in
        // radio_pulses.ino: streams 'nbytes' through the TX FIFO with bit
        // timing set by the radio's own bit-rate generator, unframed (no
        // preamble/sync/length byte), via rl_transmit_raw_bits(). Caller must
        // call armOokTx() first for OOK, same as before setTX() on the GDO0
        // path. Returns 0 on success.
        int sendRawBits(uint8_t* data, int nbytes);

        void setIdle(void);                 // put transceiver in IDLE state

        // Hardware packet engine (CC1101 packet handler + FIFOs), any modulation.
        // Re-writes every framing register from the shadow values: the direct
        // (GDO0) modes and the raw-bits FIFO path change PKTCTRL0/MDMCFG2
        // behind the shadow copies, so packet operations restore them first.
        void applyPacketFraming(void);
        // Switch to packet mode (ccmode 1, pktfmt 0), restore the framing and
        // transmit 'len' payload bytes; the chip adds preamble, sync word,
        // length/address bytes and CRC. addr < 0 uses the configured 'addr'.
        // Blocking; leaves the radio idle. Returns RL_PKT_OK or RL_PKT_ERR_*.
        int  pktSend(const uint8_t* data, int len, int addr);
        // Switch to packet mode and arm packet RX. RL_PKT_OK or RL_PKT_ERR_*.
        int  pktRxStart(void);
        // Non-blocking FIFO drain, returns RL_PKT_RX_* (see rl_cc1101.h).
        int  pktRxPoll(rl_pkt_t* out);

        int  version(void);                 // CC1101 VERSION status register (chip id)
        int  partnum(void);                 // CC1101 PARTNUM status register

    private:
        void default_init(void);
        int lastFreq;
        int mod;
        int chan;
        int chanSp;
        int dev;
        int rxbw;
        int drate;
        // Per-board empirical correction for radio_pulses_send_fifo(): on at
        // least one real CC1101 module/clone, the actual over-the-air bit
        // period measured via SDR was ~2x shorter than MDMCFG3/MDMCFG4
        // (verified correct against the TI datasheet DRATE formula) implied -
        // a hardware-specific discrepancy, not a computation bug. In permille
        // (1000 = 1.0x, no change). Applied as a multiplier on the requested
        // baud: targetBaud = naiveTargetBaud * fifoDrateCalPermille / 1000.
        // Default 1000 so boards without this quirk are unaffected; set via
        // 'radio r0 set fifocal <permille>' after measuring the real
        // discrepancy on your own hardware (e.g. via SDR), never assumed.
        int fifoDrateCalPermille;
        int ccmode;
        int pa;
        int smode;
        int swordHi;
        int swordLo;
        int achk;
        int addr;
        int dataw;
        int pktfmt;
        int pktlmode;
        int pktlen;
        int crcen;
        int crcaf;
        int dcfilteroff;
        int manchen;
        int fecen;
        int prelen;
        int pqt;
        int asen;
        int rxen;
        int txen;
};
//------------------------------------------------------------------------------------------------------------------
#endif// __CC1101_H__
//------------------------------------------------------------------------------------------------------------------
