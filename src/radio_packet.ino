//------------------------------------------------------------------------------------------------------------------
// Author: Grzegorz Rajtar
// e-mail: mcgregor@blackmesaeast.com.pl
// (c) 2026
// Modified: 2026-11-24
//------------------------------------------------------------------------------------------------------------------
// radio <iface> pkt ... - packets through the CC1101's own packet handler
//
//   pkt [cfg] [json]                        - show the framing the chip will use
//   pkt send <hex> [repeat] [gapMs]         - transmit one payload
//   pkt sendto <addr> <hex> [repeat] [gapMs]- same, with an explicit address byte
//   pkt add <hex>                           - append to the TX staging buffer
//   pkt clear | show                        - clear / print the staging buffer
//   pkt sendbuf [repeat] [gapMs]            - transmit the staging buffer
//   pkt recv [timeoutMs] [json|hex]         - wait for one packet (0 = until ctrl-c)
//
// Only the PAYLOAD is given or returned. The chip builds and checks the rest
// of the frame from the radio parameters:
//
//   [preamble][sync word][length][address][payload ...][CRC-16]
//     preamble   'preamble' index 0..7 = 2,3,4,6,8,12,16,24 bytes; RX qualifier 'pqt'
//     sync word  'syncword', 'syncmode' (none / 16 / 32 bits, carrier sense)
//     length     'pktlenmode' 1 = variable: length byte sent, 'pktlen' = RX max
//                'pktlenmode' 0 = fixed: no length byte, frame is 'pktlen' bytes
//     address    'addrchk' > 0: address byte sent; RX drops other addresses
//     CRC-16     'crc' (and 'crcaf' = drop bad-CRC packets in the chip)
//     coding     'whitening', 'manchester', 'fec'
//     RX status  'appendstatus' = exact per-packet RSSI/LQI/CRC from the chip
//
// The payload limit is 255 bytes. A CLI line is at most 255 characters, so a
// long payload is loaded with several 'pkt add' lines and sent with 'pkt sendbuf'.
// TX and RX refill/drain the 64-byte FIFO while the packet is on air.
//------------------------------------------------------------------------------------------------------------------
#include "settings.h"
#include "CmdHandler.h"
#include "cc1101.h"
#include "radio_iface.h"
#include "radio_packet.h"
#include "rl_cc1101.h"
#include "utils.h"
//------------------------------------------------------------------------------------------------------------------
// monitor interaction (defined in Monitor.ino)
int  monitor_iface_mode(radio_iface_t* ifc);   // 0 not monitored, 1 packet mode, 2 direct mode
void monitor_pkt_rearm(void);                  // re-arm the packet-mode monitor after a TX
//------------------------------------------------------------------------------------------------------------------
#define PKT_DEF_RECV_TIMEOUT_MS 5000
#define PKT_MAX_REPEAT          10000
#define PKT_MAX_GAP_MS          60000
//------------------------------------------------------------------------------------------------------------------
static uint8_t  pkt_txbuf[RL_PKT_MAX_PAYLOAD];   // 'pkt add' staging buffer
static int      pkt_txbuf_len = 0;
static uint8_t  pkt_parse_tmp[RL_PKT_MAX_PAYLOAD];
static rl_pkt_t pkt_rx;
//------------------------------------------------------------------------------------------------------------------
static const uint8_t pkt_preamble_bytes[8] = { 2, 3, 4, 6, 8, 12, 16, 24 };
//------------------------------------------------------------------------------------------------------------------
const char* radio_pkt_err_str(int rc)
{
   switch (rc)
   {
      case RL_PKT_OK:            return "ok";
      case RL_PKT_ERR_NO_RADIO:  return "radio not initialised";
      case RL_PKT_ERR_FORMAT:    return "framing not supported by the packet engine (pktlenmode 2 = infinite; use fixed 0 or variable 1)";
      case RL_PKT_ERR_LENGTH:    return "payload length does not fit the framing (fixed mode: payload + address byte must equal pktlen; variable: max 255 incl. address byte)";
      case RL_PKT_ERR_TIMEOUT:   return "transmit timeout";
      case RL_PKT_ERR_UNDERFLOW: return "TX FIFO underflow";
      case RL_PKT_ERR_CALIB:     return "synthesizer did not start (STX ignored)";
      default:                   return "unknown error";
   }
}
//------------------------------------------------------------------------------------------------------------------
static void pkt_print_hex(const uint8_t* d, int n)
{
   static const char hx[] = "0123456789ABCDEF";
   for (int i = 0; i < n; i++)
   {
      STDOUT.print(hx[d[i] >> 4]);
      STDOUT.print(hx[d[i] & 0x0F]);
   }
}
//------------------------------------------------------------------------------------------------------------------
void radio_pkt_print(const char* ifname, int mod, const rl_pkt_t* p, bool json)
{
   if (json)
   {
      STDOUT.print("{ \"iface\":\""); STDOUT.print(ifname);
      STDOUT.print("\", \"ts\":"); STDOUT.print(p->tsMs);
      STDOUT.print(", \"mod\":\""); STDOUT.print(RadioDev::modulation(mod));
      STDOUT.print("\", \"rssi\":"); STDOUT.print(p->rssi);
      STDOUT.print(", \"lqi\":"); STDOUT.print(p->lqi);
      STDOUT.print(", \"crc\":"); STDOUT.print(p->crcOk ? "true" : "false");
      STDOUT.print(", \"crcen\":"); STDOUT.print(p->crcEn ? "true" : "false");
      STDOUT.print(", \"len\":"); STDOUT.print(p->len);
      if (p->addr >= 0) { STDOUT.print(", \"addr\":"); STDOUT.print(p->addr); }
      STDOUT.print(", \"hex\":\""); pkt_print_hex(p->data, p->len); STDOUT.println("\" }");
   }
   else
   {
      STDOUT.print(ifname); STDOUT.print(" ts="); STDOUT.print(p->tsMs);
      STDOUT.print(" "); STDOUT.print(RadioDev::modulation(mod));
      STDOUT.print(" rssi="); STDOUT.print(p->rssi); STDOUT.print(" lqi="); STDOUT.print(p->lqi);
      STDOUT.print(" crc="); STDOUT.print(p->crcOk ? 1 : 0);
      STDOUT.print(" crcen="); STDOUT.print(p->crcEn ? 1 : 0);
      STDOUT.print(" len="); STDOUT.print(p->len);
      if (p->addr >= 0) { STDOUT.print(" addr="); STDOUT.print(p->addr); }
      STDOUT.print(" ");
      pkt_print_hex(p->data, p->len);
      STDOUT.println();
   }
}
//------------------------------------------------------------------------------------------------------------------
static int pkt_hexval(char c)
{
   if (c >= '0' && c <= '9') return c - '0';
   if (c >= 'a' && c <= 'f') return c - 'a' + 10;
   if (c >= 'A' && c <= 'F') return c - 'A' + 10;
   return -1;
}
//------------------------------------------------------------------------------------------------------------------
// Strict hex -> bytes: an even number of hex digits, at most 'max' bytes.
// Returns the byte count, or -1 on a malformed string, -2 if too long.
static int pkt_parse_hex(const char* s, uint8_t* out, int max)
{
   int n = strlen(s);
   if (n == 0 || (n & 1)) return -1;
   if (n / 2 > max) return -2;
   for (int i = 0; i < n; i += 2)
   {
      int hi = pkt_hexval(s[i]), lo = pkt_hexval(s[i + 1]);
      if (hi < 0 || lo < 0) return -1;
      out[i / 2] = (uint8_t)((hi << 4) | lo);
   }
   return n / 2;
}
//------------------------------------------------------------------------------------------------------------------
// Decimal or 0x-prefixed integer within [lo, hi]. Returns false if invalid.
static bool pkt_parse_int(const char* s, long lo, long hi, long* out)
{
   char* end = 0;
   long v = strtol(s, &end, 0);
   if (end == s || *end != 0 || v < lo || v > hi) return false;
   *out = v;
   return true;
}
//------------------------------------------------------------------------------------------------------------------
static bool pkt_ctrl_c(void)
{
   while (STDIN.available() > 0)
   {
      int c = STDIN.read();
      if (c == CTRL_C || c == CTRL_F || c == CTRL_D) return true;
   }
   return false;
}
//------------------------------------------------------------------------------------------------------------------
static void pkt_cfg_from_radio(RadioDev* r, rl_pkt_cfg_t* c)
{
   // The shadow values are what every packet operation writes to the chip
   // first (RadioDev::applyPacketFraming), with the format forced to FIFO.
   memset(c, 0, sizeof(*c));
   c->lenMode      = (uint8_t)r->getPacketLengthMode();
   c->pktFormat    = 0;
   c->pktLen       = (uint8_t)r->getPacketLength();
   c->crcEn        = r->getCrcEnable() != 0;
   c->crcAutoflush = r->getCrcAf() != 0;
   c->whitening    = r->getDataWhitening() != 0;
   c->appendStatus = r->getAppendStatus() != 0;
   c->addrChk      = (uint8_t)r->getAddressCheck();
   c->addr         = (uint8_t)r->getAddress();
   c->syncMode     = (uint8_t)r->getSyncMode();
   c->sync1        = (uint8_t)r->getSyncWordHigh();
   c->sync0        = (uint8_t)r->getSyncWordLow();
   c->manchester   = r->getManchester() != 0;
   c->fec          = r->getFEC() != 0;
   c->numPreamble  = (uint8_t)(r->getPreambleLen() & 0x07);
   c->pqt          = (uint8_t)r->getPQT();
}
//------------------------------------------------------------------------------------------------------------------
// Largest payload that a receiver with this same configuration accepts;
// -1 when the framing cannot be used by the packet engine.
static int pkt_max_payload(const rl_pkt_cfg_t* c)
{
   int a = c->addrChk ? 1 : 0;
   if (c->lenMode == 1) return (c->pktLen > a) ? c->pktLen - a : 0;
   if (c->lenMode == 0) return (c->pktLen > a) ? c->pktLen - a : -1;
   return -1;
}
//------------------------------------------------------------------------------------------------------------------
static const char* pkt_syncmode_str(int m)
{
   static const char* t[8] = { "none", "15/16", "16/16", "30/32", "none+cs", "15/16+cs", "16/16+cs", "30/32+cs" };
   return t[m & 7];
}
//------------------------------------------------------------------------------------------------------------------
static void pkt_cfg_warnings(const rl_pkt_cfg_t* c, bool json)
{
   const char* w[6];
   int n = 0;
   if (c->lenMode == 2)                      w[n++] = "pktlenmode 2 (infinite) is not supported by the packet engine";
   if (c->lenMode == 1 && c->pktLen == 0)    w[n++] = "pktlen 0 in variable mode: RX discards every packet";
   if (c->lenMode == 0 && c->pktLen == 0)    w[n++] = "pktlen 0 in fixed mode is not a valid packet";
   if ((c->syncMode & 3) == 0)               w[n++] = "syncmode without sync word: RX does not detect packet starts";
   if (c->crcAutoflush && !c->crcEn)         w[n++] = "crcaf has no effect with crc off";
   if (c->crcAutoflush && pkt_max_payload(c) > 61) w[n++] = "crcaf only works for packets that fit the 64-byte FIFO (<= 61 payload bytes)";

   if (json)
   {
      STDOUT.print(", \"warnings\":[");
      for (int i = 0; i < n; i++) { if (i) STDOUT.print(","); STDOUT.print("\""); STDOUT.print(w[i]); STDOUT.print("\""); }
      STDOUT.print("]");
   }
   else
   {
      for (int i = 0; i < n; i++) { STDOUT.print("  warning    : "); STDOUT.println(w[i]); }
   }
}
//------------------------------------------------------------------------------------------------------------------
static CmdStatus_e pkt_cfg_cmd(radio_iface_t* ifc, bool json)
{
   rl_pkt_cfg_t c;
   pkt_cfg_from_radio(ifc->radio, &c);
   int maxp = pkt_max_payload(&c);
   int preB = pkt_preamble_bytes[c.numPreamble & 7];

   if (json)
   {
      STDOUT.print("{ \"iface\":\""); STDOUT.print(ifc->name);
      STDOUT.print("\", \"preamble\":"); STDOUT.print(preB);
      STDOUT.print(", \"pqt\":"); STDOUT.print(c.pqt);
      STDOUT.print(", \"syncmode\":"); STDOUT.print(c.syncMode);
      STDOUT.print(", \"sync\":\""); pkt_print_hex(&c.sync1, 1); pkt_print_hex(&c.sync0, 1);
      STDOUT.print("\", \"lenmode\":"); STDOUT.print(c.lenMode);
      STDOUT.print(", \"pktlen\":"); STDOUT.print(c.pktLen);
      STDOUT.print(", \"addrchk\":"); STDOUT.print(c.addrChk);
      STDOUT.print(", \"addr\":"); STDOUT.print(c.addr);
      STDOUT.print(", \"crc\":"); STDOUT.print(c.crcEn ? "true" : "false");
      STDOUT.print(", \"crcaf\":"); STDOUT.print(c.crcAutoflush ? "true" : "false");
      STDOUT.print(", \"whitening\":"); STDOUT.print(c.whitening ? "true" : "false");
      STDOUT.print(", \"manchester\":"); STDOUT.print(c.manchester ? "true" : "false");
      STDOUT.print(", \"fec\":"); STDOUT.print(c.fec ? "true" : "false");
      STDOUT.print(", \"appendstatus\":"); STDOUT.print(c.appendStatus ? "true" : "false");
      STDOUT.print(", \"maxpayload\":"); STDOUT.print(maxp);
      pkt_cfg_warnings(&c, true);
      STDOUT.println(" }");
      return OK;
   }

   STDOUT.print("packet framing on "); STDOUT.println(ifc->name);
   STDOUT.print("  preamble   : "); STDOUT.print(preB); STDOUT.print(" bytes, RX quality threshold pqt="); STDOUT.println(c.pqt);
   STDOUT.print("  sync word  : 0x"); pkt_print_hex(&c.sync1, 1); pkt_print_hex(&c.sync0, 1);
   STDOUT.print(", mode "); STDOUT.print(c.syncMode); STDOUT.print(" ("); STDOUT.print(pkt_syncmode_str(c.syncMode)); STDOUT.println(")");
   STDOUT.print("  length     : ");
   if (c.lenMode == 1)      { STDOUT.print("variable, length byte sent, RX max pktlen="); STDOUT.println(c.pktLen); }
   else if (c.lenMode == 0) { STDOUT.print("fixed, frame = pktlen="); STDOUT.print(c.pktLen); STDOUT.println(" bytes (incl. address byte)"); }
   else                     { STDOUT.println("infinite (not usable for packets)"); }
   STDOUT.print("  address    : ");
   if (c.addrChk == 0) STDOUT.println("off");
   else
   {
      STDOUT.print("byte sent, RX accepts addr="); STDOUT.print(c.addr);
      if (c.addrChk >= 2) STDOUT.print(" + 0x00");
      if (c.addrChk == 3) STDOUT.print(" + 0xFF");
      STDOUT.println();
   }
   STDOUT.print("  crc        : "); STDOUT.print(c.crcEn ? "on" : "off");
   STDOUT.print(", autoflush "); STDOUT.println(c.crcAutoflush ? "on" : "off");
   STDOUT.print("  coding     : whitening "); STDOUT.print(c.whitening ? "on" : "off");
   STDOUT.print(", manchester "); STDOUT.print(c.manchester ? "on" : "off");
   STDOUT.print(", fec "); STDOUT.println(c.fec ? "on" : "off");
   STDOUT.print("  rx status  : appended RSSI/LQI/CRC "); STDOUT.println(c.appendStatus ? "on" : "off (status registers read after the packet)");
   STDOUT.print("  frame      : [preamble][sync]");
   if (c.lenMode == 1) STDOUT.print("[len]");
   if (c.addrChk)      STDOUT.print("[addr]");
   STDOUT.print("[payload]");
   if (c.crcEn)        STDOUT.print("[crc16]");
   STDOUT.println();
   STDOUT.print("  payload    : ");
   if (maxp < 0) STDOUT.println("-");
   else if (c.lenMode == 0) { STDOUT.print("exactly "); STDOUT.print(maxp); STDOUT.println(" bytes"); }
   else { STDOUT.print("1.."); STDOUT.print(maxp); STDOUT.println(" bytes (RX limit; TX allows up to 255 incl. address)"); }
   pkt_cfg_warnings(&c, false);
   return OK;
}
//------------------------------------------------------------------------------------------------------------------
// Transmit 'len' bytes 'repeat' times; addr < 0 = configured address.
static CmdStatus_e pkt_do_send(radio_iface_t* ifc, const uint8_t* data, int len, int addr,
                               int nopt, char** opt, CmdHandler* h)
{
   long repeat = 1, gapMs = 0;
   if (nopt >= 1 && !pkt_parse_int(opt[0], 1, PKT_MAX_REPEAT, &repeat)) { h->setHint("repeat 1..10000"); return WRONG_PARAMS; }
   if (nopt >= 2 && !pkt_parse_int(opt[1], 0, PKT_MAX_GAP_MS, &gapMs))  { h->setHint("gapMs 0..60000"); return WRONG_PARAMS; }

   int mon = monitor_iface_mode(ifc);
   if (mon == 2) { h->setHint("a direct-mode monitor is running on this interface, 'monitor stop' first"); return WRONG_PARAMS; }

   RadioDev* r = ifc->radio;
   long done = 0;
   int  rc   = RL_PKT_OK;
   bool stop = false;
   while (done < repeat && !stop)
   {
      rc = r->pktSend(data, len, addr);
      if (rc != RL_PKT_OK) break;
      done++;
      if (done < repeat)
      {
         stop = pkt_ctrl_c();
         uint32_t s = millis();
         while (!stop && (long)(millis() - s) < gapMs) stop = pkt_ctrl_c();
      }
   }
   if (mon == 1) monitor_pkt_rearm();   // TX left the chip idle; resume monitoring

   if (rc != RL_PKT_OK)
   {
      STDOUT.print("pkt send failed: "); STDOUT.println(radio_pkt_err_str(rc));
      return CC_ERROR;
   }
   STDOUT.print("pkt sent: len="); STDOUT.print(len);
   if (done > 1) { STDOUT.print(" x"); STDOUT.print(done); }
   STDOUT.println();
   return OK;
}
//------------------------------------------------------------------------------------------------------------------
static CmdStatus_e pkt_recv_cmd(radio_iface_t* ifc, int nopt, char** opt, CmdHandler* h)
{
   long timeoutMs = PKT_DEF_RECV_TIMEOUT_MS;
   bool json = true;
   for (int i = 0; i < nopt; i++)
   {
      if      (!strcmp(opt[i], "json")) json = true;
      else if (!strcmp(opt[i], "hex"))  json = false;
      else if (!pkt_parse_int(opt[i], 0, 86400000L, &timeoutMs)) { h->setHint("pkt recv [timeoutMs] [json|hex]"); return WRONG_PARAMS; }
   }
   if (monitor_iface_mode(ifc) != 0) { h->setHint("the monitor is using this interface, 'monitor stop' first"); return WRONG_PARAMS; }

   RadioDev* r = ifc->radio;
   int rc = r->pktRxStart();
   if (rc != RL_PKT_OK)
   {
      STDOUT.print("pkt recv failed: "); STDOUT.println(radio_pkt_err_str(rc));
      return CC_ERROR;
   }

   int ovf = 0, drop = 0;
   bool got = false, aborted = false;
   uint32_t s = millis();
   while (true)
   {
      int pr = r->pktRxPoll(&pkt_rx);
      if (pr == RL_PKT_RX_PACKET)        { got = true; break; }
      else if (pr == RL_PKT_RX_OVERFLOW) ovf++;
      else if (pr == RL_PKT_RX_DROPPED)  drop++;
      if (timeoutMs > 0 && (long)(millis() - s) >= timeoutMs) break;
      if (pkt_ctrl_c()) { aborted = true; break; }
   }
   r->setIdle();

   if (got)
   {
      radio_pkt_print(ifc->name, r->getModulation(), &pkt_rx, json);
      return OK;
   }
   STDOUT.print("pkt recv: "); STDOUT.print(aborted ? "aborted" : "timeout");
   if (ovf || drop) { STDOUT.print(" (overflows="); STDOUT.print(ovf); STDOUT.print(" dropped="); STDOUT.print(drop); STDOUT.print(")"); }
   STDOUT.println();
   return aborted ? OK : CC_ERROR;
}
//------------------------------------------------------------------------------------------------------------------
static void pkt_usage(void)
{
   STDOUT.println("radio <iface> pkt - packets via the CC1101 packet handler (payload only; the chip adds preamble/sync/len/addr/crc)");
   STDOUT.println("- pkt [cfg] [json]                         : show the framing (set it with 'radio <iface> set ...')");
   STDOUT.println("- pkt send <hex> [repeat] [gapMs]          : transmit a payload (max 255 bytes)");
   STDOUT.println("- pkt sendto <addr> <hex> [repeat] [gapMs] : same, with an explicit address byte (addrchk > 0)");
   STDOUT.println("- pkt add <hex>                            : append to the TX buffer (for payloads longer than one line)");
   STDOUT.println("- pkt clear | show                         : clear / print the TX buffer");
   STDOUT.println("- pkt sendbuf [repeat] [gapMs]             : transmit the TX buffer");
   STDOUT.println("- pkt recv [timeoutMs] [json|hex]          : wait for one packet (default 5000 ms, 0 = until ctrl-c)");
   STDOUT.println("framing params: preamble pqt syncmode syncword pktlenmode(0 fixed,1 variable) pktlen addrchk addr crc crcaf whitening manchester fec appendstatus");
}
//------------------------------------------------------------------------------------------------------------------
CmdStatus_e radio_pkt_cmd(radio_iface_t* ifc, int nval, char** vals, CmdHandler* h)
{
   if (nval < 1) return pkt_cfg_cmd(ifc, false);
   const char* a = vals[0];

   if (!strcmp(a, "help")) { pkt_usage(); return OK; }
   if (!strcmp(a, "json")) return pkt_cfg_cmd(ifc, true);
   if (!strcmp(a, "cfg"))  return pkt_cfg_cmd(ifc, nval >= 2 && !strcmp(vals[1], "json"));

   if (!strcmp(a, "send"))
   {
      if (nval < 2) { h->setHint("pkt send <hex> [repeat] [gapMs]"); return NOT_ENOUGH_PARAMS; }
      int n = pkt_parse_hex(vals[1], pkt_parse_tmp, RL_PKT_MAX_PAYLOAD);
      if (n < 0) { h->setHint(n == -2 ? "payload longer than 255 bytes" : "payload: even number of hex digits, e.g. 0A1B2C"); return WRONG_PARAMS; }
      return pkt_do_send(ifc, pkt_parse_tmp, n, -1, nval - 2, &vals[2], h);
   }
   if (!strcmp(a, "sendto"))
   {
      if (nval < 3) { h->setHint("pkt sendto <addr> <hex> [repeat] [gapMs]"); return NOT_ENOUGH_PARAMS; }
      long addr;
      if (!pkt_parse_int(vals[1], 0, 255, &addr)) { h->setHint("addr 0..255"); return WRONG_PARAMS; }
      int n = pkt_parse_hex(vals[2], pkt_parse_tmp, RL_PKT_MAX_PAYLOAD);
      if (n < 0) { h->setHint(n == -2 ? "payload longer than 255 bytes" : "payload: even number of hex digits, e.g. 0A1B2C"); return WRONG_PARAMS; }
      return pkt_do_send(ifc, pkt_parse_tmp, n, (int)addr, nval - 3, &vals[3], h);
   }
   if (!strcmp(a, "add"))
   {
      if (nval < 2) { h->setHint("pkt add <hex>"); return NOT_ENOUGH_PARAMS; }
      int n = pkt_parse_hex(vals[1], pkt_parse_tmp, RL_PKT_MAX_PAYLOAD);
      if (n < 0 && n != -2) { h->setHint("payload: even number of hex digits, e.g. 0A1B2C"); return WRONG_PARAMS; }
      if (n == -2 || pkt_txbuf_len + n > RL_PKT_MAX_PAYLOAD) { h->setHint("TX buffer would exceed 255 bytes"); return WRONG_PARAMS; }
      memcpy(&pkt_txbuf[pkt_txbuf_len], pkt_parse_tmp, n);
      pkt_txbuf_len += n;
      STDOUT.print("pkt buffer: len="); STDOUT.println(pkt_txbuf_len);
      return OK;
   }
   if (!strcmp(a, "clear")) { pkt_txbuf_len = 0; STDOUT.println("pkt buffer: len=0"); return OK; }
   if (!strcmp(a, "show"))
   {
      STDOUT.print("pkt buffer: len="); STDOUT.print(pkt_txbuf_len); STDOUT.print(" ");
      pkt_print_hex(pkt_txbuf, pkt_txbuf_len);
      STDOUT.println();
      return OK;
   }
   if (!strcmp(a, "sendbuf"))
   {
      if (pkt_txbuf_len == 0) { h->setHint("TX buffer is empty, use 'pkt add <hex>'"); return WRONG_PARAMS; }
      return pkt_do_send(ifc, pkt_txbuf, pkt_txbuf_len, -1, nval - 1, &vals[1], h);
   }
   if (!strcmp(a, "recv")) return pkt_recv_cmd(ifc, nval - 1, &vals[1], h);

   h->setHint("pkt cfg|send|sendto|add|clear|show|sendbuf|recv|help");
   return COMMAND_NOT_FOUND;
}
//------------------------------------------------------------------------------------------------------------------
