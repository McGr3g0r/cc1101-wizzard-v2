//------------------------------------------------------------------------------------------------------------------
// Author: Grzegorz Rajtar
// e-mail: mcgregor@blackmesaeast.com.pl
// (c) 2026
// Modified: 2026-11-25
//------------------------------------------------------------------------------------------------------------------
// radio <iface> sweep ... - swept spectrum (source data for a waterfall view)
//
//   sweep start <startHz> <stopHz> <stepHz> [rxbwHz] [lines] [dwellUs] [json|hex]
//   sweep stop
//   sweep status
//
// The CC1101 has no IQ output, so this is a swept-tuned analyzer: the radio
// hops across the span and reads RSSI at every point. One pass over the span
// = one output line = one waterfall row. The firmware only measures; the host
// draws, averages, peak-holds, etc.
//
//   rxbwHz   RX filter bandwidth = resolution bandwidth. 0/omitted = auto: the
//            narrowest filter >= stepHz, so neighbouring points overlap and
//            nothing in the span falls between them. Snapped to the CC1101
//            values 58035..812500 Hz.
//   lines    number of lines, 0/omitted = until 'sweep stop'
//   dwellUs  wait after entering RX before RSSI is read, 0/omitted = auto
//            (RX settling + RSSI filter time for the chosen bandwidth)
//
// Output, one line per pass (JSON default):
//   { "sweep":"r0", "ts":123456, "f0":433000000, "df":25000, "n":73, "rbw":58035, "rssi":"5A5B..." }
//   hex: sweep r0 ts=123456 f0=433000000 df=25000 n=73 rbw=58035 5A5B...
// 'rssi' has 2 hex digits per point, point i is at f0 + i*df:
//   dBm = value / 2 - 138        (0.5 dB steps, -138 .. -10.5 dBm)
// (value = CC1101 RSSI register XOR 0x80, i.e. the datasheet conversion with
// RSSI_offset 74, shifted to an unsigned byte.)
//
// How it works: before the first line (and every SWEEP_RECAL_MS after) the
// synthesizer is calibrated once per point and the result stored; a hop is
// then IDLE -> write frequency + stored calibration -> RX without
// calibration (~75 us instead of ~800 us). Everything runs as a
// non-blocking state machine from loop(), so the CLI stays responsive.
// While a sweep runs, other commands that would reconfigure the radio are
// refused; 'sweep stop' restores the previous frequency and RX bandwidth.
//------------------------------------------------------------------------------------------------------------------
#include "settings.h"
#include "CmdHandler.h"
#include "cc1101.h"
#include "radio_iface.h"
#include "radio_sweep.h"
#include "rl_cc1101.h"
//------------------------------------------------------------------------------------------------------------------
int monitor_iface_mode(radio_iface_t* ifc);   // Monitor.ino
//------------------------------------------------------------------------------------------------------------------
#define SWEEP_MAX_POINTS     512
#define SWEEP_SETTLE_US      90       // IDLE -> RX without calibration is ~75 us (datasheet), plus margin
#define SWEEP_CAL_WAIT_US    720      // SCAL duration, poll MARCSTATE after this
#define SWEEP_CAL_TIMEOUT_US 5000
#define SWEEP_RECAL_MS       60000    // re-calibrate the table periodically (temperature drift)
#define SWEEP_MAX_DWELL_US   100000
#define SWEEP_FMT_JSON       0
#define SWEEP_FMT_HEX        1
//------------------------------------------------------------------------------------------------------------------
static const long sweep_rxbw_table[16] =
{
   58035, 67708, 81250, 101563, 116071, 135417, 162500, 203125,
   232143, 270833, 325000, 406250, 464286, 541667, 650000, 812500
};
//------------------------------------------------------------------------------------------------------------------
enum { SW_CAL, SW_SWEEP };
//------------------------------------------------------------------------------------------------------------------
static struct
{
   bool           active;
   radio_iface_t* ifc;
   uint32_t       f0, df;
   int            n;
   long           rbw;
   uint32_t       dwellUs;
   uint32_t       maxLines;     // 0 = endless
   int            fmt;
   int            phase;
   int            idx;
   bool           waiting;      // a cal/tune was started, result due at 'due'
   uint32_t       due;
   uint32_t       calStartUs;
   uint32_t       lastCalMs;
   uint32_t       lineTs;
   uint32_t       lines;
   uint32_t       startMs;
   uint32_t       lastLineMs;   // duration of the last completed line
   int            savedFreqKhz;
   int            savedRxBw;
} sw;
static rl_sweep_pt_t sw_pts[SWEEP_MAX_POINTS];
static uint8_t       sw_rssi[SWEEP_MAX_POINTS];
static char          sw_line[2 * SWEEP_MAX_POINTS + 1];
//------------------------------------------------------------------------------------------------------------------
bool radio_sweep_active(void) { return sw.active; }
radio_iface_t* radio_sweep_iface(void) { return sw.active ? sw.ifc : 0; }
//------------------------------------------------------------------------------------------------------------------
long radio_sweep_snap_rxbw(long hz)
{
   long best = sweep_rxbw_table[0];
   long bestErr = labs(hz - best);
   for (int i = 1; i < 16; i++)
   {
      long e = labs(hz - sweep_rxbw_table[i]);
      if (e < bestErr) { best = sweep_rxbw_table[i]; bestErr = e; }
   }
   return best;
}
//------------------------------------------------------------------------------------------------------------------
static long sweep_auto_rxbw(uint32_t stepHz)
{
   for (int i = 0; i < 16; i++) if (sweep_rxbw_table[i] >= (long)stepHz) return sweep_rxbw_table[i];
   return sweep_rxbw_table[15];
}
//------------------------------------------------------------------------------------------------------------------
// RX settling + time for the RSSI estimate to follow a new channel. The RSSI
// filter runs at a rate proportional to the RX filter bandwidth, so narrow
// filters need longer; ~20 / rbw s covers the default AGC filter length with
// margin. Tunable with the dwellUs argument if a host sees smeared lines.
static uint32_t sweep_auto_dwell(long rbw)
{
   uint32_t t = (uint32_t)(20000000L / rbw);
   if (t < 20) t = 20;
   return SWEEP_SETTLE_US + t;
}
//------------------------------------------------------------------------------------------------------------------
static bool sweep_parse_u32(const char* s, uint32_t lo, uint32_t hi, uint32_t* out)
{
   char* end = 0;
   unsigned long v = strtoul(s, &end, 0);
   if (end == s || *end != 0 || v < lo || v > hi) return false;
   *out = (uint32_t)v;
   return true;
}
//------------------------------------------------------------------------------------------------------------------
static void sweep_finish(const char* why)
{
   if (!sw.active) return;
   sw.active = false;
   rl_sweep_end();
   RadioDev* r = sw.ifc->radio;
   r->setRxBw(sw.savedRxBw);
   r->setFreq(sw.savedFreqKhz);
   r->setIdle();
   STDOUT.print("sweep "); STDOUT.print(why);
   STDOUT.print(": lines="); STDOUT.println(sw.lines);
}
//------------------------------------------------------------------------------------------------------------------
static void sweep_emit_line(void)
{
   static const char hx[] = "0123456789ABCDEF";
   for (int i = 0; i < sw.n; i++)
   {
      sw_line[2 * i]     = hx[sw_rssi[i] >> 4];
      sw_line[2 * i + 1] = hx[sw_rssi[i] & 0x0F];
   }
   sw_line[2 * sw.n] = 0;

   if (sw.fmt == SWEEP_FMT_JSON)
   {
      STDOUT.print("{ \"sweep\":\""); STDOUT.print(sw.ifc->name);
      STDOUT.print("\", \"ts\":"); STDOUT.print(sw.lineTs);
      STDOUT.print(", \"f0\":"); STDOUT.print(sw.f0);
      STDOUT.print(", \"df\":"); STDOUT.print(sw.df);
      STDOUT.print(", \"n\":"); STDOUT.print(sw.n);
      STDOUT.print(", \"rbw\":"); STDOUT.print(sw.rbw);
      STDOUT.print(", \"rssi\":\""); STDOUT.print(sw_line); STDOUT.println("\" }");
   }
   else
   {
      STDOUT.print("sweep "); STDOUT.print(sw.ifc->name);
      STDOUT.print(" ts="); STDOUT.print(sw.lineTs);
      STDOUT.print(" f0="); STDOUT.print(sw.f0);
      STDOUT.print(" df="); STDOUT.print(sw.df);
      STDOUT.print(" n="); STDOUT.print(sw.n);
      STDOUT.print(" rbw="); STDOUT.print(sw.rbw);
      STDOUT.print(" "); STDOUT.println(sw_line);
   }
}
//------------------------------------------------------------------------------------------------------------------
void radio_sweep_poll(void)
{
   if (!sw.active) return;

   // Do as many steps as are due right now, never wait: each step either
   // starts an operation and records when its result is due, or collects a
   // result whose time has come. Bounded so one call never runs long.
   uint32_t budget = micros();
   while (sw.active && (uint32_t)(micros() - budget) < 2000)
   {
      uint32_t now = micros();

      if (sw.phase == SW_CAL)
      {
         if (!sw.waiting)
         {
            rl_sweep_cal_start(&sw_pts[sw.idx]);
            sw.calStartUs = now;
            sw.due = now + SWEEP_CAL_WAIT_US;
            sw.waiting = true;
            return;
         }
         if ((int32_t)(now - sw.due) < 0) return;
         if (!rl_sweep_cal_poll(&sw_pts[sw.idx]))
         {
            if ((uint32_t)(now - sw.calStartUs) > SWEEP_CAL_TIMEOUT_US) { sweep_finish("aborted (synthesizer calibration failed)"); return; }
            sw.due = now + 50;
            return;
         }
         sw.waiting = false;
         if (++sw.idx >= sw.n)
         {
            sw.phase = SW_SWEEP;
            sw.idx = 0;
            sw.lastCalMs = millis();
         }
         continue;
      }

      // SW_SWEEP
      if (!sw.waiting)
      {
         if (sw.idx == 0) sw.lineTs = millis();
         rl_sweep_tune(&sw_pts[sw.idx]);
         sw.due = micros() + sw.dwellUs;
         sw.waiting = true;
         return;
      }
      if ((int32_t)(now - sw.due) < 0) return;
      sw_rssi[sw.idx] = rl_sweep_rssi_raw() ^ 0x80;
      sw.waiting = false;
      if (++sw.idx >= sw.n)
      {
         sw.idx = 0;
         sw.lines++;
         sw.lastLineMs = millis() - sw.lineTs;
         sweep_emit_line();
         if (sw.maxLines && sw.lines >= sw.maxLines) { sweep_finish("done"); return; }
         if (millis() - sw.lastCalMs > SWEEP_RECAL_MS) sw.phase = SW_CAL;
      }
   }
}
//------------------------------------------------------------------------------------------------------------------
static CmdStatus_e sweep_start(radio_iface_t* ifc, int nval, char** vals, CmdHandler* h)
{
   const char* usage = "sweep start <startHz> <stopHz> <stepHz> [rxbwHz] [lines] [dwellUs] [json|hex]";
   if (sw.active) { h->setHint("a sweep is already running, 'sweep stop' first"); return WRONG_PARAMS; }
   if (monitor_iface_mode(ifc) != 0) { h->setHint("the monitor is using this interface, 'monitor stop' first"); return WRONG_PARAMS; }

   int fmt = SWEEP_FMT_JSON;
   uint32_t num[6] = { 0, 0, 0, 0, 0, 0 };
   int nnum = 0;
   for (int i = 0; i < nval; i++)
   {
      if      (!strcmp(vals[i], "json")) fmt = SWEEP_FMT_JSON;
      else if (!strcmp(vals[i], "hex"))  fmt = SWEEP_FMT_HEX;
      else if (nnum < 6 && sweep_parse_u32(vals[i], 0, 0xFFFFFFFFUL, &num[nnum])) nnum++;
      else { h->setHint(usage); return WRONG_PARAMS; }
   }
   if (nnum < 3) { h->setHint(usage); return NOT_ENOUGH_PARAMS; }

   uint32_t f0 = num[0], f1 = num[1], df = num[2];
   if (df < 1000) { h->setHint("stepHz >= 1000"); return WRONG_PARAMS; }
   if (f1 < f0) { h->setHint("stopHz must be >= startHz"); return WRONG_PARAMS; }
   int band = rl_sweep_band(f0);
   if (band == 0 || rl_sweep_band(f1) != band) { h->setHint("start and stop must be in one band: 300-348, 387-464 or 779-928 MHz"); return WRONG_PARAMS; }
   uint32_t n = (f1 - f0) / df + 1;
   if (n > SWEEP_MAX_POINTS) { h->setHint("too many points (max 512): use a larger step or a smaller span"); return WRONG_PARAMS; }

   long rbw = (nnum >= 4 && num[3] != 0) ? radio_sweep_snap_rxbw((long)num[3]) : sweep_auto_rxbw(df);
   uint32_t lines = (nnum >= 5) ? num[4] : 0;
   uint32_t dwell = (nnum >= 6 && num[5] != 0) ? num[5] : sweep_auto_dwell(rbw);
   if (dwell > SWEEP_MAX_DWELL_US) { h->setHint("dwellUs <= 100000"); return WRONG_PARAMS; }

   RadioDev* r = ifc->radio;
   sw.ifc          = ifc;
   sw.savedFreqKhz = r->getFreq();
   sw.savedRxBw    = r->getRxBw();

   // the RX filter is set through RadioDev (RadioLib computes the register
   // fields) before the sweep takes the chip over; restored by 'sweep stop'
   r->setIdle();
   r->setRxBw((int)rbw);
   if (!rl_sweep_begin()) { h->setHint("radio not initialised"); return CC_ERROR; }

   sw.f0 = f0; sw.df = df; sw.n = (int)n; sw.rbw = rbw;
   sw.dwellUs = dwell; sw.maxLines = lines; sw.fmt = fmt;
   for (int i = 0; i < sw.n; i++) rl_sweep_prepare(&sw_pts[i], f0 + (uint32_t)i * df);
   sw.phase = SW_CAL; sw.idx = 0; sw.waiting = false;
   sw.lines = 0; sw.lastLineMs = 0; sw.startMs = millis();
   sw.active = true;

   STDOUT.print("sweep started on "); STDOUT.print(ifc->name);
   STDOUT.print(": f0="); STDOUT.print(f0);
   STDOUT.print(" f1="); STDOUT.print(f0 + (uint32_t)(n - 1) * df);
   STDOUT.print(" df="); STDOUT.print(df);
   STDOUT.print(" n="); STDOUT.print(n);
   STDOUT.print(" rbw="); STDOUT.print(rbw);
   STDOUT.print(" dwell="); STDOUT.print(dwell);
   STDOUT.print("us lines="); STDOUT.print(lines);
   STDOUT.print(" fmt="); STDOUT.print(fmt == SWEEP_FMT_JSON ? "json" : "hex");
   STDOUT.print(" (type 'radio "); STDOUT.print(ifc->name); STDOUT.println(" sweep stop' to end)");
   return OK;
}
//------------------------------------------------------------------------------------------------------------------
static CmdStatus_e sweep_status(void)
{
   if (!sw.active) { STDOUT.println("sweep: idle"); return OK; }
   uint32_t el = millis() - sw.startMs;
   STDOUT.print("sweep: running on "); STDOUT.print(sw.ifc->name);
   STDOUT.print(" f0="); STDOUT.print(sw.f0);
   STDOUT.print(" df="); STDOUT.print(sw.df);
   STDOUT.print(" n="); STDOUT.print(sw.n);
   STDOUT.print(" rbw="); STDOUT.print(sw.rbw);
   STDOUT.print(" dwell="); STDOUT.print(sw.dwellUs);
   STDOUT.print("us lines="); STDOUT.print(sw.lines);
   STDOUT.print(" line_ms="); STDOUT.print(sw.lastLineMs);
   STDOUT.print(" lines_per_s=");
   STDOUT.println(el ? (float)sw.lines * 1000.0f / (float)el : 0.0f, 1);
   return OK;
}
//------------------------------------------------------------------------------------------------------------------
CmdStatus_e radio_sweep_cmd(radio_iface_t* ifc, int nval, char** vals, CmdHandler* h)
{
   if (nval < 1 || !strcmp(vals[0], "status")) return sweep_status();
   if (!strcmp(vals[0], "start")) return sweep_start(ifc, nval - 1, &vals[1], h);
   if (!strcmp(vals[0], "stop"))
   {
      if (!sw.active) { STDOUT.println("sweep: idle"); return OK; }
      sweep_finish("stopped");
      return OK;
   }
   h->setHint("sweep start <startHz> <stopHz> <stepHz> [rxbwHz] [lines] [dwellUs] [json|hex] | stop | status");
   return COMMAND_NOT_FOUND;
}
//------------------------------------------------------------------------------------------------------------------
