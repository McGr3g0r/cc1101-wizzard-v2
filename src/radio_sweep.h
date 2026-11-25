//------------------------------------------------------------------------------------------------------------------
// Author: Grzegorz Rajtar
// e-mail: mcgregor@blackmesaeast.com.pl
// (c) 2026
// Modified: 2026-11-25
//------------------------------------------------------------------------------------------------------------------
#ifndef __RADIO_SWEEP_H__
#define __RADIO_SWEEP_H__
//------------------------------------------------------------------------------------------------------------------
#include "CmdHandler.h"
#include "radio_iface.h"
//------------------------------------------------------------------------------------------------------------------
// 'radio <iface> sweep start|stop|status' (swept spectrum / waterfall source)
CmdStatus_e radio_sweep_cmd(radio_iface_t* ifc, int nval, char** vals, CmdHandler* h);
// Called every loop() iteration; non-blocking, advances the sweep state machine.
void radio_sweep_poll(void);
bool radio_sweep_active(void);
radio_iface_t* radio_sweep_iface(void);
// Nearest RX filter bandwidth the CC1101 supports (58035..812500 Hz).
long radio_sweep_snap_rxbw(long hz);
//------------------------------------------------------------------------------------------------------------------
#endif// __RADIO_SWEEP_H__
//------------------------------------------------------------------------------------------------------------------
