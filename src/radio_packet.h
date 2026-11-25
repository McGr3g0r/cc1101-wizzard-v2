//------------------------------------------------------------------------------------------------------------------
// Author: Grzegorz Rajtar
// e-mail: mcgregor@blackmesaeast.com.pl
// (c) 2026
// Modified: 2026-11-24
//------------------------------------------------------------------------------------------------------------------
#ifndef __RADIO_PACKET_H__
#define __RADIO_PACKET_H__
//------------------------------------------------------------------------------------------------------------------
#include "CmdHandler.h"
#include "radio_iface.h"
#include "rl_cc1101.h"
//------------------------------------------------------------------------------------------------------------------
// 'radio <iface> pkt ...' sub-commands (hardware packet engine), see radio_packet.ino
CmdStatus_e radio_pkt_cmd(radio_iface_t* ifc, int nval, char** vals, CmdHandler* h);
// One received packet as one output line - JSON or hex text. Shared by
// 'pkt recv' and the packet-mode monitor so both emit the same format.
void radio_pkt_print(const char* ifname, int mod, const rl_pkt_t* p, bool json);
// Human-readable text for an RL_PKT_ERR_* code.
const char* radio_pkt_err_str(int rc);
//------------------------------------------------------------------------------------------------------------------
#endif// __RADIO_PACKET_H__
//------------------------------------------------------------------------------------------------------------------
