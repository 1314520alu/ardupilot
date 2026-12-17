/*
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * The files under src/ are included here so waf's top-level glob does not
 * compile them into builds that leave AP_ARINC429_ENABLED at 0.
 */

#include "AP_ARINC429_config.h"

#if AP_ARINC429_ENABLED

#include "AP_ARINC429.h"

#include <AP_HAL/AP_HAL.h>
#include <AP_Arming/AP_Arming.h>
#include <AP_Logger/AP_Logger_config.h>
#include <AP_Math/AP_Math.h>
#include <AP_Notify/AP_Notify.h>
#include <AP_RPM/AP_RPM_config.h>
/* 4.6.3 has no AP_Motors_config.h. Motors stay compiled into the vehicle. */
#ifndef AP_MOTORS_ENABLED
#define AP_MOTORS_ENABLED 1
#endif
#include <AP_Baro/AP_Baro_config.h>
#include <AP_AHRS/AP_AHRS_config.h>
#include <AP_GPS/AP_GPS_config.h>
#include <AP_RTC/AP_RTC_config.h>
#include <GCS_MAVLink/GCS.h>
#include <RC_Channel/RC_Channel.h>
#include <cstdio>
#include <cstring>
#include <errno.h>

#if HAL_LOGGING_ENABLED
#include <AP_Logger/AP_Logger.h>
#endif

#if AP_RPM_ENABLED
#include <AP_RPM/AP_RPM.h>
#endif
#if AP_MOTORS_ENABLED
#include <AP_Motors/AP_Motors_Class.h>
#endif
#if AP_BARO_ENABLED
#include <AP_Baro/AP_Baro.h>
#endif
#if AP_AHRS_ENABLED
#include <AP_AHRS/AP_AHRS.h>
#endif
#if AP_GPS_ENABLED
#include <AP_GPS/AP_GPS.h>
#include <AP_Common/time.h>
#endif
#if AP_RTC_ENABLED
#include <AP_RTC/AP_RTC.h>
#endif

#if AP_NETWORKING_ENABLED
#include <AP_Networking/AP_Networking.h>
#endif

extern const AP_HAL::HAL &hal;

AP_ARINC429 *AP_ARINC429::_singleton;

const AP_Param::GroupInfo AP_ARINC429::var_info[] = {
    // @Param: ENABLE
    // @DisplayName: CS35 ARINC429 enable
    // @Description: Enable the CS35 ARINC429 codec. Default is enabled. Received words are monitoring data. Label 310 carries the helicopter collective as a voltage. Labels 312, 313, 314 and 316 carry baro pressure, baro temperature, absolute altitude and true airspeed when those samples are valid. Labels 321 to 326 carry UTC from GPS or the RTC. Labels 317, 320 and 331 are not sent. Labels 340, 342 and 344 are filled only when A429_ENG_CH selects an RC channel. This does not move motors, servos, or eRob, and it does not claim Ethernet.
    // @Values: 0:Disabled,1:Enabled
    // @User: Advanced
    AP_GROUPINFO_FLAGS("ENABLE", 0, AP_ARINC429, _enable, 1, AP_PARAM_FLAG_ENABLE),

    // @Param: SDI
    // @DisplayName: CS35 ARINC429 expected SDI
    // @Description: Source/Destination Identifier required on D9..D10 before a word is fresh. Appendix B default is 00.
    // @Values: 0:00,1:01,2:10,3:11
    // @User: Advanced
    AP_GROUPINFO("SDI", 1, AP_ARINC429, _sdi, 0),

    // @Param: NG_TO
    // @DisplayName: Ng freshness timeout
    // @Description: Freshness timeout for label 144 Ng. 0 disables the timeout. The 24 ms ECU nominal refresh is not this value. An invalid word does not refresh the timer.
    // @Units: ms
    // @Range: 0 60000
    // @User: Advanced
    AP_GROUPINFO("NG_TO", 2, AP_ARINC429, _to_ng_ms, 0),

    // @Param: NP_TO
    // @DisplayName: Np freshness timeout
    // @Description: Freshness timeout for label 145 Np. 0 disables the timeout. Invalid words do not refresh the timer.
    // @Units: ms
    // @Range: 0 60000
    // @User: Advanced
    AP_GROUPINFO("NP_TO", 3, AP_ARINC429, _to_np_ms, 0),

    // @Param: T45_TO
    // @DisplayName: T45 freshness timeout
    // @Description: Freshness timeout for label 147 T45. 0 disables the timeout. Invalid words do not refresh the timer.
    // @Units: ms
    // @Range: 0 60000
    // @User: Advanced
    AP_GROUPINFO("T45_TO", 4, AP_ARINC429, _to_t45_ms, 0),

    // @Param: MKP_TO
    // @DisplayName: Torque freshness timeout
    // @Description: Freshness timeout for label 151 torque. 0 disables the timeout. Invalid words do not refresh the timer.
    // @Units: ms
    // @Range: 0 60000
    // @User: Advanced
    AP_GROUPINFO("MKP_TO", 5, AP_ARINC429, _to_mkp_ms, 0),

    // @Param: WN1_TO
    // @DisplayName: Warn freshness timeout
    // @Description: Freshness timeout for label 175 warn. 0 disables the timeout. Invalid words do not refresh the timer.
    // @Units: ms
    // @Range: 0 60000
    // @User: Advanced
    AP_GROUPINFO("WN1_TO", 6, AP_ARINC429, _to_wn1_ms, 0),

    // @Param: ST_TO
    // @DisplayName: State freshness timeout
    // @Description: Freshness timeout for label 176 state. 0 disables the timeout. Invalid words do not refresh the timer.
    // @Units: ms
    // @Range: 0 60000
    // @User: Advanced
    AP_GROUPINFO("ST_TO", 7, AP_ARINC429, _to_st_ms, 0),

    // @Param: WN2_TO
    // @DisplayName: Warn2 freshness timeout
    // @Description: Freshness timeout for label 177 warn2. 0 disables the timeout. Invalid words do not refresh the timer.
    // @Units: ms
    // @Range: 0 60000
    // @User: Advanced
    AP_GROUPINFO("WN2_TO", 8, AP_ARINC429, _to_wn2_ms, 0),

    // @Param: IP0
    // @DisplayName: NT1-M peer address octet 0
    // @Description: Most significant octet of the NT1-M TCP server address. Zero is a legal octet, so 10.0.0.1 and 192.168.0.7 are usable. The socket stays closed only when all four octets are 0 or A429_REM_PORT is 0. This does not change the flight controller address. The manual example 192.168.3.7 is not programmed here.
    // @Range: 0 255
    // @User: Advanced
    AP_GROUPINFO("IP0", 9, AP_ARINC429, _ip0, 0),

    // @Param: IP1
    // @DisplayName: NT1-M peer address octet 1
    // @Description: Second octet of the NT1-M TCP server address. Zero is a legal octet. Combined with IP0, IP2 and IP3; a single zero octet does not disable the client.
    // @Range: 0 255
    // @User: Advanced
    AP_GROUPINFO("IP1", 10, AP_ARINC429, _ip1, 0),

    // @Param: IP2
    // @DisplayName: NT1-M peer address octet 2
    // @Description: Third octet of the NT1-M TCP server address. Zero is a legal octet. Combined with the other octets; a single zero octet does not disable the client.
    // @Range: 0 255
    // @User: Advanced
    AP_GROUPINFO("IP2", 11, AP_ARINC429, _ip2, 0),

    // @Param: IP3
    // @DisplayName: NT1-M peer address octet 3
    // @Description: Least significant octet of the NT1-M TCP server address. Zero is a legal octet. The destination is unconfigured only when the whole address is 0.0.0.0 or the remote port is 0.
    // @Range: 0 255
    // @User: Advanced
    AP_GROUPINFO("IP3", 12, AP_ARINC429, _ip3, 0),

    // @Param: REM_PORT
    // @DisplayName: NT1-M TCP server port
    // @Description: Remote TCP port of the NT1-M. 0 does not open a socket. The manual factory example is 8887 and is not programmed here. The flight controller connects as a TCP client and uses an ephemeral local port.
    // @Range: 0 65535
    // @User: Advanced
    AP_GROUPINFO("REM_PORT", 13, AP_ARINC429, _rem_port, 0),

    // @Param: LOC_PORT
    // @DisplayName: Unused local port
    // @Description: Stored only. The TCP client does not bind this port. The shared Ethernet interface is not claimed.
    // @Range: 0 65535
    // @User: Advanced
    AP_GROUPINFO("LOC_PORT", 14, AP_ARINC429, _loc_port, 0),

    // @Param: FRAME
    // @DisplayName: ARINC429 byte framing
    // @Description: Default 2 is the RS422-429-1C profile: C0 plus four little-endian bytes, with only the label byte bit-reversed. 0 leaves the TCP bytes uninterpreted. 1 is the provisional UART429-S profile and still sends the codec logical word with the label integer not bit-reversed. No value sends a CD rate command or opens the socket by itself. The NT1-M path is not hardware-validated.
    // @Values: 0:None,1:UART429-S_C0_provisional,2:RS422-429-1C
    // @User: Advanced
    AP_GROUPINFO("FRAME", 15, AP_ARINC429, _frame, 2),

    // @Param: ENG_CH
    // @DisplayName: Engine run RC channel
    // @Description: RC channel that requests engine run. 0 leaves labels 340, 342 and 344 on the simulation snapshot. 1 to 16 select a channel. PWM above 1800 requests run. Low, middle, an invalid sample, or RC failsafe requests stop. There is no separate start label: idle makes the ECU sequence the starter and ignition. Motor interlock is aux function 32, not this channel. Cold-run and false-start use COLD_CH and FALS_CH. This does not move motors, servos, or eRob.
    // @Range: 0 16
    // @User: Advanced
    AP_GROUPINFO("ENG_CH", 16, AP_ARINC429, _eng_ch, 0),

    // @Param: COLD_CH
    // @DisplayName: Cold-run RC channel
    // @Description: RC channel for the cold-run command, protocol bit 17 of labels 340, 342 and 344. 0 disables it, which is the default, so an existing aircraft sends no cold-run until a channel is assigned. 1 to 16 select a spare channel. Do not use the engine switch, the motor-interlock channel, or a flight stick. A raw PWM rise through 1800, with the sample inside 800 to 2200 and RC not failed, pulses bit 17 for 50 ms and then clears it. The switch must be seen low before a high counts, including at boot and when this channel number changes. Holding high does not repeat. The pulse is sent only while the engine command is stop and the aircraft is on the ground. A rise on the same pass as FALS_CH sends neither bit.
    // @Range: 0 16
    // @User: Advanced
    AP_GROUPINFO("COLD_CH", 24, AP_ARINC429, _cold_ch, 0),

    // @Param: FALS_CH
    // @DisplayName: False-start RC channel
    // @Description: RC channel for the false-start command, protocol bit 18 of labels 340, 342 and 344. 0 disables it, which is the default. 1 to 16 select a spare channel, not the engine switch, the motor interlock, a flight stick, or COLD_CH. The edge, the 50 ms pulse, the arming rule, and the stop plus on-ground gate match COLD_CH. A rise on the same pass as COLD_CH sends neither bit.
    // @Range: 0 16
    // @User: Advanced
    AP_GROUPINFO("FALS_CH", 25, AP_ARINC429, _fals_ch, 0),

    // @Param: NR_INST
    // @DisplayName: Rotor RPM sensor instance
    // @Description: AP_RPM instance for measured rotor speed on label 311 and for the optional runup check. 0 is the first sensor (RPM1) and 1 is RPM2. Label 311 is sent only while this sensor returns a finite rpm and NR_REF is greater than 0. A missing sample clears 311 and does not by itself abort flight. The runup check runs only when NR_REF, NR_CRIT and RUNUP are all non-zero.
    // @Range: 0 7
    // @User: Advanced
    AP_GROUPINFO("NR_INST", 17, AP_ARINC429, _nr_inst, 0),

    // @Param: NR_REF
    // @DisplayName: Rotor rpm at 100 percent Nr
    // @Description: Rotor rpm that is 100 percent Nr. Label 311 percent is measured rpm times 100 divided by this value, at 0.01 percent resolution. 0 sends no label 311 and disables the runup check. No default rpm is substituted for 0. Flight is still commanded before Nr reaches NR_CRIT.
    // @Units: rpm
    // @Range: 0 100000
    // @Increment: 1
    // @User: Advanced
    AP_GROUPINFO("NR_REF", 18, AP_ARINC429, _nr_ref, 0),

    // @Param: NR_CRIT
    // @DisplayName: Runup Nr threshold
    // @Description: Nr percent that ends the runup watch. 0 disables the runup check. Reaching this value latches success, so a later dip does not return the command to idle.
    // @Units: %
    // @Range: 0 150
    // @Increment: 1
    // @User: Advanced
    AP_GROUPINFO("NR_CRIT", 19, AP_ARINC429, _nr_crit, 0),

    // @Param: RUNUP
    // @DisplayName: Runup time limit
    // @Description: Seconds Nr may stay below NR_CRIT after flight is commanded. 0 disables the runup check. If the time elapses while a valid RPM sample is still below NR_CRIT, labels 340, 342 and 344 return to idle until motor interlock is released or the aircraft is disarmed. No RPM sample does not abort. NR_REF, NR_CRIT and RUNUP must all be non-zero.
    // @Units: s
    // @Range: 0 120
    // @Increment: 0.1
    // @User: Advanced
    AP_GROUPINFO("RUNUP", 20, AP_ARINC429, _runup, 0),

    // @Param: CLP_V0
    // @DisplayName: Label 310 voltage at 0 percent collective
    // @Description: Voltage on label 310 when the helicopter collective output is 0 percent. 100 percent uses CLP_V100. Collective outside 0 to 100 percent is clamped, then V = CLP_V0 + (CLP_V100 - CLP_V0) * collective_percent / 100. The word is that voltage at 0.01 V, not a percent and not blade degrees. Defaults of 1 V and 9 V give V = 1 + 8 * collective_percent / 100. A missing or non-finite collective, or a non-finite endpoint, omits label 310 for that frame.
    // @Units: V
    // @Range: -300 300
    // @Increment: 0.01
    // @User: Advanced
    AP_GROUPINFO("CLP_V0", 21, AP_ARINC429, _clp_v0, 1.0f),

    // @Param: CLP_V100
    // @DisplayName: Label 310 voltage at 100 percent collective
    // @Description: Voltage on label 310 when the helicopter collective output is 100 percent. See CLP_V0. Default 9 V.
    // @Units: V
    // @Range: -300 300
    // @Increment: 0.01
    // @User: Advanced
    AP_GROUPINFO("CLP_V100", 22, AP_ARINC429, _clp_v100, 9.0f),

    // @Param: TLM_HZ
    // @DisplayName: ARINC429 telemetry rate
    // @Description: Rate of Ng, Np, T45, torque, and the fast FC-to-ECU names (collective volts, Nr, and the three command words). Other decoded labels, including FC air-data and UTC, are sent at 1 Hz, and the fourteen label counts are packed into four integers at 1 Hz. 0 disables every A429 named value and the stale text. The dataflash log is not affected. Maximum 20.
    // @Units: Hz
    // @Range: 0 20
    // @User: Advanced
    AP_GROUPINFO("TLM_HZ", 23, AP_ARINC429, _tlm_hz, 10),

    AP_GROUPEND
};

AP_ARINC429::AP_ARINC429()
{
    _singleton = this;
    AP_Param::setup_object_defaults(this, var_info);
}

static uint32_t timeout_ms_to_us(int16_t ms)
{
    if (ms <= 0) {
        return 0;
    }
    return (uint32_t)ms * 1000u;
}

static uint8_t clamp_octet(int16_t v)
{
    if (v < 0) {
        return 0;
    }
    if (v > 255) {
        return 255;
    }
    return (uint8_t)v;
}

static uint16_t clamp_port(int32_t v)
{
    if (v < 0) {
        return 0;
    }
    if (v > 65535) {
        return 65535;
    }
    return (uint16_t)v;
}

void AP_ARINC429::apply_params(void)
{
    int16_t sdi = _sdi.get();
    if (sdi < 0 || sdi > 3) {
        sdi = 0;
    }
    a429_core_set_sdi(&_core, (uint8_t)sdi);
    a429_link_set_timeout_us(&_core.link, 0, timeout_ms_to_us(_to_ng_ms.get()));
    a429_link_set_timeout_us(&_core.link, 1, timeout_ms_to_us(_to_np_ms.get()));
    a429_link_set_timeout_us(&_core.link, 2, timeout_ms_to_us(_to_t45_ms.get()));
    a429_link_set_timeout_us(&_core.link, 3, timeout_ms_to_us(_to_mkp_ms.get()));
    a429_link_set_timeout_us(&_core.link, 4, timeout_ms_to_us(_to_wn1_ms.get()));
    a429_link_set_timeout_us(&_core.link, 5, timeout_ms_to_us(_to_st_ms.get()));
    a429_link_set_timeout_us(&_core.link, 6, timeout_ms_to_us(_to_wn2_ms.get()));

    _core.endpoint.remote_ipv4 =
        ((uint32_t)clamp_octet(_ip0.get()) << 24) |
        ((uint32_t)clamp_octet(_ip1.get()) << 16) |
        ((uint32_t)clamp_octet(_ip2.get()) << 8) |
        (uint32_t)clamp_octet(_ip3.get());
    _core.endpoint.remote_port = clamp_port(_rem_port.get());
    _core.endpoint.local_port = clamp_port(_loc_port.get());
    if (_core.endpoint.remote_ipv4 != 0 && _core.endpoint.remote_port != 0) {
        _core.endpoint.carrier = A429_CARRIER_TCP_CLIENT;
    } else {
        _core.endpoint.carrier = A429_CARRIER_UNSPECIFIED;
    }
    a429_tcp_configure(&_core.tcp, 1, _core.endpoint.remote_ipv4, _core.endpoint.remote_port);
    {
        int8_t frame = _frame.get();
        uint8_t profile = A429_FRAME_NONE;
        if (frame == (int8_t)A429_FRAME_UART429S_C0) {
            profile = A429_FRAME_UART429S_C0;
        } else if (frame == (int8_t)A429_FRAME_RS422_429_1C) {
            profile = A429_FRAME_RS422_429_1C;
        }
        a429_core_set_frame(&_core, profile);
    }
}

#if AP_NETWORKING_ENABLED
int AP_ARINC429::tcp_stream_open(void *ctx, uint32_t ipv4_host, uint16_t port)
{
    AP_ARINC429 *self = static_cast<AP_ARINC429 *>(ctx);
    char addr[16];
    unsigned octets[4];
    unsigned i;
    char *p;
    if (self->_tcp_sock != nullptr) {
        delete self->_tcp_sock;
        self->_tcp_sock = nullptr;
    }
    self->_tcp_sock = NEW_NOTHROW SocketAPM(false);
    if (self->_tcp_sock == nullptr) {
        return -1;
    }
    self->_tcp_sock->set_blocking(false);
    octets[0] = (unsigned)((ipv4_host >> 24) & 0xFFu);
    octets[1] = (unsigned)((ipv4_host >> 16) & 0xFFu);
    octets[2] = (unsigned)((ipv4_host >> 8) & 0xFFu);
    octets[3] = (unsigned)(ipv4_host & 0xFFu);
    p = addr;
    for (i = 0; i < 4u; i++) {
        unsigned v = octets[i];
        char tmp[3];
        uint8_t n = 0;
        if (i > 0) {
            *p++ = '.';
        }
        do {
            tmp[n++] = (char)('0' + (v % 10u));
            v /= 10u;
        } while (v > 0u && n < 3u);
        while (n > 0u) {
            *p++ = tmp[--n];
        }
    }
    *p = '\0';
    /* Blocks this worker thread for at most 200 ms. Not the vehicle loop. */
    if (!self->_tcp_sock->connect_timeout(addr, port, 200)) {
        delete self->_tcp_sock;
        self->_tcp_sock = nullptr;
        return -1;
    }
    self->_tcp_sock->set_blocking(false);
    return 0;
}

int AP_ARINC429::tcp_stream_send(void *ctx, const uint8_t *bytes, uint16_t n)
{
    AP_ARINC429 *self = static_cast<AP_ARINC429 *>(ctx);
    ssize_t wrote;
    if (self->_tcp_sock == nullptr) {
        return -1;
    }
    wrote = self->_tcp_sock->send(bytes, n);
    if (wrote > 0) {
        return (int)wrote;
    }
    if (wrote < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
        return 0;
    }
    return -1;
}

int AP_ARINC429::tcp_stream_recv(void *ctx, uint8_t *bytes, uint16_t n)
{
    AP_ARINC429 *self = static_cast<AP_ARINC429 *>(ctx);
    ssize_t got;
    if (self->_tcp_sock == nullptr) {
        return -1;
    }
    got = self->_tcp_sock->recv(bytes, n, 0);
    if (got > 0) {
        return (int)got;
    }
    if (got < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
        return 0;
    }
    return -1;
}

void AP_ARINC429::tcp_stream_close(void *ctx)
{
    AP_ARINC429 *self = static_cast<AP_ARINC429 *>(ctx);
    if (self->_tcp_sock != nullptr) {
        delete self->_tcp_sock;
        self->_tcp_sock = nullptr;
    }
}

uint32_t AP_ARINC429::tcp_stream_now(void *ctx)
{
    (void)ctx;
    return AP_HAL::micros();
}

void AP_ARINC429::tcp_lock_cb(void *ctx)
{
    static_cast<AP_ARINC429 *>(ctx)->_tcp_sem.take_blocking();
}

void AP_ARINC429::tcp_unlock_cb(void *ctx)
{
    static_cast<AP_ARINC429 *>(ctx)->_tcp_sem.give();
}

void AP_ARINC429::tcp_worker(void)
{
    while (!hal.scheduler->is_system_initialized()) {
        hal.scheduler->delay(100);
    }
    while (true) {
        /* Do not open a socket until the existing stack has an address.
         * This function does not write NET_IP or restart the interface. */
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
        /* Host sockets do not wait on the lwIP address. The SITL
         * networking backend leaves get_ip_active() at 0. */
#else
        if (AP::network().get_ip_active() == 0) {
            hal.scheduler->delay(100);
            continue;
        }
#endif
        a429_tcp_poll(&_core.tcp, AP_HAL::micros());
        hal.scheduler->delay(2);
    }
}
#endif

void AP_ARINC429::init(void)
{
    a429_core_init(&_core);
#if AP_NETWORKING_ENABLED
    {
        a429_stream_t stream;
        memset(&stream, 0, sizeof(stream));
        stream.open = tcp_stream_open;
        stream.send = tcp_stream_send;
        stream.recv = tcp_stream_recv;
        stream.close = tcp_stream_close;
        stream.ctx = this;
        a429_tcp_set_lock(&_core.tcp, tcp_lock_cb, tcp_unlock_cb, this);
        a429_tcp_set_clock(&_core.tcp, tcp_stream_now, this);
        a429_tcp_set_stream(&_core.tcp, &stream);
        _core.tcp.io_external = 1;
        if (!_tcp_thread_started) {
            _tcp_thread_started = hal.scheduler->thread_create(
                                      FUNCTOR_BIND_MEMBER(&AP_ARINC429::tcp_worker, void),
                                      "A429TCP", 2048, AP_HAL::Scheduler::PRIORITY_NET, 0);
            if (!_tcp_thread_started) {
                _core.tcp.io_external = 0;
                a429_tcp_set_stream(&_core.tcp, nullptr);
            }
        }
    }
#endif
    _inited = true;
}

bool AP_ARINC429::read_measured_nr(float &rpm) const
{
#if AP_RPM_ENABLED
    AP_RPM *sensor = AP::rpm();
    int8_t inst = _nr_inst.get();
    rpm = 0.0f;
    if (sensor != nullptr && inst >= 0 && sensor->get_rpm((uint8_t)inst, rpm)) {
        return true;
    }
#else
    (void)_nr_inst;
    rpm = 0.0f;
#endif
    return false;
}

void AP_ARINC429::publish_measured_nr(void)
{
    float rpm = 0.0f;
    const bool sample = read_measured_nr(rpm);
    /* Clears 311 when the Hall/AP_RPM sample is missing or NR_REF is not
     * a positive scale. Does not change the stop/idle/flight words. */
    a429_link_set_measured_nr(&_core.link, sample ? 1 : 0, rpm, _nr_ref.get());
}

bool AP_ARINC429::read_collective_pct(float &pct) const
{
#if AP_MOTORS_ENABLED
    AP_Motors *motors = AP::motors();
    float norm = 0.0f;
    if (motors != nullptr && motors->get_heli_collective(norm)) {
        pct = norm * 100.0f;
        return true;
    }
#else
    (void)pct;
#endif
    return false;
}

void AP_ARINC429::publish_collective(void)
{
    float pct = 0.0f;
    const bool sample = read_collective_pct(pct);
    /* Clears 310 when the heli collective is missing or not finite.
     * Does not change label 311 or the stop/idle/flight words. */
    a429_link_set_collective(&_core.link, sample ? 1 : 0, pct,
                             _clp_v0.get(), _clp_v100.get());
}

bool AP_ARINC429::read_pressure_kpa(float &kpa) const
{
#if AP_BARO_ENABLED
    const AP_Baro &baro = AP::baro();
    if (baro.healthy()) {
        /* AP_Baro pressure is Pascal. Appendix B 312 is kPa at 0.01. */
        const float value = baro.get_pressure() / 1000.0f;
        if (isfinite(value) && is_positive(value)) {
            kpa = value;
            return true;
        }
    }
#else
    (void)kpa;
#endif
    return false;
}

bool AP_ARINC429::read_temperature_c(float &degc) const
{
#if AP_BARO_ENABLED
    const AP_Baro &baro = AP::baro();
    /* Primary barometer temperature. Not the clamped external-temperature
     * fallback used when no air-data probe has reported. */
    if (baro.healthy()) {
        const float value = baro.get_temperature();
        if (isfinite(value)) {
            degc = value;
            return true;
        }
    }
#else
    (void)degc;
#endif
    return false;
}

bool AP_ARINC429::read_altitude_amsl_m(float &alt_m) const
{
#if AP_AHRS_ENABLED
    AP_AHRS &ahrs = AP::ahrs();
    Location loc;
    float ahrs_amsl = 0.0f;
    /* AHRS location altitude is absolute AMSL when this succeeds.
     * get_alt_m(ABSOLUTE) does not return HAGL or height above home. */
    if (ahrs.healthy() && ahrs.get_location(loc) &&
        loc.get_alt_m(Location::AltFrame::ABSOLUTE, ahrs_amsl) &&
        isfinite(ahrs_amsl)) {
        alt_m = ahrs_amsl;
        return true;
    }
#endif
#if AP_BARO_ENABLED
    {
        const AP_Baro &baro = AP::baro();
        if (baro.healthy()) {
            const float rel = baro.get_altitude();
            const float baro_amsl = baro.get_altitude_AMSL();
            /* get_altitude() is height above the calibration point.
             * get_altitude_AMSL() adds field elevation. With no field
             * elevation the two match, and that relative height is not
             * sent as AMSL. */
            if (isfinite(rel) && isfinite(baro_amsl) && !is_zero(baro_amsl - rel)) {
                alt_m = baro_amsl;
                return true;
            }
        }
    }
#endif
#if AP_GPS_ENABLED
    {
        const AP_GPS &gps = AP::gps();
        float gps_amsl = 0.0f;
        if (gps.status() >= AP_GPS::GPS_OK_FIX_3D &&
            gps.location().get_alt_m(Location::AltFrame::ABSOLUTE, gps_amsl) &&
            isfinite(gps_amsl)) {
            alt_m = gps_amsl;
            return true;
        }
    }
#endif
#if !AP_AHRS_ENABLED && !AP_BARO_ENABLED && !AP_GPS_ENABLED
    (void)alt_m;
#endif
    return false;
}

bool AP_ARINC429::read_tas_mps(float &tas) const
{
#if AP_AHRS_ENABLED
    AP_AHRS &ahrs = AP::ahrs();
    float value = 0.0f;
    /* Sensor true airspeed only. A synthetic estimate is built from
     * groundspeed and is not label 316. No airspeed sensor leaves 316 clear. */
    /* 4.6.3 names the cached true-airspeed sample airspeed_estimate_true. */
    if (ahrs.using_airspeed_sensor() && ahrs.airspeed_estimate_true(value) &&
        isfinite(value) && value >= 0.0f) {
        tas = value;
        return true;
    }
#else
    (void)tas;
#endif
    return false;
}

bool AP_ARINC429::read_utc_ymdhms(int &hour, int &minute, int &second,
                                  int &year, int &month, int &day) const
{
#if AP_GPS_ENABLED
    const uint64_t usec = AP::gps().time_epoch_usec();
    /* time_epoch_usec is 0 until the GPS has a week, which is its date. */
    if (usec != 0) {
        const uint64_t sec64 = usec / 1000000ULL;
        struct tm tmd;
        if (sec64 <= 0x7FFFFFFFULL) {
            time_t sec = (time_t)sec64;
            if (gmtime_r(&sec, &tmd) != nullptr) {
                /* gmtime_r is UTC. tm_mon is 0..11; appendix B month is 1..12.
                 * No timezone offset is applied. */
                hour = tmd.tm_hour;
                minute = tmd.tm_min;
                second = tmd.tm_sec;
                year = tmd.tm_year + 1900;
                month = tmd.tm_mon + 1;
                day = tmd.tm_mday;
                return true;
            }
        }
    }
#endif
#if AP_RTC_ENABLED
    {
        uint16_t y = 0;
        uint8_t mo = 0;
        uint8_t d = 0;
        uint8_t h = 0;
        uint8_t mi = 0;
        uint8_t s = 0;
        uint16_t ms = 0;
        if (AP::rtc().get_date_and_time_utc(y, mo, d, h, mi, s, ms)) {
            /* Month from AP_RTC is 0..11. The clock is UTC, not local. */
            hour = h;
            minute = mi;
            second = s;
            year = y;
            month = (int)mo + 1;
            day = d;
            return true;
        }
    }
#endif
    (void)hour;
    (void)minute;
    (void)second;
    (void)year;
    (void)month;
    (void)day;
    return false;
}

void AP_ARINC429::publish_airdata(void)
{
    float value = 0.0f;
    int hour = 0;
    int minute = 0;
    int second = 0;
    int year = 0;
    int month = 0;
    int day = 0;
    bool sample;

    sample = read_pressure_kpa(value);
    a429_link_set_meas(&_core.link, 0312, sample ? 1 : 0, value);
    sample = read_temperature_c(value);
    a429_link_set_meas(&_core.link, 0313, sample ? 1 : 0, value);
    sample = read_altitude_amsl_m(value);
    a429_link_set_meas(&_core.link, 0314, sample ? 1 : 0, value);
    sample = read_tas_mps(value);
    a429_link_set_meas(&_core.link, 0316, sample ? 1 : 0, value);
    sample = read_utc_ymdhms(hour, minute, second, year, month, day);
    a429_link_set_utc(&_core.link, sample ? 1 : 0,
                      hour, minute, second, year, month, day);
}

static uint8_t clamp_switch_channel(int16_t ch)
{
    if (ch < 1 || ch > (int16_t)A429_ENG_CH_MAX) {
        return 0;
    }
    return (uint8_t)ch;
}

/* Same raw-PWM rules as the engine channel. Channel 0 leaves the sample clear. */
static void read_switch_sample(uint8_t chan, bool failsafe, bool rc_ok,
                               uint8_t *present, uint8_t *valid, uint8_t *fs, uint16_t *pwm)
{
    RC_Channel *c;
    int16_t raw;

    *present = 0;
    *valid = 0;
    *fs = failsafe ? 1u : 0u;
    *pwm = 0;
    if (chan < 1u || chan > A429_ENG_CH_MAX) {
        return;
    }
    c = rc().channel((uint8_t)(chan - 1u));
    if (c == nullptr) {
        return;
    }
    *present = 1u;
    raw = c->get_radio_in();
    if (raw > 0) {
        *pwm = (uint16_t)raw;
    }
    if (rc_ok &&
        raw > (int16_t)RC_Channel::RC_MIN_LIMIT_PWM &&
        raw < (int16_t)RC_Channel::RC_MAX_LIMIT_PWM) {
        *valid = 1u;
    }
}

void AP_ARINC429::command_engine_mode(void)
{
    a429_mode_in_t in;
    a429_pcmd_levels_t levels;
    int step;
    int16_t ch;

    memset(&in, 0, sizeof(in));
    in.enable = _enable.get() == 0 ? 0u : 1u;
    ch = _eng_ch.get();
    if (ch < 0 || ch > 255) {
        ch = 0;
    }
    in.eng_ch = (uint8_t)ch;
    if (in.enable && in.eng_ch >= 1u && in.eng_ch <= A429_ENG_CH_MAX) {
        const bool failsafe = rc().in_rc_failsafe();
        const bool rc_ok = rc().has_valid_input() && !failsafe;
        RC_Channel *chan = rc().channel((uint8_t)(in.eng_ch - 1u));
        RC_Channel *ilock = rc().find_channel_for_option(RC_Channel::AUX_FUNC::MOTOR_INTERLOCK);
        int16_t pwm = 0;

        in.rc_failsafe = failsafe ? 1u : 0u;
        if (chan != nullptr) {
            in.rc_present = 1u;
            pwm = chan->get_radio_in();
            if (pwm > 0) {
                in.rc_pwm = (uint16_t)pwm;
            }
            if (rc_ok &&
                pwm > (int16_t)RC_Channel::RC_MIN_LIMIT_PWM &&
                pwm < (int16_t)RC_Channel::RC_MAX_LIMIT_PWM) {
                in.rc_valid = 1u;
            }
        }
        if (ilock == nullptr) {
            in.interlock_released = 1u;
        } else if (rc_ok) {
            if (ilock->get_aux_switch_pos() == RC_Channel::AuxSwitchPos::HIGH) {
                in.interlock_high = 1u;
            } else {
                in.interlock_released = 1u;
            }
        }
        in.armed = AP::arming().is_armed() ? 1u : 0u;
        in.on_ground = AP_Notify::flags.flying ? 0u : 1u;
        {
            float rpm = 0.0f;
            if (read_measured_nr(rpm)) {
                in.nr_sample = 1u;
                in.nr_rpm = rpm;
            }
        }
        in.nr_ref = _nr_ref.get();
        in.nr_crit_pct = _nr_crit.get();
        if (is_positive(_runup.get())) {
            float runup_s = _runup.get();
            if (runup_s > 4000000.0f) {
                runup_s = 4000000.0f;
            }
            in.runup_ms = (uint32_t)(runup_s * 1000.0f);
        }
        in.now_ms = AP_HAL::millis();
        in.cold_ch = clamp_switch_channel(_cold_ch.get());
        in.fals_ch = clamp_switch_channel(_fals_ch.get());
        read_switch_sample(in.cold_ch, failsafe, rc_ok,
                           &in.cold_present, &in.cold_valid, &in.cold_failsafe, &in.cold_pwm);
        read_switch_sample(in.fals_ch, failsafe, rc_ok,
                           &in.fals_present, &in.fals_valid, &in.fals_failsafe, &in.fals_pwm);
    }

    step = a429_mode_step(&_mode_state, &in, &levels);
    if (step > 0) {
        uint8_t i;
        for (i = 0; i < A429_PCMD_N; i++) {
            a429_sim_set_pcmd(&_core.link, i, &levels);
        }
    } else if (step < 0) {
        a429_sim_clear_pcmd(&_core.link);
    }
}

static const uint16_t phase1_disp[A429_RX_N] = {144, 145, 147, 151, 175, 176, 177};
static const char *const phase1_name[A429_RX_N] = {"Ng", "Np", "T45", "Mkp", "Wn1", "St", "Wn2"};

static_assert(sizeof("A4T45") - 1 <= 10, "A429 named value");
static_assert(sizeof("A4NGC") - 1 <= 10, "A429 named value");
static_assert(sizeof("A4STA") - 1 <= 10, "A429 named value");

static uint16_t label_disp_u8(uint8_t label)
{
    uint16_t v = 0;
    uint16_t mul = 1;
    uint16_t x = label;

    while (x > 0u) {
        v = uint16_t(v + (x & 7u) * mul);
        x = uint16_t(x >> 3);
        mul = uint16_t(mul * 10u);
    }
    return v;
}

static int32_t pack_counts(const a429_link_t *link, uint8_t group)
{
    int32_t pack = 0;
    uint8_t b;

    for (b = 0; b < 4u; b++) {
        a429_mon_view_t v;
        const uint8_t idx = uint8_t(group * 4u + b);
        uint16_t c;
        if (idx >= A429_MON_N || a429_mon_view(link, idx, &v) != 1) {
            continue;
        }
        c = v.count_1s;
        if (c > 255u) {
            c = 255u;
        }
        pack |= int32_t(uint32_t(c) << (8u * b));
    }
    return pack;
}

static uint16_t timeout_mask(const a429_link_t *link)
{
    uint16_t mask = 0;
    uint8_t i;

    for (i = 0; i < a429_mon_n(); i++) {
        a429_mon_view_t v;
        if (a429_mon_view(link, i, &v) == 1 && v.timed_out) {
            mask = uint16_t(mask | (1u << i));
        }
    }
    return mask;
}

uint8_t AP_ARINC429::tlm_hz(void) const
{
    const int16_t hz = _tlm_hz.get();
    if (hz <= 0) {
        return 0;
    }
    if (hz > 20) {
        return 20;
    }
    return uint8_t(hz);
}

void AP_ARINC429::log_rx_words(void)
{
    a429_wordq_item_t item;

    while (a429_link_pop_word(&_core.link, &item) == 1) {
#if HAL_LOGGING_ENABLED
        if (!AP::logger().logging_enabled()) {
            continue;
        }
        // @LoggerMessage: A4RX
        // @Description: One received CS35 ARINC429 word. Lbl is the octal label written in decimal digits, so octal 0144 is 144. EU is NaN when the word has no engineering scale. RxUS is the vehicle microsecond clock at decode.
        // @Field: TimeUS: Time since system startup
        // @Field: Lbl: Octal label as a decimal integer
        // @Field: Raw: Logical 32-bit word after label-byte reversal
        // @Field: EU: Engineering value when the word scaled, otherwise NaN
        // @Field: Data: Signed data field
        // @Field: Flg: Parity, engineering valid, discrete valid, phase-one fresh, reserved bits ok, SDI ok
        // @FieldBits: Flg: Parity,EU,Disc,Fresh,Rsv,SDI
        // @Field: RxUS: Vehicle microseconds when the word was decoded
        AP::logger().Write(
            "A4RX",
            "TimeUS,Lbl,Raw,EU,Data,Flg,RxUS",
            "s-----s",
            "F00000F",
            "QHIfhBI",
            uint64_t(AP_HAL::micros64()),
            uint16_t(label_disp_u8(item.label)),
            uint32_t(item.raw),
            float(item.eu),
            int16_t(item.data),
            uint8_t(item.flags),
            uint32_t(item.time_us));
#else
        (void)item;
#endif
    }
}

void AP_ARINC429::log_stats(uint32_t now_us)
{
#if HAL_LOGGING_ENABLED
    a429_stats_view_t st;
    a429_mon_view_t m[A429_MON_N];
    uint8_t i;

    if (!AP::logger().logging_enabled()) {
        return;
    }
    if (_stat_log_us != 0u && (int32_t)(now_us - _stat_log_us) < 1000000) {
        return;
    }
    _stat_log_us = now_us == 0u ? 1u : now_us;
    a429_link_stats(&_core.link, &st);
    for (i = 0; i < A429_MON_N; i++) {
        if (a429_mon_view(&_core.link, i, &m[i]) != 1) {
            memset(&m[i], 0, sizeof(m[i]));
        }
    }
    // @LoggerMessage: A4ST
    // @Description: One-second CS35 ARINC429 receive totals. To is a bitmask of monitored labels whose freshness timeout has fired, in A4C0 pack order.
    // @Field: TimeUS: Time since system startup
    // @Field: BTot: Socket bytes received
    // @Field: FTot: Decoded frames
    // @Field: B1s: Socket bytes in the last stats window
    // @Field: F1s: Decoded frames in the last stats window
    // @Field: Par: Words that failed odd parity
    // @Field: Dec: Words that failed reserved bits, SDI, label lookup, or BNR range
    // @Field: Drop: Received words not copied into the log queue
    // @Field: To: Timeout bitmask, bit 0 is label 144
    AP::logger().Write(
        "A4ST",
        "TimeUS,BTot,FTot,B1s,F1s,Par,Dec,Drop,To",
        "sb-Bz----",
        "F00000000",
        "QIIIIIIIH",
        uint64_t(AP_HAL::micros64()),
        uint32_t(st.bytes_total),
        uint32_t(st.frames_total),
        uint32_t(st.bytes_1s),
        uint32_t(st.frames_1s),
        uint32_t(st.parity_errors),
        uint32_t(st.decode_errors),
        uint32_t(st.q_drop),
        uint16_t(timeout_mask(&_core.link)));
    // @LoggerMessage: A4S1
    // @Description: Label counts in the last one-second ARINC429 window, first seven bench labels.
    // @Field: TimeUS: Time since system startup
    // @Field: C144: Label 144 Ng count
    // @Field: C145: Label 145 Np count
    // @Field: C146: Label 146 Ngc count
    // @Field: C147: Label 147 T45 count
    // @Field: C151: Label 151 torque count
    // @Field: C152: Label 152 P3 count
    // @Field: C153: Label 153 ECU collective count
    AP::logger().Write(
        "A4S1",
        "TimeUS,C144,C145,C146,C147,C151,C152,C153",
        "szzzzzzz",
        "F0000000",
        "QHHHHHHH",
        uint64_t(AP_HAL::micros64()),
        uint16_t(m[0].count_1s),
        uint16_t(m[1].count_1s),
        uint16_t(m[2].count_1s),
        uint16_t(m[3].count_1s),
        uint16_t(m[4].count_1s),
        uint16_t(m[5].count_1s),
        uint16_t(m[6].count_1s));
    // @LoggerMessage: A4S2
    // @Description: Label counts in the last one-second ARINC429 window, remaining seven bench labels.
    // @Field: TimeUS: Time since system startup
    // @Field: C154: Label 154 LGt count
    // @Field: C155: Label 155 T1 count
    // @Field: C156: Label 156 ECU P0 count
    // @Field: C160: Label 160 NgAc count
    // @Field: C175: Label 175 warn count
    // @Field: C176: Label 176 state count
    // @Field: C177: Label 177 warn2 count
    AP::logger().Write(
        "A4S2",
        "TimeUS,C154,C155,C156,C160,C175,C176,C177",
        "szzzzzzz",
        "F0000000",
        "QHHHHHHH",
        uint64_t(AP_HAL::micros64()),
        uint16_t(m[7].count_1s),
        uint16_t(m[8].count_1s),
        uint16_t(m[9].count_1s),
        uint16_t(m[10].count_1s),
        uint16_t(m[11].count_1s),
        uint16_t(m[12].count_1s),
        uint16_t(m[13].count_1s));
#else
    (void)now_us;
#endif
}

/* Receive slow names occupy steps 0..15. FC transmit slow names follow. */
static const uint8_t tlm_rx_slow_n = 16;

static void send_tx_row(const a429_tx_tlm_t &row)
{
#if HAL_GCS_ENABLED
    if (row.name == nullptr) {
        return;
    }
    if (row.is_int) {
        gcs().send_named_int(row.name, row.data);
    } else {
        gcs().send_named_float(row.name, row.eu);
    }
#else
    (void)row;
#endif
}

void AP_ARINC429::send_tx_fast(void)
{
#if HAL_GCS_ENABLED
    a429_tx_tlm_t rows[A429_TX_TLM_N];
    const uint8_t n = a429_tx_telemetry(&_core.link, rows, A429_TX_TLM_N);
    uint8_t i;

    for (i = 0; i < n; i++) {
        if (rows[i].fast) {
            send_tx_row(rows[i]);
        }
    }
#endif
}

void AP_ARINC429::send_tx_slow(uint8_t slow_i)
{
#if HAL_GCS_ENABLED
    a429_tx_tlm_t rows[A429_TX_TLM_N];
    const uint8_t n = a429_tx_telemetry(&_core.link, rows, A429_TX_TLM_N);
    uint8_t i;

    if (slow_i >= A429_TX_TLM_SLOW_N) {
        return;
    }
    for (i = 0; i < n; i++) {
        if (!rows[i].fast && rows[i].slow_i == slow_i) {
            send_tx_row(rows[i]);
            return;
        }
    }
#else
    (void)slow_i;
#endif
}

void AP_ARINC429::send_slow(uint8_t step)
{
    if (step >= tlm_rx_slow_n) {
        send_tx_slow(uint8_t(step - tlm_rx_slow_n));
        return;
    }
#if HAL_GCS_ENABLED
    static const struct {
        uint8_t mon;
        uint8_t kind;
        const char *name;
    } rows[] = {
        {2, 0, "A4NGC"},
        {5, 0, "A4P3"},
        {6, 2, "A4CLP"},
        {7, 0, "A4LGT"},
        {8, 0, "A4T1"},
        {9, 0, "A4P0"},
        {10, 0, "A4NGA"},
        {11, 1, "A4WN1"},
        {12, 1, "A4STA"},
        {13, 1, "A4WN2"},
    };
    if (step < 10u) {
        a429_mon_view_t v;
        if (a429_mon_view(&_core.link, rows[step].mon, &v) != 1) {
            return;
        }
        if (rows[step].kind == 0) {
            if (v.eu_valid) {
                gcs().send_named_float(rows[step].name, v.eu);
            }
        } else if (rows[step].kind == 1) {
            if (v.fresh && v.disc_valid) {
                gcs().send_named_int(rows[step].name, v.data);
            }
        } else if (v.struct_ok) {
            gcs().send_named_float(rows[step].name, float(v.data));
        }
        return;
    }
    if (step < 14u) {
        static const char *const names[] = {"A4C0", "A4C1", "A4C2", "A4C3"};
        gcs().send_named_int(names[step - 10u], pack_counts(&_core.link, uint8_t(step - 10u)));
        return;
    }
    if (step == 14u) {
        gcs().send_named_int("A4PAR", int32_t(_core.link.counters.parity_errors));
        return;
    }
    if (step == 15u) {
        gcs().send_named_int("A4DEC", int32_t(_core.link.counters.decode_errors));
    }
#else
    (void)step;
#endif
}

void AP_ARINC429::publish_telemetry(uint32_t now_us)
{
    const uint8_t hz = tlm_hz();
    uint32_t period;
    uint8_t i;

    if (hz == 0) {
        return;
    }
    period = 1000000u / hz;
    if (_tlm_fast_us == 0u || (int32_t)(now_us - _tlm_fast_us) >= (int32_t)period) {
        static const struct {
            uint8_t rx;
            const char *name;
        } fast_rows[] = {
            {0, "A4NG"},
            {1, "A4NP"},
            {2, "A4T45"},
            {3, "A4MKP"},
        };
        _tlm_fast_us = now_us == 0u ? 1u : now_us;
#if HAL_GCS_ENABLED
        for (i = 0; i < 4u; i++) {
            float eu = 0.0f;
            if (get_fresh_eu(fast_rows[i].rx, eu)) {
                gcs().send_named_float(fast_rows[i].name, eu);
            }
        }
#else
        (void)i;
#endif
        send_tx_fast();
    }
    if (!_tlm_slow_on) {
        if (_tlm_slow_us == 0u || (int32_t)(now_us - _tlm_slow_us) >= 1000000) {
            _tlm_slow_on = 1;
            _tlm_slow_i = 0;
            _tlm_slow_us = now_us == 0u ? 1u : now_us;
        }
    }
    if (_tlm_slow_on) {
        send_slow(_tlm_slow_i);
        _tlm_slow_i++;
        if (_tlm_slow_i >= uint8_t(tlm_rx_slow_n + A429_TX_TLM_SLOW_N)) {
            _tlm_slow_on = 0;
        }
    }
}

void AP_ARINC429::note_freshness(uint32_t now_ms)
{
    uint8_t i;

    if (tlm_hz() == 0) {
        return;
    }
    for (i = 0; i < A429_RX_N; i++) {
        const bool fresh = _core.link.rx[i].fresh != 0;
        const bool want_down = _fresh_seen[i] != 0 && !fresh;
        if (fresh) {
            _fresh_seen[i] = 1;
        }
        if (want_down == (_fresh_down[i] != 0)) {
            continue;
        }
        if (_fresh_ms[i] != 0u && uint32_t(now_ms - _fresh_ms[i]) < 1000u) {
            continue;
        }
        _fresh_ms[i] = now_ms == 0u ? 1u : now_ms;
        _fresh_down[i] = want_down ? 1u : 0u;
#if HAL_GCS_ENABLED
        if (want_down) {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "A429 %u %s stale",
                          unsigned(phase1_disp[i]), phase1_name[i]);
        } else {
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "A429 %u %s ok",
                          unsigned(phase1_disp[i]), phase1_name[i]);
        }
#endif
    }
}

void AP_ARINC429::update(void)
{
    const uint32_t now_us = AP_HAL::micros();
    if (!_inited) {
        return;
    }
    if (_enable.get() == 0) {
        /* Drop a previous takeover. Default ENG_CH 0 never owned the words,
         * so this does not wipe a simulation snapshot. */
        command_engine_mode();
        a429_tcp_configure(&_core.tcp, 0, 0, 0);
        a429_core_set_frame(&_core, A429_FRAME_NONE);
        a429_link_session_lost(&_core.link);
        note_freshness(AP_HAL::millis());
        return;
    }
    apply_params();
    command_engine_mode();
    publish_measured_nr();
    publish_collective();
    publish_airdata();
    /*
     * Scheduling and byte-pipe maintenance. One 12.5 ms slot carries
     * every FC word that has a sample, so label 310 stays at 80 Hz.
     * Label 310 is the heli collective in volts. Label 311 is measured
     * Nr. Labels 312, 313, 314 and 316 are the air-data samples.
     * Labels 321..326 are UTC. Labels 317, 320 and 331 are not sent.
     * Decode on this thread, after the TCP worker has only filled the
     * byte pipe. Named values for received labels and for FC words in
     * this slot, plus stale text, are sent from here.
     * The three command words are not copied into motors, servos, EFI,
     * or eRob. Unconfigured framing sends no bytes, and no CD rate
     * command is generated.
     */
    a429_core_update(&_core, now_us);
    log_rx_words();
    log_stats(now_us);
    publish_telemetry(now_us);
    note_freshness(AP_HAL::millis());
}

void AP_ARINC429::sim_inject_rx(uint32_t raw)
{
    if (!_inited) {
        return;
    }
    a429_core_inject_rx(&_core, raw, AP_HAL::micros());
}

void AP_ARINC429::sim_set_clp_v(float volts)
{
    if (!_inited) {
        return;
    }
    /* Direct snapshot. The next enabled update() replaces it from the
     * heli collective, or clears label 310 when that sample is unusable. */
    a429_sim_set_clp(&_core.link, volts);
}

void AP_ARINC429::sim_set_nr_pct(float pct)
{
    if (!_inited) {
        return;
    }
    /* Direct snapshot. The next enabled update() replaces it from AP_RPM,
     * or clears label 311 when the sample or NR_REF is unusable. */
    a429_sim_set_nr(&_core.link, pct);
}

bool AP_ARINC429::sim_set_pcmd(uint8_t index, const a429_pcmd_levels_t &levels)
{
    if (!_inited) {
        return false;
    }
    return a429_sim_set_pcmd(&_core.link, index, &levels) == 1;
}

void AP_ARINC429::sim_clear_tx(void)
{
    if (!_inited) {
        return;
    }
    a429_sim_clear(&_core.link);
}

bool AP_ARINC429::get_fresh_eu(uint8_t rx_index, float &eu) const
{
    float value;
    if (a429_core_fresh_eu(&_core, rx_index, &value) != 1) {
        return false;
    }
    eu = value;
    return true;
}

bool AP_ARINC429::get_fresh_disc(uint8_t rx_index, int16_t &data) const
{
    int16_t value;
    if (a429_core_fresh_disc(&_core, rx_index, &value) != 1) {
        return false;
    }
    data = value;
    return true;
}

namespace AP
{
AP_ARINC429 *arinc429()
{
    return AP_ARINC429::get_singleton();
}
}

#include "src/arinc429_catalog.c"
#include "src/arinc429_word.c"
#include "src/arinc429_sched.c"
#include "src/arinc429_link.c"
#include "src/arinc429_frame.c"
#include "src/arinc429_tcp.c"
#include "src/arinc429_transport.c"
#include "src/arinc429_mode.c"

#endif  // AP_ARINC429_ENABLED
