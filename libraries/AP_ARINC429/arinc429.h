/*
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */
#pragma once

#include "arinc429_defs.h"

#ifdef __cplusplus
extern "C" {
#endif

const a429_label_info_t *a429_catalog(uint16_t *count);
const a429_label_info_t *a429_catalog_find(uint16_t label_oct);

uint32_t a429_apply_odd_parity(uint32_t word);
int a429_parity_ok(uint32_t word);

int a429_encode_bnr(uint8_t label_oct, uint8_t sdi, uint8_t sm, float eu, uint32_t *out);
int a429_encode_pcmd(uint8_t label_oct, uint8_t sdi, uint8_t sm,
                     const a429_pcmd_levels_t *levels, uint32_t *out);
void a429_inspect(uint32_t raw, uint8_t expected_sdi, a429_word_view_t *view);
void a429_pcmd_decode(uint16_t data, a429_pcmd_levels_t *levels);

void a429_edge_reset(a429_edge_state_t *st);
void a429_edge_update(a429_edge_state_t *st, const a429_pcmd_levels_t *now,
                      int sample_valid, a429_pcmd_edges_t *edges);

void a429_sched_init(a429_sched_t *s);
int a429_sched_poll(a429_sched_t *s, uint32_t now_us);

void a429_link_init(a429_link_t *link);
void a429_link_set_sdi(a429_link_t *link, uint8_t sdi);
void a429_link_rearm_edges(a429_link_t *link);
void a429_link_set_timeout_us(a429_link_t *link, uint8_t rx_index, uint32_t timeout_us);
void a429_link_ingest(a429_link_t *link, uint32_t raw, uint32_t now_us);
void a429_link_poll_timeouts(a429_link_t *link, uint32_t now_us);
void a429_link_note_bytes(a429_link_t *link, uint32_t n, uint32_t now_us);
void a429_link_note_frames(a429_link_t *link, uint32_t n, uint32_t now_us);
void a429_link_poll_stats(a429_link_t *link, uint32_t now_us);
void a429_link_stats(const a429_link_t *link, a429_stats_view_t *out);
uint8_t a429_mon_n(void);
int a429_mon_view(const a429_link_t *link, uint8_t index, a429_mon_view_t *out);
int a429_link_pop_word(a429_link_t *link, a429_wordq_item_t *out);
void a429_link_session_lost(a429_link_t *link);
int a429_link_fresh_eu(const a429_link_t *link, uint8_t rx_index, float *eu);
int a429_link_fresh_disc(const a429_link_t *link, uint8_t rx_index, int16_t *data);
int a429_phase1_rx_index(uint16_t label_oct);
int a429_pcmd_index(uint16_t label_oct);

void a429_sim_clear(a429_link_t *link);
void a429_sim_clear_pcmd(a429_link_t *link);
void a429_sim_set_clp(a429_link_t *link, float volts);
void a429_sim_set_nr(a429_link_t *link, float pct);
int a429_sim_set_pcmd(a429_link_t *link, uint8_t index, const a429_pcmd_levels_t *levels);

/*
 * Nr percent is rpm * 100 / nr_ref, the same scale as the runup check.
 * Returns 1 only for a finite sample and a positive finite reference.
 * A zero reference is not treated as an assumed 100 percent rpm.
 */
int a429_nr_percent(int sample, float rpm, float nr_ref, float *pct);

/*
 * Label 310 voltage from a collective percent. Vehicle defaults are
 * v_at_0 = 1 and v_at_100 = 9, so V = 1 + 8 * (percent / 100). Percent outside
 * 0..100 is clamped before that conversion. Returns 0 when the sample
 * is missing or any input is not finite. The result is volts.
 */
int a429_clp_volts(int sample, float collective_pct, float v_at_0, float v_at_100, float *volts);

/*
 * Publish label 311 from a measured rpm, or clear it. Does not touch
 * CLP or the command words. A missing sample, a non-finite rpm, or a
 * reference that is not a positive scale clears 311. The previous
 * percent is not held, and a percent that does not fit the 0.01 BNR
 * field is not sent.
 */
void a429_link_set_measured_nr(a429_link_t *link, int sample, float rpm, float nr_ref);

/*
 * Publish label 310 from a collective percent, or clear it. Does not
 * touch Nr or the command words. A missing sample, a non-finite
 * percent, a non-finite endpoint, or a voltage that does not fit the
 * 0.01 V BNR field clears 310. The previous voltage is not held.
 */
void a429_link_set_collective(a429_link_t *link, int sample, float collective_pct,
                              float v_at_0, float v_at_100);

/*
 * Publish one air-data label, or clear it. label_oct is 312, 313, 314
 * or 316. A missing sample, a non-finite value, a non-positive pressure,
 * a negative true airspeed, or a value that does not fit the catalog
 * BNR field clears that label and does not hold the previous sample.
 * 317, 320, 331 and the clock labels are refused here. 321..326 are
 * published only by a429_link_set_utc, all six together.
 */
void a429_link_set_meas(a429_link_t *link, uint16_t label_oct, int sample, float eu);

/*
 * Publish labels 321..326 from UTC fields, or clear all six. sample 0
 * clears the set. Hour is 0..23, minute and second are 0..59, month is
 * 1..12, day is 1..31, and year is the Gregorian year. A field outside
 * that range, or a value that does not fit the BNR field, clears every
 * time label. Second 60 is not rewritten to 59.
 */
void a429_link_set_utc(a429_link_t *link, int sample,
                       int hour, int minute, int second,
                       int year, int month, int day);

/*
 * One engine-mode step. Returns 1 and fills levels when this logic owns
 * labels 340/342/344. Returns -1 when ownership is released and those three
 * words must be cleared. Returns 0 when the simulation snapshot must be
 * left alone, including the default eng_ch of 0 before any takeover.
 * Channel-switch and rotor-brake are written 0. Cold-run and false-start
 * stay 0 unless the matching channel rises while the command is stop
 * and the aircraft is on the ground. That rise is a 50 ms pulse, then 0.
 */
int a429_mode_step(a429_mode_state_t *st, const a429_mode_in_t *in, a429_pcmd_levels_t *levels);
uint8_t a429_link_build_tx(a429_link_t *link, uint32_t *words, uint8_t max_n);

/*
 * FC-to-ECU named values for the current transmit set.
 * A row is written only when the published snapshot still includes that
 * label and last_tx still contains its word. The value is decoded from
 * that word, so it matches what the slot carried. A cleared label is
 * omitted even when last_tx has not been rebuilt. Returns the number of
 * rows written, in label order. out may be shorter than A429_TX_TLM_N.
 */
uint8_t a429_tx_telemetry(const a429_link_t *link, a429_tx_tlm_t *out, uint8_t max_n);

uint8_t a429_label_bit_reverse(uint8_t logical_label);
uint32_t a429_label_wire_swap(uint32_t word);
int a429_frame_profile_active(uint8_t profile);
int a429_rs422_rate_encode(uint8_t rate, uint8_t *out, uint8_t cap, uint8_t *out_n);
int a429_frame_encode(uint8_t profile, const uint32_t *words, uint8_t nwords,
                      uint8_t *out, uint8_t cap, uint8_t *out_n);
void a429_frame_dec_init(a429_frame_dec_t *dec, uint8_t profile);
void a429_frame_dec_resync(a429_frame_dec_t *dec);
uint8_t a429_frame_push(a429_frame_dec_t *dec, const uint8_t *bytes, uint8_t n,
                        uint32_t *words, uint8_t max_words);

void a429_tcp_init(a429_tcp_t *tcp);
void a429_tcp_set_stream(a429_tcp_t *tcp, const a429_stream_t *stream);
void a429_tcp_set_lock(a429_tcp_t *tcp, void (*lock)(void *ctx), void (*unlock)(void *ctx), void *ctx);
void a429_tcp_set_clock(a429_tcp_t *tcp, uint32_t (*now_us)(void *ctx), void *ctx);
void a429_tcp_configure(a429_tcp_t *tcp, uint8_t enabled, uint32_t peer_ip, uint16_t peer_port);
void a429_tcp_abandon_hold(a429_tcp_t *tcp);
void a429_tcp_poll(a429_tcp_t *tcp, uint32_t now_us);
int a429_tcp_submit(a429_tcp_t *tcp, const uint8_t *bytes, uint8_t n, uint32_t now_us);
uint8_t a429_tcp_drain(a429_tcp_t *tcp, uint8_t *out, uint8_t max_n);
uint8_t a429_tcp_drain_epoch(a429_tcp_t *tcp, uint8_t *out, uint8_t max_n, uint32_t *epoch);

const a429_transport_t *a429_transport_null(void);
void a429_core_init(a429_core_t *core);
void a429_core_set_frame(a429_core_t *core, uint8_t profile);
void a429_core_set_sdi(a429_core_t *core, uint8_t sdi);
int a429_core_fresh_eu(const a429_core_t *core, uint8_t rx_index, float *eu);
int a429_core_fresh_disc(const a429_core_t *core, uint8_t rx_index, int16_t *data);
void a429_core_set_transport(a429_core_t *core, const a429_transport_t *transport);
void a429_core_update(a429_core_t *core, uint32_t now_us);
void a429_core_inject_rx(a429_core_t *core, uint32_t raw, uint32_t now_us);

#ifdef __cplusplus
}
#endif
