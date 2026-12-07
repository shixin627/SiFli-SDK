/**
 ******************************************************************************
 * @file   bloc_health.h
 * @author Skaiwalk software development team
 * @brief  Persist health data (sleep / heart-rate curve) to per-day JSON files
 *         under /health, so it survives BLE disconnection and can be synced to
 *         the phone later (store-and-forward, mirroring the exercise writer).
 ******************************************************************************
 */

#ifndef __BLOC_HEALTH_H__
#define __BLOC_HEALTH_H__

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdint.h>
#include <rtconfig.h>
#include "watch_global_data.h" /* watch_sys_sleep_state_t */

#ifdef APP_WATCH_LITE_OS
/* Lite OS: no health features (founder 2026-12-07). bloc_health.c is not built,
   the LCPU runs no background HR / sleep, so there is nothing to store or replay. */
static inline void health_store_sleep_async(const watch_sys_sleep_state_t *state) { (void)state; }
static inline void health_store_hr_async(uint32_t timestamp_utc, uint8_t bpm) { (void)timestamp_utc; (void)bpm; }
static inline void health_store_hr_skip_async(uint32_t timestamp_utc, uint8_t reason) { (void)timestamp_utc; (void)reason; }
static inline void health_backfill_hr_async(uint32_t since_ts) { (void)since_ts; }
static inline void health_cleanup_old_files(void) {}
#else

/* IMPORTANT: both functions take watch_storage_api_lock() and touch flash, so
   they MUST be called off the BLE/RPC threads (KE_EVT2 4KB stack → STKOF).
   Route via a worker thread; do not call directly from communicate_* or the
   data_service indication handlers.

   File shapes consumed by the phone (delete_after_sync stays FALSE; the phone
   upserts idempotently by day, the watch ages files out by retention):
     /health/sleep_YYYYMMDD.json : {ts_utc,stage,total_min,deep_min,rem_min,
                                    light_min,waso_min,hr,rhr}   (overwritten)
     /health/hr_YYYYMMDD.json    : {samples:[{ts,bpm[,reason]},...]} (appended)
                                    reason>0 = gap, bpm:0; codes per ADR-0011 D2 */
void store_sleep_data(const watch_sys_sleep_state_t *state);
/* reason==0: a normal HR point {ts,bpm}. reason>0: a 5-min bucket where no HR
   was recorded, stored as {ts,bpm:0,reason} so the phone can label the gap. */
void store_hr_sample(uint32_t timestamp_utc, uint8_t bpm, uint8_t reason);

/* Thread-safe enqueue: copies the record and hands it to the health worker
   thread for persistence. SAFE to call from the BLE/RPC threads (non-blocking
   rt_mq_send; the worker does the flash + cJSON work off-thread). Use THESE,
   not the store_* functions, from communicate_* / data_service handlers. */
void health_store_sleep_async(const watch_sys_sleep_state_t *state);
void health_store_hr_async(uint32_t timestamp_utc, uint8_t bpm);
/* Persist a 5-min gap (no HR point) with its reason; same store-and-forward
   path as health_store_hr_async. Safe to call from BLE/RPC threads. */
void health_store_hr_skip_async(uint32_t timestamp_utc, uint8_t reason);

/* Replay stored HR points NEWER than since_ts back to the phone as ordinary
   KEY_HEART_CURVE_SAMPLE / KEY_HEART_CURVE_SKIP frames — the "forward" half of
   store-and-forward, which was missing: the watch has always persisted these
   points but nothing ever read them back, so anything sampled while BLE was
   down never reached the phone. Driven by KEY_HR_BACKFILL_REQ on reconnect.
   Safe to call from the BLE thread (enqueues; the worker does the flash work).
   Bounded by HR_BACKFILL_MAX_DAYS / HR_BACKFILL_MAX_FRAMES and paced so a
   night's replay cannot swamp the BLE notify queue; stops early if the link
   drops again. Overlap is harmless — the phone's ts_epoch is a PRIMARY KEY. */
void health_backfill_hr_async(uint32_t since_ts);

/* Delete /health files older than the retention window so flash doesn't grow
   unbounded. Takes watch_storage_api_lock(); call from a normal thread, not a
   BLE/RPC handler. */
void health_cleanup_old_files(void);
#endif /* APP_WATCH_LITE_OS */

#ifdef __cplusplus
}
#endif

#endif /* __BLOC_HEALTH_H__ */
