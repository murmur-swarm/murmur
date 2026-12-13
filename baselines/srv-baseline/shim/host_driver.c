/*
 * Host driver for SEU-NetSI swarm_ranging.c (SRv1 master / SRv2 SR-optimal3).
 *
 * The upstream protocol source is compiled unmodified by including it into
 * this translation unit, so its static functions (generateRangingMessage,
 * processRangingMessage, ...) can be driven directly from a discrete-event
 * radio simulator. One shared-library copy is loaded per simulated drone
 * (separate globals). The firmware's TX/RX tasks are replaced by explicit
 * calls: build a message at the node's TX instant, report the TX timestamp,
 * and hand each received frame with its RX timestamp to the protocol.
 *
 * Build-time options (see build.sh): -DRANGING_PERIOD=<ms> (the only change
 * to upstream: the header's #define is wrapped in #ifndef), -DSHIM_SRV1 for
 * the master/SRv1 source (adds topologySensing, as in its RX task).
 */
#include "swarm_ranging.c"

#include <stdio.h>

uint32_t shim_now_ms = 0;
unsigned char shim_rx_slot[sizeof(Ranging_Message_With_Timestamp_t)];
int shim_rx_slot_size = 0;
int shim_rx_slot_full = 0;

static uint16_t shim_address = 0;
static uint64_t shim_timestamp = 0;      /* served by dwt_read{tx,rx}timestamp */
static float shim_velocity[3] = {0, 0, 0};
static float shim_position[3] = {0, 0, 0};

/* ---- adhocdeck / DW3000 stubs ---- */
uint16_t uwbGetAddress() { return shim_address; }
void uwbRegisterListener(UWB_Message_Listener_t *l) { (void)l; }
int uwbSendPacketBlock(UWB_Packet_t *p) { (void)p; return 1; }
int uwbSendPacket(UWB_Packet_t *p) { (void)p; return 1; }
void dwt_readtxtimestamp(uint8_t *ts) { memcpy(ts, &shim_timestamp, 5); }
void dwt_readrxtimestamp(uint8_t *ts) { memcpy(ts, &shim_timestamp, 5); }

#ifdef SHIM_SRV1
/* OLSR multipoint-relay bookkeeping used by SRv1's topologySensing(); routing is
 * not simulated, so the MPR sets stay empty (ranging does not depend on them). */
static MPR_Set_t shim_mpr_set;
static MPR_Selector_Set_t shim_mpr_selector_set;
MPR_Set_t *getGlobalMPRSet() { return &shim_mpr_set; }
MPR_Selector_Set_t *getGlobalMPRSelectorSet() { return &shim_mpr_selector_set; }
bool mprSetHas(MPR_Set_t *s, UWB_Address_t a) { (void)s; (void)a; return false; }
void mprSelectorSetAdd(MPR_Selector_Set_t *s, UWB_Address_t a) { (void)s; (void)a; }
void mprSelectorSetRemove(MPR_Selector_Set_t *s, UWB_Address_t a) { (void)s; (void)a; }
bool mprSelectorSetHas(MPR_Selector_Set_t *s, UWB_Address_t a) { (void)s; (void)a; return false; }
void mprSelectorSetUpdateExpirationTime(MPR_Selector_Set_t *s, UWB_Address_t a) { (void)s; (void)a; }
#endif

/* ---- log stubs: velocity / position served by the driver ---- */
logVarId_t logGetVarId(const char *group, const char *name) {
  if (!strcmp(name, "vx")) return 1;
  if (!strcmp(name, "vy")) return 2;
  if (!strcmp(name, "vz")) return 3;
  if (!strcmp(name, "x")) return 4;
  if (!strcmp(name, "y")) return 5;
  if (!strcmp(name, "z")) return 6;
  (void)group;
  return 0;
}
float logGetFloat(logVarId_t id) {
  if (id >= 1 && id <= 3) return shim_velocity[id - 1];
  if (id >= 4 && id <= 6) return shim_position[id - 4];
  return 0.0f;
}

/* ---- software timers (eviction / statistics) ---- */
#define SHIM_MAX_TIMERS 8
static struct { TimerCallbackFunction_t cb; uint32_t period, next; int active; } shim_timers[SHIM_MAX_TIMERS];
static int shim_timer_count = 0;
TimerHandle_t xTimerCreate(const char *name, TickType_t period, UBaseType_t reload, void *id, TimerCallbackFunction_t cb) {
  (void)name; (void)reload; (void)id;
  if (shim_timer_count >= SHIM_MAX_TIMERS) return 0;
  shim_timers[shim_timer_count].cb = cb;
  shim_timers[shim_timer_count].period = period ? period : 1;
  shim_timers[shim_timer_count].active = 0;
  shim_timer_count++;
  return (TimerHandle_t)(intptr_t)shim_timer_count;   /* 1-based */
}
BaseType_t xTimerStart(TimerHandle_t t, TickType_t wait) {
  (void)wait;
  int i = (int)(intptr_t)t - 1;
  if (i < 0 || i >= shim_timer_count) return pdFAIL;
  shim_timers[i].active = 1;
  shim_timers[i].next = shim_now_ms + shim_timers[i].period;
  return pdPASS;
}

/* ---- public API (ctypes) ---- */
static UWB_Packet_t shim_tx_packet;
static int shim_initialised = 0;

int shim_version(void) {
#ifdef SHIM_SRV1
  return 1;
#else
  return 2;
#endif
}

void shim_init(uint16_t address, uint32_t now_ms) {
  shim_address = address;
  shim_now_ms = now_ms;
  rangingInit();
  shim_initialised = 1;
}

void shim_set_kinematics(float vx, float vy, float vz, float x, float y, float z) {
  shim_velocity[0] = vx; shim_velocity[1] = vy; shim_velocity[2] = vz;
  shim_position[0] = x; shim_position[1] = y; shim_position[2] = z;
}

void shim_tick(uint32_t now_ms) {
  shim_now_ms = now_ms;
  for (int i = 0; i < shim_timer_count; i++) {
    while (shim_timers[i].active && (int32_t)(now_ms - shim_timers[i].next) >= 0) {
      shim_timers[i].next += shim_timers[i].period;
      shim_timers[i].cb((TimerHandle_t)(intptr_t)(i + 1));
    }
  }
}

/* Build the next ranging message (as the TX task does). Returns the frame
 * length in bytes (UWB packet header + ranging message) and copies the frame
 * into out (at most maxlen bytes). */
int shim_build_tx(uint32_t now_ms, uint8_t *out, int maxlen) {
  shim_tick(now_ms);
  shim_tx_packet.header.srcAddress = uwbGetAddress();
  shim_tx_packet.header.destAddress = UWB_DEST_ANY;
  shim_tx_packet.header.type = UWB_RANGING_MESSAGE;
  Ranging_Message_t *msg = (Ranging_Message_t *)&shim_tx_packet.payload;
  generateRangingMessage(msg);
  shim_tx_packet.header.length = sizeof(UWB_Packet_Header_t) + msg->header.msgLength;
  int len = shim_tx_packet.header.length;
  memcpy(out, &shim_tx_packet, len < maxlen ? len : maxlen);
  return len;
}

/* TX-done interrupt: 40-bit device TX timestamp of the frame just built. */
void shim_tx_done(uint64_t tx_timestamp) {
  shim_timestamp = tx_timestamp & 0xFFFFFFFFFFULL;
  rangingTxCallback(&shim_tx_packet);
}

/* RX-done interrupt + RX task. Returns 1 if a distance towards the sender was
 * produced by this message (distanceTowards[src] written), else 0. */
int shim_rx(uint32_t now_ms, const uint8_t *frame, int len, uint64_t rx_timestamp) {
  static UWB_Packet_t rx_packet;
  shim_tick(now_ms);
  memset(&rx_packet, 0, sizeof(rx_packet));
  memcpy(&rx_packet, frame, len < (int)sizeof(rx_packet) ? len : (int)sizeof(rx_packet));
  uint16_t src = ((Ranging_Message_t *)rx_packet.payload)->header.srcAddress;
  if (src > NEIGHBOR_ADDRESS_MAX) return 0;
  shim_timestamp = rx_timestamp & 0xFFFFFFFFFFULL;
  shim_rx_slot_full = 0;
  rangingRxCallback(&rx_packet);
  if (!shim_rx_slot_full) return 0;
  int16_t before = distanceTowards[src];
  distanceTowards[src] = -32768;            /* sentinel: detect a new distance */
  Ranging_Message_With_Timestamp_t *item = (Ranging_Message_With_Timestamp_t *)shim_rx_slot;
  processRangingMessage(item);
#ifdef SHIM_SRV1
  topologySensing(&item->rangingMessage);
#endif
  if (distanceTowards[src] == -32768) {
    distanceTowards[src] = before;
    return 0;
  }
  return 1;
}

int16_t shim_get_distance_cm(uint16_t address) {
  return address <= NEIGHBOR_ADDRESS_MAX ? distanceTowards[address] : -1;
}

/* 1 = regular DS-TWR, 2 = compensatory (SRv2 only), 0 = unknown. */
int shim_get_distance_source(uint16_t address) {
#ifdef SHIM_SRV1
  (void)address;
  return 1;
#else
  return address <= NEIGHBOR_ADDRESS_MAX ? distanceSource[address] : 0;
#endif
}

int shim_ranging_table_size(void) { return rangingTableSet.size; }
int shim_max_body_units(void) { return (int)RANGING_MAX_BODY_UNIT; }
int shim_max_tr_units(void) { return (int)RANGING_MAX_Tr_UNIT; }
int shim_frame_len_max(void) { return (int)UWB_FRAME_LEN_MAX; }
int shim_ranging_period(void) { return (int)RANGING_PERIOD; }
