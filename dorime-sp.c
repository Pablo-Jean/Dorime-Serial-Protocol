/*
 * dorime-sp.c
 *
 *  Created on: Mar 6, 2024
 *      Author: pablo-jean
 */


#include "dorime-sp.h"

/**
 * Macros
 */

#define DORIME_SET_STATE(c, s)		((c)->_internal.enState = (s))

#define PRV_ACK_VALID		0
#define PRV_ACK_REFUSED		1
#define PRV_ACK_INVALID		2

#define PRV_RX_NONE			0	// nothing complete yet
#define PRV_RX_OK			1	// a valid frame is ready in the frame buffer
#define PRV_RX_BAD			2	// a DATA frame with the expected head failed CRC/tail

/*
 * Wire helpers (little-endian, no unaligned access, no packed structs)
 */

static void prv_put16(uint8_t *p, uint16_t v){
	p[0] = (uint8_t)(v);
	p[1] = (uint8_t)(v >> 8);
}

static void prv_put32(uint8_t *p, uint32_t v){
	p[0] = (uint8_t)(v);
	p[1] = (uint8_t)(v >> 8);
	p[2] = (uint8_t)(v >> 16);
	p[3] = (uint8_t)(v >> 24);
}

static uint16_t prv_get16(const uint8_t *p){
	return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t prv_get32(const uint8_t *p){
	return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
			((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

// Header fields into `b` (first DORIME_PCK_OFF_DATA bytes)
static void prv_put_head(uint8_t *b, uint8_t header, uint32_t id, uint16_t dst, uint16_t src, uint16_t len){
	b[DORIME_PCK_OFF_HEADER] = header;
	prv_put16(&b[DORIME_PCK_OFF_VERSION], DORIME_PACKET_VERSION);
	prv_put32(&b[DORIME_PCK_OFF_ID], id);
	prv_put16(&b[DORIME_PCK_OFF_DST], dst);
	prv_put16(&b[DORIME_PCK_OFF_SRC], src);
	prv_put16(&b[DORIME_PCK_OFF_LEN], len);
}

// CRC + Tail. `len` is the number of data bytes between head and CRC
static void prv_finish_frame(uint8_t *b, uint16_t len){
	uint32_t crcPos = DORIME_PCK_OFF_DATA + len;

	prv_put32(&b[crcPos], dorime_crc32(b, crcPos));
	b[crcPos + DORIME_PCK_CRC_SIZE] = DORIME_TAIL;
}

static void prv_build_short(uint8_t *b, uint8_t header, uint32_t id, uint16_t dst, uint16_t src, uint16_t field){
	prv_put_head(b, header, id, dst, src, field);
	prv_finish_frame(b, 0);
}

// Header, tail, version and CRC. (`len` = data bytes of the frame)
static bool prv_frame_valid(const uint8_t *b, uint16_t len, uint8_t header){
	uint32_t crcPos = DORIME_PCK_OFF_DATA + len;

	if (b[DORIME_PCK_OFF_HEADER] != header)
		return false;
	if (b[crcPos + DORIME_PCK_CRC_SIZE] != DORIME_TAIL)
		return false;
	if ((prv_get16(&b[DORIME_PCK_OFF_VERSION]) >> 8) != DORIME_VERSION_MAJOR)
		return false;
	return (dorime_crc32((uint8_t*)b, crcPos) == prv_get32(&b[crcPos]));
}

/*
 * Privates
 */

static void prv_lock(dorime_t *c){
	if (c->fxns._lock != NULL){
		c->fxns._lock();
	}
}

static void prv_unlock(dorime_t *c){
	if (c->fxns._unlock != NULL){
		c->fxns._unlock();
	}
}

static dorime_err_e prv_dir(dorime_t *c, dorime_interface_dir_e dir){
	if (c->fxns._dir != NULL){
		if (c->fxns._dir(dir) != 0)
			return DORIME_FAILED;
	}
	c->_internal.enInterfaceDir = dir;
	return DORIME_OK;
}

static void prv_update_tick(dorime_t *c){
	uint32_t now = c->fxns._tickCont();
	uint32_t delta = now - c->_internal.u32LastCnt;	// wrap-safe

	c->_internal.u32LastCnt = now;
	c->_internal.u64Tick += (uint64_t)delta * c->u32MsPerCount;
}

static void prv_set_deadline(dorime_t *c, uint32_t ms){
	c->_internal.u64Deadline = c->_internal.u64Tick + ms;
}

static bool prv_expired(dorime_t *c){
	return (c->_internal.u64Tick >= c->_internal.u64Deadline);
}

static uint32_t prv_data_timeout(dorime_t *c, uint16_t len){
	return c->u32Timeout + ((uint32_t)len * c->u32ByteTimeout);
}

/*
 * RX ring buffer: single producer (ISR) / single consumer (handler).
 * Each side only writes its own index.
 */

static bool prv_ring_push(dorime_t *c, uint8_t b){
	uint16_t head = c->_internal.u16RingHead;
	uint16_t next = (uint16_t)((head + 1) % DORIME_RX_RING_SIZE);

	if (next == c->_internal.u16RingTail){
		c->stats.u32RxOverflow++;
		return false;
	}
	c->_internal.u8Ring[head] = b;
	c->_internal.u16RingHead = next;
	return true;
}

static bool prv_ring_pop(dorime_t *c, uint8_t *b){
	uint16_t tail = c->_internal.u16RingTail;

	if (tail == c->_internal.u16RingHead)
		return false;
	*b = c->_internal.u8Ring[tail];
	c->_internal.u16RingTail = (uint16_t)((tail + 1) % DORIME_RX_RING_SIZE);
	return true;
}

static void prv_ring_flush(dorime_t *c){
	c->_internal.u16RingTail = c->_internal.u16RingHead;
}

/*
 * Frame parser
 *
 * It hunts for the expected header in the byte stream. Once found, the
 * candidate is checked while it arrives (head fields) and when complete (CRC
 * and tail). A failed candidate costs only its first byte: the remaining
 * bytes are fed again to hunt for another header, so a truncated or corrupted
 * frame, or noise, never desynchronizes the reception.
 */

static dorime_err_e prv_rx_arm(dorime_t *c, uint8_t expect, uint8_t *frame, uint16_t need){
	dorime_rxparser_t *rx = &c->_internal.rx;

	rx->u8Expect = expect;
	rx->pFrame = frame;
	rx->u16Need = need;
	rx->u16Got = 0;

	if (c->enRxMode == DORIME_RX_MODE_PACKET){
		// The port receives exactly `need` bytes and tells us when done
		if (prv_dir(c, DORIME_INTERFACE_DIRECTION_RX) != DORIME_OK)
			return DORIME_FAILED;
		c->_internal.bRxEvent = false;
		c->_internal.RxIsWaiting = true;
		if (c->fxns._rx(frame, need) != 0){
			c->_internal.RxIsWaiting = false;
			return DORIME_FAILED;
		}
		rx->bArmed = true;
		return DORIME_OK;
	}

	rx->bArmed = true;
	if (c->_internal.enInterfaceDir != DORIME_INTERFACE_DIRECTION_RX){
		prv_dir(c, DORIME_INTERFACE_DIRECTION_RX);
	}
	return DORIME_OK;
}

static void prv_rx_disarm(dorime_t *c){
	c->_internal.rx.bArmed = false;
	c->_internal.rx.u16Got = 0;
}

// PACKET mode: gives up a pending fxns._rx
static void prv_rx_cancel(dorime_t *c){
	if (c->_internal.RxIsWaiting){
		c->fxns._abort();
		c->_internal.RxIsWaiting = false;
		c->_internal.bRxEvent = false;
	}
	prv_rx_disarm(c);
}

// Fields that can be checked as soon as the head (DORIME_PCK_OFF_DATA bytes)
// is complete
static bool prv_rx_head_ok(dorime_t *c){
	const uint8_t *f = c->_internal.rx.pFrame;
	uint16_t dst, src, field;

	if ((prv_get16(&f[DORIME_PCK_OFF_VERSION]) >> 8) != DORIME_VERSION_MAJOR)
		return false;

	dst = prv_get16(&f[DORIME_PCK_OFF_DST]);
	src = prv_get16(&f[DORIME_PCK_OFF_SRC]);
	field = prv_get16(&f[DORIME_PCK_OFF_LEN]);

	switch (c->_internal.rx.u8Expect){
	case DORIME_HEADER_START:
		// nobody sends from the broadcast address or from our own address
		return (field != 0 && field <= c->u16MaxDataLen &&
				src != DORIME_ADDR_BROADCAST && src != c->u16Address);
	case DORIME_HEADER_ACK:
		// the ACK comes from the device we are talking to, addressed to us
		if (prv_get32(&f[DORIME_PCK_OFF_ID]) != c->_internal.u32ID)
			return false;
		if (dst != c->u16Address || src != c->_internal.u16DestAddr)
			return false;
		return (field == DORIME_PACKET_ACK || field == DORIME_PACKET_NOT_ACK);
	case DORIME_HEADER_DATA:
		return (prv_get32(&f[DORIME_PCK_OFF_ID]) == c->_internal.u32RxID &&
				dst == c->_internal.u16RxAddr &&
				src == c->_internal.u16RxSrc &&
				field == c->_internal.u16DataLen);
	default:
		return false;
	}
}

static int prv_rx_feed(dorime_t *c, uint8_t b);

// Discards the first byte of the failed candidate and hunts again in the rest
static void prv_rx_resync(dorime_t *c){
	dorime_rxparser_t *rx = &c->_internal.rx;
	uint8_t *f = rx->pFrame;
	uint16_t n = rx->u16Got;
	uint16_t i;

	c->stats.u32Resyncs++;
	rx->u16Got = 0;
	// Re-feeding never overruns what is still to be read: the bytes are
	// stored at indexes lower than the one being read.
	for (i = 1; i < n; i++){
		prv_rx_feed(c, f[i]);
	}
}

static int prv_rx_feed(dorime_t *c, uint8_t b){
	dorime_rxparser_t *rx = &c->_internal.rx;

	if (rx->u16Got == 0){
		if (b != rx->u8Expect)
			return PRV_RX_NONE;		// hunting: not a header
		rx->pFrame[0] = b;
		rx->u16Got = 1;
		return PRV_RX_NONE;
	}

	rx->pFrame[rx->u16Got++] = b;

	if (rx->u16Got == DORIME_PCK_OFF_DATA){
		if (!prv_rx_head_ok(c)){
			prv_rx_resync(c);
			return PRV_RX_NONE;
		}
	}

	if (rx->u16Got == rx->u16Need){
		if (prv_frame_valid(rx->pFrame, (uint16_t)(rx->u16Need - DORIME_PCK_OVERHEAD), rx->u8Expect)){
			return PRV_RX_OK;
		}
		c->stats.u32CrcErrors++;
		if (rx->u8Expect == DORIME_HEADER_DATA){
			// The head matched the transaction in progress: this is our
			// frame, corrupted. Let the sender know (NOT_ACK)
			return PRV_RX_BAD;
		}
		prv_rx_resync(c);
	}
	return PRV_RX_NONE;
}

// Returns PRV_RX_*. BYTE mode: consumes the ring buffer. PACKET mode: checks
// the frame the port has just received.
static int prv_rx_poll(dorime_t *c){
	dorime_rxparser_t *rx = &c->_internal.rx;
	uint8_t b;
	int r;

	if (!rx->bArmed)
		return PRV_RX_NONE;

	if (c->enRxMode == DORIME_RX_MODE_PACKET){
		bool crcOk;

		if (!c->_internal.bRxEvent)
			return PRV_RX_NONE;
		c->_internal.bRxEvent = false;
		c->_internal.RxIsWaiting = false;
		prv_rx_disarm(c);

		crcOk = prv_frame_valid(rx->pFrame, (uint16_t)(rx->u16Need - DORIME_PCK_OVERHEAD), rx->u8Expect);
		if (!crcOk){
			c->stats.u32CrcErrors++;
		}
		return (crcOk && prv_rx_head_ok(c)) ? PRV_RX_OK : PRV_RX_BAD;
	}

	while (prv_ring_pop(c, &b)){
		c->_internal.u64LastRx = c->_internal.u64Tick;
		r = prv_rx_feed(c, b);
		if (r != PRV_RX_NONE){
			prv_rx_disarm(c);
			return r;
		}
	}

	// Frame truncated: forget it, the next header starts a new one
	if (rx->u16Got != 0 &&
			(c->_internal.u64Tick - c->_internal.u64LastRx) >= c->_internal.u32GapTimeout){
		rx->u16Got = 0;
	}
	return PRV_RX_NONE;
}

// No frame being received, nothing to read and the line was quiet
static bool prv_bus_free(dorime_t *c){
	if (c->_internal.rx.u16Got != 0)
		return false;
	if (c->_internal.u16RingHead != c->_internal.u16RingTail)
		return false;
	return ((c->_internal.u64Tick - c->_internal.u64LastRx) >= c->u32BusIdleTime);
}

/*
 * TX
 *
 * TxIsWaiting is set BEFORE the port is called, so the ISR discards the echo
 * from the very first byte. A TX complete event fired before tx() returns is
 * not lost either.
 */
static dorime_err_e prv_start_tx(dorime_t *c, uint8_t *data, uint16_t len){
	prv_rx_cancel(c);
	c->_internal.bTxEvent = false;
	c->_internal.TxIsWaiting = true;
	prv_ring_flush(c);

	if (prv_dir(c, DORIME_INTERFACE_DIRECTION_TX) != DORIME_OK){
		c->_internal.TxIsWaiting = false;
		return DORIME_FAILED;
	}
	if (c->fxns._tx(data, len) != 0){
		c->_internal.TxIsWaiting = false;
		prv_dir(c, DORIME_INTERFACE_DIRECTION_RX);
		return DORIME_FAILED;
	}
	return DORIME_OK;
}

// Handler side of the "TX complete" event
static void prv_tx_done(dorime_t *c){
	c->_internal.bTxEvent = false;
#if (DORIME_DIR_IN_ISR == 0)
	prv_dir(c, DORIME_INTERFACE_DIRECTION_RX);
#endif
}

// Cancels pending I/O (releasing the line) and frees the data buffer
static void prv_release(dorime_t *c){
	bool wasTx = c->_internal.TxIsWaiting;

	if (wasTx || c->_internal.RxIsWaiting){
		c->fxns._abort();
		c->_internal.TxIsWaiting = false;
		c->_internal.RxIsWaiting = false;
		if (wasTx){
			prv_dir(c, DORIME_INTERFACE_DIRECTION_RX);
		}
	}
	c->_internal.bTxEvent = false;
	c->_internal.bRxEvent = false;
	if (c->packet.Buffer != NULL){
		c->fxns._memFree(c->packet.Buffer);
		c->packet.Buffer = NULL;
	}
}

// PACKET mode: there is no re-synchronization, so after a failure the
// reception is aborted and the device stays quiet while the medium (possibly
// still carrying the rest of a frame) goes silent
static void prv_enter_cooldown(dorime_t *c){
	prv_release(c);
	prv_rx_disarm(c);
	prv_set_deadline(c, c->u32CooldownTimeout);
	DORIME_SET_STATE(c, DOR_STATE_COOLDOWN);
}

// Where a failed/timed out reception goes
static void prv_recover(dorime_t *c){
	if (c->enRxMode == DORIME_RX_MODE_PACKET){
		prv_enter_cooldown(c);
	}
	else{
		DORIME_SET_STATE(c, DOR_STATE_ABORT);
	}
}

// Failure/timeout events: src = sender of the message the event is about
static void prv_evt_fail(dorime_t *c, dorime_event_e ev, bool sending){
	dorime_evparams_fail_t p;

	if (sending){
		p.src = c->u16Address;
		p.dst = c->_internal.u16DestAddr;
	}
	else{
		p.src = c->_internal.u16RxSrc;
		p.dst = c->_internal.u16RxAddr;
	}
	dorime_cb_event(c, ev, &p);
}

static void prv_evt_ack_ok(dorime_t *c, uint16_t src){
	dorime_evparams_ack_t p;

	p.src = src;
	dorime_cb_event(c, DORIME_EVT_ACK_OK, &p);
}

static void prv_tx_failed(dorime_t *c){
	prv_evt_fail(c, DORIME_EVT_SEND_FAILED, true);
	DORIME_SET_STATE(c, DOR_STATE_ABORT);
}

static void prv_rx_failed(dorime_t *c){
	prv_evt_fail(c, DORIME_EVT_REC_FAILED, false);
	prv_recover(c);
}

// The sender is not known (a START that could not be validated)
static void prv_rx_failed_unknown(dorime_t *c){
	dorime_cb_event(c, DORIME_EVT_REC_FAILED, NULL);
	prv_recover(c);
}

static int prv_check_ack(dorime_t *c){
	const uint8_t *b = c->packet.Header;

	if (!prv_frame_valid(b, 0, DORIME_HEADER_ACK))
		return PRV_ACK_INVALID;
	if (prv_get32(&b[DORIME_PCK_OFF_ID]) != c->_internal.u32ID)
		return PRV_ACK_INVALID;
	if (prv_get16(&b[DORIME_PCK_OFF_DST]) != c->u16Address ||
			prv_get16(&b[DORIME_PCK_OFF_SRC]) != c->_internal.u16DestAddr)
		return PRV_ACK_INVALID;
	if (prv_get16(&b[DORIME_PCK_OFF_LEN]) != DORIME_PACKET_ACK)
		return PRV_ACK_REFUSED;
	return PRV_ACK_VALID;
}

// Waits for an ACK frame (BYTE mode: the ring may already hold it)
static dorime_err_e prv_wait_ack(dorime_t *c){
	prv_set_deadline(c, c->u32Timeout);
	return prv_rx_arm(c, DORIME_HEADER_ACK, c->packet.Header, DORIME_PCK_OVERHEAD);
}

// Receiver: waits for the DATA packet announced by START
static void prv_begin_data_rx(dorime_t *c){
	prv_set_deadline(c, prv_data_timeout(c, c->_internal.u16DataLen));
	DORIME_SET_STATE(c, DOR_STATE_WAITING_PACKET);
	if (prv_rx_arm(c, DORIME_HEADER_DATA, c->packet.Buffer, (uint16_t)c->packet.BufferLen) != DORIME_OK){
		prv_rx_failed(c);
	}
}

/** Dorime States: receiving **/

static void prv_state_idle(dorime_t *c){
	bool pending;
	int r;

	if (!c->_internal.rx.bArmed){
		// on failure it is retried in the next call
		prv_rx_arm(c, DORIME_HEADER_START, c->packet.Header, DORIME_PCK_OVERHEAD);
	}

	r = prv_rx_poll(c);
	if (r == PRV_RX_OK){
		// A valid START (version, length, CRC and tail already checked)
		DORIME_SET_STATE(c, DOR_STATE_ADDR_CHECK);
		return;
	}
	if (r == PRV_RX_BAD){
		// PACKET mode: the fixed window did not hold a START, so the framing
		// is doubtful. The cooldown realigns it
		prv_rx_failed_unknown(c);
		return;
	}

	prv_lock(c);
	pending = c->_internal.bSendPending;
	prv_unlock(c);
	if (!pending)
		return;

	if (c->enRxMode == DORIME_RX_MODE_PACKET){
		// The port cannot tell a half received frame: the send wins
		prv_rx_cancel(c);
		DORIME_SET_STATE(c, DOR_STATE_START_SEND);
	}
	else if (prv_bus_free(c)){
		prv_rx_disarm(c);
		DORIME_SET_STATE(c, DOR_STATE_START_SEND);
	}
}

static void prv_state_addr_check(dorime_t *c){
	const uint8_t *b = c->packet.Header;
	uint16_t addr, src, len;
	bool isBroadcast, mine;

	addr = prv_get16(&b[DORIME_PCK_OFF_DST]);
	src = prv_get16(&b[DORIME_PCK_OFF_SRC]);
	len = prv_get16(&b[DORIME_PCK_OFF_LEN]);
	isBroadcast = (addr == DORIME_ADDR_BROADCAST);
	// Only Targets listen to broadcasts: a Target never broadcasts
	mine = (addr == c->u16Address) ||
			(isBroadcast && c->_internal.enType == DORIME_TYPE_TARGET);

	if (!mine){
		// Other devices are talking
		if (c->enRxMode == DORIME_RX_MODE_PACKET){
			// the rest of their transaction would be taken as START windows
			prv_enter_cooldown(c);
		}
		else{
			// just keep listening
			DORIME_SET_STATE(c, DOR_STATE_IDLE);
		}
		return;
	}

	c->_internal.u32RxID = prv_get32(&b[DORIME_PCK_OFF_ID]);
	c->_internal.u16RxAddr = addr;
	c->_internal.u16RxSrc = src;
	c->_internal.u16DataLen = len;
	c->_internal.isBroadcast = isBroadcast;
	c->_internal.bTxTransaction = false;
	c->_internal.bDeliver = false;

	c->packet.BufferLen = DORIME_PCK_OVERHEAD + len;
	c->packet.Buffer = (uint8_t*)c->fxns._memAlloc(c->packet.BufferLen);
	if (c->packet.Buffer == NULL){
		prv_rx_failed(c);
		return;
	}

	{
		dorime_evparams_addr_match_t params;

		params.addr = addr;
		params.src = src;
		dorime_cb_event(c, DORIME_EVT_ADDR_MATCH, &params);
	}

	if (isBroadcast){
		// Nobody answers a broadcast
		prv_begin_data_rx(c);
	}
	else{
		DORIME_SET_STATE(c, DOR_STATE_SEND_ACK);
	}
}

static void prv_state_send_ack(dorime_t *c){
	prv_build_short(c->packet.Header, DORIME_HEADER_ACK, c->_internal.u32RxID,
			c->_internal.u16RxSrc, c->u16Address, DORIME_PACKET_ACK);
	prv_set_deadline(c, c->u32Timeout);
	DORIME_SET_STATE(c, DOR_STATE_WAITING_ACK_SENDED);
	if (prv_start_tx(c, c->packet.Header, DORIME_PCK_OVERHEAD) != DORIME_OK){
		prv_rx_failed(c);
	}
}

static void prv_state_waiting_ack_sended(dorime_t *c){
	if (c->_internal.bTxEvent){
		prv_tx_done(c);
		prv_begin_data_rx(c);
	}
	else if (prv_expired(c)){
		DORIME_SET_STATE(c, DOR_STATE_TIMEOUT);
	}
}

static void prv_state_waiting_packet(dorime_t *c){
	int r = prv_rx_poll(c);

	if (r == PRV_RX_OK){
		DORIME_SET_STATE(c, DOR_STATE_RECEIVED_PACKET);
	}
	else if (r == PRV_RX_BAD){
		DORIME_SET_STATE(c, DOR_STATE_PACKET_FAILED);
	}
	else if (prv_expired(c)){
		DORIME_SET_STATE(c, DOR_STATE_TIMEOUT);
	}
}

static void prv_state_received_packet(dorime_t *c){
	// The parser already validated head, CRC and tail
	if (c->_internal.isBroadcast){
		// No ACK: deliver right now
		dorime_evparams_data_t params;

		params.data = &c->packet.Buffer[DORIME_PCK_OFF_DATA];
		params.len = c->_internal.u16DataLen;
		params.src = c->_internal.u16RxSrc;
		params.dst = c->_internal.u16RxAddr;
		dorime_cb_event(c, DORIME_EVT_DATA_REC, &params);
		DORIME_SET_STATE(c, DOR_STATE_ABORT);
	}
	else{
		// The data is delivered only after the ACK left the device
		c->_internal.u16AckCode = DORIME_PACKET_ACK;
		c->_internal.bDeliver = true;
		DORIME_SET_STATE(c, DOR_STATE_SEND_FINAL_ACK);
	}
}

static void prv_state_packet_failed(dorime_t *c){
	prv_evt_fail(c, DORIME_EVT_REC_FAILED, false);
	if (c->_internal.isBroadcast){
		DORIME_SET_STATE(c, DOR_STATE_ABORT);
	}
	else{
		// Let the sender know right away, so it does not wait for a timeout
		c->_internal.u16AckCode = DORIME_PACKET_NOT_ACK;
		c->_internal.bDeliver = false;
		DORIME_SET_STATE(c, DOR_STATE_SEND_FINAL_ACK);
	}
}

static void prv_state_send_final_ack(dorime_t *c){
	prv_build_short(c->packet.Header, DORIME_HEADER_ACK, c->_internal.u32RxID,
			c->_internal.u16RxSrc, c->u16Address, c->_internal.u16AckCode);
	prv_set_deadline(c, c->u32Timeout);
	DORIME_SET_STATE(c, DOR_STATE_WAITING_FINAL_ACK_SENDED);
	if (prv_start_tx(c, c->packet.Header, DORIME_PCK_OVERHEAD) != DORIME_OK){
		// ACK not sent: do not deliver, the sender will time out and retry
		prv_rx_failed(c);
	}
}

static void prv_state_waiting_final_ack_sended(dorime_t *c){
	if (c->_internal.bTxEvent){
		prv_tx_done(c);
		if (c->_internal.bDeliver){
			dorime_evparams_data_t params;

			params.data = &c->packet.Buffer[DORIME_PCK_OFF_DATA];
			params.len = c->_internal.u16DataLen;
			params.src = c->_internal.u16RxSrc;
			params.dst = c->_internal.u16RxAddr;
			// the user MUST copy the data, it will be freed soon
			dorime_cb_event(c, DORIME_EVT_DATA_REC, &params);
		}
		DORIME_SET_STATE(c, DOR_STATE_ABORT);
	}
	else if (prv_expired(c)){
		DORIME_SET_STATE(c, DOR_STATE_TIMEOUT);
	}
}

/** Dorime States: sending **/

static void prv_state_start_send(dorime_t *c){
	prv_lock(c);
	c->_internal.bSendPending = false;
	prv_unlock(c);

	c->_internal.bTxTransaction = true;
	c->_internal.isBroadcast = (c->_internal.u16DestAddr == DORIME_ADDR_BROADCAST);

	// The data is already stored (and the memory allocated) by dorime_send_data()
	prv_build_short(c->packet.Header, DORIME_HEADER_START, c->_internal.u32ID,
			c->_internal.u16DestAddr, c->u16Address, c->_internal.u16TxLen);
	prv_set_deadline(c, c->u32Timeout);
	DORIME_SET_STATE(c, DOR_STATE_WAITING_START_SENDED);
	if (prv_start_tx(c, c->packet.Header, DORIME_PCK_OVERHEAD) != DORIME_OK){
		prv_tx_failed(c);
	}
}

static void prv_state_waiting_start_sended(dorime_t *c){
	if (c->_internal.bTxEvent){
		prv_tx_done(c);
		DORIME_SET_STATE(c, DOR_STATE_START_WAITING_ACK);
		if (c->_internal.isBroadcast){
			// No ACK on broadcasts, just give the receivers time to arm
			prv_set_deadline(c, c->u32BroadcastGuard);
		}
		else if (prv_wait_ack(c) != DORIME_OK){
			prv_tx_failed(c);
		}
	}
	else if (prv_expired(c)){
		DORIME_SET_STATE(c, DOR_STATE_TIMEOUT);
	}
}

static void prv_state_start_waiting_ack(dorime_t *c){
	int r;

	if (c->_internal.isBroadcast){
		if (prv_expired(c)){
			DORIME_SET_STATE(c, DOR_STATE_SEND_DATA);
		}
		return;
	}
	r = prv_rx_poll(c);
	if (r == PRV_RX_OK){
		DORIME_SET_STATE(c, DOR_STATE_START_REC_ACK);
	}
	else if (r == PRV_RX_BAD){
		// PACKET mode: unexpected/corrupted frame in the ACK window
		prv_tx_failed(c);
	}
	else if (prv_expired(c)){
		DORIME_SET_STATE(c, DOR_STATE_TIMEOUT);
	}
}

static void prv_state_start_rec_ack(dorime_t *c){
	if (prv_check_ack(c) == PRV_ACK_VALID){
		DORIME_SET_STATE(c, DOR_STATE_SEND_DATA);
	}
	else{
		prv_tx_failed(c);
	}
}

static void prv_state_send_data(dorime_t *c){
	uint8_t *b = c->_internal.pu8TxBuf;
	uint16_t len = c->_internal.u16TxLen;

	// The payload is already in place (copied by dorime_send_data())
	prv_put_head(b, DORIME_HEADER_DATA, c->_internal.u32ID,
			c->_internal.u16DestAddr, c->u16Address, len);
	prv_finish_frame(b, len);

	prv_set_deadline(c, prv_data_timeout(c, len));
	DORIME_SET_STATE(c, DOR_STATE_WAITING_DATA_SENDED);
	if (prv_start_tx(c, b, (uint16_t)c->_internal.u32TxBufLen) != DORIME_OK){
		prv_tx_failed(c);
	}
}

static void prv_state_waiting_data_sended(dorime_t *c){
	if (c->_internal.bTxEvent){
		prv_tx_done(c);
		if (c->_internal.isBroadcast){
			// Nothing to wait for: done
			c->_internal.u32ID++;
			// a broadcast has no ACK: nobody to report
			prv_evt_ack_ok(c, DORIME_ADDR_BROADCAST);
			DORIME_SET_STATE(c, DOR_STATE_ABORT);
		}
		else{
			DORIME_SET_STATE(c, DOR_STATE_SEND_WAITING_ACK);
			if (prv_wait_ack(c) != DORIME_OK){
				prv_tx_failed(c);
			}
		}
	}
	else if (prv_expired(c)){
		DORIME_SET_STATE(c, DOR_STATE_TIMEOUT);
	}
}

static void prv_state_send_waiting_ack(dorime_t *c){
	int r = prv_rx_poll(c);

	if (r == PRV_RX_OK){
		DORIME_SET_STATE(c, DOR_STATE_SEND_REC_ACK);
	}
	else if (r == PRV_RX_BAD){
		prv_tx_failed(c);
	}
	else if (prv_expired(c)){
		DORIME_SET_STATE(c, DOR_STATE_TIMEOUT);
	}
}

static void prv_state_send_rec_ack(dorime_t *c){
	if (prv_check_ack(c) == PRV_ACK_VALID){
		// ID only advances on success: a user retry reuses the same ID
		c->_internal.u32ID++;
		// prv_check_ack() verified that the ACK came from the destination
		prv_evt_ack_ok(c, c->_internal.u16DestAddr);
		DORIME_SET_STATE(c, DOR_STATE_ABORT);
	}
	else{
		prv_tx_failed(c);
	}
}

/** Dorime States: common **/

// Drops the pending/active send: frees its buffer and lets a new one in.
// The TX must already be cancelled (prv_release()): the port may be reading
// the buffer. Done under the lock, so it cannot race with dorime_send_data().
static void prv_tx_teardown(dorime_t *c){
	uint8_t *buf;

	prv_lock(c);
	buf = c->_internal.pu8TxBuf;
	c->_internal.pu8TxBuf = NULL;
	c->_internal.u32TxBufLen = 0;
	c->_internal.bSendPending = false;
	c->_internal.bTxBusy = false;
	prv_unlock(c);

	if (buf != NULL){
		c->fxns._memFree(buf);
	}
}

static void prv_state_abort(dorime_t *c){
	prv_release(c);
	// Bytes already in the ring are kept: they may be the next frame
	prv_rx_disarm(c);
	// A send ended (done, failed, timed out) or an abort was requested.
	// A pending send is NOT dropped when only a reception ends.
	if (c->_internal.bTxTransaction || c->_internal.bFreeTx){
		c->_internal.bTxTransaction = false;
		c->_internal.bFreeTx = false;
		prv_tx_teardown(c);
	}
	c->_internal.bDeliver = false;
	c->_internal.isBroadcast = false;
	DORIME_SET_STATE(c, DOR_STATE_IDLE);
}

static void prv_state_cooldown(dorime_t *c){
	if (prv_expired(c)){
		DORIME_SET_STATE(c, DOR_STATE_ABORT);
	}
}

static void prv_state_timeout(dorime_t *c){
	prv_evt_fail(c, DORIME_EVT_TIMEOUT, c->_internal.bTxTransaction);
	prv_recover(c);
}

/*
 * Publics
 */

dorime_err_e dorime_init(dorime_t *control){
	if (control == NULL){
		return DORIME_INVALID_HANDLE;
	}
	// check mandatory functions
	if (control->fxns._tx == NULL ||
			control->fxns._abort == NULL ||
			control->fxns._tickCont == NULL){
		return DORIME_INVALID_PARAMETERS;
	}
	// check for invalid parameters
	if (control->u32MsPerCount == 0 ||
			control->u32Timeout == 0 ||
			control->u16MaxDataLen == 0 ||
			control->u16MaxDataLen > DORIME_MAX_DATA_LEN_LIMIT ||
			control->u16Address == DORIME_ADDR_BROADCAST){
		return DORIME_INVALID_PARAMETERS;
	}
	if (control->enRxMode != DORIME_RX_MODE_BYTE &&
			control->enRxMode != DORIME_RX_MODE_PACKET){
		return DORIME_INVALID_PARAMETERS;
	}
	if (control->enRxMode == DORIME_RX_MODE_PACKET &&
			control->fxns._rx == NULL){
		return DORIME_INVALID_PARAMETERS;
	}
	// memory functions come in pairs
	if ((control->fxns._memAlloc == NULL) != (control->fxns._memFree == NULL)){
		return DORIME_INVALID_PARAMETERS;
	}

	// if no Memory Allocation fxn was declared, we will use
	// `malloc`and `free`.
	if (control->fxns._memAlloc == NULL){
		control->fxns._memAlloc = malloc;
		control->fxns._memFree = free;
	}

	memset(&control->_internal, 0, sizeof(control->_internal));
	memset(&control->stats, 0, sizeof(control->stats));

	if (control->u16Address == DORIME_ADDR_CONTROLLER){
		control->_internal.enType = DORIME_TYPE_CONTROLLER;
	}
	else{
		control->_internal.enType = DORIME_TYPE_TARGET;
	}
	control->_internal.u8InitFlag = DORIME_INITIALIZED_FLAG;
	control->_internal.enState = DOR_STATE_IDLE;
	control->_internal.enInterfaceDir = DORIME_INTERFACE_DIRECTION_SLEEP;
	control->_internal.u32LastCnt = control->fxns._tickCont();
	if (control->u32CooldownTimeout == 0){
		control->u32CooldownTimeout = control->u32Timeout;
	}
	control->_internal.u32GapTimeout = (control->u32InterByteTimeout != 0) ?
			control->u32InterByteTimeout : control->u32Timeout;

	control->packet.Buffer = NULL;
	control->packet.BufferLen = 0;

	return DORIME_OK;
}

dorime_err_e dorime_handler(dorime_t *control){
	if (control == NULL){
		return DORIME_INVALID_HANDLE;
	}
	if (control->_internal.u8InitFlag != DORIME_INITIALIZED_FLAG){
		return DORIME_NOT_INITIALIZED;
	}

	prv_update_tick(control);

	if (control->_internal.bAbortReq){
		control->_internal.bAbortReq = false;
		control->_internal.bFreeTx = true;	// the send (if any) is dropped by ABORT
		prv_ring_flush(control);
		DORIME_SET_STATE(control, DOR_STATE_ABORT);
	}

	switch (control->_internal.enState){
	case DOR_STATE_IDLE:
		prv_state_idle(control);
		break;
	case DOR_STATE_ADDR_CHECK:
		prv_state_addr_check(control);
		break;
	case DOR_STATE_SEND_ACK:
		prv_state_send_ack(control);
		break;
	case DOR_STATE_WAITING_ACK_SENDED:
		prv_state_waiting_ack_sended(control);
		break;
	case DOR_STATE_WAITING_PACKET:
		prv_state_waiting_packet(control);
		break;
	case DOR_STATE_RECEIVED_PACKET:
		prv_state_received_packet(control);
		break;
	case DOR_STATE_PACKET_FAILED:
		prv_state_packet_failed(control);
		break;
	case DOR_STATE_SEND_FINAL_ACK:
		prv_state_send_final_ack(control);
		break;
	case DOR_STATE_WAITING_FINAL_ACK_SENDED:
		prv_state_waiting_final_ack_sended(control);
		break;

	case DOR_STATE_START_SEND:
		prv_state_start_send(control);
		break;
	case DOR_STATE_WAITING_START_SENDED:
		prv_state_waiting_start_sended(control);
		break;
	case DOR_STATE_START_WAITING_ACK:
		prv_state_start_waiting_ack(control);
		break;
	case DOR_STATE_START_REC_ACK:
		prv_state_start_rec_ack(control);
		break;
	case DOR_STATE_SEND_DATA:
		prv_state_send_data(control);
		break;
	case DOR_STATE_WAITING_DATA_SENDED:
		prv_state_waiting_data_sended(control);
		break;
	case DOR_STATE_SEND_WAITING_ACK:
		prv_state_send_waiting_ack(control);
		break;
	case DOR_STATE_SEND_REC_ACK:
		prv_state_send_rec_ack(control);
		break;

	case DOR_STATE_COOLDOWN:
		prv_state_cooldown(control);
		break;
	case DOR_STATE_ABORT:
		prv_state_abort(control);
		break;
	case DOR_STATE_TIMEOUT:
		prv_state_timeout(control);
		break;
	default:
		DORIME_SET_STATE(control, DOR_STATE_ABORT);
		break;
	}

	return DORIME_OK;
}

dorime_err_e dorime_send_data(dorime_t *control, uint16_t destAddr, const uint8_t *data, uint16_t len){
	dorime_err_e err = DORIME_OK;
	uint8_t *buf;
	uint32_t size;

	if (control == NULL){
		return DORIME_INVALID_HANDLE;
	}
	if (control->_internal.u8InitFlag != DORIME_INITIALIZED_FLAG){
		return DORIME_NOT_INITIALIZED;
	}
	if (data == NULL || len == 0 || len > control->u16MaxDataLen){
		return DORIME_INVALID_PARAMETERS;
	}
	// A Target can only talk to the Controller (and never broadcasts)
	if (control->_internal.enType == DORIME_TYPE_TARGET &&
			destAddr != DORIME_ADDR_CONTROLLER){
		return DORIME_NOT_ALLOWED;
	}
	if (destAddr == control->u16Address){
		return DORIME_NOT_ALLOWED;
	}

	// Cheap early exit: no allocation when a send is already in progress
	if (control->_internal.bTxBusy){
		return DORIME_NOT_ALLOWED;
	}

	// The data is copied, so the caller can reuse its buffer right away.
	// The allocation is made outside the lock (it may be slow).
	size = DORIME_PCK_OVERHEAD + len;
	buf = (uint8_t*)control->fxns._memAlloc(size);
	if (buf == NULL){
		return DORIME_NO_MEMORY;
	}
	memcpy(&buf[DORIME_PCK_OFF_DATA], data, len);

	prv_lock(control);
	if (control->_internal.bTxBusy){
		err = DORIME_NOT_ALLOWED;		// lost the race against another caller
	}
	else{
		control->_internal.u16DestAddr = destAddr;
		control->_internal.pu8TxBuf = buf;
		control->_internal.u32TxBufLen = size;
		control->_internal.u16TxLen = len;
		control->_internal.bTxBusy = true;
		control->_internal.bSendPending = true;
	}
	prv_unlock(control);

	if (err != DORIME_OK){
		control->fxns._memFree(buf);
	}
	return err;
}

dorime_err_e dorime_abort(dorime_t *control){
	if (control == NULL){
		return DORIME_INVALID_HANDLE;
	}
	if (control->_internal.u8InitFlag != DORIME_INITIALIZED_FLAG){
		return DORIME_NOT_INITIALIZED;
	}

	// Executed by dorime_handler(), where all state changes live
	control->_internal.bAbortReq = true;

	return DORIME_OK;
}

dorime_err_e dorime_rx_byte(dorime_t *control, uint8_t byte){
	if (control == NULL){
		return DORIME_INVALID_HANDLE;
	}
	if (control->_internal.u8InitFlag != DORIME_INITIALIZED_FLAG){
		return DORIME_NOT_INITIALIZED;
	}

	if (control->enRxMode != DORIME_RX_MODE_BYTE){
		return DORIME_NOT_ALLOWED;
	}
	// Own transmission echoed by the transceiver: not data
	if (control->_internal.TxIsWaiting){
		return DORIME_OK;
	}
	return prv_ring_push(control, byte) ? DORIME_OK : DORIME_FAILED;
}

dorime_err_e dorime_rx_bytes(dorime_t *control, const uint8_t *data, uint16_t len){
	dorime_err_e err = DORIME_OK;
	uint16_t i;

	if (control == NULL){
		return DORIME_INVALID_HANDLE;
	}
	if (data == NULL){
		return DORIME_INVALID_PARAMETERS;
	}
	if (control->enRxMode != DORIME_RX_MODE_BYTE){
		return DORIME_NOT_ALLOWED;
	}
	for (i = 0; i < len; i++){
		if (dorime_rx_byte(control, data[i]) != DORIME_OK){
			err = DORIME_FAILED;
		}
	}
	return err;
}

dorime_err_e dorime_rx_event(dorime_t *control){
	if (control == NULL){
		return DORIME_INVALID_HANDLE;
	}
	if (control->_internal.u8InitFlag != DORIME_INITIALIZED_FLAG){
		return DORIME_NOT_INITIALIZED;
	}
	if (control->enRxMode != DORIME_RX_MODE_PACKET){
		return DORIME_NOT_ALLOWED;
	}

	// Ignores events that do not belong to a reception requested by us
	if (control->_internal.RxIsWaiting){
		control->_internal.bRxEvent = true;
	}

	return DORIME_OK;
}

dorime_err_e dorime_tx_event(dorime_t *control){
	if (control == NULL){
		return DORIME_INVALID_HANDLE;
	}
	if (control->_internal.u8InitFlag != DORIME_INITIALIZED_FLAG){
		return DORIME_NOT_INITIALIZED;
	}

	// Ignores events that do not belong to a transmission requested by us
	if (control->_internal.TxIsWaiting){
		// From now on the received bytes are real data, not echo
		control->_internal.TxIsWaiting = false;
#if (DORIME_DIR_IN_ISR != 0)
		prv_dir(control, DORIME_INTERFACE_DIRECTION_RX);
#endif
		control->_internal.bTxEvent = true;
	}

	return DORIME_OK;
}

/*
 * Weak Routines: These routines can be customized by developer,
 * to reach better performance
 */

DORIME_WEAK uint32_t dorime_crc32(uint8_t *arr, uint32_t len){
#if (DORIME_USE_INTERNAL_CRC32 == 0)
	return xcrc32(arr, len, 0x00);
#else
	// Same result as xcrc32(arr, len, 0): CRC-32, poly 0x04C11DB7,
	// MSB-first, init 0x00000000, no reflection, no final XOR
	uint32_t crc = 0x00000000;
	uint32_t i;
	uint8_t k;

	for (i = 0; i < len; i++){
		crc ^= ((uint32_t)arr[i] << 24);
		for (k = 0; k < 8; k++){
			crc = (crc & 0x80000000UL) ? ((crc << 1) ^ 0x04C11DB7UL) : (crc << 1);
		}
	}
	return crc;
#endif
}

DORIME_WEAK void dorime_cb_event(dorime_t *control, dorime_event_e event, void* params){
	(void)control;
	(void)event;
	(void)params;
}
