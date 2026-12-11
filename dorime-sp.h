/*
 * dorime-sp.h
 *
 *  Created on: Mar 6, 2024
 *      Author: pablo-jean
 */

#ifndef DORIME_SP_H_
#define DORIME_SP_H_

/**
 * includes
 */

#include <stdint.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>

// CRC-32: by default uses xcrc32() from "aux/crc32.h" (crc32.c must be part
// of the build). Define DORIME_USE_INTERNAL_CRC32=1 to use the built-in
// implementation (same algorithm as xcrc32, no extra files needed).
#ifndef DORIME_USE_INTERNAL_CRC32
#define DORIME_USE_INTERNAL_CRC32	0
#endif

#if (DORIME_USE_INTERNAL_CRC32 == 0)
#include "useful/crc32.h"
#endif

#include "dorime-sp-interface.h"

/*
 * Data Packet Structure (all multi-byte fields are LITTLE-ENDIAN on the wire)
 *
 * | Header | Version | Pck ID | Dst | Src | Len | Data  | CRC | Tail |
 *    1B        2B        4B      2B    2B    2B     Len    4B     1B
 *
 *    Header: The first byte, indicates the start of a transmission
 *    		and identifies the packet type. The receiver hunts for it in
 *    		the byte stream.
 *    Version: Protocol version (MAJOR << 8 | MINOR). A receiver rejects
 *    		packets with a different MAJOR.
 *    Pck ID: Incremented after every successfully acknowledged transmission,
 *    		so a user retry of a failed send reuses the same ID. The ACK
 *    		echoes the ID of the packet it acknowledges.
 *    Dst: The address of the receiver (0x0000 for Controller, 0xFFFF for
 *    		a broadcasting)
 *    Src: The address of the device that SENT the packet. It is reported by
 *    		the events (ADDR_MATCH, DATA_REC, ACK_OK...) and addresses the ACKs.
 *    Len: Length, in bytes, of the Data. In Start packets, it announces the
 *    		length of the Data packet. In Ack packets, this field carries the
 *    		ACK code (DORIME_PACKET_ACK / DORIME_PACKET_NOT_ACK) and no
 *    		Data is present.
 *    Data: The useful information
 *    CRC: CRC-32 calculation to check if data is not corrupted.
 *    		The calculation starts in Header, ending on the Data
 *    Tail: Signals the end of the packet. Works with CRC to check packet
 *    		integrity
 *
 * Reception (selected by dorime_t.enRxMode):
 *
 * DORIME_RX_MODE_BYTE: bytes are pushed (ISR) to a ring buffer and parsed by
 * the handler. As soon as a valid header candidate is found, the fields are
 * checked as they arrive (version, ID, length, address) and the whole frame
 * is validated by CRC. If anything fails, the parser discards only the first
 * byte of the candidate and keeps hunting in the bytes already received, so
 * noise, truncated frames and foreign traffic never desynchronize it.
 *
 * DORIME_RX_MODE_PACKET: the port receives exactly the number of bytes the
 * current step expects (18 for START/ACK, 18 + Len for DATA) and signals it
 * with dorime_rx_event(). The frame is validated as a whole. There is no
 * re-synchronization: on a failure the reception is aborted and the device
 * stays quiet for u32CooldownTimeout, so the medium can go silent.
 *
 * Transaction (unicast):
 *
 *   Sender                         Receiver
 *     | --- START (len) ------------> |
 *     | <------------------- ACK ---- |
 *     | --- DATA -------------------> |
 *     | <------------------- ACK ---- |   (ACK or NOT_ACK, after CRC check)
 *
 * Transaction (broadcast): START, guard time, DATA. Nobody answers, to avoid
 * collisions on the shared medium.
 *
 * Since START/ACK have no Data, their size is DORIME_PCK_OVERHEAD (18 bytes).
 * A DATA packet has DORIME_PCK_OVERHEAD + Len bytes.
 */

/**
 * Macros
 */
#define DORIME_VERSION_MAJOR		2
#define DORIME_VERSION_MINOR		0
#define DORIME_PACKET_VERSION		((DORIME_VERSION_MAJOR << 8) | (DORIME_VERSION_MINOR))

#define DORIME_INITIALIZED_FLAG		0xD0

#define DORIME_HEADER_START			0xA0
#define DORIME_HEADER_ACK			0xA2
#define DORIME_HEADER_DATA			0xA4
#define DORIME_HEADER_RESP			0xA6	// reserved
#define DORIME_TAIL					0xED

#define DORIME_PACKET_ACK			0x0000
#define DORIME_PACKET_NOT_ACK		0x0101

#define DORIME_ADDR_CONTROLLER		0x0000
#define DORIME_ADDR_BROADCAST		0xFFFF

#define DORIME_ALIVE_CTR_2_TGT		"DORIME"
#define DORIME_ALIVE_TGT_2_CTR		"AMENO"

// Wire layout
#define DORIME_PCK_OFF_HEADER		0
#define DORIME_PCK_OFF_VERSION		1
#define DORIME_PCK_OFF_ID			3
#define DORIME_PCK_OFF_DST			7
#define DORIME_PCK_OFF_SRC			9
#define DORIME_PCK_OFF_LEN			11
#define DORIME_PCK_OFF_DATA			13
#define DORIME_PCK_CRC_SIZE			4
#define DORIME_PCK_TAIL_SIZE		1
#define DORIME_PCK_OVERHEAD			(DORIME_PCK_OFF_DATA + DORIME_PCK_CRC_SIZE + DORIME_PCK_TAIL_SIZE)

// Biggest value accepted by u16MaxDataLen (tx lengths are 16 bits)
#define DORIME_MAX_DATA_LEN_LIMIT	(0xFFFF - DORIME_PCK_OVERHEAD)

#define DORIME_FXN_SET_TX(handle, pTx)			(handle)->fxns._tx = (pTx)
#define DORIME_FXN_SET_RX(handle, pRx)			(handle)->fxns._rx = (pRx)
#define DORIME_FXN_SET_ABORT(handle, pAbort)	(handle)->fxns._abort = (pAbort)
#define DORIME_FXN_SET_DIR(handle, pDir)		(handle)->fxns._dir = (pDir)
#define DORIME_FXN_SET_LOCK(handle, pLock)		(handle)->fxns._lock = (pLock)
#define DORIME_FXN_SET_UNLOCK(handle, pUnlock)	(handle)->fxns._unlock = (pUnlock)
#define DORIME_FXN_SET_TCKCNT(handle, pCnt)		(handle)->fxns._tickCont = (pCnt)
#define DORIME_FXN_SET_MALLOC(handle, pMalloc)	(handle)->fxns._memAlloc = (pMalloc)
#define DORIME_FXN_SET_FREE(handle, pFree)		(handle)->fxns._memFree = (pFree)

/*
 * Configuration Macros
 */

// Size of the RX ring buffer (bytes) of EACH instance (DORIME_RX_MODE_BYTE
// only; use 4 if every instance runs in DORIME_RX_MODE_PACKET). It must
// absorb the bytes that arrive while the handler is not running:
//   size >= (bytes per ms) * (worst handler period in ms) + margin
#ifndef DORIME_RX_RING_SIZE
#define DORIME_RX_RING_SIZE		64
#endif

#if (DORIME_RX_RING_SIZE < 4 || DORIME_RX_RING_SIZE > 0xFFFF)
#error "DORIME_RX_RING_SIZE must be between 4 and 65535"
#endif

// 1: dorime_tx_event() switches the transceiver back to RX immediately
// (inside the ISR), minimizing the turnaround time. `dir` must be ISR-safe.
// 0: the switch is made by dorime_handler().
#ifndef DORIME_DIR_IN_ISR
#define DORIME_DIR_IN_ISR		1
#endif

// Weak attribute (GCC/Clang/ARMCC/IAR)
#if defined(__ICCARM__)
#define DORIME_WEAK		__weak
#elif defined(__GNUC__) || defined(__clang__) || defined(__ARMCC_VERSION)
#define DORIME_WEAK		__attribute__((weak))
#else
#define DORIME_WEAK
#endif

/**
 * Enumerates
 */

typedef enum{
	// Every event that has a peer reports ITS ADDRESS in params (src = who sent
	// the message the event is about). `params` is only valid during the callback.
	DORIME_EVT_ADDR_MATCH,		// params: dorime_evparams_addr_match_t* (src, addr)
	DORIME_EVT_DATA_REC,		// params: dorime_evparams_data_t* (data, len, src, dst)
	DORIME_EVT_RESP_REC,		// reserved
	DORIME_EVT_REC_FAILED,		// a reception was discarded (bad CRC in DATA, no memory...)
								// params: dorime_evparams_fail_t* (src, dst), or NULL
								// when the sender is unknown (PACKET mode, bad START window)
	DORIME_EVT_ACK_OK,			// dorime_send_data() finished successfully
								// params: dorime_evparams_ack_t* (src = who acknowledged)
	DORIME_EVT_SEND_FAILED,		// dorime_send_data() failed (NOT_ACK, tx error)
								// params: dorime_evparams_fail_t* (src = this device, dst = peer)
	DORIME_EVT_TIMEOUT			// a transaction timed out (see u32Timeout)
								// params: dorime_evparams_fail_t* (src, dst of the transaction)
}dorime_event_e;

typedef enum{
	// Default (value 0): the port feeds every received byte with
	// dorime_rx_byte()/dorime_rx_bytes(); the library hunts for headers and
	// re-synchronizes by itself. Best for noisy media (RF, long RS485).
	DORIME_RX_MODE_BYTE = 0,
	// The port receives a fixed number of bytes with fxns._rx and calls
	// dorime_rx_event() when done. Fewer interrupts (DMA/IT block transfers),
	// but no re-synchronization. Best for clean, short links.
	DORIME_RX_MODE_PACKET
}dorime_rx_mode_e;

typedef enum{
	DORIME_TYPE_CONTROLLER,
	DORIME_TYPE_TARGET
}dorime_dev_type_e;

typedef enum{
	DORIME_OK,
	DORIME_FAILED,
	DORIME_NOT_ALLOWED,
	DORIME_NOT_INITIALIZED,
	DORIME_INVALID_PARAMETERS,
	DORIME_INVALID_HANDLE,
	DORIME_NO_MEMORY,			// dorime_send_data(): the internal buffer could not be allocated

	DORIME_UNKNOWN = 0xFF
}dorime_err_e;

typedef enum{
	DOR_STATE_IDLE,

	// Receiving
	DOR_STATE_ADDR_CHECK,
	DOR_STATE_SEND_ACK,
	DOR_STATE_WAITING_ACK_SENDED,
	DOR_STATE_WAITING_PACKET,
	DOR_STATE_RECEIVED_PACKET,
	DOR_STATE_PACKET_FAILED,
	DOR_STATE_SEND_FINAL_ACK,
	DOR_STATE_WAITING_FINAL_ACK_SENDED,

	// Sending
	DOR_STATE_START_SEND,
	DOR_STATE_WAITING_START_SENDED,
	DOR_STATE_START_WAITING_ACK,
	DOR_STATE_START_REC_ACK,
	DOR_STATE_SEND_DATA,
	DOR_STATE_WAITING_DATA_SENDED,
	DOR_STATE_SEND_WAITING_ACK,
	DOR_STATE_SEND_REC_ACK,

	// Common
	DOR_STATE_ABORT,
	DOR_STATE_COOLDOWN,		// DORIME_RX_MODE_PACKET only
	DOR_STATE_TIMEOUT
}dorime_state_e;

/**
 * Typedefs and Structs
 */

typedef struct{
	uint16_t len;
	uint8_t *data;
	uint16_t src;				// who sent the data
	uint16_t dst;				// destination: own address or DORIME_ADDR_BROADCAST
}dorime_evparams_data_t;

typedef struct{
	uint16_t resp;
}dorime_evparams_resp_rec_t;

typedef struct{
	uint16_t addr;				// destination of the START: own address or DORIME_ADDR_BROADCAST
	uint16_t src;				// who is sending
}dorime_evparams_addr_match_t;

typedef struct{
	uint16_t src;				// who acknowledged (DORIME_ADDR_BROADCAST on a broadcast, which has no ACK)
}dorime_evparams_ack_t;

typedef struct{
	uint16_t src;				// sender of the message the event is about
	uint16_t dst;				// its destination
}dorime_evparams_fail_t;

// Frame parser state (internal)
typedef struct{
	uint8_t *pFrame;		// where the candidate frame is being assembled
	uint16_t u16Need;		// bytes of the complete frame
	uint16_t u16Got;		// bytes of the candidate already stored
	uint8_t u8Expect;		// header being hunted
	bool bArmed;
}dorime_rxparser_t;

typedef struct{
	/*
	 * Configuration: fill BEFORE calling dorime_init()
	 */
	uint16_t u16Address;			// 0x0000 = Controller, others = Target (not 0xFFFF)
	dorime_rx_mode_e enRxMode;		// reception mode (default DORIME_RX_MODE_BYTE)
	uint32_t u32MsPerCount;			// milliseconds per count of fxns._tickCont
	uint32_t u32Timeout;			// ms, timeout for each step of a transaction
	uint32_t u32ByteTimeout;		// ms per payload byte, added to the Data steps (0 = none)
	uint32_t u32InterByteTimeout;	// BYTE mode: ms, longest silence inside a frame (0 = u32Timeout)
	uint32_t u32BusIdleTime;		// BYTE mode: ms of silence required before transmitting (0 = off)
	uint32_t u32CooldownTimeout;	// PACKET mode: ms kept quiet after a failure (0 = u32Timeout)
	uint32_t u32BroadcastGuard;		// ms between START and DATA on broadcasts
	uint16_t u16MaxDataLen;			// biggest payload accepted/sent (<= DORIME_MAX_DATA_LEN_LIMIT)

	// fxns
	struct {
		dorime_tx_f _tx;			// mandatory
		dorime_rx_f _rx;			// mandatory in DORIME_RX_MODE_PACKET, unused in BYTE
		dorime_dir_f _dir;
		dorime_getcnt_f _tickCont;	// mandatory
		dorime_abort_f _abort;		// mandatory
		dorime_lock_f _lock;
		dorime_unlock_f _unlock;
		dorime_alloc_f _memAlloc;	// both or none (default: malloc/free)
		dorime_free_f _memFree;
	}fxns;

	// diagnostics (read only)
	struct {
		volatile uint32_t u32RxOverflow;	// bytes lost: ring buffer full
		uint32_t u32CrcErrors;				// candidate frames that failed CRC/tail
		uint32_t u32Resyncs;				// times the parser had to re-synchronize
	}stats;

	// interns: do not touch
	struct {
		uint64_t u64Tick;			// ms
		uint64_t u64Deadline;		// ms
		uint64_t u64LastRx;			// ms, last byte consumed by the parser
		uint32_t u32LastCnt;
		uint32_t u32GapTimeout;		// resolved u32InterByteTimeout

		uint32_t u32ID;				// ID of the next/current transmission
		uint32_t u32RxID;			// ID of the packet being received
		uint16_t u16DestAddr;
		uint16_t u16RxAddr;			// address the received START was sent to
		uint16_t u16RxSrc;			// who sent the START being served
		uint16_t u16DataLen;		// length of the data being received
		uint16_t u16AckCode;
		uint8_t *pu8TxBuf;			// DATA frame of the pending/active send (allocated by dorime_send_data)
		uint32_t u32TxBufLen;
		uint16_t u16TxLen;			// payload length of the pending/active send

		dorime_rxparser_t rx;

		dorime_dev_type_e enType;
		dorime_state_e enState;
		dorime_interface_dir_e enInterfaceDir;
		uint8_t u8InitFlag;

		bool isBroadcast;
		bool bTxTransaction;		// current transaction is a send
		bool bDeliver;				// deliver received data after final ACK
		bool bFreeTx;				// an abort was requested: drop the pending/active send

		// written by ISRs / other tasks, consumed by dorime_handler()
		volatile bool TxIsWaiting;
		volatile bool RxIsWaiting;	// PACKET mode: a fxns._rx is pending
		volatile bool bRxEvent;		// PACKET mode: fxns._rx completed
		volatile bool bTxEvent;
		volatile bool bAbortReq;
		volatile bool bSendPending;
		volatile bool bTxBusy;

		// RX ring buffer: ISR produces (head), handler consumes (tail)
		volatile uint8_t u8Ring[DORIME_RX_RING_SIZE];
		volatile uint16_t u16RingHead;
		volatile uint16_t u16RingTail;
	}_internal;

	// packets
	struct{
		uint8_t Header[DORIME_PCK_OVERHEAD];	// START and ACK packets
		uint8_t *Buffer;						// DATA packet (dynamic)
		uint32_t BufferLen;
	}packet;
}dorime_t;

/**
 * Publics
 */

dorime_err_e dorime_init(dorime_t *control);

// Call periodically (main loop or task). All state changes happen here.
dorime_err_e dorime_handler(dorime_t *control);

// Starts sending `len` bytes to `destAddr`. The data is COPIED into an
// internal buffer (DORIME_PCK_OVERHEAD + len bytes) allocated with
// fxns._memAlloc (malloc by default), so `data` can be reused as soon as the
// function returns. The buffer is freed when the send ends: DORIME_EVT_ACK_OK,
// DORIME_EVT_SEND_FAILED, DORIME_EVT_TIMEOUT or dorime_abort().
// Returns DORIME_NOT_ALLOWED while another send is in progress and
// DORIME_NO_MEMORY if the buffer could not be allocated (nothing is queued).
// It allocates: do not call it from an ISR with a non ISR-safe allocator.
dorime_err_e dorime_send_data(dorime_t *control, uint16_t destAddr, const uint8_t *data, uint16_t len);

dorime_err_e dorime_abort(dorime_t *control);

// Reception input of DORIME_RX_MODE_BYTE (ISR-safe): feed the library with
// the received bytes. Returns DORIME_FAILED if the ring buffer overflowed
// (bytes were lost). Bytes received while the library is transmitting (echo)
// are discarded. Return DORIME_NOT_ALLOWED in DORIME_RX_MODE_PACKET.
dorime_err_e dorime_rx_byte(dorime_t *control, uint8_t byte);

dorime_err_e dorime_rx_bytes(dorime_t *control, const uint8_t *data, uint16_t len);

// Reception event of DORIME_RX_MODE_PACKET (ISR-safe): the reception started
// by fxns._rx is complete. Returns DORIME_NOT_ALLOWED in DORIME_RX_MODE_BYTE.
dorime_err_e dorime_rx_event(dorime_t *control);

// Transmission complete event (ISR-safe): see dorime-sp-interface.h
dorime_err_e dorime_tx_event(dorime_t *control);

// Weak routines
// User can replace this functions to build a routine
// with a better performance
uint32_t dorime_crc32(uint8_t *arr, uint32_t len);

// callbacks (weak default does nothing). Called from dorime_handler().
// For DORIME_EVT_DATA_REC the data is only valid during the callback:
// the user MUST copy it.
void dorime_cb_event(dorime_t *control, dorime_event_e event, void* params);

#endif /* DORIME_SP_H_ */
