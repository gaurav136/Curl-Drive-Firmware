/*
 * fdcan_comm.hpp
 *
 *  Created on: Dec 9, 2025
 *      Author: dark
 */

#ifndef FD_CAN_FDCAN_COMM_HPP_
#define FD_CAN_FDCAN_COMM_HPP_


/*
 *
 * FDCAN communication library for STM32G4
 * Simple single-initialization interface - init once, transmit/receive ready
 *
 */


#include <cstdint>
#include <cstring>
#include "fdcan.h"
#include "stm32g4xx_hal_def.h"
#include "stm32g4xx_hal_fdcan.h"

/* FDCAN Configuration Constants */
#define FDCAN_MAX_PAYLOAD_SIZE    64U

/* DLC extraction: HAL provides the DLC code in rx_header.DataLength (0..15).
 * Use `dlcToBytes((uint8_t)rx_header.DataLength)` to convert to actual byte count.
 */

/* FDCAN Callback Types */
typedef void (*FDCANRxCallback)(uint32_t id, uint8_t* data, uint32_t length);
typedef void (*FDCANErrorCallback)(uint32_t error_flags);

/* FDCAN Error Status Flags (decoded from PSR) */
#define FDCAN_ERR_WARNING       (1U << 0U)   /* Error warning state */
#define FDCAN_ERR_PASSIVE       (1U << 1U)   /* Error passive state */
#define FDCAN_BUS_OFF           (1U << 2U)   /* Bus-off state - requires restart */

/**
 * @class FDCANCommunication
 * @brief FDCAN communication library for STM32G4
 *
 * Simple single-call initialization:
 *   g_fdcan_comm.init(0, 0x100, 0x1FF, FDCAN_FILTER_RANGE, &my_rx_callback, &my_error_callback);
 *   // Now ready to transmit/receive
 *
 * Features:
 * - Single initialization call configures everything
 * - RX/error callbacks with ISR-safe processing
 * - Error monitoring (warning, passive, bus-off, overflows)
 * - Automatic bus-off recovery
 * - CAN-FD support with proper DLC handling
 */
class FDCANCommunication {
public:
    FDCANCommunication();

    /**
     * @brief Initialize FDCAN - CALL THIS ONCE at startup
     *
     * Configures filter, global filter, callbacks, and enables interrupts.
     * After this call, device is ready to transmit and receive.
     *
     * @param filter_index Filter index to use (0-127)
     * @param id1 First filter ID or min ID (for RANGE filter)
     * @param id2 Second filter ID or max ID (for RANGE filter)
     * @param filter_type Filter type:
     *                   - FDCAN_FILTER_DUAL: Accept id1 or id2
     *                   - FDCAN_FILTER_MASK: Accept (ID & id2) == id1
     *                   - FDCAN_FILTER_RANGE: Accept id1 <= ID <= id2
     * @param rx_cb RX callback (called when message received)
     * @param error_cb Error callback (called on error/status change)
     * @return true if successful, false on error
     */
    bool init(uint8_t filter_index, uint32_t id1, uint32_t id2,
              uint32_t filter_type, FDCANRxCallback rx_cb, FDCANErrorCallback error_cb);

    /**
     * @brief Deinitialize FDCAN peripheral
     * @return true if successful
     */
    bool deinit(void);

    /**
     * @brief Transmit FDCAN message (non-blocking)
     * @param id CAN message ID (11-bit standard: 0x000-0x7FF)
     * @param data Data buffer pointer
     * @param length Data length (0-64 bytes, auto-capped)
     * @param use_fd Enable CAN-FD frame format (default: true)
     * @return true if transmission queued successfully
     */
    bool transmit(uint32_t id, const uint8_t* data, uint32_t length, bool use_fd = true);

    /**
     * @brief Receive FDCAN message (non-blocking from RX FIFO0)
     *
     * Can be called from RX callback or polled manually.
     * Returns false if FIFO empty (normal condition).
     *
     * @param id Pointer to store received CAN ID
     * @param data Pointer to buffer for data (should be 64 bytes minimum)
     * @param length Pointer to store data length (in bytes)
     * @return true if message received, false if FIFO empty
     */
    bool receive(uint32_t* id, uint8_t* data, uint32_t* length);

    /**
     * @brief Get current error status (decoded flags)
     *
     * Reads PSR register and decodes to human-readable flags.
     *
     * @return Bitmask: FDCAN_ERR_WARNING | FDCAN_ERR_PASSIVE | FDCAN_BUS_OFF | ...
     */
    uint32_t getErrorStatus(void);

    /**
     * @brief Clear error status flags in PSR register
     */
    void clearErrorStatus(void);

    /**
     * @brief Check if in bus-off state (requires restart)
     * @return true if bus-off, false otherwise
     */
    bool isBusOff(void) const;

    /**
     * @brief Recover from bus-off condition
     *
     * Stops FDCAN, waits for recovery, then restarts.
     * Only needed if bus-off condition detected.
     *
     * @return true if recovery successful
     */
    bool recoverFromBusOff(void);

    /**
     * @brief Process RX FIFO (called from HAL callback internally)
     */
    void processRxFifo(void);

    /**
     * @brief Process error (called from HAL callback internally)
     */
    void processError(void);

    /**
     * @brief Convert byte count to DLC value
     * @param size Number of bytes (0-64)
     * @return DLC code value (0-15 or FDCAN_DLC_BYTES_*)
     */
    static uint32_t bytesToDlc(uint8_t size);

    /**
     * @brief Convert DLC value to actual byte count
     * @param dlc DLC code (0-15)
     * @return Number of bytes (0-64), or 0 if invalid
     */
    static uint32_t dlcToBytes(uint8_t dlc);

    /**
     * @brief Decode PSR register to human-readable error flags
     * @param psr Protocol Status Register value
     * @return Decoded flags: FDCAN_ERR_WARNING | FDCAN_ERR_PASSIVE | ...
     */
    static uint32_t decodeErrorStatus(uint32_t psr);

private:
    FDCAN_HandleTypeDef* hfdcan;
    FDCANRxCallback rx_callback;
    FDCANErrorCallback error_callback;
    uint32_t last_error_status;
    bool is_initialized;
    bool is_bus_off;
};

/* Global instance for interrupt handler access */
extern FDCANCommunication g_fdcan_comm;



#endif /* FD_CAN_FDCAN_COMM_HPP_ */
