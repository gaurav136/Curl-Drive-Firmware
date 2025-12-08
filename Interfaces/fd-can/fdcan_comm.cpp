/*
 * fdcan_comm.cpp
 *
 * FDCAN communication library implementation for STM32G4
 * Error monitoring, bus-off recovery, simple initialization
 *
 * Created on: Dec 9, 2025
 * Author: dark
 */

#include "fdcan_comm.hpp"

/* Global instance for interrupt handler */
FDCANCommunication g_fdcan_comm;

/* ============================================================================
 * Constructor
 * ============================================================================ */

FDCANCommunication::FDCANCommunication()
    : hfdcan(&hfdcan2),
      rx_callback(nullptr),
      error_callback(nullptr),
      last_error_status(0U),
      is_initialized(false),
      is_bus_off(false)
{
}

/* ============================================================================
 * Initialization (Single-call - configures everything)
 * ============================================================================ */

bool FDCANCommunication::init(uint8_t filter_index, uint32_t id1, uint32_t id2,
                               uint32_t filter_type, FDCANRxCallback rx_cb, FDCANErrorCallback error_cb)
{
    FDCAN_FilterTypeDef filter_config = {0};

    /* Validate inputs */
    if (filter_index > 127U || rx_cb == nullptr || error_cb == nullptr) {
        return false;
    }

    /* Store callbacks */
    rx_callback = rx_cb;
    error_callback = error_cb;

    /* === Configure RX Filter === */
    filter_config.IdType = FDCAN_STANDARD_ID;
    filter_config.FilterIndex = filter_index;
    filter_config.FilterType = filter_type;  /* DUAL, MASK, or RANGE */
    filter_config.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    filter_config.FilterID1 = id1;
    filter_config.FilterID2 = id2;

    if (HAL_FDCAN_ConfigFilter(hfdcan, &filter_config) != HAL_OK) {
        return false;
    }

    /* === Configure Global Filter === */
    /* Reject non-matching standard/extended IDs, filter remote frames */
    if (HAL_FDCAN_ConfigGlobalFilter(hfdcan,
                                      FDCAN_REJECT,
                                      FDCAN_REJECT,
                                      FDCAN_FILTER_REMOTE,
                                      FDCAN_FILTER_REMOTE) != HAL_OK) {
        return false;
    }

    /* === Enable Interrupts === */
    if (HAL_FDCAN_ActivateNotification(hfdcan,
                                       FDCAN_IT_RX_FIFO0_NEW_MESSAGE,
                                       0U) != HAL_OK) {
        return false;
    }

    /* === Start FDCAN === */
    if (HAL_FDCAN_Start(hfdcan) != HAL_OK) {
        return false;
    }

    is_initialized = true;
    is_bus_off = false;

    return true;
}

/* ============================================================================
 * Deinitialization
 * ============================================================================ */

bool FDCANCommunication::deinit(void)
{
    if (!is_initialized) {
        return false;
    }

    /* Deactivate notifications */
    if (HAL_FDCAN_DeactivateNotification(hfdcan,
                                         FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != HAL_OK) {
        return false;
    }

    /* Stop FDCAN */
    if (HAL_FDCAN_Stop(hfdcan) != HAL_OK) {
        return false;
    }

    is_initialized = false;
    return true;
}

/* ============================================================================
 * Transmission
 * ============================================================================ */

bool FDCANCommunication::transmit(uint32_t id, const uint8_t* data,
                                   uint32_t length, bool use_fd)
{
    FDCAN_TxHeaderTypeDef tx_header = {0};

    if (!is_initialized || data == nullptr) {
        return false;
    }

    /* Cap length at max payload */
    if (length > FDCAN_MAX_PAYLOAD_SIZE) {
        length = FDCAN_MAX_PAYLOAD_SIZE;
    }

    /* Configure TX header */
    tx_header.Identifier = id & 0x7FFU;  /* Standard ID (11-bit) */
    tx_header.IdType = FDCAN_STANDARD_ID;
    tx_header.TxFrameType = FDCAN_DATA_FRAME;
    tx_header.DataLength = bytesToDlc(length);  /* DLC encoding - HAL performs <<16 internally */
    tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx_header.BitRateSwitch = use_fd ? FDCAN_BRS_ON : FDCAN_BRS_OFF;
    tx_header.FDFormat = use_fd ? FDCAN_FD_CAN : FDCAN_CLASSIC_CAN;
    tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    tx_header.MessageMarker = 0U;

    /* Add message to TX FIFO */
    if (HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &tx_header, (uint8_t*)data) != HAL_OK) {
        return false;
    }

    return true;
}

/* ============================================================================
 * Reception
 * ============================================================================ */

bool FDCANCommunication::receive(uint32_t* id, uint8_t* data, uint32_t* length)
{
    if (id == nullptr || data == nullptr || length == nullptr) {
        return false;
    }

    FDCAN_RxHeaderTypeDef rx_header = {0};
    uint8_t rx_data[FDCAN_MAX_PAYLOAD_SIZE] = {0};

    /* Get message from RX FIFO0 */
    if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &rx_header, rx_data) != HAL_OK) {
        return false;
    }

    /* Extract and decode message
     * Note: HAL fills rx_header.DataLength with the DLC code (0-15),
     * not the raw byte count. Convert DLC -> bytes with dlcToBytes().
     */
    *id = rx_header.Identifier;
    *length = dlcToBytes((uint8_t)rx_header.DataLength);

    if (*length > FDCAN_MAX_PAYLOAD_SIZE) {
        *length = FDCAN_MAX_PAYLOAD_SIZE;
    }

    std::memcpy(data, rx_data, *length);
    return true;
}

/* ============================================================================
 * Error Monitoring and Recovery
 * ============================================================================ */

uint32_t FDCANCommunication::getErrorStatus(void)
{
    uint32_t psr = hfdcan->Instance->PSR;
    last_error_status = decodeErrorStatus(psr);
    return last_error_status;
}

void FDCANCommunication::clearErrorStatus(void)
{
    /* Clear error flags in PSR register */
    hfdcan->Instance->PSR &= ~(FDCAN_PSR_EP | FDCAN_PSR_EW | FDCAN_PSR_BO);
}

bool FDCANCommunication::isBusOff(void) const
{
    return is_bus_off || ((hfdcan->Instance->PSR & FDCAN_PSR_BO) != 0U);
}

bool FDCANCommunication::recoverFromBusOff(void)
{
    if (!is_bus_off && (hfdcan->Instance->PSR & FDCAN_PSR_BO) == 0U) {
        return true;  /* Not in bus-off */
    }

    /* Stop FDCAN */
    if (HAL_FDCAN_Stop(hfdcan) != HAL_OK) {
        return false;
    }

    /* Wait for bus recovery (typically a few milliseconds) */
    volatile uint32_t wait_count = 0U;
    while ((hfdcan->Instance->PSR & FDCAN_PSR_BO) != 0U && wait_count < 1000000U) {
        wait_count++;
    }

    /* Restart FDCAN */
    if (HAL_FDCAN_Start(hfdcan) != HAL_OK) {
        return false;
    }

    is_bus_off = false;
    return true;
}

/* ============================================================================
 * Helper Functions
 * ============================================================================ */

uint32_t FDCANCommunication::bytesToDlc(uint8_t size)
{
    /* Convert byte count to DLC value */
    return (size <= 8U) ? size :
           (size <= 12U) ? FDCAN_DLC_BYTES_12 :
           (size <= 16U) ? FDCAN_DLC_BYTES_16 :
           (size <= 20U) ? FDCAN_DLC_BYTES_20 :
           (size <= 24U) ? FDCAN_DLC_BYTES_24 :
           (size <= 32U) ? FDCAN_DLC_BYTES_32 :
           (size <= 48U) ? FDCAN_DLC_BYTES_48 :
           FDCAN_DLC_BYTES_64;
}

uint32_t FDCANCommunication::dlcToBytes(uint8_t dlc)
{
    /* Lookup table for DLC to bytes conversion (CAN-FD spec) */
    static const uint32_t DLC_BYTES_TABLE[16U] = {
        0U,  1U,  2U,  3U,   4U,   5U,   6U,   7U,
        8U,  12U, 16U, 20U,  24U,  32U,  48U,  64U
    };

    if (dlc >= 16U) {
        return 0U;
    }

    return DLC_BYTES_TABLE[dlc];
}

uint32_t FDCANCommunication::decodeErrorStatus(uint32_t psr)
{
    uint32_t error_flags = 0U;

    /* Check Error Warning (EW) flag */
    if ((psr & FDCAN_PSR_EW) != 0U) {
        error_flags |= FDCAN_ERR_WARNING;
    }

    /* Check Error Passive (EP) flag */
    if ((psr & FDCAN_PSR_EP) != 0U) {
        error_flags |= FDCAN_ERR_PASSIVE;
    }

    /* Check Bus-Off (BO) flag */
    if ((psr & FDCAN_PSR_BO) != 0U) {
        error_flags |= FDCAN_BUS_OFF;
    }

    return error_flags;
}

/* ============================================================================
 * Interrupt Processing
 * ============================================================================ */

void FDCANCommunication::processRxFifo(void)
{
    uint32_t id = 0U;
    uint8_t data[FDCAN_MAX_PAYLOAD_SIZE] = {0};
    uint32_t length = 0U;

    /* Process all available messages in RX FIFO0 */
    while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) != 0U) {
        /* Clear data buffer */
        std::memset(data, 0, sizeof(data));

        /* Receive message from FIFO */
        if (!receive(&id, data, &length)) {
            /* Error getting message - get error status and invoke callback */
            last_error_status = getErrorStatus();
            if (error_callback != nullptr) {
                error_callback(last_error_status);
            }
            return;
        }

        /* Invoke user callback with received data */
        if (rx_callback != nullptr) {
            rx_callback(id, data, length);
        }
    }
}

void FDCANCommunication::processError(void)
{
    uint32_t error_flags = getErrorStatus();

    /* Check for bus-off condition */
    if ((error_flags & FDCAN_BUS_OFF) != 0U) {
        is_bus_off = true;
    }

    /* Invoke error callback */
    if (error_callback != nullptr) {
        error_callback(error_flags);
    }

    clearErrorStatus();
}

/* ============================================================================
 * HAL Callback Implementations
 * ============================================================================ */

/**
 * @brief RX FIFO0 callback - called by HAL_FDCAN_IRQHandler
 * Processes all messages in the RX FIFO0 when new message interrupt occurs
 */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != 0U) {
        g_fdcan_comm.processRxFifo();
    }
}

/**
 * @brief Error status callback - called by HAL_FDCAN_IRQHandler
 * Handles FDCAN error conditions (warning, passive, bus-off, overflows, etc.)
 */
void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *hfdcan)
{
    g_fdcan_comm.processError();
}

