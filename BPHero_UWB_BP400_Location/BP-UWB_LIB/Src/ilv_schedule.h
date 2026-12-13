/**
 * @file    ilv_schedule.h
 * @brief   Deterministic Interleaved DS-TWR slot-schedule builder.
 *
 * @details This module is hardware-independent so the exact firmware
 *          implementation can also be compiled and exercised by host tests.
 */
#ifndef ILV_SCHEDULE_H
#define ILV_SCHEDULE_H

#include <stddef.h>
#include <stdint.h>

typedef enum
{
    ILV_SCHEDULE_OK = 0,
    ILV_SCHEDULE_INVALID_ARGUMENT,
    ILV_SCHEDULE_INVALID_TABLE
} ilv_schedule_status_t;

/**
 * @brief Build and validate the balanced schedule for @p node_count nodes.
 *
 * @param node_count   Node addresses are 1..node_count; node_count is the sink.
 * @param table        Flat row-major output table.
 * @param table_size   Available bytes at @p table.
 * @param row_width    Bytes per row: initiator, count, responders, padding.
 * @param scratch      Temporary workspace; contents are not preserved.
 * @param scratch_size Available bytes at @p scratch.
 *
 * @return ILV_SCHEDULE_OK on success, otherwise an error status.
 */
ilv_schedule_status_t ilv_schedule_build(uint8_t node_count,
                                         uint8_t *table,
                                         size_t table_size,
                                         uint8_t row_width,
                                         uint8_t *scratch,
                                         size_t scratch_size);

/**
 * @brief Validate full pair coverage, balance, ordering and zero padding.
 */
ilv_schedule_status_t ilv_schedule_validate(uint8_t node_count,
                                            const uint8_t *table,
                                            size_t table_size,
                                            uint8_t row_width,
                                            uint8_t *scratch,
                                            size_t scratch_size);

#endif /* ILV_SCHEDULE_H */
