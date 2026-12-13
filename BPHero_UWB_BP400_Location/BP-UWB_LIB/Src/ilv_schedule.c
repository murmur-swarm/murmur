/**
 * @file    ilv_schedule.c
 * @brief   Runtime builder for the Interleaved DS-TWR slot schedule.
 */
#include <string.h>
#include "ilv_schedule.h"

static ilv_schedule_status_t ilv_schedule_check_buffers(uint8_t node_count,
                                                        const uint8_t *table,
                                                        size_t table_size,
                                                        uint8_t row_width,
                                                        const uint8_t *scratch,
                                                        size_t scratch_size)
{
    size_t required_table;
    size_t required_scratch;
    uint8_t cap;

    if (node_count < 2u || table == NULL || scratch == NULL)
        return ILV_SCHEDULE_INVALID_ARGUMENT;

    cap = (uint8_t)((node_count + 1u) / 2u);
    if (row_width < (uint8_t)(2u + cap))
        return ILV_SCHEDULE_INVALID_ARGUMENT;

    required_table = (size_t)(node_count - 1u) * row_width;
    required_scratch = (size_t)node_count * node_count;
    if (table_size < required_table || scratch_size < required_scratch)
        return ILV_SCHEDULE_INVALID_ARGUMENT;

    return ILV_SCHEDULE_OK;
}

ilv_schedule_status_t ilv_schedule_validate(uint8_t node_count,
                                            const uint8_t *table,
                                            size_t table_size,
                                            uint8_t row_width,
                                            uint8_t *scratch,
                                            size_t scratch_size)
{
    ilv_schedule_status_t status;
    uint8_t cap;
    uint16_t slot;
    uint16_t i;
    uint16_t j;

    status = ilv_schedule_check_buffers(node_count, table, table_size,
                                        row_width, scratch, scratch_size);
    if (status != ILV_SCHEDULE_OK)
        return status;

    cap = (uint8_t)((node_count + 1u) / 2u);
    memset(scratch, 0, (size_t)node_count * node_count);

    for (slot = 0u; slot < (uint16_t)(node_count - 1u); slot++)
    {
        const uint8_t *row = &table[(size_t)slot * row_width];
        uint8_t initiator = row[0];
        uint8_t count = row[1];
        uint8_t previous = 0u;

        if (initiator != (uint8_t)(slot + 1u) || count == 0u || count > cap
            || count > (uint8_t)(row_width - 2u))
            return ILV_SCHEDULE_INVALID_TABLE;

        for (i = 0u; i < count; i++)
        {
            uint8_t responder = row[2u + i];
            uint8_t low;
            uint8_t high;
            size_t pair_index;

            if (responder == 0u || responder > node_count
                || responder == initiator || responder <= previous)
                return ILV_SCHEDULE_INVALID_TABLE;

            low = (initiator < responder) ? initiator : responder;
            high = (initiator < responder) ? responder : initiator;
            pair_index = (size_t)(low - 1u) * node_count + (high - 1u);
            if (scratch[pair_index] != 0u)
                return ILV_SCHEDULE_INVALID_TABLE;

            scratch[pair_index] = 1u;
            previous = responder;
        }

        for (i = (uint16_t)(2u + count); i < row_width; i++)
        {
            if (row[i] != 0u)
                return ILV_SCHEDULE_INVALID_TABLE;
        }
    }

    for (i = 1u; i < node_count; i++)
    {
        for (j = (uint8_t)(i + 1u); j <= node_count; j++)
        {
            size_t pair_index = (size_t)(i - 1u) * node_count + (j - 1u);
            if (scratch[pair_index] == 0u)
                return ILV_SCHEDULE_INVALID_TABLE;
        }
    }

    return ILV_SCHEDULE_OK;
}

ilv_schedule_status_t ilv_schedule_build(uint8_t node_count,
                                         uint8_t *table,
                                         size_t table_size,
                                         uint8_t row_width,
                                         uint8_t *scratch,
                                         size_t scratch_size)
{
    ilv_schedule_status_t status;
    uint8_t cap;
    uint8_t n;          /* initiators 1..n; node_count is the sink */
    uint8_t reach;      /* clockwise successors each initiator polls */
    uint16_t i;
    uint16_t j;
    uint16_t s;

    status = ilv_schedule_check_buffers(node_count, table, table_size,
                                        row_width, scratch, scratch_size);
    if (status != ILV_SCHEDULE_OK)
        return status;

    cap = (uint8_t)((node_count + 1u) / 2u);
    memset(table, 0, (size_t)(node_count - 1u) * row_width);
    memset(scratch, 0, (size_t)node_count * node_count);

    /* Rotational construction of the paper's Proposition "Balanced schedule"
     * (Algorithm 1).  scratch[(i-1)*node_count + (j-1)] = 1 means "i polls j".
     *   1. Every initiator i = 1..n polls the sink (node_count).
     *   2. Initiators sit on a circle; i polls its next `reach` clockwise
     *      neighbours, reach = (n-1)/2 for odd n and n/2 - 1 for even n.
     *   3. Even n only: each of the n/2 diametrically opposite pairs is
     *      polled by its lower-addressed member.
     * Every pair is covered exactly once; out-degrees are <= ceil(N/2). */
    n = (uint8_t)(node_count - 1u);
    reach = (uint8_t)(((n & 1u) != 0u) ? ((n - 1u) / 2u) : (n / 2u - 1u));

    for (i = 1u; i <= n; i++)
    {
        scratch[(size_t)(i - 1u) * node_count + (node_count - 1u)] = 1u;

        for (s = 1u; s <= reach; s++)
        {
            j = (uint16_t)(((i - 1u + s) % n) + 1u);
            scratch[(size_t)(i - 1u) * node_count + (j - 1u)] = 1u;
        }

        if ((n & 1u) == 0u)
        {
            j = (uint16_t)(((i - 1u + n / 2u) % n) + 1u);
            if (i < j)
                scratch[(size_t)(i - 1u) * node_count + (j - 1u)] = 1u;
        }
    }

    /* Emit rows with responders in ascending address order; a responder's
     * position in its row is its response sub-slot. */
    for (i = 0u; i < (uint16_t)(node_count - 1u); i++)
    {
        uint8_t *row = &table[(size_t)i * row_width];
        uint8_t count = 0u;

        row[0] = (uint8_t)(i + 1u);
        for (j = 0u; j < node_count; j++)
        {
            if (scratch[(size_t)i * node_count + j] != 0u)
            {
                if (count >= cap)
                    return ILV_SCHEDULE_INVALID_TABLE;
                row[2u + count] = (uint8_t)(j + 1u);
                count++;
            }
        }
        row[1] = count;
    }

    return ilv_schedule_validate(node_count, table, table_size, row_width,
                                 scratch, scratch_size);
}
