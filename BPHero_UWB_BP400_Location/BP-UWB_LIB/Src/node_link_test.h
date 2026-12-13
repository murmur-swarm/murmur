/**
 * @file    node_link_test.h
 * @brief   Boot-time mesh link test — Poll/Ack ping to each peer.
 * @details Runs once during node start-up before the test framework takes
 *          over.  Each node sends a Poll to every peer and waits for an
 *          Ack with retry/back-off semantics; results print locally and,
 *          on non-leader nodes, are forwarded to the leader inside an 'L'
 *          frame so the user sees a single combined log.
 *
 *          The 'L' frame layout is:
 *              [0]='L'  [1]=src_addr  [2]=count
 *              [3..]=triplets of (peer_addr, ok, rtt_ms)
 */

#ifndef NODE_LINK_TEST_H
#define NODE_LINK_TEST_H

#include <stdint.h>

/**
 * @brief  Run the boot-time link test on this node.
 * @details Staggers nodes by SHORT_ADDR so they test sequentially; mutes
 *          the DW1000 ISR while polling SYS_STATUS for each Ack so the
 *          radio stays in a known state.  Restores ISR-driven RX before
 *          returning.  Blocks until every peer has been queried.
 */
void node_link_test_run(void);

/**
 * @brief  Print 'L' frame contents — called by the leader on each RX.
 * @param  data      Pointer to messageData of the received 'L' frame.
 * @param  data_len  Bytes available in messageData (frame_len minus MAC+FCS).
 */
void node_link_test_print_remote(const uint8_t *data, uint16_t data_len);

#endif /* NODE_LINK_TEST_H */
