#ifndef SEARCH_NODE_INFO_H
#define SEARCH_NODE_INFO_H

#include "global_operator.h"
#include "globals.h"
#include "state_id.h"

// For documentation on classes relevant to storing and working with registered
// states see the file state_registry.h.

/*
  g and real_g are ap_float: as int, action costs with decimals were cut off, and
  A* could return plans that are not optimal. The order of the members avoids
  padding (32 bytes; with int g and real_g it was 24).
*/
struct SearchNodeInfo {
    enum NodeStatus {NEW = 0, OPEN = 1, CLOSED = 2, DEAD_END = 3};

    unsigned int status : 2;
    StateID parent_state_id;
    ap_float g;
    ap_float real_g;
    const GlobalOperator *creating_operator;

    SearchNodeInfo()
        : status(NEW), parent_state_id(StateID::no_state), g(-1), real_g(-1),
          creating_operator(0) {
    }
};

static_assert(sizeof(SearchNodeInfo) == 32, "SearchNodeInfo has padding");

#endif
