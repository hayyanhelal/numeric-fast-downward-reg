#ifndef CEGAR_ARC_H
#define CEGAR_ARC_H

class AbstractTask;

namespace cegar {
class AbstractState;

struct Arc {
    int op_id;
    /*
      Position of the same transition in the other state's list (incoming for an
      outgoing arc and vice versa), so that arcs are removed without a search.
      Only maintained for the arcs stored in abstract states.
    */
    int partner;
    AbstractState *target;

    Arc(int op_id, AbstractState *state)
        : op_id(op_id),
          partner(-1),
          target(state) {
    }

    bool operator==(const Arc &other) {
        return op_id == other.op_id && target == other.target;
    }
};
}

#endif
