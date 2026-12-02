// SPDX-License-Identifier: MIT
// Names the V5 router and RouteSafety use that the shared OG stubs
// (test/test_routing_og/stubs) do not carry. Force-included by run.sh.
#ifndef TEST_ROUTING_V5_STUBS_H
#define TEST_ROUTING_V5_STUBS_H
int infraProbePowerSource(void);
struct CurrentSenseOverlayStateStub { int virtualWireNode1 = -1, virtualWireNode2 = -1; };
extern CurrentSenseOverlayStateStub currentSenseOverlayState;
static inline bool core1FramesHeld(void) { return false; }
namespace core1req { static inline bool allIdle(void) { return true; } }
#endif
