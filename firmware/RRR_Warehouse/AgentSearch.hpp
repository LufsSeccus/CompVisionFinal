// =============================================================================
//  AgentSearch.hpp — which address to ask next when looking for the PC.
//
//  Phone hotspots give out changing addresses, so with AGENT_IP "auto" the arm asks one
//  address of its own network after the other until a micro-ROS agent answers (an iPhone
//  hotspot has 13). Addresses are plain numbers: a.b.c.d = a<<24 | b<<16 | c<<8 | d.
//  Pure math: tested on the PC.
// =============================================================================
#ifndef AGENT_SEARCH_HPP
#define AGENT_SEARCH_HPP

#include <stdint.h>

// The usable address after `current`, skipping our own and the router's. Starts over at the
// end of the network, or when `current` is not in it. 0 if there is nobody else to ask.
inline uint32_t nextAgentAddress(uint32_t current, uint32_t own, uint32_t mask, uint32_t router) {
    const uint32_t net = own & mask, last = net | ~mask;         // last = broadcast address
    if (last - net < 4) return 0;
    uint32_t a = ((current & mask) == net) ? current : net;
    for (int tries = 0; tries < 5; ++tries) {
        if (++a >= last) a = net + 1;
        if (a != own && a != router) return a;
    }
    return 0;
}

#endif  // AGENT_SEARCH_HPP
