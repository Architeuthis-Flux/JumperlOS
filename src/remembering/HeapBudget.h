// SPDX-License-Identifier: MIT
//
// HeapBudget - the one rule every large on-demand allocation follows.
//
// The SRAM heap is a single pool. Most of it used to be handed out for good,
// whether or not the feature that owned it was in use: a fixed MicroPython GC
// heap, 10 KB of overlay pixels, a 24 KB transfer buffer. Now the big optional
// consumers take what they need when they need it, and this file is what keeps
// them from starving each other or the firmware:
//
//   1. Boot-permanent allocations come first (FatFS, undo, menus, nets). They
//      pack at the bottom of the heap in setup() and never move, so they can't
//      leave holes.
//   2. On-demand claimants are few and big, and each comes in one size or a
//      short ladder of them: the 1.2 KB overlay slot, the 24 KB shared buffer,
//      MicroPython heap areas (the initial 32 KB, then at least as much again
//      each time it grows). A freed block is a hole the next claimant of that
//      kind fits, so the heap doesn't shred into slivers nobody can use.
//   3. Every one of them asks here first. A claim that would leave less than
//      the floor is refused, and the caller fails the way it already knows how
//      (addOverlay returns -1, MicroPython raises MemoryError, the editor says
//      so). The floor is the calibrated figure the firmware's own transient
//      needs were measured against (BoardCaps::mpCHeapReserveKb: a config save
//      aborts the board on a plain `new` below ~25 KB on the V5).
//   4. A block is given back only at a point where nothing can still be
//      reading it. Today that means MicroPython's grown areas, which go back
//      when a collection finds one empty and on a soft reset. Overlay slots
//      and the shared buffer are kept once claimed: core 1 renders overlays
//      lock-free, and the editor's rows point straight into the shared buffer
//      (zero-copy), so neither may be freed underneath its reader.
//
// Deliberately not a separate arena: a fixed partition between "the heap" and
// "the arena" is the very thing that kept RAM idle. One pool, one floor.
#ifndef HEAP_BUDGET_H
#define HEAP_BUDGET_H

#include <Arduino.h>
#include <stdlib.h>
#include "boards/board.h"

// C heap the firmware keeps for itself, whatever the optional features want.
inline size_t heapFloorBytes( ) {
    return (size_t)board::currentBoard( ).caps.mpCHeapReserveKb * 1024;
}

// How much an on-demand claimant may take right now without breaching the floor.
inline size_t heapSpareBytes( ) {
    const size_t freeNow = (size_t)rp2040.getFreeHeap( );
    const size_t floor = heapFloorBytes( );
    return freeNow > floor ? freeNow - floor : 0;
}

inline bool heapCanSpare( size_t bytes ) {
    return heapSpareBytes( ) >= bytes;
}

// malloc() behind the gate: nullptr when taking `bytes` would breach the floor
// (or when the heap has no contiguous block that size).
inline void* heapClaim( size_t bytes ) {
    return heapCanSpare( bytes ) ? malloc( bytes ) : nullptr;
}

#endif // HEAP_BUDGET_H