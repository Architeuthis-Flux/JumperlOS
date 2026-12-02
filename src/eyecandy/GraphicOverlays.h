// SPDX-License-Identifier: MIT
#ifndef GRAPHIC_OVERLAYS_H
#define GRAPHIC_OVERLAYS_H

#include <Arduino.h>
#include <stdint.h>

// ============================================================================
// Breadboard Coordinate System (10x30)
// ============================================================================
//
// The breadboard is treated as a single 10-row × 30-column matrix that runs
// VISUAL TOP -> BOTTOM (verified 2026-08 for the guided-placement work; the
// old "(E, D, C, B, A)" note here was the wrong lettering guess):
//
//   Row 1  = top outer edge (A, furthest from the center gap)
//   Row 5  = gap-adjacent top row (E)
//   Row 6  = gap-adjacent bottom row (F)
//   Row 10 = bottom outer edge (J)
//   Columns 1-30 = Breadboard columns 1-30
//
// Evidence (three independent sources agree; details in the task-6 guided-
// placement report): printChar's font-bit -> pixel mapping plus text being
// readable on the bench pins pixel offset 0 as the physically UPPER hole in
// both halves (screenMap's row-1 block is exactly the offset-0 pixels); the
// wire renderer's "position 0 = outer tip" staple geometry mirrors bottom
// columns consistently with that; and Jumperless-docs 09.5 documents
// "Row 1-5: Top half (A-E) ... y=5 (Row 5/E)".
//
// ============================================================================

// Maximum overlays and size constraints.
// Graphic overlays are a breadboard-LED-matrix feature (10 rows x 30 cols of
// addressable color). The OG Jumperless has a single LED per row, so overlays
// can't render there; it keeps one slot and no-ops the renderer (see
// renderGraphicOverlays). The struct/API stay intact so the ~12 files that
// reference the overlay system still compile unchanged.
//
// Pixel storage is NOT part of this table any more. Eight slots of 300 pixels
// were 9.6 KB of static RAM on every V5, used or not; a slot's 1.2 KB buffer
// is now claimed from the heap the first time that slot is used (see
// GraphicOverlay::colors and HeapBudget.h).
#if defined(OG_JUMPERLESS)
#define MAX_GRAPHIC_OVERLAYS 1
#else
#define MAX_GRAPHIC_OVERLAYS 8
#endif
#define MAX_OVERLAY_WIDTH 30   // Max columns
#define MAX_OVERLAY_HEIGHT 10  // Max rows
#define MAX_OVERLAY_PIXELS (MAX_OVERLAY_WIDTH * MAX_OVERLAY_HEIGHT)  // 300 pixels

/**
 * @brief A single graphic overlay that can be rendered on breadboard LEDs
 * 
 * Overlays render on top of all other LED visualizations (after showNets,
 * showLEDmeasurements, showAllRowAnimations). Color 0 is treated as transparent.
 * 
 * Colors are stored in row-major order: colors[row * width + col]
 */
struct GraphicOverlay {
    char name[32];           // Overlay identifier
    int startRow;            // Starting row (1-10)
    int startCol;            // Starting column (1-30)
    int width;               // Width in columns
    int height;              // Height in rows
    // RGB colors, 0 = transparent. MAX_OVERLAY_PIXELS entries, or nullptr
    // until this slot is first used. `enabled` implies non-null: the buffer is
    // in place before `enabled` is set, and is never freed or moved afterwards
    // (renderGraphicOverlays reads it lock-free from core 1). A slot that has
    // been cleared keeps its buffer and is the first one reused.
    // ponytail: grow-only, so a board that once showed 8 overlays holds 9.6 KB
    // until reboot. If that ever matters, free cleared slots at a state load
    // under the core-1 frame hold.
    uint32_t* colors;
    bool enabled;
    
    void clear();
};

/**
 * @brief Global state for all graphic overlays
 */
struct GraphicOverlayState {
    GraphicOverlay overlays[MAX_GRAPHIC_OVERLAYS];
    int numOverlays;
    
    void clear();
    
    /**
     * @brief Add a 2D overlay
     * @param name Unique identifier for the overlay
     * @param startRow Starting row (1-10)
     * @param startCol Starting column (1-30)
     * @param width Width in columns
     * @param height Height in rows
     * @param colors Array of RGB colors in row-major order (0 = transparent)
     * @return Overlay index on success, -1 on failure
     */
    int addOverlay(const char* name, int startRow, int startCol,
                   int width, int height, const uint32_t* colors);
    
    /**
     * @brief Remove overlay by name
     * @return true if found and removed
     */
    bool removeOverlay(const char* name);
    
    /**
     * @brief Remove overlay by index
     * @return true if valid index and removed
     */
    bool removeOverlay(int index);
    
    /**
     * @brief Clear all overlays
     */
    void clearAll();
    
    /**
     * @brief Find overlay by name
     * @return Index if found, -1 otherwise
     */
    int findByName(const char* name) const;
    
    /**
     * @brief Set a single pixel in the overlay buffer
     * @param row Breadboard row (1-10)
     * @param col Column (1-30)
     * @param color RGB color (0 = transparent)
     * @param overlayName Overlay to draw into, created if it doesn't exist yet
     */
    void setPixel(int row, int col, uint32_t color,
                  const char* overlayName = "_DIRECT_PIXELS_");
    
    /**
     * @brief Shift overlay position by delta
     * @param name Overlay to move
     * @param deltaRow Rows to shift (negative = up, positive = down)
     * @param deltaCol Columns to shift (negative = left, positive = right)
     * @return true if overlay found and moved
     */
    bool shiftOverlay(const char* name, int deltaRow, int deltaCol);
    
    /**
     * @brief Place overlay at absolute position
     * @param name Overlay to move
     * @param newRow New starting row (1-10)
     * @param newCol New starting column (1-30)
     * @return true if overlay found and moved
     */
    bool placeOverlay(const char* name, int newRow, int newCol);



    
    void debugMenu(void);


};

// Global overlay state
extern GraphicOverlayState graphicOverlayState;

// Initialize the overlay system
void initGraphicOverlays();

// Render all overlays - called after showAllRowAnimations() in Core2 loop
void renderGraphicOverlays();

// YAML serialization helpers (called from States.cpp)
void serializeOverlaysToYAML(String& output, int withANSI = 0);
bool deserializeOverlaysFromYAML(const char* yamlContent, String& errorMsg);

// JSON serialization helper (called from JsonState.cpp)
void serializeOverlaysToJSON(String& output);

// Run the Snake game (breadboard LED overlay). Used as app and from overlay debug menu.
// Exit: serial 'q', or hold clickwheel.
void runSnakeGame(void);

// TODO: Future enhancements
// - Support for rails (power rail LEDs)
// - Support for nano header LEDs



#endif // GRAPHIC_OVERLAYS_H
