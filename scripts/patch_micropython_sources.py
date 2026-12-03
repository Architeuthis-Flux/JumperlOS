#!/usr/bin/env python3
"""
Post-build patches for MicroPython embed sources.

Applied automatically by build_micropython.sh after the stock MicroPython
files are copied into micropython_embed/. These patches fix issues specific
to the Jumperless embed port that cannot be addressed through mpconfigport.h
hooks or port-level overrides.

Each patch function documents the bug it fixes, and the script verifies that
patches applied correctly.
"""

import os
import sys

def patch_pyexec_readline_reset(micropython_embed_dir):
    """
    Fix: ViperIDE requires double-press of stop button when input() is active.

    Root cause: When Python's input() builtin calls readline(), it sets the
    global readline state (rl) to point at a stack-allocated vstr. When
    KeyboardInterrupt fires (NLR jump from mp_hal_stdin_rx_chr), the C stack
    unwinds but the global rl struct retains a dangling rl.line pointer.

    In pyexec_raw_repl_process_char's reset: label, vstr_reset() cleans the
    repl vstr but does NOT call readline_init(). When ViperIDE's Ctrl+B byte
    arrives, readline_process_char() checks vstr_len(rl.line)==rl.orig_line_len
    which reads garbage from the dangling pointer, FAILS, and Ctrl+B gets
    swallowed as a cursor movement instead of being returned as a mode-switch
    control character. The friendly REPL never activates.

    Fix: Add readline_init() calls at the reset: label (after every script
    execution) and in the Ctrl+B handler (belt-and-suspenders before mode switch).

    The friendly REPL's input_restart: already calls readline_init(), which is
    why this bug only manifests in raw REPL mode (used by ViperIDE/mpremote).
    """
    pyexec_path = os.path.join(
        micropython_embed_dir, "shared", "runtime", "pyexec.c"
    )

    if not os.path.exists(pyexec_path):
        print(f"  WARNING: {pyexec_path} not found, skipping patch")
        return False

    with open(pyexec_path, "r") as f:
        content = f.read()

    patched = False

    # Patch 1: Add readline_init at the reset: label after vstr_reset
    # Stock code:
    #     vstr_reset(MP_STATE_VM(repl_line));
    #     mp_hal_stdout_tx_str(">");
    old_reset = (
        'vstr_reset(MP_STATE_VM(repl_line));\n'
        '    mp_hal_stdout_tx_str(">");'
    )
    new_reset = (
        'vstr_reset(MP_STATE_VM(repl_line));\n'
        '    // JL patch: reset readline state after script execution to clear\n'
        '    // dangling rl.line pointer left by input() interrupted via NLR\n'
        '    readline_init(MP_STATE_VM(repl_line), "");\n'
        '    mp_hal_stdout_tx_str(">");'
    )

    if old_reset in content:
        content = content.replace(old_reset, new_reset, 1)
        patched = True
        print("  Applied patch 1: readline_init at reset: label")
    elif 'readline_init(MP_STATE_VM(repl_line), "");' in content and 'JL patch' in content:
        print("  Patch 1 already applied (readline_init at reset: label)")
        patched = True
    else:
        print("  WARNING: Could not apply patch 1 (reset: label context not found)")
        print("           Upstream pyexec.c may have changed - manual review needed")

    # Patch 2: Add readline_init before pyexec_friendly_repl_process_char in Ctrl+B handler
    # Stock code:
    #         repl.paste_mode = false;
    #         pyexec_friendly_repl_process_char(CHAR_CTRL_B);
    old_ctrlb = (
        'repl.paste_mode = false;\n'
        '        pyexec_friendly_repl_process_char(CHAR_CTRL_B);'
    )
    new_ctrlb = (
        'repl.paste_mode = false;\n'
        '        // JL patch: ensure clean readline state before switching to friendly REPL\n'
        '        readline_init(MP_STATE_VM(repl_line), "");\n'
        '        pyexec_friendly_repl_process_char(CHAR_CTRL_B);'
    )

    if old_ctrlb in content:
        content = content.replace(old_ctrlb, new_ctrlb, 1)
        patched = True
        print("  Applied patch 2: readline_init in Ctrl+B handler")
    elif 'readline_init' in content and 'clean readline state before switching' in content:
        print("  Patch 2 already applied (readline_init in Ctrl+B handler)")
        patched = True
    else:
        print("  WARNING: Could not apply patch 2 (Ctrl+B handler context not found)")
        print("           Upstream pyexec.c may have changed - manual review needed")

    if patched:
        with open(pyexec_path, "w") as f:
            f.write(content)

    return patched


def patch_gc_auto_area_free(micropython_embed_dir):
    """
    Fix: MICROPY_GC_SPLIT_HEAP_AUTO frees heap areas it must not free.

    With the auto split heap on, gc_sweep_free_blocks() releases every
    non-first area it finds empty with MP_PLAT_FREE_HEAP() and unlinks it.
    Stock MicroPython assumes two things that are not true here:

    1. That every non-first area came from MP_PLAT_ALLOC_HEAP(). Ours don't:
       mp_embed_init() adds the PSRAM region with gc_add(). On a board with
       the PSRAM mod the first collection would free() a pointer into the
       PSRAM window and drop the 8 MB heap from the area list.
       MP_PLAT_HEAP_AREA_IS_AUTO(area) (mpconfigport.h) says which areas the
       GC may give back.

    2. That last_used_block == 0 means "empty". It also describes an area
       whose only live object is a one-block object in block 0, and freeing
       that area is a use-after-free. Block 0's own allocation-table entry
       settles it.

    Fix: both conditions added to the one `if`, plus a default for the macro.
    """
    gc_path = os.path.join(micropython_embed_dir, "py", "gc.c")

    if not os.path.exists(gc_path):
        print(f"  WARNING: {gc_path} not found, skipping patch")
        return False

    with open(gc_path, "r") as f:
        content = f.read()

    old_if = "        if (last_used_block == 0 && prev_area != NULL) {\n"
    new_if = (
        "        // JUMPERLESS PATCH: only areas the GC allocated itself, and only\n"
        "        // when block 0 is free too (last_used_block == 0 is also what an\n"
        "        // area with one live block-0 object looks like).\n"
        "        if (last_used_block == 0 && prev_area != NULL\n"
        "            && ATB_GET_KIND(area, 0) == AT_FREE\n"
        "            && MP_PLAT_HEAP_AREA_IS_AUTO(area)) {\n"
    )
    old_decl = "// Free unmarked heads and their tails\nstatic void gc_sweep_free_blocks(void) {\n"
    new_decl = (
        "// JUMPERLESS PATCH: which non-first areas gc_sweep_free_blocks() may hand\n"
        "// to MP_PLAT_FREE_HEAP(). Stock behaviour is \"all of them\".\n"
        "#ifndef MP_PLAT_HEAP_AREA_IS_AUTO\n"
        "#define MP_PLAT_HEAP_AREA_IS_AUTO(area) (1)\n"
        "#endif\n"
        "\n"
    ) + old_decl

    if "MP_PLAT_HEAP_AREA_IS_AUTO(area)) {" in content:
        print("  gc.c: auto-area free guard already applied")
        return True
    if old_if not in content or old_decl not in content:
        print("  WARNING: Could not apply gc.c auto-area patch (context not found)")
        print("           Upstream gc.c may have changed - manual review needed")
        return False

    content = content.replace(old_decl, new_decl, 1).replace(old_if, new_if, 1)
    with open(gc_path, "w") as f:
        f.write(content)
    print("  gc.c: auto-area free guard applied")
    return True


def patch_pyexec_after_exception_print(micropython_embed_dir):
    """
    Add: a port hook that runs right after an uncaught exception's traceback
    is printed, while output still belongs to the error text.

    MICROPY_BOARD_AFTER_PYTHON_EXEC runs too late for this: by then pyexec has
    sent the raw REPL's closing EOF, and anything printed after it breaks the
    framing every host tool waits for. Jumperless uses the hook to follow an
    uncaught MemoryError with one line saying how full the heap is and what
    clears it (jl_after_exception_print_hook, micropython_embed.c).
    """
    pyexec_path = os.path.join(micropython_embed_dir, "shared", "runtime", "pyexec.c")
    if not os.path.exists(pyexec_path):
        print(f"  WARNING: {pyexec_path} not found, skipping patch")
        return False
    with open(pyexec_path, "r") as f:
        content = f.read()
    if "MICROPY_BOARD_AFTER_EXCEPTION_PRINT" in content:
        print("  pyexec.c: after-exception-print hook already applied")
        return True
    old = (
        "        } else { // other exception\n"
        "            mp_obj_print_exception(&mp_plat_print, MP_OBJ_FROM_PTR(nlr.ret_val));\n"
    )
    new = old + (
        "            // JUMPERLESS PATCH: a line or two from the port, still inside the\n"
        "            // error text (before the raw REPL's closing EOF).\n"
        "            #ifdef MICROPY_BOARD_AFTER_EXCEPTION_PRINT\n"
        "            MICROPY_BOARD_AFTER_EXCEPTION_PRINT(nlr.ret_val);\n"
        "            #endif\n"
    )
    if old not in content:
        print("  WARNING: Could not apply pyexec.c after-exception-print patch (context not found)")
        print("           Upstream pyexec.c may have changed - manual review needed")
        return False
    with open(pyexec_path, "w") as f:
        f.write(content.replace(old, new, 1))
    print("  pyexec.c: after-exception-print hook applied")
    return True


def patch_pyexec_empty_line(micropython_embed_dir):
    """
    Fix: Enter on an empty line at the friendly prompt prints
    "SyntaxError: invalid syntax".

    The event-driven friendly REPL (the one MpRemoteService feeds from the
    MicroPython port, USBSer2) hands every finished line to the compiler,
    the empty one too, and this parser rejects empty single-input. Stock
    MicroPython only skips the empty line in the blocking REPL further down
    the same file ("else if (vstr_len(&line) == 0) continue;").

    Only the first line of a statement is skipped. In a continuation
    ("... ") an empty line still ends the block, as before.
    """
    pyexec_path = os.path.join(micropython_embed_dir, "shared", "runtime", "pyexec.c")
    if not os.path.exists(pyexec_path):
        print(f"  WARNING: {pyexec_path} not found, skipping patch")
        return False
    with open(pyexec_path, "r") as f:
        content = f.read()
    if "Enter on an empty line is just a new prompt" in content:
        print("  pyexec.c: empty-line patch already applied")
        return True
    old = (
        "        if (ret < 0) {\n"
        "            return 0;\n"
        "        }\n"
        "\n"
        "        if (!mp_repl_continue_with_input(vstr_null_terminated_str(MP_STATE_VM(repl_line)))) {\n"
        "            goto exec;\n"
        "        }\n"
    )
    new = (
        "        if (ret < 0) {\n"
        "            return 0;\n"
        "        }\n"
        "\n"
        "        // JUMPERLESS PATCH: Enter on an empty line is just a new prompt. Stock\n"
        "        // code compiles the empty line (only the blocking REPL below skips it)\n"
        "        // and the parser answers \"SyntaxError: invalid syntax\".\n"
        "        if (vstr_len(MP_STATE_VM(repl_line)) == 0) {\n"
        "            goto input_restart;\n"
        "        }\n"
        "\n"
        "        if (!mp_repl_continue_with_input(vstr_null_terminated_str(MP_STATE_VM(repl_line)))) {\n"
        "            goto exec;\n"
        "        }\n"
    )
    if content.count(old) != 1:
        print("  WARNING: Could not apply pyexec.c empty-line patch (context not found)")
        print("           Upstream pyexec.c may have changed - manual review needed")
        return False
    with open(pyexec_path, "w") as f:
        f.write(content.replace(old, new, 1))
    print("  pyexec.c: empty-line patch applied")
    return True


def main():
    if len(sys.argv) < 2:
        # Default path relative to this script
        script_dir = os.path.dirname(os.path.abspath(__file__))
        micropython_embed_dir = os.path.join(
            script_dir, "..", "lib", "micropython", "micropython_embed"
        )
    else:
        micropython_embed_dir = sys.argv[1]

    micropython_embed_dir = os.path.realpath(micropython_embed_dir)

    print(f"Applying Jumperless patches to MicroPython sources...")
    print(f"  Target: {micropython_embed_dir}")

    all_ok = True

    # Apply all patches
    if not patch_pyexec_readline_reset(micropython_embed_dir):
        all_ok = False

    if not patch_gc_auto_area_free(micropython_embed_dir):
        all_ok = False

    if not patch_pyexec_after_exception_print(micropython_embed_dir):
        all_ok = False

    if not patch_pyexec_empty_line(micropython_embed_dir):
        all_ok = False

    # Add future patches here as new functions

    if all_ok:
        print("All patches applied successfully.")
    else:
        print("WARNING: Some patches could not be applied.", file=sys.stderr)
        sys.exit(1)


if __name__ == "__main__":
    main()
