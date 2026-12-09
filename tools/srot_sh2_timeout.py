"""Bound synchronous SH-2 reply waits in the pinned Adafruit BNO08x library."""

from pathlib import Path

Import("env")

_ORIGINAL = """    // While op not complete and not timed out.
    while ((pSh2->pOp != 0) &&
           ((pOp->timeout_us == 0) ||
            ((now_us-start_us) < pOp->timeout_us))) {"""
_BOUNDED = """    // Bound operations for which the library does not set a reply deadline.
    const uint32_t timeout_us = pOp->timeout_us ? pOp->timeout_us : 150000;
    while ((pSh2->pOp != 0) && (now_us - start_us < timeout_us)) {"""


def bound_sh2_replies(env, node):
    source = Path(node.srcnode().get_abspath())
    if not source.parent.parent.name.startswith("Adafruit BNO08x"):
        return node

    original = source.read_text(encoding="utf-8")
    if original.count(_ORIGINAL) != 1:
        raise RuntimeError("Recheck the SH-2 reply timeout patch for this library version")

    generated = Path(env.subst("$BUILD_DIR")) / "bounded-sh2" / source.name
    patched = original.replace(_ORIGINAL, _BOUNDED, 1)
    generated.parent.mkdir(parents=True, exist_ok=True)
    if not generated.exists() or generated.read_text(encoding="utf-8") != patched:
        generated.write_text(patched, encoding="utf-8")
    return env.File(str(generated))


env.AddBuildMiddleware(bound_sh2_replies, "*/sh2.c")
