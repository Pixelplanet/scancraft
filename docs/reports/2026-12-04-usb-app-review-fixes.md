# 2026-12-04 — app-side fixes from the USB phase 3 review

Review: `2026-12-03-usb-phase3-review.md` (Medium 2, Medium 3, low "script steps do not wait").

## Changes
- **Stable discovery order** (`scancraft-driver/src/registry.rs`): `discover_all` sorts drivers
  real scanners first, the simulator (`mock`) last, then by driver id; each driver keeps its own
  order. `connect` script step takes an optional text, `connect:<text>`: first discovered device
  whose model name or transport description contains it (case-insensitive: `connect:usb`,
  `connect:simulat`). Without text it connects the selected device (now the first real scanner).
  It logs and does not say the serial. A text without a match says so and connects nothing.
  Documented in the `dev.rs` header with the other `--auto` steps.
- **`disconnect` then `quit`**: `ScanCraftApp::disconnecting` keeps the `JoinHandle`s of the stop /
  disconnect tasks (finished ones are dropped when a new one is added); `shutdown()` awaits them
  and its own stop inside the existing 3 s bound, with the existing warning on timeout.
- **Step gate**: `dev.rs::step_gate_holds` also holds while `discovering`, `connecting` or
  `preview_starting` (`ScanCraftApp::device_op_pending`). No new timeout: the flags are cleared by
  the device events, success or failure.

## Tests
`registry::discovery_order_is_stable_…`, app `connect_text_picks_…`,
`shutdown_waits_for_a_disconnect_that_is_still_running` (fake device, slow `disconnect` sets a
flag), `finished_disconnect_handles_are_dropped_…`, dev `the_step_gate_holds_while_…`.

## Left
Other review findings are untouched. A connect that hangs forever would hold the script (as a
busy job does); no timeout was added.
