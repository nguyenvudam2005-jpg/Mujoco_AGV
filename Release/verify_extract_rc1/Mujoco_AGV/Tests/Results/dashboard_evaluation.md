# Evaluation — Attempt 1

## Overall Verdict: MAJOR REVISION

## Overall Assessment

The dashboard has a coherent industrial control-room direction, but control semantics and backend contracts contain safety and visibility defects that prevent approving it as an operational interface. An offline browser view and accessibility tree were inspected in Edge at approximately tablet-sized viewport; the dedicated browser automation host was unavailable and exact 1440/768/375 viewport or live ROS endpoint verification could not be completed.

## Scores

| Criterion | Score | Status | Weight | Notes |
|-----------|-------|--------|--------|-------|
| Design Quality | 2/3 | PASS | HIGH | Consistent navy panels, cyan/amber accents, map-centred layout and coherent industrial typography. |
| Originality | 2/3 | PASS | HIGH | Custom compass mark, robot map and compact telemetry specifically support the AGV task. |
| Craft | 1/3 | PASS | MEDIUM | Clear structure, focus rings and responsive breakpoints, although 10–12 px labels are dense and exact responsive widths remain untested. |
| Functionality | 0/3 | FAIL | MEDIUM | Emergency-stop requests can be delayed behind normal command requests; asynchronous backend errors are not shown, input limits conflict with backend, and result field names do not match. |

## What's Working Well

- No telemetry values are invented when disconnected; manual and start controls disable, while the connection failure is visible.
- Direction buttons have accessible labels, keyboard support, and release/cancel sends a zero command.
- Real reference/odometry/ground-truth tracks and keyboard-labelled zoom controls have a clear legend and waiting state.

## Issues Found

### Issue 1: Emergency stop waits behind ordinary HTTP requests
- **What:** `requestAction` serializes all actions, including estop, and `stopManual()` queues a zero manual command ahead of estop. One request can take up to 900 ms to time out.
- **Where:** `requestAction`, `stopManual` and the `[data-action]` handler.
- **Why it matters:** A stuck normal request delays the highest-priority safety action.
- **Suggested fix:** Send estop immediately using an independent request; keep server-side e-stop latched and reject late manual commands. Show unconfirmed/failed delivery explicitly.

### Issue 2: Backend action failures are hidden
- **What:** HTTP 202 only acknowledges enqueuing, while actual validation errors appear in `state.error`; `render()` ignores that field and `command()` displays a success message on 202.
- **Where:** `command()` and `render()`.
- **Why it matters:** The interface can claim a command was sent without showing that the system rejected it.
- **Suggested fix:** Display persistent backend error and distinguish queued from confirmed state; clear only when the backend clears the error.

### Issue 3: Manual limits and result schema conflict with backend
- **What:** Slider allows 0.4 m/s and turns scale to 0.8 rad/s; backend allows 0.15 m/s and 0.5 rad/s. UI requests `position_rmse`, `yaw_rmse`, `end_error`, `max_error`, while backend currently provides `_m`/`_rad` suffixed names.
- **Where:** Manual slider and result rendering.
- **Why it matters:** Valid-looking settings are rejected and actual results are not displayed.
- **Suggested fix:** Match displayed limits to the controller limits and accept the precise backend metric names; synchronize contract with parent.

### Issue 4: Shape defaults and metric availability
- **What:** Selecting a rectangle leaves the default length at 2 m instead of the requested 3 × 2 m; download requires `results.samples`, which backend currently does not supply.
- **Where:** Shape selector and results.
- **Why it matters:** Defaults do not match the requested scenario and CSV remains unavailable despite backend logging real data.
- **Suggested fix:** Set documented shape defaults at selection without silently overwriting user-edited settings; expose authenticated/local result download from real backend data or provide compatible sample schema.

## Priority Fixes for Next Attempt

1. Bypass the normal request queue for estop and show both backend rejection and delivery uncertainty.
2. Align manual/auto control limits, response states and result field names with the actual backend.
3. Verify shape defaults and CSV export against real data, then inspect the page at desktop, tablet and mobile sizes with the backend connected.

## Should the next attempt REFINE or PIVOT?

REFINE: the design direction is coherent. The priority is correctness and safe handling of control states; responsive and live end-to-end checks remain required.
