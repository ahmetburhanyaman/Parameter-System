# PX4 Ground-Safe Sync Dashboard - Solution Notes

This document explains the current solution in plain technical terms:

- what we assumed
- which design choices we made
- why those choices were made
- what the main pros and cons are

It reflects the current project state, not the earlier prototype.

## 1. Problem We Chose To Solve

The product goal is intentionally narrow:

1. Read a server-side PX4 reference parameter file.
2. Make the active PX4 vehicle match that reference safely.
3. Never write parameters while the vehicle is airborne.
4. Show sync activity clearly both in the web dashboard and in QGroundControl.
5. Survive PX4 version differences between the reference and the active vehicle.

This is not a general-purpose PX4 tuning tool. It is a safety-constrained sync and demo dashboard.

## 2. Core Assumptions

The current solution assumes the following:

1. PX4 SITL is available locally and reachable over MAVLink.
2. The server reference file is reachable over HTTP/HTTPS.
3. The reference file may come from an older PX4 version than the active vehicle.
4. The reference file may include many parameters that should not be trusted as runtime authority.
5. QGroundControl is a separate observer, not the control plane for sync.
6. Safety matters more than matching every parameter from the server.
7. A rejected or deferred sync is preferable to an unsafe sync.

## 3. Main Design Choices

### 3.1 Ground-only parameter writes

We chose to make the write primitive itself enforce safety.

That means `PARAM_SET` is only allowed when all of the following are true:

- PX4 is connected
- landed state is fresh
- `ON_GROUND`
- disarmed
- ground settle time has passed
- disarm settle time has passed

This was chosen instead of relying only on UI buttons or higher-level sync logic.

**Why**

- UI checks can be bypassed accidentally by future code changes.
- A low-level guard is harder to break.
- The safety rule becomes true for every sync entry point.

**Pros**

- Strong safety boundary
- Easier to reason about
- Prevents accidental airborne writes even if orchestration regresses

**Cons**

- Conservative behavior can delay sync after landing
- More blocked/deferred states must be explained to operators

### 3.2 Allowlist-first server sync policy

We chose not to let the server reference own the whole vehicle.

Instead:

- a small safe subset is allowed from the server
- large critical classes are local-owned and filtered out

Examples of local-owned groups:

- `SYS_*`
- `VT_*`
- `FW_*`
- `MC_*`
- `MPC_*`
- `EKF2_*`
- `CAL_*`
- `SENS_*`
- `BAT*`
- `RC_*`

Examples of safe operational values that may be accepted:

- RTL behavior
- selected mission behavior values
- selected geofence/nav values
- selected non-identity operational settings

**Why**

- The reference file can contain airframe identity, estimator, calibration, and hardware assumptions that do not belong to the local SITL vehicle.
- A blacklist-only approach was too fragile.
- The system must not let the server make the vehicle “think” it is a different aircraft.

**Pros**

- Much safer against bad or mismatched references
- Prevents the server from breaking the SITL vehicle identity
- Makes behavior more predictable

**Cons**

- Many reference parameters are intentionally ignored
- Operators may initially think “filtering” means something is broken
- Full parity with the server is no longer the goal

### 3.3 Version mapping before diff

We chose to normalize the reference before comparing it to the vehicle.

Pipeline:

`fetch -> parse -> version map -> runtime normalize -> safety filter -> diff -> write -> verify`

**Why**

- The reference may be from PX4 v1.13 while the active vehicle is newer.
- Without mapping, many renamed or split parameters would appear as missing or invalid.

**Pros**

- Better compatibility across PX4 versions
- Cleaner diff
- More explainable behavior in the dashboard

**Cons**

- Mapping logic adds maintenance cost
- Incorrect mappings would be dangerous if untested
- Mapped values still need safety filtering afterward

### 3.4 Explicit QGC lifecycle events

We chose to emit sync lifecycle updates as `STATUSTEXT` rather than relying only on PX4 parameter traffic.

Examples:

- `Sync started`
- `Version mapped: ...`
- `Reference scoped: ...`
- `Params updated: ...`
- `Sync deferred: airborne`
- `Sync complete`

**Why**

- Raw parameter traffic is not a clear operator notification channel.
- We wanted parity between the dashboard and QGC.

**Pros**

- Better operator visibility
- Easier demos and debugging
- Dashboard and QGC tell the same story

**Cons**

- QGC banner behavior depends on severity and QGC UX rules
- Too many events can become noisy without dedupe

### 3.5 Event dedupe

We chose to dedupe repeated QGC event messages for a short cooldown window.

**Why**

- Auto-sync and periodic polling can otherwise spam QGC and the dashboard timeline.

**Pros**

- Cleaner operator experience
- Important state changes stand out

**Cons**

- Repeated identical events may be suppressed even if an operator expected to see them again immediately

### 3.6 Stock reset as first-class recovery

We chose to make “Reset to Stock PX4 Defaults” a primary recovery path.

This action restores the stock airframe script, clears temporary SITL state, restarts PX4, and respawns the vehicle.

**Why**

- SITL state can drift after experimentation.
- A clean “known good” reset is more useful than many ad-hoc recovery steps.

**Pros**

- Reliable demo recovery
- Fast return to a known baseline
- Helps separate sync issues from sim issues

**Cons**

- It is disruptive
- It clears temporary state by design

### 3.7 Simple launcher-first operator flow

We chose to provide one main launcher:

```bash
./run.sh
```

This starts PX4 SITL, the dashboard, and QGroundControl.

**Why**

- Demo and evaluation flow should be simple.
- The system needs to be easy to run on another machine.

**Pros**

- Lower setup friction
- Better reproducibility

**Cons**

- Launcher scripts need to encode more environment assumptions

## 4. What We Intentionally Did Not Optimize For

These were conscious non-goals:

1. Full server authority over every PX4 parameter
2. Rich multi-page dashboard navigation
3. Advanced mission planning
4. Heavy frontend framework adoption
5. Supporting every possible PX4 airframe equally

The system is optimized for a specific case-study workflow, not for becoming a full flight ops suite.

## 5. Dashboard Design Choices

The current web UI is intentionally simple:

- top-heavy control surface
- fewer sections
- deeper technical detail only below the fold
- operator actions first, explanation second

We moved away from a dense, report-like page because it was harder to operate quickly and harder to present.

**Pros**

- Easier demo flow
- Lower cognitive load
- Better separation between “operate” and “inspect”

**Cons**

- Some technical information is now hidden in collapsible sections
- Power users may want denser information on one screen

## 6. Pros of the Overall Solution

The current solution has these strengths:

1. Stronger safety guarantees for parameter writes
2. Clearer operator feedback in both dashboard and QGC
3. Better behavior across PX4 version differences
4. Cleaner recovery via stock reset
5. Easier local setup with `setup.sh`, `doctor.sh`, and `run.sh`
6. Better explanation of filtering, mapping, and sync state

## 7. Cons and Known Trade-offs

The current solution also has real trade-offs:

1. The allowlist-first policy means many server parameters are intentionally ignored.
2. QGC popup behavior is partly controlled by QGC itself, not only by us.
3. VMware/Gazebo/PX4 SITL instability can still affect demos even when sync safety is correct.
4. Disabling safety filters is possible for testing, but risky by design.
5. Version-mapping logic must keep pace with future PX4 changes.

## 8. Known Limits

There are still limits outside the sync core:

### 8.1 Simulator instability is separate from sync correctness

Some VTOL behavior problems observed in SITL were caused by sim or estimator instability, not by parameter sync itself.

This is why the product now emphasizes:

- safe sync boundaries
- stock reset recovery
- clearer operator messages

instead of trying to “solve” every flight-dynamics issue in the dashboard layer.

### 8.2 QGC alert presentation is not fully ours to control

We can send `STATUSTEXT` with suitable severity, but QGC ultimately decides how prominently each message is presented.

The system therefore guarantees emission and consistency, not exact pixel-perfect QGC alert behavior in every case.

## 9. Why This Solution Is Reasonable

This solution is a good fit for the case because it prefers:

- safety over completeness
- explainability over magic
- recoverability over brittle automation
- reproducible demo flow over highly dynamic behavior

That is the right bias for a case-study product intended to be shown, tested, and reasoned about by others.

## 10. Recommended Operator Flow

For the current product, the recommended workflow is:

1. Start the system with `./run.sh`
2. Verify PX4 and QGC are connected
3. Keep sync paused until the vehicle is in a known good ground state
4. Run `Sync Now` or enable auto-sync
5. Observe QGC and dashboard events
6. If the sim becomes messy, use `Reset to Stock PX4 Defaults`

This keeps the product behavior understandable and repeatable.
