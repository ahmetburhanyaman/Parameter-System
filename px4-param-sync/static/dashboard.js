let currentState = null;
let selectedSafetyGroups = new Set();
let safetySelectionHydrated = false;
let lastSafetyGroupLabels = [];

const SAFETY_GROUP_STORAGE_KEY = "px4-safety-groups-v1";
const DEFAULT_SAFETY_GROUPS = [
    "Airframe identity",
    "Estimator",
    "Calibration / sensors",
];
const RECOMMENDED_SAFETY_GROUPS = [
    "Battery / RC / hardware",
    "Arming policy",
    "VTOL / FW / MC tuning",
];

function byId(id) {
    return document.getElementById(id);
}

function setText(id, value) {
    const el = byId(id);
    if (el) {
        el.textContent = value;
    }
}

function setHtml(id, value) {
    const el = byId(id);
    if (el) {
        el.innerHTML = value;
    }
}

function setDisabled(id, value) {
    const el = byId(id);
    if (el) {
        el.disabled = value;
    }
}

function escapeHtml(value) {
    return String(value ?? "")
        .replaceAll("&", "&amp;")
        .replaceAll("<", "&lt;")
        .replaceAll(">", "&gt;")
        .replaceAll('"', "&quot;")
        .replaceAll("'", "&#39;");
}

function formatNumber(value, unit = "") {
    if (!Number.isFinite(Number(value))) {
        return "--";
    }
    return `${Number(value).toFixed(1)}${unit}`;
}

function formatTimestamp(value) {
    if (!value) {
        return "--";
    }
    const date = new Date(value * 1000);
    return date.toLocaleTimeString([], { hour: "2-digit", minute: "2-digit", second: "2-digit" });
}

function phaseTitle(phase) {
    return {
        idle: "Idle",
        syncing: "Syncing",
        rebooting: "Resetting PX4",
        checking: "Running prearm checks",
        ready: "Ready",
        arming: "Arming",
        taking_off: "Taking off",
        landing: "Landing",
        error: "Blocked",
    }[phase] || "Idle";
}

function phaseNote(state) {
    if (!state.px4_connected) return "Waiting for PX4 heartbeat.";
    if (state.flight_blockers?.length) return state.flight_blockers[0];
    if (state.reconnect_pending) return "PX4 is reconnecting.";
    if (state.sync_in_progress) return "Ground-safe sync is running.";
    if (state.deferred) return "Changes are deferred until the vehicle lands.";
    if (state.reboot_required) return "Restart PX4 to apply reboot-required params.";
    if (state.flight_ready) return "Ground-safe checks passed.";
    return state.sync_status_text || "PX4 is connected and waiting for your next action.";
}

function systemBannerTitle(state) {
    if (!state.px4_connected) return "Waiting for PX4";
    if (state.reconnect_pending) return "Refreshing PX4 after a reset";
    if (state.flight_action_phase === "syncing") return "Applying a ground-safe sync";
    if (state.deferred) return "Airborne changes are deferred";
    if (state.flight_action_phase === "landing") return "Landing in progress";
    if (state.flight_action_phase === "taking_off") return "Takeoff in progress";
    if (state.reboot_required) return "Reboot required before the next sync";
    if (state.flight_ready) return "Ground-safe and ready";
    return "Connected and under operator control";
}

function systemBannerText(state) {
    if (!state.px4_connected) {
        return "Connect PX4 to populate the dashboard.";
    }
    if (state.deferred) {
        return "Reference changed in flight. No PARAM_SET calls are sent until PX4 is back on the ground and disarmed.";
    }
    if (state.reconnect_pending) {
        return "PX4 has reconnected and the parameter cache is refreshing in the background.";
    }
    if (state.reboot_required) {
        return "A safe sync succeeded, but PX4 still needs a restart for reboot-required params.";
    }
    return phaseNote(state);
}

function vehicleTitle(state) {
    if (!state.px4_connected) return "Disconnected";
    if (state.armed) return "Armed";
    return state.landed_state_text || "Connected";
}

function vehicleNote(state) {
    if (!state.px4_connected) return "PX4 has not connected yet.";
    return `${state.mode_text || "UNKNOWN"} • ${state.reference_reachable ? "Reference reachable" : "Reference offline"}`;
}

function setStatusBadge(element, text, ok) {
    if (!element) return;
    element.textContent = text;
    element.className = `mini-badge ${ok ? "ok" : "warn"}`;
}

function renderListPanel(containerId, items, emptyText) {
    const el = byId(containerId);
    if (!el) return;
    if (!items || items.length === 0) {
        el.innerHTML = `<div class="empty-state">${escapeHtml(emptyText)}</div>`;
        return;
    }
    el.innerHTML = `<ul>${items.map((item) => `<li>${escapeHtml(item)}</li>`).join("")}</ul>`;
}

function renderTableRows(bodyId, rows, formatter, emptyText, colspan) {
    const body = byId(bodyId);
    if (!body) return;
    if (!rows || rows.length === 0) {
        body.innerHTML = `<tr><td colspan="${colspan}" class="table-empty">${escapeHtml(emptyText)}</td></tr>`;
        return;
    }
    body.innerHTML = rows.map(formatter).join("");
}

function renderLocalOwnedCloud(items) {
    const el = byId("local-owned-cloud");
    if (!el) return;
    if (!items || items.length === 0) {
        el.innerHTML = `<span class="chip">No local-owned params reported</span>`;
        return;
    }
    el.innerHTML = items.map((item) => `<span class="chip">${escapeHtml(item)}</span>`).join("");
}

function isDefaultSafetyGroup(label) {
    return DEFAULT_SAFETY_GROUPS.includes(label);
}

function isRecommendedSafetyGroup(label) {
    return RECOMMENDED_SAFETY_GROUPS.includes(label);
}

function persistSafetyGroups() {
    try {
        localStorage.setItem(SAFETY_GROUP_STORAGE_KEY, JSON.stringify(activeSafetyGroups()));
    } catch (error) {
        console.warn("Unable to persist safety group selection", error);
    }
}

function loadStoredSafetyGroups() {
    try {
        const raw = localStorage.getItem(SAFETY_GROUP_STORAGE_KEY);
        if (!raw) return null;
        const parsed = JSON.parse(raw);
        return Array.isArray(parsed) ? parsed : null;
    } catch (error) {
        console.warn("Unable to load safety group selection", error);
        return null;
    }
}

function setDefaultSafetyGroups(availableLabels) {
    const preferred = DEFAULT_SAFETY_GROUPS.filter((label) => availableLabels.includes(label));
    selectedSafetyGroups = new Set(preferred.length ? preferred : availableLabels.slice(0, 3));
}

function updateSafetySelectionNote(message) {
    const el = byId("safety-selection-note");
    if (el) {
        el.textContent = message;
    }
}

function activeSafetyGroups() {
    return Array.from(selectedSafetyGroups);
}

function filteredViolationsForSelection(state) {
    const violations = (state?.safety_violations || []).filter((item) => item.action === "filtered");
    if (!violations.length || selectedSafetyGroups.size === 0) {
        return violations;
    }
    return violations.filter((item) => selectedSafetyGroups.has(item.group || "Other safety rules"));
}

function renderSafetyGroupControls(groups) {
    const el = byId("filter-group-controls");
    if (!el) return;
    if (!currentState?.safety_filters_enabled) {
        selectedSafetyGroups = new Set();
        safetySelectionHydrated = false;
        lastSafetyGroupLabels = [];
        updateSafetySelectionNote("Safety filters are disabled. Future syncs will use the full mapped server reference.");
        el.innerHTML = `<span class="chip">Safety filters are disabled</span>`;
        return;
    }

    if (!groups || groups.length === 0) {
        selectedSafetyGroups = new Set();
        safetySelectionHydrated = false;
        lastSafetyGroupLabels = [];
        updateSafetySelectionNote("Default focus keeps this area compact. Recommended groups are highlighted separately.");
        el.innerHTML = `<span class="chip">No groups yet</span>`;
        return;
    }

    const availableLabels = groups.map((group) => group.label);
    const available = new Set(availableLabels);

    if (!safetySelectionHydrated) {
        const stored = loadStoredSafetyGroups();
        const storedValid = (stored || []).filter((label) => available.has(label));
        if (storedValid.length) {
            selectedSafetyGroups = new Set(storedValid);
            updateSafetySelectionNote(`Showing your saved safety view (${storedValid.length} groups).`);
        } else {
            setDefaultSafetyGroups(availableLabels);
            updateSafetySelectionNote(`Showing ${activeSafetyGroups().length} default groups. Recommended groups are marked in green.`);
        }
        safetySelectionHydrated = true;
    } else {
        selectedSafetyGroups = new Set(activeSafetyGroups().filter((group) => available.has(group)));
        if (selectedSafetyGroups.size === 0) {
            setDefaultSafetyGroups(availableLabels);
        }
    }

    if (
        lastSafetyGroupLabels.length !== availableLabels.length ||
        lastSafetyGroupLabels.some((label, index) => label !== availableLabels[index])
    ) {
        lastSafetyGroupLabels = [...availableLabels];
    }

    const allSelected = selectedSafetyGroups.size === availableLabels.length;
    const chips = [
        `<button class="chip filter-chip ${allSelected ? "active" : ""}" data-group="__all">All groups</button>`,
        ...groups.map((group) => {
            const active = selectedSafetyGroups.has(group.label);
            const tierClass = isDefaultSafetyGroup(group.label)
                ? "preset-default"
                : (isRecommendedSafetyGroup(group.label) ? "preset-recommended" : "");
            const tierTag = isDefaultSafetyGroup(group.label)
                ? `<em class="chip-tag chip-tag-default">Default</em>`
                : (isRecommendedSafetyGroup(group.label) ? `<em class="chip-tag chip-tag-recommended">Recommended</em>` : "");
            return `<button class="chip filter-chip ${active ? "active" : ""} ${tierClass}" data-group="${escapeHtml(group.label)}">${escapeHtml(group.label)} <span>${group.count}</span>${tierTag}</button>`;
        }),
    ];
    el.innerHTML = chips.join("");
    el.querySelectorAll(".filter-chip").forEach((button) => {
        button.addEventListener("click", () => {
            const label = button.dataset.group;
            if (label === "__all") {
                selectedSafetyGroups = new Set(availableLabels);
            } else if (selectedSafetyGroups.has(label)) {
                selectedSafetyGroups.delete(label);
            } else {
                selectedSafetyGroups.add(label);
            }
            if (selectedSafetyGroups.size === 0) {
                setDefaultSafetyGroups(availableLabels);
            }
            updateSafetySelectionNote(`Showing ${activeSafetyGroups().length} selected groups. Save to keep this view.`);
            if (currentState) {
                renderSafetyExplorer(currentState);
            }
        });
    });
}

function renderFilteredGroups(groups, visibleViolations) {
    const grid = byId("filtered-groups-grid");
    if (!grid) return;
    if (!groups || groups.length === 0) {
        grid.innerHTML = `<div class="empty-state">No filtered server parameters yet.</div>`;
        return;
    }

    const selected = activeSafetyGroups();
    const visibleSet = new Set((visibleViolations || []).map((item) => item.group));
    const visibleGroups = selected.length
        ? groups.filter((group) => visibleSet.has(group.label))
        : groups;

    if (visibleGroups.length === 0) {
        grid.innerHTML = `<div class="empty-state">No filtered parameters match the selected safety groups.</div>`;
        return;
    }

    grid.innerHTML = visibleGroups.map((group) => `
        <article class="group-card">
            <header>
                <div>
                    <h4>${escapeHtml(group.label)}</h4>
                    <div class="card-tags">
                        ${isDefaultSafetyGroup(group.label) ? `<span class="chip-tag chip-tag-default">Default</span>` : ""}
                        ${isRecommendedSafetyGroup(group.label) ? `<span class="chip-tag chip-tag-recommended">Recommended</span>` : ""}
                    </div>
                </div>
                <strong>${group.count}</strong>
            </header>
            <p>${escapeHtml((group.reasons || [])[0] || "Filtered by the server safety policy.")}</p>
            <div class="example-row">${(group.examples || []).map((item) => `<span class="micro-chip">${escapeHtml(item)}</span>`).join("")}</div>
        </article>
    `).join("");
}

function renderSafetyExplorer(state) {
    const groups = state.source_filtered_groups || [];
    renderSafetyGroupControls(groups);
    if (!state.safety_filters_enabled) {
        document.getElementById("filtered-groups-grid").innerHTML = `<div class="empty-state">Safety filters are disabled.</div>`;
        renderListPanel("filtered-box", [], "Safety filters are disabled.");
        return;
    }
    const visibleViolations = filteredViolationsForSelection(state);
    const visibleNames = visibleViolations.map((item) => `${item.name} — ${item.reason}`);
    renderFilteredGroups(groups, visibleViolations);
    renderListPanel("filtered-box", visibleNames, "No filtered server parameters.");
}

function renderTimeline(events) {
    const el = byId("event-timeline");
    if (!el) return;
    if (!events || events.length === 0) {
        el.innerHTML = `<div class="empty-state">No sync events yet.</div>`;
        return;
    }
    el.innerHTML = events.map((event) => `
        <article class="timeline-item">
            <div class="timeline-topline">
                <strong>${escapeHtml(event.title)}</strong>
                <span>${escapeHtml(formatTimestamp(event.timestamp))}</span>
            </div>
            <p>${escapeHtml(event.short_text)}</p>
            ${event.detail ? `<p>${escapeHtml(event.detail)}</p>` : ""}
            <div class="timeline-meta">
                <span class="event-pill level-${escapeHtml(event.level)}">${escapeHtml(event.level)}</span>
                <span class="event-pill ${event.qgc_sent ? "qgc-sent" : "qgc-deduped"}">${event.qgc_sent ? "Sent to QGC" : "Deduped"}</span>
            </div>
        </article>
    `).join("");
}

function renderDedupeState(entries) {
    const el = byId("dedupe-list");
    if (!el) return;
    if (!entries || entries.length === 0) {
        el.innerHTML = `<div class="empty-state">No dedupe entries yet.</div>`;
        return;
    }
    el.innerHTML = entries.map((entry) => `
        <article class="timeline-item">
            <div class="timeline-topline">
                <strong>${escapeHtml(entry.short_text)}</strong>
                <span>${escapeHtml(`${entry.age_s}s ago`)}</span>
            </div>
            ${entry.detail ? `<p>${escapeHtml(entry.detail)}</p>` : ""}
            <div class="timeline-meta">
                <span class="event-pill qgc-deduped">${escapeHtml(entry.key)}</span>
            </div>
        </article>
    `).join("");
}

function updateButtons(state) {
    const onGround = state.landed_state === 1;
    const busy = state.sync_in_progress || state.reconnect_pending || ["rebooting", "checking", "arming"].includes(state.flight_action_phase);
    const takeoffNeedsReference = state.auto_sync_enabled && !state.reference_reachable;

    setDisabled("btn-sync-toggle", !state.px4_connected && !state.auto_sync_enabled);
    setDisabled("btn-sync-now", !state.px4_connected || busy);
    setDisabled("btn-takeoff", !state.px4_connected || !onGround || state.armed || busy || takeoffNeedsReference);
    setDisabled("btn-land", !state.px4_connected || busy || (!state.armed && onGround));
    setDisabled("btn-open-3d", state.reconnect_pending || state.flight_action_phase === "rebooting");
    setDisabled("btn-reboot", !state.px4_connected || !onGround || state.armed || busy);
    setDisabled("btn-reset-stock", !state.px4_connected || !onGround || state.armed || busy);
    setDisabled("btn-force-reset-sitl", state.reconnect_pending || state.flight_action_phase === "rebooting");
    setDisabled("btn-safety-toggle", busy);
    setText("btn-sync-toggle", state.auto_sync_enabled ? "Pause Sync" : "Enable Sync");
    setText("btn-safety-toggle", state.safety_filters_enabled ? "Disable Filters" : "Enable Filters");
}

async function toggleSync() {
    if (!currentState) return;
    const endpoint = currentState.auto_sync_enabled ? "/api/sync/pause" : "/api/sync/resume";
    await runAction(endpoint);
}

async function toggleSafetyFilters() {
    if (!currentState) return;
    const disabling = currentState.safety_filters_enabled;
    if (disabling) {
        const ok = window.confirm(
            "Disable all safety filters for future syncs? Ground-only write protection will still stay active."
        );
        if (!ok) return;
    }
    const endpoint = disabling ? "/api/safety/disable" : "/api/safety/enable";
    await runAction(endpoint);
}

async function runAction(endpoint) {
    try {
        const response = await fetch(endpoint, { method: "POST" });
        const data = await response.json();
        if (!data.ok) {
            alert(data.error || "Action failed");
        }
        await pollState();
        return data;
    } catch (error) {
        alert(`Error: ${error}`);
        return { ok: false, error: String(error) };
    }
}

async function confirmResetStock() {
    const ok = window.confirm(
        "Reset to Stock PX4 Defaults will restore the stock airframe script, clear temporary SITL state, restart PX4, and respawn the vehicle. Continue?"
    );
    if (ok) {
        await runAction("/api/sitl/reset-stock");
    }
}

async function confirmForceReset() {
    const ok = window.confirm(
        "Emergency Force Reset cancels sync first and then aggressively rebuilds the SITL session. Continue?"
    );
    if (ok) {
        await runAction("/api/sitl/force-reset");
    }
}

function saveSafetyGroups() {
    persistSafetyGroups();
    updateSafetySelectionNote(`Saved ${activeSafetyGroups().length} safety groups locally.`);
}

function resetSafetyGroups() {
    setDefaultSafetyGroups(lastSafetyGroupLabels);
    updateSafetySelectionNote(`Showing ${activeSafetyGroups().length} default groups. Click Save to keep them.`);
    if (currentState) {
        renderSafetyExplorer(currentState);
    }
}

async function pollState() {
    try {
        const response = await fetch("/api/state");
        const state = await response.json();
        currentState = state;

        const pill = byId("link-pill");
        if (pill) {
            pill.className = `status-pill ${state.px4_connected ? "online" : "offline"}`;
            pill.textContent = state.px4_connected ? `PX4 connected (sys ${state.px4_system_id})` : "PX4 disconnected";
        }

        setText("sync-mode", state.auto_sync_enabled ? "Auto Sync On" : "Auto Sync Off");
        setText("system-banner-title", systemBannerTitle(state));
        setText("system-banner-text", systemBannerText(state));
        setText("phase-main", phaseTitle(state.flight_action_phase));
        setText("phase-note", phaseNote(state));
        setText("vehicle-title", vehicleTitle(state));
        setText("vehicle-note", vehicleNote(state));
        setText("meta-profile", state.sim_profile || "--");
        setText("meta-mode", state.mode_text || "--");
        setText("armed-flag", state.armed ? "Yes" : "No");
        setText("landed-flag", state.landed_state_text || "--");
        setText("meta-alt", formatNumber(state.takeoff_altitude, " m"));
        setText("meta-current-alt", formatNumber(state.relative_altitude_m, " m"));
        setText("sync-time", state.last_sync_time > 0 ? `${state.last_sync_time.toFixed(1)}s` : "--");
        setText("diff-count", state.last_diff_count || 0);
        setText("reboot-needed", state.reboot_required ? "Yes" : "No");
        setText("cmd-result", state.last_command_result || "--");
        setText("safety-mode-flag", state.safety_filters_enabled ? "Filters On" : "Filters Off");
        setText("deferred-flag", state.deferred ? "Yes" : "No");
        setText("ready-flag", state.flight_ready ? "Ready" : "Not ready");
        setText("ap-count", state.autopilot_param_count || 0);
        setText("ref-count", state.reference_param_count || 0);
        setText("sync-summary", `${state.last_sync_acked || 0} / ${state.verified_count || 0} / ${state.retry_success_count || 0} / ${state.failed_count || 0}`);
        setText("gz-gui-flag", state.gz_gui_running ? "Open" : "Closed");
        setText("takeoff-behavior", state.takeoff_behavior || "Takeoff behavior is unavailable.");
        setText("landing-behavior", state.landing_behavior || "Landing behavior is unavailable.");
        setText("sync-policy", state.server_sync_policy || "--");
        setText("filtered-count", state.filtered_count || 0);
        setText("source-filtered-count", state.source_filtered_count || 0);
        setText("filtered-summary", state.filtered_summary || "No changed parameters were blocked.");
        setText("source-filtered-summary", state.source_filtered_summary || "No reference parameters are outside the active sync scope.");
        setText("version-chain", state.version_chain || "--");
        setText("ref-version", state.ref_version || state.version_summary?.reference_version || "--");
        setText("ap-version", state.ap_version || state.version_summary?.autopilot_version || "--");
        setText("mapped-count", state.mapped_count || 0);
        setText("removed-split-count", `${state.removed_count || 0} / ${state.split_count || 0}`);
        setText("version-chain-copy", state.version_summary?.chain
            ? `Reference ${state.version_summary.reference_version} mapped into PX4 ${state.version_summary.autopilot_version} through ${state.version_summary.chain}.`
            : "Mapping details appear here when a reference version differs from active PX4.");
        setText("stock-source", state.stock_defaults_source || "--");
        if (byId("reset-mode-text")) {
            setText("reset-mode-text", state.reset_mode_text || byId("reset-mode-text").textContent);
        }
        setText("sync-status-text", state.sync_status_text || "No sync status yet.");

        const messageItems = [];
        if (state.last_statustext) messageItems.push(`STATUSTEXT: ${state.last_statustext}`);
        if (state.last_preflight_messages?.length) messageItems.push(...state.last_preflight_messages);
        if (state.last_command_ack) {
            messageItems.push(`COMMAND_ACK ${state.last_command_ack.command}: ${state.last_command_ack.result_text}`);
        }

        renderLocalOwnedCloud(state.local_owned_params || []);
        renderSafetyExplorer(state);
        renderListPanel("blockers-box", state.flight_blockers || [], "No active blockers.");
        renderListPanel("messages-box", messageItems.slice(0, 12), "No recent prearm or status messages.");
        renderTimeline(state.recent_events || []);
        renderDedupeState(state.event_dedupe_state || []);

        renderTableRows(
            "changes-body",
            state.recent_changes || [],
            (row) => `<tr><td>${escapeHtml(row.name)}</td><td>${escapeHtml(row.ref ?? "--")}</td><td>${escapeHtml(row.current ?? "--")}</td><td>${escapeHtml(row.status)}</td></tr>`,
            "No recent sync rows.",
            4
        );
        renderTableRows(
            "mapping-body",
            state.version_summary?.representative_mappings || state.mapping_log || [],
            (row) => `<tr><td>${escapeHtml(row.old)}</td><td>${escapeHtml(row.new ?? "removed")}</td><td>${escapeHtml(row.action)}</td><td>${escapeHtml(row.new_val ?? "--")}</td></tr>`,
            "No mapping rows.",
            4
        );

        setText("arch-version-count", `${state.mapped_count || 0} mapped`);
        setText("arch-filter-count", `${state.filtered_count || 0} filtered`);
        setText("arch-ground-gate", state.deferred ? "Deferred" : (state.flight_ready ? "Safe" : "Watching"));
        setText("arch-event-count", `${(state.recent_events || []).length} events`);

        updateButtons(state);
    } catch (error) {
        console.error(error);
    }
}

const logEl = byId("log-container");
if (logEl) {
    const evtSource = new EventSource("/stream");
    evtSource.onmessage = (event) => {
        const line = document.createElement("div");
        const text = event.data;
        line.className = "log-line";
        if (text.includes("[WARNING]")) line.classList.add("warn");
        if (text.includes("[ERROR]")) line.classList.add("error");
        line.textContent = text;
        logEl.appendChild(line);
        while (logEl.children.length > 260) logEl.removeChild(logEl.firstChild);
        logEl.scrollTop = logEl.scrollHeight;
    };
}

setInterval(pollState, 1000);
pollState();
