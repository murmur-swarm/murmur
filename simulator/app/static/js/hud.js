// Heads-up display: stat chips, status label/text, progress meter, and error box.

import {
    frameValue,
    simTimeValue,
    fpsValue,
    computeRateValue,
    realtimeFactorValue,
    backendCombinationValue,
    ekfCostValue,
    ekfShareValue,
    guidanceCostValue,
    guidanceShareValue,
    statusLabel,
    statusText,
    meterFill,
    progressMeter,
    errorBox,
    runSummary,
} from "./dom.js?v=20260911a";

export function setMeterProgress(progress) {
    const percent = Math.round(progress * 100);
    meterFill.style.width = `${progress * 100}%`;
    progressMeter.setAttribute("aria-valuenow", String(percent));
}
import { formatSimTime } from "./format.js?v=20260911a";
import { state } from "./state.js?v=20260911a";
import { setPrimaryButtonState, shouldIgnoreButtonStateUpdate } from "./controls.js?v=20260911a";

export function updateHud(frameCount, dt, fps) {
    frameValue.textContent = String(frameCount);
    simTimeValue.textContent = formatSimTime(frameCount, dt);
    fpsValue.textContent = fps.toFixed(1);
}

export function updateBackendPerformance(performance) {
    const rawRate = performance?.iterations_per_second;
    const rawFactor = performance?.realtime_factor;
    const rate = Number(rawRate);
    const factor = Number(rawFactor);
    computeRateValue.textContent = rawRate != null && Number.isFinite(rate)
        ? `${rate >= 1000 ? rate.toFixed(0) : rate.toFixed(1)} iter/s`
        : "—";
    realtimeFactorValue.textContent = rawFactor != null && Number.isFinite(factor)
        ? `${factor >= 1000 ? factor.toFixed(0) : factor.toFixed(1)}×`
        : "—";

    const ekfCost = Number(performance?.ekf_microseconds_per_event);
    const ekfShare = Number(performance?.ekf_share_percent);
    const guidanceCost = Number(performance?.guidance_microseconds_per_update);
    const guidanceShare = Number(performance?.guidance_share_percent);
    ekfCostValue.textContent = performance?.ekf_microseconds_per_event != null && Number.isFinite(ekfCost)
        ? `${ekfCost.toFixed(1)} µs/event`
        : "—";
    ekfShareValue.textContent = performance?.ekf_share_percent != null && Number.isFinite(ekfShare)
        ? `${ekfShare.toFixed(1)}% active`
        : "—";
    guidanceCostValue.textContent = (
        performance?.guidance_microseconds_per_update != null && Number.isFinite(guidanceCost)
    ) ? `${guidanceCost.toFixed(1)} µs/update` : "—";
    guidanceShareValue.textContent = (
        performance?.guidance_share_percent != null && Number.isFinite(guidanceShare)
    ) ? `${guidanceShare.toFixed(1)}% active` : "—";
}

export function setBackendPerformanceContext(metadata) {
    const shortName = (value) => value === "c" ? "C" : "PY";
    backendCombinationValue.textContent = [
        metadata?.ekf_backend,
        metadata?.guidance_backend,
        metadata?.guidance_runtime_backend,
    ].map(shortName).join(" / ");
    backendCombinationValue.title = "EKF / Guidance / Runtime";
}

export function resetBackendPerformance() {
    updateBackendPerformance(null);
}

export function setPlaybackContextFromMetadata(metadata, playbackPhase) {
    state.activePlaybackMode = metadata?.playback_mode ?? "realtime";
    state.activePlaybackPhase = playbackPhase ?? "idle";
    state.lossThreshold = Number(metadata?.loss_threshold ?? state.fieldDefaults.loss_threshold ?? 0.25);
    state.currentStructureScale = Number(metadata?.structure_scale ?? state.fieldDefaults.structure_scale ?? 12);
    state.structureDescriptor = metadata?.structure ?? null;
    if (typeof metadata?.compute_point_error === "boolean") {
        state.displayOptions.showPointError = metadata.compute_point_error;
    }
    if (Array.isArray(metadata?.point_roles) && metadata.point_roles.length > 0) {
        state.pointRoles = metadata.point_roles;
    } else {
        state.pointRoles = null;
    }
}

function formatRange(min, max) {
    return `[${Number(min).toFixed(1)}, ${Number(max).toFixed(1)}]`;
}

export function renderSummary(summary) {
    if (!summary) {
        runSummary.hidden = true;
        runSummary.replaceChildren();
        return;
    }

    const box = summary.final_bounding_box ?? {};
    const min = box.min ?? [];
    const max = box.max ?? [];
    const entries = [
        ["Points", summary.point_count],
        ["Frames", summary.frame_count],
        [
            "Relative-altitude RMSE",
            summary.relative_altitude_rmse_m == null
                ? "—"
                : `${Number(summary.relative_altitude_rmse_m).toPrecision(6)} m`,
        ],
        ["X range", min.length && max.length ? formatRange(min[0], max[0]) : "—"],
        ["Y range", min.length > 1 && max.length > 1 ? formatRange(min[1], max[1]) : "—"],
    ];

    runSummary.replaceChildren();
    entries.forEach(([label, value]) => {
        const row = document.createElement("div");
        row.className = "summary-row";
        const term = document.createElement("span");
        term.className = "summary-label";
        term.textContent = label;
        const detail = document.createElement("span");
        detail.className = "summary-value";
        detail.textContent = String(value);
        row.append(term, detail);
        runSummary.appendChild(row);
    });
    runSummary.hidden = false;
}

export function renderPositions() {
    // Backward-compatible no-op kept so stale cached modules do not abort app
    // bootstrap while the browser refreshes to the latest JS bundle.
}

export function updateStatus(payload, options = {}) {
    const { allowButton = true } = options;
    state.activePlaybackPhase = payload.playback_phase ?? state.activePlaybackPhase;
    if (
        payload.status
        && payload.status !== state.activeRunStatus
        && allowButton
        && !shouldIgnoreButtonStateUpdate(payload.status)
    ) {
        setPrimaryButtonState(payload.status);
    }
    if (state.activeRunStatus === "paused" && payload.status === "running") {
        // Stale in-flight event from before the pause landed; keep the paused view.
        return;
    }
    statusLabel.textContent = payload.status.toUpperCase();
    setMeterProgress(payload.progress);

    if (state.activePlaybackMode === "chunked" && payload.playback_phase === "computing") {
        statusText.textContent = `Computing next chunk... Iterations: ${payload.iteration_count}/${payload.max_iterations}`;
    } else if (state.activePlaybackMode === "postrun" && payload.playback_phase === "computing") {
        statusText.textContent = `Computing full history... Iterations: ${payload.iteration_count}/${payload.max_iterations}`;
    } else {
        statusText.textContent = `Iterations: ${payload.iteration_count}/${payload.max_iterations} | Progress: ${(payload.progress * 100).toFixed(1)}%`;
    }
}

export function renderError(error) {
    if (!error) {
        errorBox.hidden = true;
        errorBox.textContent = "";
        return;
    }
    errorBox.hidden = false;
    errorBox.textContent = `${error.type}: ${error.message}`;
}
