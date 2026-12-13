// Headless Monte Carlo tab, batch lifecycle, progress, and result downloads.

import { prettifyLabel } from "./format.js?v=20260911a";

const form = document.getElementById("monte-carlo-form");
const startButton = document.getElementById("mc-start-button");
const cancelButton = document.getElementById("mc-cancel-button");
const statusLabel = document.getElementById("mc-status-label");
const progressText = document.getElementById("mc-progress-text");
const progressMeter = document.getElementById("mc-progress-meter");
const meterFill = document.getElementById("mc-meter-fill");
const completedCount = document.getElementById("mc-completed-count");
const failedCount = document.getElementById("mc-failed-count");
const workerStatus = document.getElementById("mc-worker-status");
const currentSeed = document.getElementById("mc-current-seed");
const elapsed = document.getElementById("mc-elapsed");
const errorBox = document.getElementById("mc-error");
const summaryBox = document.getElementById("mc-summary");
const resultsBody = document.getElementById("mc-results-body");
const csvLink = document.getElementById("mc-download-csv");
const jsonButton = document.getElementById("mc-download-json");
const allBackendsToggle = document.getElementById("mc-all-backends-toggle");
const ekfBackendSelect = document.getElementById("mc-ekf-backend");
const guidanceBackendSelect = document.getElementById("mc-guidance-backend");
const guidanceRuntimeBackendSelect = document.getElementById("mc-guidance-runtime-backend");

let activeBatchId = null;
let eventSource = null;
let finalResult = null;
let optionsLoaded = false;
let loadedOptions = null;

const TERMINAL_STATUSES = new Set([
    "completed",
    "completed_with_failures",
    "cancelled",
    "failed",
]);

const selectMappings = {
    "mc-scenario-name": "scenario_names",
    "mc-spatial-dimension": "spatial_dimensions",
    "mc-control-algorithm": "control_algorithms",
    "mc-ekf-initialization": "ekf_initialization_modes",
    "mc-ekf-backend": "ekf_backends",
    "mc-guidance-backend": "guidance_backends",
    "mc-guidance-runtime-backend": "guidance_runtime_backends",
    "mc-evaluation-metric": "evaluation_metrics",
    "mc-range-bias-profile": "range_bias_profiles",
};

function prettify(value) {
    return String(value).replaceAll("_", " ");
}

function prettifyOption(value) {
    const rawValue = String(value);
    return /^[23]d$/i.test(rawValue) ? rawValue.toUpperCase() : prettifyLabel(rawValue);
}

function syncGuidanceBackendCompatibility(preferredSource = "runtime") {
    if (
        preferredSource === "guidance"
        && guidanceBackendSelect.value !== "c"
        && guidanceRuntimeBackendSelect.value === "c"
    ) {
        guidanceRuntimeBackendSelect.value = "python";
    }
    if (guidanceRuntimeBackendSelect.value === "c") {
        guidanceBackendSelect.value = "c";
    }
    syncAllBackendsToggle();
}

function syncAllBackendsToggle() {
    const allC = [
        ekfBackendSelect.value,
        guidanceBackendSelect.value,
        guidanceRuntimeBackendSelect.value,
    ].every((backend) => backend === "c");
    const target = allC ? "Python" : "C";
    allBackendsToggle.textContent = `Set all to ${target}`;
    allBackendsToggle.setAttribute("aria-label", `Set all backends to ${target}`);
}

function toggleAllBackends() {
    const allC = [
        ekfBackendSelect.value,
        guidanceBackendSelect.value,
        guidanceRuntimeBackendSelect.value,
    ].every((backend) => backend === "c");
    const target = allC ? "python" : "c";
    ekfBackendSelect.value = target;
    guidanceBackendSelect.value = target;
    guidanceRuntimeBackendSelect.value = target;
    syncGuidanceBackendCompatibility("runtime");
}

async function readJson(response) {
    const payload = await response.json().catch(() => ({}));
    if (!response.ok) {
        const detail = payload.detail;
        throw new Error(typeof detail === "string" ? detail : JSON.stringify(detail || payload));
    }
    return payload;
}

async function loadOptions() {
    const response = await fetch("/api/options");
    const options = await readJson(response);
    loadedOptions = options;
    Object.entries(selectMappings).forEach(([elementId, optionKey]) => {
        const select = document.getElementById(elementId);
        const selected = select.value;
        select.replaceChildren();
        options[optionKey].forEach((value) => {
            const option = document.createElement("option");
            option.value = value;
            option.textContent = prettifyOption(value);
            select.appendChild(option);
        });
        if (Array.from(select.options).some((option) => option.value === selected)) {
            select.value = selected;
        }
    });
    if (!optionsLoaded) {
        document.getElementById("mc-scenario-name").value =
            options.scenario_names.includes("algorithm_only_flat")
                ? "algorithm_only_flat"
                : options.scenario_names[0];
        const defaults = Object.fromEntries(
            options.configurable_fields.map((field) => [field.name, field.default])
        );
        Object.entries({
            "mc-spatial-dimension": defaults.spatial_dimension,
            "mc-control-algorithm": defaults.control_algorithm,
            "mc-ekf-initialization": defaults.ekf_initialization,
            "mc-ekf-backend": defaults.ekf_backend,
            "mc-guidance-backend": defaults.guidance_backend,
            "mc-guidance-runtime-backend": defaults.guidance_runtime_backend,
            "mc-evaluation-metric": defaults.evaluation_metric,
            "mc-range-bias-profile": defaults.range_bias_profile,
        }).forEach(([id, value]) => {
            document.getElementById(id).value = value;
        });
        syncGuidanceBackendCompatibility("runtime");
        options.configurable_fields.forEach((field) => {
            const input = form.querySelector(`[data-field="${field.name}"]`);
            if (
                input
                && input.tagName === "INPUT"
                && field.default != null
                && field.name !== "seed"
            ) {
                input.value = String(field.default);
            }
        });
        syncScenarioDefaults();
    }
    optionsLoaded = true;
    syncAllBackendsToggle();
    allBackendsToggle.disabled = false;
}

function syncScenarioDefaults() {
    if (!loadedOptions) return;
    const scenarioName = document.getElementById("mc-scenario-name").value;
    const halfRangeInput = form.querySelector('[data-field="uniform_half_range"]');
    const scenarioDefaults = loadedOptions.scenario_defaults?.[scenarioName];
    const halfRange = scenarioDefaults?.uniform_half_range;
    halfRangeInput.disabled = halfRange == null || startButton.disabled;
    halfRangeInput.value = halfRange == null ? "" : String(halfRange);
    halfRangeInput.title = halfRange == null
        ? "This scenario does not use random uniform initialization."
        : "Initialization range defined by the selected scenario.";
}

function syncExecutionMode() {
    const executionMode = document.getElementById("mc-execution-mode").value;
    const workerInput = document.getElementById("mc-worker-count");
    workerInput.disabled = executionMode === "sequential" || startButton.disabled;
    workerInput.title = executionMode === "sequential"
        ? "Sequential mode always uses one worker."
        : "Leave empty to use the available CPUs.";
}

function buildPayload() {
    const payload = {};
    form.querySelectorAll("[data-field]").forEach((element) => {
        const field = element.dataset.field;
        if (element.tagName === "SELECT") {
            payload[field] = element.value || null;
            return;
        }
        if (element.value === "") {
            payload[field] = null;
            return;
        }
        payload[field] = Number(element.value);
    });
    if (payload.execution_mode === "sequential") {
        payload.worker_count = null;
    }
    return payload;
}

function setRunning(running) {
    startButton.disabled = running;
    cancelButton.disabled = !running;
    form.querySelectorAll("input, select").forEach((element) => {
        element.disabled = running;
    });
    allBackendsToggle.disabled = running;
    if (!running) {
        syncScenarioDefaults();
        syncExecutionMode();
    }
}

function renderRunRows(runResults, { append = false } = {}) {
    if (!append) {
        resultsBody.replaceChildren();
    }
    runResults.forEach((run) => {
        const row = document.createElement("tr");
        const values = [
            run.run_number,
            run.seed,
            run.status,
            run.final_evaluation_value == null
                ? "—"
                : Number(run.final_evaluation_value).toPrecision(6),
            run.minimum_evaluation_value == null
                ? "—"
                : Number(run.minimum_evaluation_value).toPrecision(6),
            run.relative_altitude_rmse_m == null
                ? "—"
                : `${Number(run.relative_altitude_rmse_m).toPrecision(6)} m`,
            `${Number(run.duration_seconds).toFixed(3)} s`,
        ];
        values.forEach((value) => {
            const cell = document.createElement("td");
            cell.textContent = value;
            row.appendChild(cell);
        });
        if (run.error_message) {
            row.title = `${run.error_type}: ${run.error_message}`;
        }
        resultsBody.appendChild(row);
    });
}

function renderStatus(payload) {
    const progress = payload.progress || {};
    const percent = Math.max(0, Math.min(Number(progress.batch_progress || 0) * 100, 100));
    statusLabel.textContent = prettify(payload.status || "running");
    meterFill.style.width = `${percent}%`;
    progressMeter.setAttribute("aria-valuenow", String(percent));
    progressText.textContent =
        `Lead run ${progress.run_number || 0} of ${progress.run_count || 0} · `
        + `active ${progress.active_count || 0}/${progress.worker_count || 1} · `
        + `batch ${percent.toFixed(2)}%`;
    completedCount.textContent = String(progress.completed_count || 0);
    failedCount.textContent = String(progress.failed_count || 0);
    workerStatus.textContent =
        `${progress.active_count || 0}/${progress.worker_count || 1}`;
    currentSeed.textContent = progress.seed == null ? "—" : String(progress.seed);
    elapsed.textContent = `${Number(progress.elapsed_seconds || 0).toFixed(1)} s`;
    if (Object.hasOwn(payload, "run_results")) {
        renderRunRows(payload.run_results);
    }
    if (payload.run_result) {
        renderRunRows([payload.run_result], { append: true });
    }
    errorBox.hidden = !payload.error;
    errorBox.textContent = payload.error
        ? `${payload.error.type}: ${payload.error.message}`
        : "";
    if (TERMINAL_STATUSES.has(payload.status)) {
        setRunning(false);
    }
}

function renderSummary(result) {
    finalResult = result;
    const stats = result.summary.final_evaluation_value;
    const altitudeStats = result.summary.relative_altitude_rmse_m;
    const metricLabel = String(result.evaluation_metric || "metric").toUpperCase();
    summaryBox.hidden = false;
    summaryBox.replaceChildren();
    const heading = document.createElement("strong");
    heading.textContent =
        `${result.summary.successful_count} completed · `
        + `${result.summary.failed_count} failed · `
        + `${result.summary.cancelled_count} cancelled`;
    summaryBox.appendChild(heading);
    const metrics = document.createElement("p");
    metrics.textContent = stats.mean == null
        ? "No successful-run statistics are available."
        : `Final ${metricLabel} mean ${Number(stats.mean).toPrecision(6)}, `
          + `median ${Number(stats.median).toPrecision(6)}, `
          + `std ${Number(stats.std).toPrecision(6)}, `
          + `p5 ${Number(stats.p5).toPrecision(6)}, `
          + `p95 ${Number(stats.p95).toPrecision(6)}.`;
    summaryBox.appendChild(metrics);
    if (altitudeStats?.mean != null) {
        const altitudeMetrics = document.createElement("p");
        altitudeMetrics.textContent =
            `Relative-altitude RMSE mean ${Number(altitudeStats.mean).toPrecision(6)} m, `
            + `median ${Number(altitudeStats.median).toPrecision(6)} m, `
            + `p95 ${Number(altitudeStats.p95).toPrecision(6)} m.`;
        summaryBox.appendChild(altitudeMetrics);
    }
    csvLink.href = `/api/monte-carlo/runs/${activeBatchId}/csv`;
    csvLink.hidden = false;
    jsonButton.hidden = false;
}

async function fetchResult() {
    if (!activeBatchId) return;
    const response = await fetch(`/api/monte-carlo/runs/${activeBatchId}/result`);
    if (response.status === 409) return;
    const payload = await readJson(response);
    renderSummary(payload.result);
}

function closeEvents() {
    eventSource?.close();
    eventSource = null;
}

function openEvents(batchId) {
    closeEvents();
    eventSource = new EventSource(`/api/monte-carlo/runs/${batchId}/events`);
    ["snapshot", "status", "progress", "run_result"].forEach((eventName) => {
        eventSource.addEventListener(eventName, async (event) => {
            const payload = JSON.parse(event.data);
            renderStatus(payload);
            if (
                eventName === "snapshot"
                && TERMINAL_STATUSES.has(payload.status)
            ) {
                closeEvents();
                if (payload.has_result) {
                    await fetchResult();
                }
            }
        });
    });
    ["completed", "failed"].forEach((eventName) => {
        eventSource.addEventListener(eventName, async (event) => {
            const payload = JSON.parse(event.data);
            renderStatus(payload);
            closeEvents();
            if (payload.has_result) {
                await fetchResult();
            }
        });
    });
    eventSource.onerror = () => {
        if (eventSource?.readyState === EventSource.CLOSED) {
            eventSource = null;
        }
    };
}

async function startBatch(event) {
    event.preventDefault();
    errorBox.hidden = true;
    summaryBox.hidden = true;
    csvLink.hidden = true;
    jsonButton.hidden = true;
    finalResult = null;
    resultsBody.replaceChildren();
    setRunning(true);
    statusLabel.textContent = "Starting";
    try {
        const response = await fetch("/api/monte-carlo/runs", {
            method: "POST",
            headers: { "Content-Type": "application/json" },
            body: JSON.stringify(buildPayload()),
        });
        const created = await readJson(response);
        activeBatchId = created.batch_id;
        document.getElementById("mc-base-seed").placeholder = String(created.base_seed);
        workerStatus.textContent = `0/${created.worker_count}`;
        openEvents(activeBatchId);
    } catch (error) {
        setRunning(false);
        statusLabel.textContent = "Error";
        errorBox.hidden = false;
        errorBox.textContent = error.message;
    }
}

async function cancelBatch() {
    if (!activeBatchId) return;
    cancelButton.disabled = true;
    try {
        const response = await fetch(
            `/api/monte-carlo/runs/${activeBatchId}/cancel`,
            { method: "POST" },
        );
        await readJson(response);
        statusLabel.textContent = "Cancelling";
    } catch (error) {
        errorBox.hidden = false;
        errorBox.textContent = error.message;
    }
}

function downloadJson() {
    if (!finalResult) return;
    const blob = new Blob([JSON.stringify(finalResult, null, 2)], {
        type: "application/json",
    });
    const url = URL.createObjectURL(blob);
    const anchor = document.createElement("a");
    anchor.href = url;
    anchor.download = `monte_carlo_${activeBatchId}.json`;
    anchor.click();
    URL.revokeObjectURL(url);
}

export async function initMonteCarlo() {
    form.addEventListener("submit", startBatch);
    document.getElementById("mc-scenario-name").addEventListener(
        "change",
        syncScenarioDefaults,
    );
    document.getElementById("mc-execution-mode").addEventListener(
        "change",
        syncExecutionMode,
    );
    guidanceRuntimeBackendSelect.addEventListener("change", () => {
        syncGuidanceBackendCompatibility("runtime");
    });
    guidanceBackendSelect.addEventListener("change", () => {
        syncGuidanceBackendCompatibility("guidance");
    });
    ekfBackendSelect.addEventListener("change", syncAllBackendsToggle);
    allBackendsToggle.addEventListener("click", toggleAllBackends);
    cancelButton.addEventListener("click", cancelBatch);
    jsonButton.addEventListener("click", downloadJson);
    await loadOptions();
    syncExecutionMode();
    syncAllBackendsToggle();
}
