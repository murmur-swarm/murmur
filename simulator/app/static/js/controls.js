// Form controls: option loading, defaults, chunk-field syncing, run payload
// (de)serialization, and the primary button / interactive-lock state machine.

import {
    scenarioSelect,
    spatialDimensionSelect,
    algorithmSelect,
    ekfSelect,
    ekfBackendSelect,
    guidanceBackendSelect,
    guidanceRuntimeBackendSelect,
    allBackendsToggle,
    evaluationMetricSelect,
    rangeBiasProfileSelect,
    playbackModeSelect,
    chunkSimulationSecondsLabel,
    chunkIterationsLabel,
    chunkSimulationSecondsInput,
    chunkIterationsInput,
    pointErrorToggle,
    formationLossToggle,
    scaleCircleToggle,
    trailsToggle,
    desiredStructureToggle,
    desiredStructureEdgeModeSelect,
    backendPerformanceToggle,
    pointErrorStage,
    lossStage,
    computeRateStat,
    realtimeFactorStat,
    ekfPerformanceStat,
    guidancePerformanceStat,
    dtInput,
    seedInput,
    startButton,
    presetNameInput,
    presetSelect,
    savePresetButton,
    loadPresetButton,
    deletePresetButton,
} from "./dom.js?v=20260911a";
import { parseMaybeNumber, formatChunkSimulationSeconds, prettifyLabel } from "./format.js?v=20260911a";

const DEFAULT_SCENARIO_NAME = "algorithm_only_flat";
import { fetchOptions } from "./api.js?v=20260911a";
import { state, numericFieldIds, transformVectorFields } from "./state.js?v=20260911a";

function readVectorField(componentIds) {
    const values = componentIds.map((fieldId) => parseMaybeNumber(document.getElementById(fieldId)?.value ?? ""));
    return values.every((value) => value == null) ? null : values.map((value) => value ?? 0);
}

function writeVectorField(componentIds, value) {
    componentIds.forEach((fieldId, index) => {
        const element = document.getElementById(fieldId);
        if (element) {
            element.value = value?.[index] == null ? "" : String(value[index]);
        }
    });
}

export function syncDisplayOptionsFromControls() {
    state.displayOptions.showPointError = Boolean(pointErrorToggle?.checked);
    state.displayOptions.showFormationLoss = Boolean(formationLossToggle?.checked);
    state.displayOptions.showScaleCircle = Boolean(scaleCircleToggle?.checked);
    state.displayOptions.showTrails = Boolean(trailsToggle?.checked);
    state.displayOptions.showDesiredStructureOverlay = Boolean(desiredStructureToggle?.checked);
    state.displayOptions.desiredStructureEdgeMode = desiredStructureEdgeModeSelect?.value === "complete"
        ? "complete"
        : "outline";
    state.displayOptions.showBackendPerformance = Boolean(backendPerformanceToggle?.checked);
    if (pointErrorStage) {
        pointErrorStage.hidden = !state.displayOptions.showPointError;
    }
    if (lossStage) {
        lossStage.hidden = !state.displayOptions.showFormationLoss;
    }
    if (computeRateStat) {
        computeRateStat.hidden = !state.displayOptions.showBackendPerformance;
    }
    if (realtimeFactorStat) {
        realtimeFactorStat.hidden = !state.displayOptions.showBackendPerformance;
    }
    if (ekfPerformanceStat) {
        ekfPerformanceStat.hidden = !state.displayOptions.showBackendPerformance;
    }
    if (guidancePerformanceStat) {
        guidancePerformanceStat.hidden = !state.displayOptions.showBackendPerformance;
    }
}

export function appendOption(select, value, label) {
    const option = document.createElement("option");
    option.value = value;
    option.textContent = label ?? value;
    select.appendChild(option);
}

export function getEffectiveDt() {
    const parsedDt = parseMaybeNumber(dtInput.value);
    if (parsedDt != null && parsedDt > 0) {
        return parsedDt;
    }
    const defaultDt = Number(state.fieldDefaults.dt ?? 0.01);
    return defaultDt > 0 ? defaultDt : 0.01;
}

export function syncChunkFields(preferredSource = state.lastChunkInputSource) {
    const dt = getEffectiveDt();
    const chunkSeconds = parseMaybeNumber(chunkSimulationSecondsInput.value);
    const chunkIterations = parseMaybeNumber(chunkIterationsInput.value);

    if (preferredSource === "iterations") {
        if (chunkIterations != null) {
            const normalizedIterations = Math.max(Math.round(chunkIterations), 1);
            chunkIterationsInput.value = String(normalizedIterations);
            chunkSimulationSecondsInput.value = formatChunkSimulationSeconds(normalizedIterations * dt);
            return;
        }
        if (chunkSeconds != null) {
            const normalizedIterations = Math.max(Math.round(chunkSeconds / dt), 1);
            chunkSimulationSecondsInput.value = formatChunkSimulationSeconds(chunkSeconds);
            chunkIterationsInput.value = String(normalizedIterations);
            return;
        }
    } else {
        if (chunkSeconds != null) {
            const normalizedIterations = Math.max(Math.round(chunkSeconds / dt), 1);
            chunkSimulationSecondsInput.value = formatChunkSimulationSeconds(chunkSeconds);
            chunkIterationsInput.value = String(normalizedIterations);
            return;
        }
        if (chunkIterations != null) {
            const normalizedIterations = Math.max(Math.round(chunkIterations), 1);
            chunkIterationsInput.value = String(normalizedIterations);
            chunkSimulationSecondsInput.value = formatChunkSimulationSeconds(normalizedIterations * dt);
            return;
        }
    }

    chunkSimulationSecondsInput.value = "";
    chunkIterationsInput.value = "";
}

export function syncChunkControlsVisibility() {
    const isChunked = playbackModeSelect.value === "chunked";
    chunkSimulationSecondsLabel.hidden = !isChunked;
    chunkIterationsLabel.hidden = !isChunked;
    chunkSimulationSecondsLabel.classList.toggle("is-hidden", !isChunked);
    chunkIterationsLabel.classList.toggle("is-hidden", !isChunked);
    chunkSimulationSecondsInput.disabled = state.controlsLocked || !isChunked;
    chunkIterationsInput.disabled = state.controlsLocked || !isChunked;
}

export function buildRunPayload() {
    syncGuidanceBackendCompatibility("runtime");
    const payload = {
        scenario_name: scenarioSelect.value,
        spatial_dimension: spatialDimensionSelect.value || "2d",
        compute_point_error: Boolean(pointErrorToggle.checked),
        show_scale_circle: Boolean(scaleCircleToggle.checked),
        show_trails: Boolean(trailsToggle.checked),
        show_backend_performance: Boolean(backendPerformanceToggle.checked),
        control_algorithm: algorithmSelect.value || null,
        ekf_initialization: ekfSelect.value || null,
        ekf_backend: ekfBackendSelect.value || null,
        guidance_backend: guidanceBackendSelect.value || null,
        guidance_runtime_backend: guidanceRuntimeBackendSelect.value || null,
        evaluation_metric: evaluationMetricSelect.value || null,
        range_bias_profile: rangeBiasProfileSelect.value || "none",
        playback_mode: playbackModeSelect.value || "realtime",
    };
    syncDisplayOptionsFromControls();

    for (const fieldId of numericFieldIds) {
        const element = document.getElementById(fieldId);
        if (!element) {
            continue;
        }
        payload[fieldId] = parseMaybeNumber(element.value);
    }
    for (const [payloadField, componentIds] of Object.entries(transformVectorFields)) {
        payload[payloadField] = readVectorField(componentIds);
    }

    if (seedInput?.dataset.autoResolved === "true") {
        payload.seed = null;
    }

    if (payload.playback_mode !== "chunked") {
        payload.chunk_simulation_seconds = null;
        payload.chunk_iterations = null;
    }

    if (seedInput.value === "") {
        payload.seed = null;
    }

    return payload;
}

export function applyPayloadToForm(payload) {
    if (payload.scenario_name) {
        scenarioSelect.value = payload.scenario_name;
    }
    if (payload.spatial_dimension != null) {
        spatialDimensionSelect.value = payload.spatial_dimension;
    }
    if (payload.control_algorithm != null) {
        algorithmSelect.value = payload.control_algorithm;
    }
    if (payload.ekf_initialization != null) {
        ekfSelect.value = payload.ekf_initialization;
    }
    if (payload.ekf_backend != null) {
        ekfBackendSelect.value = payload.ekf_backend;
    }
    if (payload.guidance_backend != null) {
        guidanceBackendSelect.value = payload.guidance_backend;
    }
    if (payload.guidance_runtime_backend != null) {
        guidanceRuntimeBackendSelect.value = payload.guidance_runtime_backend;
    }
    syncGuidanceBackendCompatibility("runtime");
    if (payload.evaluation_metric != null) {
        evaluationMetricSelect.value = payload.evaluation_metric;
    }
    if (payload.range_bias_profile != null) {
        rangeBiasProfileSelect.value = payload.range_bias_profile;
    }
    if (payload.playback_mode != null) {
        playbackModeSelect.value = payload.playback_mode;
    }
    if (pointErrorToggle) {
        pointErrorToggle.checked = Boolean(payload.compute_point_error);
    }
    if (formationLossToggle) {
        formationLossToggle.checked = Boolean(payload.show_formation_loss);
    }
    if (scaleCircleToggle) {
        scaleCircleToggle.checked = Boolean(payload.show_scale_circle);
    }
    if (trailsToggle) {
        trailsToggle.checked = payload.show_trails == null ? true : Boolean(payload.show_trails);
    }
    if (desiredStructureToggle) {
        desiredStructureToggle.checked = Boolean(payload.show_desired_structure_overlay);
    }
    if (desiredStructureEdgeModeSelect) {
        desiredStructureEdgeModeSelect.value = payload.desired_structure_edge_mode === "complete"
            ? "complete"
            : "outline";
    }
    if (backendPerformanceToggle) {
        backendPerformanceToggle.checked = Boolean(payload.show_backend_performance);
    }
    syncDisplayOptionsFromControls();

    for (const fieldId of numericFieldIds) {
        const element = document.getElementById(fieldId);
        if (!element) {
            continue;
        }
        const value = payload[fieldId];
        element.value = value == null ? "" : String(value);
    }
    for (const [payloadField, componentIds] of Object.entries(transformVectorFields)) {
        writeVectorField(componentIds, payload[payloadField]);
    }
    delete seedInput.dataset.autoResolved;
    seedInput.placeholder = "Random";

    if (payload.chunk_iterations != null) {
        state.lastChunkInputSource = "iterations";
    } else if (payload.chunk_simulation_seconds != null) {
        state.lastChunkInputSource = "simulation_seconds";
    }
    syncChunkFields(state.lastChunkInputSource);
    syncChunkControlsVisibility();
    // Keep the preset's half-range value; only sync the enabled/disabled state.
    syncHalfRangeForScenario();
}

export function applyDefaultValues() {
    if (scenarioSelect.options.length > 0) {
        const hasDefaultScenario = Array.from(scenarioSelect.options)
            .some((option) => option.value === DEFAULT_SCENARIO_NAME);
        scenarioSelect.value = hasDefaultScenario
            ? DEFAULT_SCENARIO_NAME
            : scenarioSelect.options[0].value;
    }
    if (state.fieldDefaults.control_algorithm != null) {
        algorithmSelect.value = state.fieldDefaults.control_algorithm;
    }
    if (state.fieldDefaults.spatial_dimension != null) {
        spatialDimensionSelect.value = state.fieldDefaults.spatial_dimension;
    }
    if (state.fieldDefaults.ekf_initialization != null) {
        ekfSelect.value = state.fieldDefaults.ekf_initialization;
    }
    if (state.fieldDefaults.ekf_backend != null) {
        ekfBackendSelect.value = state.fieldDefaults.ekf_backend;
    }
    if (state.fieldDefaults.guidance_backend != null) {
        guidanceBackendSelect.value = state.fieldDefaults.guidance_backend;
    }
    if (state.fieldDefaults.guidance_runtime_backend != null) {
        guidanceRuntimeBackendSelect.value = state.fieldDefaults.guidance_runtime_backend;
    }
    syncGuidanceBackendCompatibility("runtime");
    if (state.fieldDefaults.evaluation_metric != null) {
        evaluationMetricSelect.value = state.fieldDefaults.evaluation_metric;
    }
    if (state.fieldDefaults.range_bias_profile != null) {
        rangeBiasProfileSelect.value = state.fieldDefaults.range_bias_profile;
    }
    if (state.fieldDefaults.playback_mode != null) {
        playbackModeSelect.value = state.fieldDefaults.playback_mode;
    }
    if (pointErrorToggle) {
        pointErrorToggle.checked = false;
    }
    if (formationLossToggle) {
        formationLossToggle.checked = false;
    }
    if (scaleCircleToggle) {
        scaleCircleToggle.checked = false;
    }
    if (trailsToggle) {
        trailsToggle.checked = true;
    }
    if (desiredStructureToggle) {
        desiredStructureToggle.checked = false;
    }
    if (desiredStructureEdgeModeSelect) {
        desiredStructureEdgeModeSelect.value = "outline";
    }
    if (backendPerformanceToggle) {
        backendPerformanceToggle.checked = false;
    }
    syncDisplayOptionsFromControls();
    for (const fieldId of numericFieldIds) {
        const element = document.getElementById(fieldId);
        if (!element) {
            continue;
        }
        const defaultValue = state.fieldDefaults[fieldId];
        element.value = defaultValue == null ? "" : String(defaultValue);
    }
    for (const [payloadField, componentIds] of Object.entries(transformVectorFields)) {
        writeVectorField(componentIds, state.fieldDefaults[payloadField]);
    }
    delete seedInput.dataset.autoResolved;
    seedInput.placeholder = "Random";
    state.lastChunkInputSource = "simulation_seconds";
    syncChunkFields(state.lastChunkInputSource);
    syncChunkControlsVisibility();
    syncHalfRangeForScenario({ resetValue: true });
    allBackendsToggle.disabled = false;
}

export function syncHalfRangeForScenario({ resetValue = false } = {}) {
    const halfRangeInput = document.getElementById("uniform_half_range");
    if (!halfRangeInput) {
        return;
    }
    const meta = state.scenarioDefaults[scenarioSelect.value];
    const isRandomInit =
        meta?.initialization_mode === "random_uniform" || meta?.initialization_mode === "random_uniform_flat";

    if (!isRandomInit) {
        // Explicit/desired initial positions: the half-range knob has no effect.
        halfRangeInput.disabled = true;
        halfRangeInput.title = "Not used — this scenario has explicit initial positions";
        return;
    }

    halfRangeInput.disabled = state.controlsLocked;
    halfRangeInput.title = "";
    if (resetValue) {
        // Show the scenario's own half-range so the field is WYSIWYG.
        const scenarioValue = meta?.uniform_half_range ?? state.fieldDefaults.uniform_half_range;
        halfRangeInput.value = scenarioValue == null ? "" : String(scenarioValue);
    }
}

export async function loadOptions() {
    const payload = await fetchOptions();

    state.fieldDefaults = Object.fromEntries(payload.configurable_fields.map((field) => [field.name, field.default]));
    state.scenarioDefaults = payload.scenario_defaults ?? {};

    payload.scenario_names.forEach((name) => appendOption(scenarioSelect, name, prettifyLabel(name)));
    payload.spatial_dimensions.forEach((name) => appendOption(spatialDimensionSelect, name, name.toUpperCase()));
    payload.control_algorithms.forEach((name) => appendOption(algorithmSelect, name, prettifyLabel(name)));
    payload.ekf_initialization_modes.forEach((name) => appendOption(ekfSelect, name, prettifyLabel(name)));
    payload.ekf_backends.forEach((name) => appendOption(ekfBackendSelect, name, prettifyLabel(name)));
    payload.guidance_backends.forEach((name) => appendOption(guidanceBackendSelect, name, prettifyLabel(name)));
    payload.guidance_runtime_backends.forEach(
        (name) => appendOption(guidanceRuntimeBackendSelect, name, prettifyLabel(name)),
    );
    payload.evaluation_metrics.forEach(
        (name) => appendOption(evaluationMetricSelect, name, prettifyLabel(name)),
    );
    payload.range_bias_profiles.forEach(
        (name) => appendOption(rangeBiasProfileSelect, name, prettifyLabel(name)),
    );
    payload.playback_modes.forEach((name) => appendOption(playbackModeSelect, name, prettifyLabel(name)));
    applyDefaultValues();
}

export function setInteractiveControlsDisabled(disabled) {
    state.controlsLocked = disabled;
    const controls = [
        scenarioSelect,
        spatialDimensionSelect,
        algorithmSelect,
        ekfSelect,
        ekfBackendSelect,
        guidanceBackendSelect,
        guidanceRuntimeBackendSelect,
        allBackendsToggle,
        evaluationMetricSelect,
        rangeBiasProfileSelect,
        playbackModeSelect,
        presetNameInput,
        presetSelect,
        savePresetButton,
        loadPresetButton,
        deletePresetButton,
        pointErrorToggle,
        ...numericFieldIds.map((fieldId) => document.getElementById(fieldId)).filter(Boolean),
        ...Object.values(transformVectorFields).flat()
            .map((fieldId) => document.getElementById(fieldId)).filter(Boolean),
    ];

    controls.filter((control) => control !== seedInput).forEach((control) => {
        control.disabled = disabled;
    });
    if (seedInput) {
        seedInput.disabled = false;
        seedInput.readOnly = disabled;
    }
    if (scaleCircleToggle) {
        scaleCircleToggle.disabled = false;
    }
    if (formationLossToggle) {
        formationLossToggle.disabled = false;
    }
    if (trailsToggle) {
        trailsToggle.disabled = false;
    }
    if (desiredStructureToggle) {
        desiredStructureToggle.disabled = false;
    }
    if (desiredStructureEdgeModeSelect) {
        desiredStructureEdgeModeSelect.disabled = false;
    }
    syncChunkControlsVisibility();
    syncHalfRangeForScenario();
}

export function syncGuidanceBackendCompatibility(preferredSource = "runtime") {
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

export function syncAllBackendsToggle() {
    if (!allBackendsToggle) {
        return;
    }
    const allC = [
        ekfBackendSelect.value,
        guidanceBackendSelect.value,
        guidanceRuntimeBackendSelect.value,
    ].every((backend) => backend === "c");
    const target = allC ? "Python" : "C";
    allBackendsToggle.textContent = `Set all to ${target}`;
    allBackendsToggle.setAttribute("aria-label", `Set all backends to ${target}`);
}

export function toggleAllBackends() {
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

export function setPrimaryButtonState(status) {
    if (state.activeRunStatus === status) {
        return;
    }
    state.activeRunStatus = status;
    if (status === "running") {
        startButton.textContent = "Pause";
        setInteractiveControlsDisabled(true);
        return;
    }
    if (status === "paused") {
        startButton.textContent = "Resume";
        setInteractiveControlsDisabled(true);
        return;
    }
    if (status === "playing") {
        startButton.textContent = "Pause";
        setInteractiveControlsDisabled(true);
        return;
    }
    if (status === "playback_paused") {
        startButton.textContent = "Resume";
        setInteractiveControlsDisabled(true);
        return;
    }
    if (status === "submitting") {
        startButton.textContent = "Pause";
        setInteractiveControlsDisabled(true);
        return;
    }
    startButton.textContent = "Start simulation";
    setInteractiveControlsDisabled(false);
    syncChunkControlsVisibility();
}

export function shouldIgnoreButtonStateUpdate(nextStatus) {
    if (state.activeRunStatus === "paused" && nextStatus === "running") {
        return true;
    }
    return ["playing", "playback_paused"].includes(state.activeRunStatus) && ["running", "completed"].includes(nextStatus);
}
