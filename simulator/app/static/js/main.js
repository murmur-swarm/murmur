// Application entry point: wires the SSE event stream, DOM event handlers, and
// bootstrap sequence on top of the feature modules.

import {
    form,
    resetButton,
    statusLabel,
    statusText,
    scenarioSelect,
    playbackModeSelect,
    chunkSimulationSecondsInput,
    chunkIterationsInput,
    dtInput,
    presetSelect,
    presetNameInput,
    savePresetButton,
    loadPresetButton,
    deletePresetButton,
    pointErrorToggle,
    formationLossToggle,
    scaleCircleToggle,
    trailsToggle,
    desiredStructureToggle,
    desiredStructureEdgeModeSelect,
    backendPerformanceToggle,
    ekfBackendSelect,
    guidanceBackendSelect,
    guidanceRuntimeBackendSelect,
    allBackendsToggle,
    seedInput,
} from "./dom.js?v=20260911a";
import { state } from "./state.js?v=20260911a";
import {
    createRun,
    cancelRun,
    pauseActiveRun,
    resumeActiveRun,
    acknowledgePlayback,
    fetchRunHistory,
    fetchRunResult,
} from "./api.js?v=20260911a";
import {
    loadOptions,
    buildRunPayload,
    setPrimaryButtonState,
    syncChunkControlsVisibility,
    syncChunkFields,
    syncHalfRangeForScenario,
    syncDisplayOptionsFromControls,
    syncGuidanceBackendCompatibility,
    syncAllBackendsToggle,
    toggleAllBackends,
} from "./controls.js?v=20260911a";
import {
    updateStatus,
    renderError,
    updateHud,
    updateBackendPerformance,
    setBackendPerformanceContext,
    resetBackendPerformance,
    setPlaybackContextFromMetadata,
    renderSummary,
    setMeterProgress,
} from "./hud.js?v=20260911a";
import { resetViewState, updateTargetBounds, scheduleRender, updateApproxFps } from "./plot.js?v=20260911a";
import {
    stopPlayback,
    startHistoryPlayback,
    pauseLocalPlayback,
    resumeLocalPlayback,
} from "./playback.js?v=20260911a";
import { appendLossPoint, resetLossChart, syncLossChart } from "./loss_chart.js?v=20260911a";
import { appendPointErrorFrame, resetPointErrorChart, syncPointErrorChart } from "./point_error_chart.js?v=20260911a";
import { refreshPresetSelect, saveCurrentPreset, loadSelectedPreset, deleteSelectedPreset } from "./presets.js?v=20260911a";
import { initTheme } from "./theme.js?v=20260911a";
import { initTimeline, showTimeline, hideTimeline } from "./timeline.js?v=20260911a";
import { initScenarioEditor } from "./scenario_editor.js?v=20260911a";
import { initMonteCarlo } from "./monte_carlo.js?v=20260911a";
import { initTabs } from "./tabs.js?v=20260911a";

let timelineLoadRevision = 0;
let nextCreateRequestId = 0;
let activeCreateRequest = null;

function closeEventStream() {
    if (state.eventSource) {
        state.eventSource.close();
        state.eventSource = null;
    }
}

function cancelPendingIteration() {
    if (state.iterationRenderRequestId != null) {
        window.cancelAnimationFrame(state.iterationRenderRequestId);
    }
    state.iterationRenderRequestId = null;
    state.pendingIterationPayload = null;
}

function effectiveRunDt() {
    return Number(state.runMetadata?.dt ?? state.fieldDefaults.dt ?? 0);
}

function selectedEvaluationMetric() {
    return state.runMetadata?.evaluation_metric ?? "mae";
}

function selectedMetricHistory(payload, fieldName) {
    return payload?.[fieldName]?.[selectedEvaluationMetric()] ?? [];
}

function renderIterationPayload(payload) {
    updateStatus(payload);
    updateTargetBounds(payload.points, payload.communication_enabled);
    state.latestPoints = payload.points;
    state.latestCommunicationEnabled = payload.communication_enabled ?? null;
    appendLossPoint(payload.evaluation_metrics?.[selectedEvaluationMetric()], {
        jobId: payload.job_id ?? state.activeJobId,
        iterationCount: payload.iteration_count,
    });
    if (state.displayOptions.showPointError) {
        appendPointErrorFrame(
            payload.point_errors_by_metric?.[selectedEvaluationMetric()] ?? [],
            payload.point_error_stddevs ?? [],
            {
                jobId: payload.job_id ?? state.activeJobId,
                iterationCount: payload.iteration_count,
            },
        );
    }
    scheduleRender();
    updateHud(payload.iteration_count, effectiveRunDt(), updateApproxFps());
    updateBackendPerformance(payload.performance);
}

function queueIterationPayload(payload) {
    if (state.activeRunStatus === "paused") {
        return;
    }
    state.pendingIterationPayload = payload;
    if (state.iterationRenderRequestId != null) {
        return;
    }
    state.iterationRenderRequestId = window.requestAnimationFrame(() => {
        state.iterationRenderRequestId = null;
        const latestPayload = state.pendingIterationPayload;
        state.pendingIterationPayload = null;
        if (latestPayload) {
            renderIterationPayload(latestPayload);
        }
    });
}

async function showBufferedHistoryTimeline(jobIdValue, buildMessage) {
    // Fetch the frames computed so far and open the scrubbing timeline.
    // Returns false when there is nothing to show (unknown job / zero frames).
    const loadRevision = ++timelineLoadRevision;
    try {
        const history = await fetchRunHistory(jobIdValue);
        if (loadRevision !== timelineLoadRevision) {
            return false;
        }
        if (!history || !history.frame_count) {
            return false;
        }
        const dt = Number(history.dt ?? state.fieldDefaults.dt ?? 0);
        showTimeline(history.position_history, dt, {
            autoplay: false,
            startAtEnd: true,
            lossHistory: selectedMetricHistory(history, "evaluation_histories"),
            pointErrorHistory: selectedMetricHistory(history, "point_error_histories"),
            pointErrorStddevHistory: history.point_error_stddev_history ?? [],
            communicationHistory: history.communication_history ?? [],
            jobId: jobIdValue,
        });
        statusText.textContent = buildMessage(history.frame_count);
        return true;
    } catch (error) {
        console.error("Failed to load run history", error);
        return false;
    }
}

function setIdleState() {
    timelineLoadRevision += 1;
    cancelPendingIteration();
    stopPlayback();
    hideTimeline();
    syncDisplayOptionsFromControls();
    state.pausedTimelineKey = null;
    state.activeJobId = null;
    state.activePlaybackMode = "realtime";
    state.activePlaybackPhase = "idle";
    state.runMetadata = null;
    statusLabel.textContent = "Idle";
    statusText.textContent = "Submit a run to see live iteration updates, progress, and results here.";
    setMeterProgress(0);
    resetLossChart();
    resetPointErrorChart();
    renderError(null);
    renderSummary(null);
    resetBackendPerformance();
    resetViewState();
    setPrimaryButtonState("idle");
}

function openEventStream(jobIdValue) {
    closeEventStream();
    state.eventSource = new EventSource(`/api/runs/${jobIdValue}/events`);
    let terminalEventHandled = false;

    state.eventSource.addEventListener("metadata", (event) => {
        const payload = JSON.parse(event.data);
        state.runMetadata = payload.metadata ?? {};
        if (
            seedInput
            && (seedInput.value === "" || seedInput.dataset.autoResolved === "true")
            && state.runMetadata.seed != null
        ) {
            seedInput.placeholder = String(state.runMetadata.seed);
            seedInput.value = String(state.runMetadata.seed);
            seedInput.dataset.autoResolved = "true";
        }
        setPlaybackContextFromMetadata(state.runMetadata, "computing");
        setBackendPerformanceContext(state.runMetadata);
    });

    state.eventSource.addEventListener("status", (event) => {
        const payload = JSON.parse(event.data);
        updateStatus(payload);
        updateHud(payload.iteration_count, effectiveRunDt(), state.smoothedFps);
        updateBackendPerformance(payload.performance);
    });

    state.eventSource.addEventListener("iteration", (event) => {
        queueIterationPayload(JSON.parse(event.data));
    });

    state.eventSource.addEventListener("chunk", (event) => {
        const payload = JSON.parse(event.data);
        updateStatus(payload, { allowButton: false });
        updateBackendPerformance(payload.performance);
        statusText.textContent = `Playing chunk ${Number(payload.chunk_index) + 1}...`;
        startHistoryPlayback(
            payload.position_history,
            effectiveRunDt(),
            async () => {
                if (payload.final_chunk) {
                    statusText.textContent = "Finalizing run...";
                } else {
                    statusText.textContent = "Computing next chunk...";
                }
                setPrimaryButtonState("running");
                try {
                    await acknowledgePlayback();
                } catch (error) {
                    renderError({ type: "PlaybackAckError", message: error.message });
                }
            },
            selectedMetricHistory(payload, "evaluation_histories"),
            selectedMetricHistory(payload, "point_error_histories"),
            payload.point_error_stddev_history ?? [],
            payload.communication_history ?? [],
        );
    });

    state.eventSource.addEventListener("paused", async (event) => {
        const payload = JSON.parse(event.data);
        cancelPendingIteration();
        // The stream re-sends a paused snapshot as a heartbeat every ~15s;
        // skip repeats so they do not reset the user's scrub position.
        const pauseKey = `${payload.job_id}:${payload.iteration_count}`;
        if (state.pausedTimelineKey === pauseKey) {
            return;
        }
        state.pausedTimelineKey = pauseKey;

        updateStatus(payload);
        if (payload.points) {
            updateTargetBounds(payload.points, payload.communication_enabled);
            state.latestPoints = payload.points;
            state.latestCommunicationEnabled = payload.communication_enabled ?? null;
            scheduleRender();
        }
        updateHud(payload.iteration_count, effectiveRunDt(), state.smoothedFps);
        updateBackendPerformance(payload.performance);

        // A paused run cannot produce new iteration events. Close the SSE
        // connection while the user scrubs so it does not keep the server
        // alive during a graceful shutdown; Resume opens a fresh stream.
        closeEventStream();

        // Let the user inspect the run so far: scrub backward, then Resume.
        await showBufferedHistoryTimeline(
            payload.job_id,
            (frames) => `Paused after ${frames} frames. Scrub the timeline, then press Resume to continue.`,
        );
        // An in-flight iteration event may land after this handler and flip
        // the label back to RUNNING; reassert the paused state.
        if (state.activeRunStatus === "paused") {
            statusLabel.textContent = "PAUSED";
        }
    });

    state.eventSource.addEventListener("completed", async (event) => {
        if (terminalEventHandled) {
            return;
        }
        terminalEventHandled = true;
        const loadRevision = ++timelineLoadRevision;
        const payload = JSON.parse(event.data);
        cancelPendingIteration();
        updateStatus(payload, { allowButton: false });
        renderSummary(payload.summary);
        stopPlayback();
        if (payload.points) {
            updateTargetBounds(payload.points, payload.communication_enabled);
            state.latestPoints = payload.points;
            state.latestCommunicationEnabled = payload.communication_enabled ?? null;
            scheduleRender();
        }
        updateHud(payload.iteration_count, effectiveRunDt(), state.smoothedFps);
        updateBackendPerformance(payload.performance);
        const completedJobId = payload.job_id;
        state.activeJobId = null;
        state.pausedTimelineKey = null;
        closeEventStream();
        setPrimaryButtonState("completed");
        statusText.textContent = "Run complete. Loading replay history...";

        try {
            const result = await fetchRunResult(completedJobId);
            if (loadRevision !== timelineLoadRevision) {
                return;
            }
            if (result?.metadata && typeof result.metadata === "object") {
                state.runMetadata = {
                    ...(state.runMetadata ?? {}),
                    ...result.metadata,
                };
                setPlaybackContextFromMetadata(state.runMetadata, "completed");
                setBackendPerformanceContext(state.runMetadata);
            }
            if (!result?.position_history?.length) {
                throw new Error("Completed run history is unavailable.");
            }
            const history = result.position_history;
            const frameTotal = history[0]?.length ?? 0;
            const isPostrun = state.runMetadata?.playback_mode === "postrun";
            showTimeline(history, effectiveRunDt(), {
                autoplay: false,
                startAtEnd: !isPostrun,
                lossHistory: selectedMetricHistory(result, "evaluation_histories"),
                pointErrorHistory: selectedMetricHistory(result, "point_error_histories"),
                pointErrorStddevHistory: result.point_error_stddev_history ?? [],
                communicationHistory: result.communication_history ?? [],
                jobId: completedJobId,
            });
            renderSummary(result.summary ?? payload.summary);
            statusText.textContent = isPostrun
                ? `Computed ${frameTotal} frames. Press Play to watch the run.`
                : `Run complete (${frameTotal} frames). Replay or scrub below.`;
        } catch (error) {
            renderError({ type: "ReplayLoadError", message: error.message });
            statusText.textContent = "Run complete, but replay history could not be loaded.";
        }
    });

    state.eventSource.addEventListener("cancelled", async (event) => {
        if (terminalEventHandled) {
            return;
        }
        terminalEventHandled = true;
        timelineLoadRevision += 1;
        const payload = JSON.parse(event.data);
        updateBackendPerformance(payload.performance);
        cancelPendingIteration();
        stopPlayback();
        state.activeJobId = null;
        state.pausedTimelineKey = null;
        setPrimaryButtonState("cancelled");
        closeEventStream();
        statusLabel.textContent = "STOPPED";

        // Offer the partial run for replay/scrubbing instead of discarding it.
        const shown = await showBufferedHistoryTimeline(
            payload.job_id,
            (frames) => `Stopped after ${frames} frames. Replay or scrub below, or start a new run.`,
        );
        if (!shown) {
            statusText.textContent = "Run stopped before any frames were computed.";
        }
    });

    state.eventSource.addEventListener("failed", (event) => {
        if (terminalEventHandled) {
            return;
        }
        terminalEventHandled = true;
        timelineLoadRevision += 1;
        const payload = JSON.parse(event.data);
        cancelPendingIteration();
        stopPlayback();
        setPrimaryButtonState("failed");
        statusLabel.textContent = "FAILED";
        statusText.textContent = "The simulation failed before completion.";
        renderError(payload.error);
        state.activeJobId = null;
        closeEventStream();
    });

    state.eventSource.onerror = () => {
        if (!state.eventSource) {
            return;
        }
        statusText.textContent = "Realtime stream disconnected. You can reset the UI and try again.";
        closeEventStream();
    };
}

form.addEventListener("submit", async (event) => {
    event.preventDefault();

    if (state.activeRunStatus === "playing") {
        pauseLocalPlayback();
        return;
    }
    if (state.activeRunStatus === "playback_paused") {
        resumeLocalPlayback();
        return;
    }
    if (state.activeRunStatus === "running") {
        try {
            const paused = await pauseActiveRun();
            if (paused?.status) {
                state.activePlaybackPhase = paused.playback_phase ?? state.activePlaybackPhase;
                setPrimaryButtonState(paused.status);
            }
        } catch (error) {
            renderError({ type: "PauseError", message: error.message });
        }
        return;
    }
    if (state.activeRunStatus === "paused") {
        // Leave scrub mode cleanly before live rendering takes over again.
        timelineLoadRevision += 1;
        stopPlayback();
        hideTimeline();
        try {
            const resumed = await resumeActiveRun();
            if (resumed?.status) {
                timelineLoadRevision += 1;
                state.pausedTimelineKey = null;
                state.activePlaybackPhase = resumed.playback_phase ?? state.activePlaybackPhase;
                setPrimaryButtonState(resumed.status);
                if (resumed.status === "running" && state.activeJobId) {
                    openEventStream(state.activeJobId);
                }
            }
        } catch (error) {
            renderError({ type: "ResumeError", message: error.message });
        }
        return;
    }

    const payload = buildRunPayload();

    cancelPendingIteration();
    timelineLoadRevision += 1;
    stopPlayback();
    hideTimeline();
    state.pausedTimelineKey = null;
    closeEventStream();
    resetViewState();
    state.runMetadata = null;

    syncDisplayOptionsFromControls();
    state.activePlaybackMode = payload.playback_mode;
    state.activePlaybackPhase = "computing";

    setPrimaryButtonState("submitting");
    statusLabel.textContent = "SUBMITTING";
    statusText.textContent = "Creating background job...";
    renderError(null);
    renderSummary(null);
    resetBackendPerformance();
    resetLossChart("Loss appears here once the run starts.");
    resetPointErrorChart("Point error appears here once the run starts.");
    setMeterProgress(0);

    const createRequest = {
        id: ++nextCreateRequestId,
        stopRequested: false,
    };
    activeCreateRequest = createRequest;
    let response;
    try {
        response = await createRun(payload);
    } catch (error) {
        if (activeCreateRequest !== createRequest) {
            return;
        }
        activeCreateRequest = null;
        if (createRequest.stopRequested) {
            statusLabel.textContent = "STOPPED";
            statusText.textContent = "Run creation failed after Stop; no job was created.";
            setPrimaryButtonState("cancelled");
            renderError({ type: "RequestError", message: error.message });
            return;
        }
        renderError({ type: "RequestError", message: error.message });
        statusLabel.textContent = "ERROR";
        statusText.textContent = "The run request failed. Check the connection and try again.";
        setPrimaryButtonState("idle");
        return;
    }

    if (!response.ok) {
        let errorPayload = {};
        try {
            errorPayload = await response.json();
        } catch {
            errorPayload = {};
        }
        if (activeCreateRequest !== createRequest) {
            return;
        }
        activeCreateRequest = null;
        const detail = errorPayload.detail ?? "Unable to start run";
        renderError({ type: "RequestError", message: JSON.stringify(detail) });
        if (createRequest.stopRequested) {
            statusLabel.textContent = "STOPPED";
            statusText.textContent = "Run creation was stopped and the server rejected the request.";
            setPrimaryButtonState("cancelled");
        } else {
            statusLabel.textContent = "ERROR";
            statusText.textContent = "Fix the request and try again.";
            setPrimaryButtonState("idle");
        }
        return;
    }

    let created;
    try {
        created = await response.json();
    } catch (error) {
        if (activeCreateRequest !== createRequest) {
            return;
        }
        activeCreateRequest = null;
        renderError({ type: "RequestError", message: error.message });
        statusLabel.textContent = createRequest.stopRequested ? "STOPPED" : "ERROR";
        statusText.textContent = "The server response did not include a usable job id.";
        setPrimaryButtonState(createRequest.stopRequested ? "cancelled" : "idle");
        return;
    }

    if (activeCreateRequest !== createRequest) {
        try {
            await cancelRun(created.job_id);
        } catch (error) {
            console.error("Unable to cancel a superseded run", error);
        }
        return;
    }
    activeCreateRequest = null;
    state.activeJobId = created.job_id;
    setPrimaryButtonState("running");
    openEventStream(created.job_id);

    if (createRequest.stopRequested) {
        statusLabel.textContent = "STOPPING";
        statusText.textContent = "Run created; sending the queued Stop request...";
        try {
            await cancelRun(created.job_id);
        } catch (error) {
            renderError({ type: "StopError", message: error.message });
            statusLabel.textContent = "ERROR";
            statusText.textContent = "The created run could not be stopped. Try again.";
        }
    }
});

resetButton.addEventListener("click", async () => {
    if (activeCreateRequest) {
        activeCreateRequest.stopRequested = true;
        cancelPendingIteration();
        stopPlayback();
        closeEventStream();
        setPrimaryButtonState("cancelled");
        statusLabel.textContent = "STOPPED";
        statusText.textContent = "Stop queued. Waiting for the server to identify the run...";
        return;
    }
    if (state.activeJobId) {
        // Active run: request cancellation and keep the stream open; the
        // "cancelled" event will surface the partial history for scrubbing.
        timelineLoadRevision += 1;
        stopPlayback();
        const jobIdToStop = state.activeJobId;
        statusText.textContent = "Stopping...";
        try {
            await cancelRun(jobIdToStop);
        } catch (error) {
            renderError({ type: "StopError", message: error.message });
            statusLabel.textContent = "ERROR";
            statusText.textContent = "The run could not be stopped. Try again.";
            return;
        }
        // The cancelled SSE event may have already been handled during the
        // await (it clears activeJobId); only fall back when the stream is
        // gone AND nobody processed the cancellation.
        if (state.activeJobId === jobIdToStop && !state.eventSource) {
            // Stream already disconnected: recover the partial run directly.
            state.activeJobId = null;
            state.pausedTimelineKey = null;
            setPrimaryButtonState("cancelled");
            statusLabel.textContent = "STOPPED";
            await showBufferedHistoryTimeline(
                jobIdToStop,
                (frames) => `Stopped after ${frames} frames. Replay or scrub below, or start a new run.`,
            );
        }
        return;
    }

    // No active run: Stop acts as a full reset/clear.
    stopPlayback();
    closeEventStream();
    setIdleState();
});

savePresetButton.addEventListener("click", saveCurrentPreset);
loadPresetButton.addEventListener("click", loadSelectedPreset);
deletePresetButton.addEventListener("click", deleteSelectedPreset);
presetSelect.addEventListener("change", () => {
    if (presetSelect.value) {
        presetNameInput.value = presetSelect.value;
    }
});
playbackModeSelect.addEventListener("change", syncChunkControlsVisibility);
guidanceRuntimeBackendSelect.addEventListener("change", () => {
    syncGuidanceBackendCompatibility("runtime");
});
guidanceBackendSelect.addEventListener("change", () => {
    syncGuidanceBackendCompatibility("guidance");
});
ekfBackendSelect.addEventListener("change", syncAllBackendsToggle);
allBackendsToggle.addEventListener("click", toggleAllBackends);
seedInput.addEventListener("input", () => {
    delete seedInput.dataset.autoResolved;
});
scenarioSelect.addEventListener("change", () => syncHalfRangeForScenario({ resetValue: true }));
chunkSimulationSecondsInput.addEventListener("input", () => {
    state.lastChunkInputSource = "simulation_seconds";
    syncChunkFields(state.lastChunkInputSource);
});
chunkIterationsInput.addEventListener("input", () => {
    state.lastChunkInputSource = "iterations";
    syncChunkFields(state.lastChunkInputSource);
});
dtInput.addEventListener("input", () => {
    syncChunkFields(state.lastChunkInputSource);
});
if (pointErrorToggle) {
    pointErrorToggle.addEventListener("change", () => {
        syncDisplayOptionsFromControls();
        syncPointErrorChart();
    });
}
if (formationLossToggle) {
    formationLossToggle.addEventListener("change", () => {
        syncDisplayOptionsFromControls();
        syncLossChart();
    });
}
if (scaleCircleToggle) {
    scaleCircleToggle.addEventListener("change", () => {
        syncDisplayOptionsFromControls();
        scheduleRender();
    });
}
if (trailsToggle) {
    trailsToggle.addEventListener("change", () => {
        syncDisplayOptionsFromControls();
        scheduleRender();
    });
}
if (desiredStructureToggle) {
    desiredStructureToggle.addEventListener("change", () => {
        syncDisplayOptionsFromControls();
        scheduleRender();
    });
}
if (desiredStructureEdgeModeSelect) {
    desiredStructureEdgeModeSelect.addEventListener("change", () => {
        syncDisplayOptionsFromControls();
        scheduleRender();
    });
}
if (backendPerformanceToggle) {
    backendPerformanceToggle.addEventListener("change", syncDisplayOptionsFromControls);
}

initTheme();
initTimeline();
setIdleState();

loadOptions()
    .then(refreshPresetSelect)
    .catch((error) => {
        renderError({ type: "BootstrapError", message: error.message });
        statusLabel.textContent = "ERROR";
        statusText.textContent = "Failed to load simulator options.";
    });

initTabs();

initScenarioEditor().catch((error) => {
    renderError({ type: "ScenarioEditorError", message: error.message });
});

initMonteCarlo().catch((error) => {
    renderError({ type: "MonteCarloError", message: error.message });
});
