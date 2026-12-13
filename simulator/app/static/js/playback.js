// Client-side playback engine for buffered position history. Uses an explicit
// playhead (milliseconds into the clip) so playback can be paused, resumed,
// replayed from the start, and seeked to an arbitrary frame.
//
// Two modes:
//   "chunk"    - transient chunk playback (chunked mode); auto-plays and calls
//                onFinish when done so the backend can compute the next chunk.
//   "timeline" - buffered full-run playback; pauses at the last frame (instead
//                of finishing) so the clip stays loaded for replay/seek.

import { statusText } from "./dom.js?v=20260911a";
import { state, createPlaybackState } from "./state.js?v=20260911a";
import { updateTargetBounds, scheduleRender, updateApproxFps } from "./plot.js?v=20260911a";
import { updateHud } from "./hud.js?v=20260911a";
import { setPrimaryButtonState } from "./controls.js?v=20260911a";
import { setActiveLossFrame, setLossSeries } from "./loss_chart.js?v=20260911a";
import { setActivePointErrorFrame, setPointErrorSeries } from "./point_error_chart.js?v=20260911a";

const MAX_CONTINUOUS_TICK_GAP_MS = 100;
const MAX_FRAMES_PER_SCREEN_AT_1X = 2;

export function stopPlayback() {
    if (state.playback.requestId != null) {
        window.cancelAnimationFrame(state.playback.requestId);
    }
    state.playback = createPlaybackState();
}

export function historyByPointToFrames(positionHistory) {
    if (!positionHistory || positionHistory.length === 0) {
        return [];
    }
    const frameCount = positionHistory[0]?.length ?? 0;
    const frames = [];
    for (let frameIndex = 0; frameIndex < frameCount; frameIndex += 1) {
        frames.push(positionHistory.map((pointHistory) => pointHistory[frameIndex]));
    }
    return frames;
}

export function normalizeLossHistory(lossHistory) {
    return Array.isArray(lossHistory) ? lossHistory.map((value) => Number(value)) : [];
}

export function normalizePointErrorHistory(pointErrorHistory) {
    if (!Array.isArray(pointErrorHistory)) {
        return [];
    }
    return pointErrorHistory.map((frame) => (
        Array.isArray(frame) ? frame.map((value) => Number(value)) : []
    ));
}


export function frameCount() {
    return state.playback.frames.length;
}

export function isPlaying() {
    return state.playback.isActive && !state.playback.isPaused;
}

function frameDurationMs() {
    const multiplier = Math.max(Number(state.playback.speedMultiplier ?? state.playbackSpeedMultiplier ?? 1), 0.25);
    return Math.max((state.playback.dt * 1000) / multiplier, 1);
}

function maxTickAdvanceMs() {
    const multiplier = Math.max(Number(state.playback.speedMultiplier ?? state.playbackSpeedMultiplier ?? 1), 0.25);
    const maxFrames = Math.max(1, Math.ceil(multiplier * MAX_FRAMES_PER_SCREEN_AT_1X));
    return frameDurationMs() * maxFrames;
}

function renderFrameAt(index) {
    state.playback.frameIndex = index;
    const framePoints = state.playback.frames[index];
    if (!framePoints) {
        return;
    }
    const communicationEnabled = state.playback.communicationHistory?.[index] ?? null;
    updateTargetBounds(framePoints, communicationEnabled);
    state.latestPoints = framePoints;
    state.latestCommunicationEnabled = communicationEnabled;
    scheduleRender();
    updateHud(index + 1, state.playback.dt, updateApproxFps());
    setActiveLossFrame(index);
    setActivePointErrorFrame(index);
    if (typeof state.playback.onFrame === "function") {
        state.playback.onFrame(index, state.playback.frames.length);
    }
}

function tick(now) {
    if (!state.playback.isActive || state.playback.isPaused) {
        return;
    }
    if (state.playback.lastTickMs == null) {
        state.playback.lastTickMs = now;
    }
    const elapsedMs = now - state.playback.lastTickMs;
    state.playback.lastTickMs = now;

    // A throttled/background tab or a busy render can leave RAF suspended for
    // a long time. Treat that as a paused clock instead of skipping frames to
    // catch up with wall time when rendering resumes.
    if (Number.isFinite(elapsedMs) && elapsedMs >= 0 && elapsedMs <= MAX_CONTINUOUS_TICK_GAP_MS) {
        state.playback.playheadMs += Math.min(elapsedMs, maxTickAdvanceMs());
    }

    const count = state.playback.frames.length;
    const frameDuration = frameDurationMs();
    const index = Math.min(Math.floor(state.playback.playheadMs / frameDuration), count - 1);

    if (index !== state.playback.frameIndex) {
        renderFrameAt(index);
    }

    if (state.playback.playheadMs >= count * frameDuration) {
        reachEnd();
        return;
    }

    state.playback.requestId = window.requestAnimationFrame(tick);
}

function reachEnd() {
    if (state.playback.mode === "chunk") {
        const onFinish = state.playback.onFinish;
        stopPlayback();
        if (typeof onFinish === "function") {
            onFinish();
        }
        return;
    }
    // Timeline mode: stop at the last frame but keep the clip loaded so the user
    // can replay or scrub afterwards.
    state.playback.hasReachedEnd = true;
    state.playback.isPaused = true;
    state.playback.requestId = null;
    state.playback.lastTickMs = null;
    if (typeof state.playback.onEnd === "function") {
        state.playback.onEnd();
    }
}

export function play() {
    if (!state.playback.isActive) {
        return;
    }
    // Restart only after the playhead has actually reached the end. The last
    // frame is rendered for one frame duration before that happens, and a
    // pause/resume during that interval must not restart the clip.
    const count = state.playback.frames.length;
    if (
        state.playback.hasReachedEnd
        || state.playback.playheadMs >= count * frameDurationMs()
    ) {
        state.playback.playheadMs = 0;
        state.playback.frameIndex = -1;
        state.playback.hasReachedEnd = false;
    }
    state.playback.isPaused = false;
    state.playback.lastTickMs = null;
    if (state.playback.requestId != null) {
        window.cancelAnimationFrame(state.playback.requestId);
    }
    state.playback.requestId = window.requestAnimationFrame(tick);
}

export function pause() {
    state.playback.isPaused = true;
    state.playback.lastTickMs = null;
    if (state.playback.requestId != null) {
        window.cancelAnimationFrame(state.playback.requestId);
        state.playback.requestId = null;
    }
}

export function togglePlay() {
    if (isPlaying()) {
        pause();
    } else {
        play();
    }
}

export function seekToFrame(index) {
    if (!state.playback.isActive) {
        return;
    }
    const count = state.playback.frames.length;
    const clamped = Math.max(0, Math.min(Math.round(index), count - 1));
    state.playback.playheadMs = clamped * frameDurationMs();
    state.playback.hasReachedEnd = clamped === count - 1;
    renderFrameAt(clamped);
}

export function loadClip(frames, dt, options = {}) {
    const {
        mode = "timeline",
        onFinish = null,
        onFrame = null,
        onEnd = null,
        autoplay = false,
        lossHistory = [],
        pointErrorHistory = [],
        pointErrorStddevHistory = [],
        communicationHistory = [],
        jobId = null,
        preservePosition = false,
    } = options;
    const previousPlayback = state.playback;
    const previousFrameDuration = frameDurationMs();
    const preservedFramePosition = preservePosition && previousPlayback.isActive
        ? previousPlayback.playheadMs / previousFrameDuration
        : 0;
    const preservedPlaying = preservePosition
        && previousPlayback.isActive
        && !previousPlayback.isPaused;
    const preservedReachedEnd = preservePosition
        && previousPlayback.isActive
        && previousPlayback.hasReachedEnd;
    stopPlayback();
    if (!frames || frames.length === 0) {
        if (typeof onFinish === "function") {
            onFinish();
        }
        return;
    }
    state.playback = {
        ...createPlaybackState(),
        isActive: true,
        isPaused: true,
        frames,
        lossHistory: normalizeLossHistory(lossHistory),
        pointErrorHistory: normalizePointErrorHistory(pointErrorHistory),
        pointErrorStddevHistory: normalizePointErrorHistory(pointErrorStddevHistory),
        communicationHistory: Array.isArray(communicationHistory) ? communicationHistory : [],
        dt,
        frameIndex: -1,
        playheadMs: 0,
        hasReachedEnd: false,
        mode,
        jobId,
        onFinish,
        onFrame,
        onEnd,
        speedMultiplier: state.playbackSpeedMultiplier,
    };
    const initialFramePosition = Math.max(
        0,
        Math.min(preservedFramePosition, frames.length - 1),
    );
    const initialFrameIndex = Math.floor(initialFramePosition);
    state.playback.playheadMs = initialFramePosition * frameDurationMs();
    state.playback.hasReachedEnd = preservedReachedEnd && initialFrameIndex === frames.length - 1;
    setLossSeries(state.playback.lossHistory, initialFrameIndex, { jobId });
    setPointErrorSeries(
        state.playback.pointErrorHistory,
        state.playback.pointErrorStddevHistory,
        initialFrameIndex,
        { jobId },
    );
    renderFrameAt(initialFrameIndex);
    if (autoplay || preservedPlaying) {
        play();
    }
}

export function setPlaybackSpeed(multiplier) {
    const numericMultiplier = Number(multiplier);
    if (!Number.isFinite(numericMultiplier) || numericMultiplier <= 0) {
        return;
    }
    const previousFrameDurationMs = frameDurationMs();
    const framePosition = state.playback.isActive
        ? state.playback.playheadMs / previousFrameDurationMs
        : null;
    state.playbackSpeedMultiplier = numericMultiplier;
    state.playback.speedMultiplier = numericMultiplier;
    if (framePosition != null) {
        state.playback.playheadMs = framePosition * frameDurationMs();
        if (state.playback.lastTickMs != null) {
            state.playback.lastTickMs = performance.now();
        }
    }
}

// --- Chunked-mode helpers (transient playback driven by the main button) ---

export function startHistoryPlayback(
    positionHistory,
    dt,
    onFinish,
    lossHistory = [],
    pointErrorHistory = [],
    pointErrorStddevHistory = [],
    communicationHistory = [],
) {
    const frames = historyByPointToFrames(positionHistory);
    if (frames.length === 0) {
        if (typeof onFinish === "function") {
            onFinish();
        }
        return;
    }
    loadClip(frames, dt, {
        mode: "chunk",
        onFinish,
        autoplay: true,
        lossHistory,
        pointErrorHistory,
        pointErrorStddevHistory,
        communicationHistory,
    });
    setPrimaryButtonState("playing");
}

export function pauseLocalPlayback() {
    if (!state.playback.isActive || state.playback.isPaused) {
        return;
    }
    pause();
    setPrimaryButtonState("playback_paused");
    statusText.textContent = "Playback paused.";
}

export function resumeLocalPlayback() {
    if (!state.playback.isActive || !state.playback.isPaused) {
        return;
    }
    play();
    setPrimaryButtonState("playing");
    if (state.activePlaybackMode === "chunked") {
        statusText.textContent = "Playing buffered chunk...";
    } else {
        statusText.textContent = "Playing full run...";
    }
}

document.addEventListener("visibilitychange", () => {
    if (document.hidden && isPlaying()) {
        state.playback.lastTickMs = null;
    }
});
