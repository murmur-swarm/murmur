// Playback timeline UI for buffered full-run history: Play/Pause, Replay (from
// the start, no recompute) and a frame scrubber for seeking to any frame.

import {
    timeline,
    playButton,
    replayButton,
    playbackSpeedSlider,
    playbackSpeedValue,
    frameSlider,
    frameReadout,
} from "./dom.js?v=20260911a";
import { state, playbackSpeedOptions } from "./state.js?v=20260911a";
import { loadClip, play, pause, togglePlay, seekToFrame, isPlaying, historyByPointToFrames, setPlaybackSpeed } from "./playback.js?v=20260911a";

function speedLabel(multiplier) {
    return `x${Number(multiplier).toString().replace(/\.0$/, "")}`;
}

function updateSpeedUi() {
    if (!playbackSpeedSlider || !playbackSpeedValue) {
        return;
    }
    const index = playbackSpeedOptions.findIndex((option) => option === state.playbackSpeedMultiplier);
    playbackSpeedSlider.value = String(index >= 0 ? index : 2);
    playbackSpeedValue.textContent = speedLabel(state.playbackSpeedMultiplier);
}

function setPlayButtonLabel() {
    if (!playButton) {
        return;
    }
    playButton.textContent = isPlaying() ? "⏸ Pause" : "▶ Play";
}

function updateReadout(index, count) {
    if (!frameReadout) {
        return;
    }
    frameReadout.textContent = `${index + 1} / ${count}`;
}

function onFrame(index, count) {
    // Keep the scrubber and readout in sync with the advancing playhead.
    frameSlider.value = String(index);
    updateReadout(index, count);
    setPlayButtonLabel();
}

function onEnd() {
    // Playback paused at the final frame; reflect that on the button.
    setPlayButtonLabel();
}

export function hideTimeline() {
    if (timeline) {
        timeline.hidden = true;
    }
    state.bufferedClip = null;
}

export function showTimeline(
    positionHistory,
    dt,
    {
        autoplay = false,
        startAtEnd = false,
        lossHistory = [],
        pointErrorHistory = [],
        pointErrorStddevHistory = [],
        communicationHistory = [],
        jobId = null,
    } = {},
) {
    const frames = historyByPointToFrames(positionHistory);
    if (frames.length === 0) {
        hideTimeline();
        return;
    }

    const preservePosition = jobId != null
        && state.playback.isActive
        && state.playback.mode === "timeline"
        && state.playback.jobId === jobId;

    state.bufferedClip = {
        frames,
        dt,
        lossHistory,
        pointErrorHistory,
        pointErrorStddevHistory,
        communicationHistory,
        jobId,
    };
    loadClip(frames, dt, {
        mode: "timeline",
        autoplay,
        onFrame,
        onEnd,
        lossHistory,
        pointErrorHistory,
        pointErrorStddevHistory,
        communicationHistory,
        jobId,
        preservePosition,
    });

    if (frameSlider) {
        frameSlider.min = "0";
        frameSlider.max = String(frames.length - 1);
    }
    if (preservePosition) {
        // loadClip has already restored the scrubber via the onFrame callback.
    } else if (startAtEnd && !autoplay) {
        seekToFrame(frames.length - 1);
    } else {
        if (frameSlider) {
            frameSlider.value = "0";
        }
        updateReadout(0, frames.length);
    }
    setPlayButtonLabel();
    updateSpeedUi();
    if (timeline) {
        timeline.hidden = false;
    }
}

export function initTimeline() {
    updateSpeedUi();
    if (playButton) {
        playButton.addEventListener("click", () => {
            togglePlay();
            setPlayButtonLabel();
        });
    }
    if (replayButton) {
        replayButton.addEventListener("click", () => {
            seekToFrame(0);
            play();
            setPlayButtonLabel();
        });
    }
    if (frameSlider) {
        frameSlider.addEventListener("input", () => {
            pause();
            seekToFrame(Number(frameSlider.value));
            setPlayButtonLabel();
        });
    }
    if (playbackSpeedSlider) {
        playbackSpeedSlider.addEventListener("input", () => {
            const nextMultiplier = playbackSpeedOptions[Number(playbackSpeedSlider.value)] ?? 1;
            setPlaybackSpeed(nextMultiplier);
            updateSpeedUi();
        });
    }
}
