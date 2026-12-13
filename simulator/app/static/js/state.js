// Shared constants and the single mutable application state object.
//
// All cross-module mutable state lives on `state` (an object) so that every
// module observes the same values: modules mutate `state.x = ...` rather than
// reassigning exported bindings (which would not propagate across imports).

export const presetStorageKey = "simulator-web-config-presets";
export const plotPadding = 56;
export const plotInnerSpan = 608;
export const fpsDisplayIntervalMs = 200;
export const boundsLerpFactor = 0.18;
export const boundsSnapThreshold = 0.02;
export const trailMaxFrames = 32;
export const playbackSpeedOptions = [0.25, 0.5, 1, 2, 4];

export const numericFieldIds = [
    "seed",
    "structure_scale",
    "dt",
    "control_update_rate_hz",
    "max_iterations",
    "uniform_half_range",
    "loss_threshold",
    "speed_coef",
    "relative_altitude_weight",
    "max_speed",
    "max_acceleration",
    "acceleration_lag_tau",
    "guidance_velocity_noise_std",
    "reconnect_filter_warmup_s",
    "reconnect_ramp_initial_weight",
    "reconnect_ramp_duration_s",
    "distance_noise_std",
    "distance_bias_std",
    "acceleration_noise_std",
    "process_acceleration_std",
    "barometer_noise_std",
    "distance_update_rate_hz",
    "acceleration_update_rate_hz",
    "barometer_update_rate_hz",
    "chunk_simulation_seconds",
    "chunk_iterations",
];

export const transformVectorFields = {
    structure_translation_xyz: [
        "structure_translation_x",
        "structure_translation_y",
        "structure_translation_z",
    ],
    structure_rotation_rpy_deg: [
        "structure_rotation_roll",
        "structure_rotation_pitch",
        "structure_rotation_yaw",
    ],
};

function createPlaybackState() {
    return {
        isActive: false,
        isPaused: false,
        frames: [],
        lossHistory: [],
        pointErrorHistory: [],
        pointErrorStddevHistory: [],
        communicationHistory: [],
        dt: 0,
        frameIndex: -1,
        requestId: null,
        playheadMs: 0,
        lastTickMs: null,
        hasReachedEnd: false,
        mode: "timeline", // "timeline" (buffered, seekable) | "chunk" (transient)
        jobId: null,
        onFinish: null,
        onFrame: null,
        onEnd: null,
        speedMultiplier: 1,
    };
}

export const state = {
    activeJobId: null,
    activeRunStatus: "idle",
    activePlaybackMode: "realtime",
    activePlaybackPhase: "idle",
    eventSource: null,
    runMetadata: null,
    pendingIterationPayload: null,
    iterationRenderRequestId: null,
    fieldDefaults: {},
    scenarioDefaults: {},
    currentViewBounds: null,
    targetViewBounds: null,
    latestPoints: null,
    latestCommunicationEnabled: null,
    lossHistory: [],
    currentLoss: null,
    pointErrorHistory: [],
    pointErrorStddevHistory: [],
    currentPointErrors: [],
    currentMeanPointError: null,
    lossThreshold: 0.25,
    currentStructureScale: 12,
    lossChartScale: null,
    pointErrorChartScale: null,
    pointErrorChartScaleMode: "auto",
    activeLossJobId: null,
    activePointErrorJobId: null,
    pointRoles: null,
    structureDescriptor: null,
    camera3d: {
        yaw: -0.65,
        pitch: 0.5,
        zoom: 1,
        panX: 0,
        panY: 0,
    },
    trail: [],
    bufferedClip: null,
    pausedTimelineKey: null,
    renderScheduled: false,
    lastFrameTimestampMs: null,
    smoothedFps: 0,
    displayedFps: 0,
    lastFpsDisplayMs: 0,
    controlsLocked: false,
    displayOptions: {
        showPointError: false,
        showFormationLoss: false,
        showScaleCircle: false,
        showTrails: true,
        showDesiredStructureOverlay: false,
        desiredStructureEdgeMode: "outline",
        showBackendPerformance: false,
    },
    playbackSpeedMultiplier: 1,
    lastChunkInputSource: "simulation_seconds",
    playback: createPlaybackState(),
};

export { createPlaybackState };
