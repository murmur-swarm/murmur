// Realtime XY plot: auto-fitting view bounds, axes, desired-structure overlay,
// scale circle, trails, points, and FPS estimation.

import {
    plot,
    cameraPresetButtons,
    plotCameraControls,
    resetCameraButton,
    spatialDimensionSelect,
} from "./dom.js?v=20260911a";
import { createSvgNode } from "./format.js?v=20260911a";
import { updateHud } from "./hud.js?v=20260911a";
import {
    state,
    plotPadding,
    plotInnerSpan,
    fpsDisplayIntervalMs,
    boundsLerpFactor,
    boundsSnapThreshold,
    trailMaxFrames,
} from "./state.js?v=20260911a";

const PREDEFINED_STRUCTURES_2D = {
    line: [[0.0, 0.0], [1.0, 0.0]],
    collinear_triple: [[0.0, 0.0], [0.5, 0.0], [1.0, 0.0]],
    triangle: [[0.0, 0.0], [1.0, 0.0], [0.5, 0.866]],
    square: [[0.0, 0.0], [0.707107, 0.0], [0.707107, 0.707107], [0.0, 0.707107]],
    pentagon: [[0.0, 0.0], [0.618034, 0.0], [0.809017, 0.587785], [0.309017, 0.951057], [-0.190983, 0.587785]],
    hexagon: [[0.0, 0.0], [0.5, 0.0], [0.75, 0.433013], [0.5, 0.866025], [0.0, 0.866025], [-0.25, 0.433013]],
    hexagram: [
        [0.0, 0.0], [0.288677, 0.0], [0.433016, 0.249994], [0.288677, 0.499989], [0.0, 0.499989], [-0.144339, 0.249994],
        [0.144339, -0.249994], [0.577355, 0.0], [0.577355, 0.499989], [0.144339, 0.749983], [-0.288677, 0.499989], [-0.288677, 0.0],
    ],
    hexagram_with_leader: [
        [0.0, 0.0], [-0.144339, -1.749983], [0.144338, -1.749983], [0.288677, -1.499989], [0.144338, -1.249994], [-0.144339, -1.249994],
        [-0.288678, -1.499989], [0.0, -1.999977], [0.433016, -1.749983], [0.433016, -1.249994], [0.0, -1.0], [-0.433016, -1.249994],
        [-0.433016, -1.749983],
    ],
    dodecagon: [
        [0.0, 0.0], [-0.0669875, 0.25], [-0.25, 0.4330125], [-0.5, 0.5], [-0.75, 0.4330125], [-0.9330125, 0.25],
        [-1.0, 0.0], [-0.9330125, -0.25], [-0.75, -0.4330125], [-0.5, -0.5], [-0.25, -0.4330125], [-0.0669875, -0.25],
    ],
    pyramid: [[0.0, 0.0], [0.707107, 0.0], [0.707107, 0.707107], [0.0, 0.707107], [0.353553, 0.353553]],
    dodecahedron: [
        [0.0, 0.0], [0.0, 0.0], [0.0, 0.577350], [0.0, 0.577350], [0.577350, 0.0], [0.577350, 0.0], [0.577350, 0.577350],
        [0.577350, 0.577350], [0.288675, 0.110264], [0.110264, -0.178411], [-0.178411, 0.288675], [0.288675, 0.110264],
        [0.110264, 0.755761], [0.755761, 0.288675], [0.288675, 0.467086], [0.467086, -0.178411], [-0.178411, 0.288675],
        [0.288675, 0.467086], [0.467086, 0.755761], [0.755761, 0.288675],
    ],
    triangular_pyramid_two_layers: [
        [0.0, 0.0], [0.866025, 0.0], [0.433013, 0.75], [0.433013, 0.25], [0.216506, 0.125], [0.649519, 0.125], [0.433013, 0.5],
    ],
};

const PREDEFINED_STRUCTURES_3D = {
    pyramid: [
        [0.0, 0.0, 0.0], [0.707107, 0.0, 0.0], [0.707107, 0.707107, 0.0],
        [0.0, 0.707107, 0.0], [0.353553, 0.353553, 0.707107],
    ],
    triangular_pyramid_two_layers: [
        [0.0, 0.0, 0.0], [0.866025, 0.0, 0.0], [0.433013, 0.75, 0.0],
        [0.433013, 0.25, 0.866025], [0.216506, 0.125, 0.433013],
        [0.649519, 0.125, 0.433013], [0.433013, 0.5, 0.433013],
    ],
    dodecahedron: [
        [0, 0, 0], [0, 0, 0.57735], [0, 0.57735, 0], [0, 0.57735, 0.57735],
        [0.57735, 0, 0], [0.57735, 0, 0.57735], [0.57735, 0.57735, 0], [0.57735, 0.57735, 0.57735],
        [0.288675, 0.110264, -0.178411], [0.110264, -0.178411, 0.288675], [-0.178411, 0.288675, 0.110264],
        [0.288675, 0.110264, 0.755761], [0.110264, 0.755761, 0.288675], [0.755761, 0.288675, 0.110264],
        [0.288675, 0.467086, -0.178411], [0.467086, -0.178411, 0.288675], [-0.178411, 0.288675, 0.467086],
        [0.288675, 0.467086, 0.755761], [0.467086, 0.755761, 0.288675], [0.755761, 0.288675, 0.467086],
    ],
};

const DEFAULT_CAMERA_3D = Object.freeze({ yaw: -0.65, pitch: 0.5, zoom: 1, panX: 0, panY: 0 });
const CAMERA_PRESETS_3D = Object.freeze({
    xy: Object.freeze({ yaw: 0, pitch: 0 }),
    xz: Object.freeze({ yaw: 0, pitch: Math.PI / 2 }),
    yz: Object.freeze({ yaw: Math.PI / 2, pitch: Math.PI / 2 }),
    iso: Object.freeze({ yaw: Math.PI / 4, pitch: Math.acos(1 / Math.sqrt(3)) }),
});

function isThreeDimensional() {
    if (state.runMetadata?.spatial_dimension) {
        return state.runMetadata.spatial_dimension === "3d";
    }
    return spatialDimensionSelect?.value === "3d";
}

export function resetCamera3d() {
    state.camera3d = { ...DEFAULT_CAMERA_3D };
    scheduleRender();
}

export function setCameraPreset3d(preset) {
    const orientation = CAMERA_PRESETS_3D[preset];
    if (!orientation) {
        return;
    }
    state.camera3d = { ...state.camera3d, ...orientation };
    scheduleRender();
}

function roleClassSuffix(index) {
    const role = state.pointRoles?.[index];
    return role ? ` role-${role}` : "";
}

let axesLayer = null;
let desiredStructureLayer = null;
let desiredStructurePath = null;
let desiredStructureGeometryKey = null;
let scaleCircleLayer = null;
let trailsLayer = null;
let pointsLayer = null;
let pointCircles = [];
let pointLabels = [];
let trailLines = [];

function discardLayers() {
    axesLayer = null;
    desiredStructureLayer = null;
    desiredStructurePath = null;
    desiredStructureGeometryKey = null;
    scaleCircleLayer = null;
    trailsLayer = null;
    pointsLayer = null;
    pointCircles = [];
    pointLabels = [];
    trailLines = [];
}

function ensureLayers() {
    if (axesLayer && axesLayer.isConnected) {
        return;
    }
    plot.replaceChildren();
    axesLayer = createSvgNode("g");
    desiredStructureLayer = createSvgNode("g");
    scaleCircleLayer = createSvgNode("g");
    trailsLayer = createSvgNode("g");
    pointsLayer = createSvgNode("g");
    plot.append(axesLayer, desiredStructureLayer, scaleCircleLayer, trailsLayer, pointsLayer);
    pointCircles = [];
    pointLabels = [];
    trailLines = [];
}

export function renderEmptyPlot(message = "Press Start to stream positions") {
    plot.replaceChildren();
    discardLayers();
    plot.classList.remove("is-3d", "is-dragging");
    delete plot.dataset.projection;
    if (plotCameraControls) {
        plotCameraControls.hidden = true;
    }
    const label = createSvgNode("text");
    label.setAttribute("x", "360");
    label.setAttribute("y", "360");
    label.setAttribute("class", "plot-empty");
    label.setAttribute("text-anchor", "middle");
    label.textContent = message;
    plot.appendChild(label);
}

export function resetViewState() {
    state.currentViewBounds = null;
    state.targetViewBounds = null;
    state.latestPoints = null;
    state.latestCommunicationEnabled = null;
    state.pointRoles = null;
    state.structureDescriptor = null;
    state.camera3d = { ...DEFAULT_CAMERA_3D };
    state.trail = [];
    state.renderScheduled = false;
    state.lastFrameTimestampMs = null;
    state.smoothedFps = 0;
    state.displayedFps = 0;
    state.lastFpsDisplayMs = 0;
    renderEmptyPlot();
    updateHud(0, Number(state.fieldDefaults.dt ?? 0), 0);
}

function communicationMask(points, communicationEnabled = null) {
    return points.map((_, index) => communicationEnabled?.[index] !== false);
}

function pushTrailFrame(points, communicationEnabled = null) {
    const visible = communicationMask(points, communicationEnabled);
    state.trail.push(points.map((point, index) => (
        visible[index] ? [Number(point[0]), Number(point[1]), Number(point[2] ?? 0)] : null
    )));
    if (state.trail.length > trailMaxFrames) {
        state.trail.shift();
    }
}

function buildSquareBounds(minX, maxX, minY, maxY) {
    const width = Math.max(maxX - minX, 1);
    const height = Math.max(maxY - minY, 1);
    const squareSpan = Math.max(width, height);
    const margin = Math.max(squareSpan * 0.18, 1);
    const paddedSpan = squareSpan + margin * 2;

    let paddedMinX = minX - margin;
    let paddedMaxX = maxX + margin;
    let paddedMinY = minY - margin;
    let paddedMaxY = maxY + margin;

    if (paddedMaxX - paddedMinX < paddedSpan) {
        paddedMaxX = paddedMinX + paddedSpan;
    }
    if (paddedMaxY - paddedMinY < paddedSpan) {
        paddedMaxY = paddedMinY + paddedSpan;
    }

    return {
        minX: paddedMinX,
        maxX: paddedMaxX,
        minY: paddedMinY,
        maxY: paddedMaxY,
    };
}

export function updateTargetBounds(points, communicationEnabled = null, { recordTrail = true } = {}) {
    if (!points || points.length === 0) {
        return;
    }

    if (recordTrail) {
        pushTrailFrame(points, communicationEnabled);
    }
    if (isThreeDimensional()) {
        state.latestPoints = points;
        state.latestCommunicationEnabled = communicationEnabled;
        state.targetViewBounds = { minX: -1, maxX: 1, minY: -1, maxY: 1 };
        state.currentViewBounds = { ...state.targetViewBounds };
        return;
    }
    const visible = communicationMask(points, communicationEnabled);
    const visiblePoints = points.filter((_, index) => visible[index]);
    if (visiblePoints.length === 0) {
        return;
    }
    const xs = visiblePoints.map((point) => point[0]);
    const ys = visiblePoints.map((point) => point[1]);
    state.targetViewBounds = buildSquareBounds(
        Math.min(...xs),
        Math.max(...xs),
        Math.min(...ys),
        Math.max(...ys),
    );

    if (!state.currentViewBounds) {
        state.currentViewBounds = { ...state.targetViewBounds };
    }
}

function animateBoundsStep() {
    if (!state.currentViewBounds || !state.targetViewBounds) {
        return false;
    }

    let didChange = false;
    for (const key of ["minX", "maxX", "minY", "maxY"]) {
        const currentValue = state.currentViewBounds[key];
        const targetValue = state.targetViewBounds[key];
        const delta = targetValue - currentValue;
        if (Math.abs(delta) <= boundsSnapThreshold) {
            state.currentViewBounds[key] = targetValue;
            continue;
        }
        state.currentViewBounds[key] = currentValue + delta * boundsLerpFactor;
        didChange = true;
    }

    return didChange;
}

function scaleX(value) {
    const span = Math.max(state.currentViewBounds.maxX - state.currentViewBounds.minX, 1e-9);
    return ((value - state.currentViewBounds.minX) / span) * plotInnerSpan + plotPadding;
}

function scaleY(value) {
    const span = Math.max(state.currentViewBounds.maxY - state.currentViewBounds.minY, 1e-9);
    return 720 - (((value - state.currentViewBounds.minY) / span) * plotInnerSpan + plotPadding);
}

function addLine(x1, y1, x2, y2, className) {
    const line = createSvgNode("line");
    line.setAttribute("x1", String(x1));
    line.setAttribute("y1", String(y1));
    line.setAttribute("x2", String(x2));
    line.setAttribute("y2", String(y2));
    line.setAttribute("class", className);
    axesLayer.appendChild(line);
}

function addText(x, y, text, className, anchor = "middle") {
    const label = createSvgNode("text");
    label.setAttribute("x", String(x));
    label.setAttribute("y", String(y));
    label.setAttribute("class", className);
    label.setAttribute("text-anchor", anchor);
    label.textContent = text;
    axesLayer.appendChild(label);
}

function niceGridStep(span, targetIntervals = 10) {
    const roughStep = Math.max(Math.abs(span) / targetIntervals, 1e-9);
    const magnitude = 10 ** Math.floor(Math.log10(roughStep));
    const normalized = roughStep / magnitude;
    if (normalized < 1.5) return magnitude;
    if (normalized < 3.5) return 2 * magnitude;
    if (normalized < 7.5) return 5 * magnitude;
    return 10 * magnitude;
}

function formatCoordinate(value, step) {
    const decimals = Math.max(0, Math.min(6, -Math.floor(Math.log10(step))));
    return Number(value.toFixed(decimals)).toString();
}

function renderAxes() {
    if (!state.currentViewBounds) {
        return;
    }

    axesLayer.replaceChildren();
    const left = plotPadding;
    const right = plotPadding + plotInnerSpan;
    const top = plotPadding;
    const bottom = plotPadding + plotInnerSpan;

    addLine(left, bottom, right, bottom, "axis-line");
    addLine(left, top, left, bottom, "axis-line");

    const xSpan = state.currentViewBounds.maxX - state.currentViewBounds.minX;
    const ySpan = state.currentViewBounds.maxY - state.currentViewBounds.minY;
    const gridStep = niceGridStep(Math.max(xSpan, ySpan));
    const gridValues = (min, max) => {
        const start = Math.floor(min / gridStep) * gridStep;
        const end = Math.ceil(max / gridStep) * gridStep;
        return Array.from(
            { length: Math.round((end - start) / gridStep) + 1 },
            (_, index) => start + index * gridStep,
        );
    };
    const xTickValues = gridValues(state.currentViewBounds.minX, state.currentViewBounds.maxX);
    const yTickValues = gridValues(state.currentViewBounds.minY, state.currentViewBounds.maxY);

    xTickValues.forEach((value) => {
        if (value < state.currentViewBounds.minX || value > state.currentViewBounds.maxX) {
            return;
        }
        const x = scaleX(value);
        addLine(x, top, x, bottom, "axis-grid");
        addLine(x, bottom, x, bottom + 8, "axis-tick");
        addText(x, bottom + 24, formatCoordinate(value, gridStep), "axis-label");
    });

    yTickValues.forEach((value) => {
        if (value < state.currentViewBounds.minY || value > state.currentViewBounds.maxY) {
            return;
        }
        const y = scaleY(value);
        addLine(left, y, right, y, "axis-grid");
        addLine(left - 8, y, left, y, "axis-tick");
        addText(left - 12, y + 4, formatCoordinate(value, gridStep), "axis-label", "end");
    });
    addText((left + right) / 2, bottom + 48, "X (m)", "axis-title");
    const yTitle = createSvgNode("text");
    yTitle.setAttribute("x", "20");
    yTitle.setAttribute("y", String((top + bottom) / 2));
    yTitle.setAttribute("class", "axis-title");
    yTitle.setAttribute("text-anchor", "middle");
    yTitle.setAttribute("transform", `rotate(-90 20 ${(top + bottom) / 2})`);
    yTitle.textContent = "Y (m)";
    axesLayer.appendChild(yTitle);
}

export function updateApproxFps() {
    const now = performance.now();
    if (state.lastFrameTimestampMs != null) {
        const deltaMs = Math.max(now - state.lastFrameTimestampMs, 1);
        const instantaneousFps = 1000 / deltaMs;
        state.smoothedFps =
            state.smoothedFps === 0 ? instantaneousFps : state.smoothedFps * 0.75 + instantaneousFps * 0.25;
    }
    state.lastFrameTimestampMs = now;
    if (state.displayedFps === 0 || now - state.lastFpsDisplayMs >= fpsDisplayIntervalMs) {
        state.displayedFps = state.smoothedFps;
        state.lastFpsDisplayMs = now;
    }
    return state.displayedFps;
}

function resizePool(pool, layer, count, tagName) {
    while (pool.length < count) {
        const node = createSvgNode(tagName);
        pool.push(node);
        layer.appendChild(node);
    }
    while (pool.length > count) {
        pool.pop().remove();
    }
}

function renderTrails(pointCount, communicationEnabled = null) {
    if (!state.displayOptions.showTrails) {
        resizePool(trailLines, trailsLayer, 0, "polyline");
        return;
    }
    resizePool(trailLines, trailsLayer, pointCount, "polyline");
    const visible = communicationMask(
        Array.from({ length: pointCount }, () => null),
        communicationEnabled,
    );
    trailLines.forEach((trail, index) => {
        const coords = [];
        if (visible[index]) {
            for (let frameIndex = state.trail.length - 1; frameIndex >= 0; frameIndex -= 1) {
                const frame = state.trail[frameIndex];
                const position = frame[index];
                if (!position) {
                    break;
                }
                coords.unshift(`${scaleX(position[0])},${scaleY(position[1])}`);
            }
        }
        trail.setAttribute("points", coords.length >= 2 ? coords.join(" ") : "");
        trail.setAttribute("class", `trail${roleClassSuffix(index)}`);
    });
}

function renderScaleCircle(points, communicationEnabled = null) {
    scaleCircleLayer.replaceChildren();
    const visible = communicationMask(points, communicationEnabled);
    const visiblePoints = points.filter((_, index) => visible[index]);
    if (!state.displayOptions.showScaleCircle || !state.currentViewBounds || !visiblePoints.length) {
        return;
    }

    const meanX = visiblePoints.reduce((sum, point) => sum + Number(point[0]), 0) / visiblePoints.length;
    const meanY = visiblePoints.reduce((sum, point) => sum + Number(point[1]), 0) / visiblePoints.length;
    const radiusWorld = Math.max(Number(state.currentStructureScale) || 0, 0) / 2;
    const span = Math.max(state.currentViewBounds.maxX - state.currentViewBounds.minX, 1e-9);
    const radiusPx = (radiusWorld / span) * plotInnerSpan;

    const circle = createSvgNode("circle");
    circle.setAttribute("class", "scale-circle");
    circle.setAttribute("cx", String(scaleX(meanX)));
    circle.setAttribute("cy", String(scaleY(meanY)));
    circle.setAttribute("r", String(radiusPx));
    scaleCircleLayer.appendChild(circle);
}

function buildRegularPolygon(nPoints) {
    return Array.from({ length: nPoints }, (_, index) => {
        const angle = (index / nPoints) * Math.PI * 2;
        return [0.5 * Math.cos(angle), 0.5 * Math.sin(angle)];
    });
}

function buildLinePoints(nPoints) {
    return Array.from({ length: nPoints }, (_, index) => [index - ((nPoints - 1) / 2), 0]);
}

function cycleEdges(pointCount, order = null) {
    const indexes = order ?? Array.from({ length: pointCount }, (_, index) => index);
    return indexes.map((index, position) => [index, indexes[(position + 1) % indexes.length]]);
}

function consecutiveEdges(pointCount) {
    return Array.from({ length: Math.max(pointCount - 1, 0) }, (_, index) => [index, index + 1]);
}

function completeEdges(pointCount) {
    const edges = [];
    for (let start = 0; start < pointCount - 1; start += 1) {
        for (let end = start + 1; end < pointCount; end += 1) {
            edges.push([start, end]);
        }
    }
    return edges;
}

const OUTLINE_EDGES_BY_PREDEFINED_STRUCTURE = Object.freeze({
    line: [[0, 1]],
    collinear_triple: [[0, 1], [1, 2]],
    triangle: cycleEdges(3),
    square: cycleEdges(4),
    pentagon: cycleEdges(5),
    hexagon: cycleEdges(6),
    dodecagon: cycleEdges(12),
    hexagram: cycleEdges(12, [0, 11, 5, 10, 4, 9, 3, 8, 2, 7, 1, 6]),
    hexagram_with_leader: [
        [0, 10],
        ...cycleEdges(12, [0, 11, 5, 10, 4, 9, 3, 8, 2, 7, 1, 6])
            .map(([start, end]) => [start + 1, end + 1]),
    ],
    pyramid: [
        [0, 1], [1, 2], [2, 3], [3, 0],
        [0, 4], [1, 4], [2, 4], [3, 4],
    ],
    triangular_pyramid_two_layers: [
        [0, 1], [1, 2], [2, 0], [4, 5], [5, 6], [6, 4],
        [0, 4], [1, 5], [2, 6], [4, 3], [5, 3], [6, 3],
    ],
    dodecahedron: [
        [0, 8], [0, 9], [0, 10], [1, 9], [1, 11], [1, 16],
        [2, 10], [2, 12], [2, 14], [3, 12], [3, 16], [3, 17],
        [4, 8], [4, 13], [4, 15], [5, 11], [5, 15], [5, 19],
        [6, 13], [6, 14], [6, 18], [7, 17], [7, 18], [7, 19],
        [8, 14], [9, 15], [10, 16], [11, 17], [12, 18], [13, 19],
    ],
});

function desiredStructureEdges(pointCount) {
    if (state.displayOptions.desiredStructureEdgeMode === "complete") {
        return completeEdges(pointCount);
    }
    const descriptor = state.structureDescriptor;
    if (!descriptor) {
        return [];
    }
    if (descriptor.kind === "regular_polygon") {
        return cycleEdges(pointCount);
    }
    if (descriptor.kind === "line") {
        return consecutiveEdges(pointCount);
    }
    if (descriptor.kind !== "predefined") {
        return [];
    }
    return (OUTLINE_EDGES_BY_PREDEFINED_STRUCTURE[descriptor.name] ?? [])
        .filter(([start, end]) => start < pointCount && end < pointCount);
}

function getDesiredStructurePoints() {
    const descriptor = state.structureDescriptor;
    if (!descriptor || typeof descriptor !== "object") {
        return [];
    }
    if (descriptor.kind === "predefined") {
        return PREDEFINED_STRUCTURES_2D[descriptor.name] ?? [];
    }
    if (descriptor.kind === "regular_polygon" && Number.isInteger(descriptor.n_points) && descriptor.n_points >= 3) {
        return buildRegularPolygon(descriptor.n_points);
    }
    if (descriptor.kind === "line" && Number.isInteger(descriptor.n_points) && descriptor.n_points >= 2) {
        return buildLinePoints(descriptor.n_points);
    }
    return [];
}

function computeMean(points) {
    if (!points.length) {
        return [0, 0];
    }
    return [
        points.reduce((sum, [x]) => sum + Number(x), 0) / points.length,
        points.reduce((sum, [, y]) => sum + Number(y), 0) / points.length,
    ];
}

function resolveDesiredAnchorIndex(pointCount) {
    const algorithmIndex = Array.isArray(state.pointRoles)
        ? state.pointRoles.findIndex((role) => role === "algorithm")
        : -1;
    if (algorithmIndex >= 0 && algorithmIndex < pointCount) {
        return algorithmIndex;
    }
    return 0;
}

function renderDesiredStructure(points) {
    if (!state.displayOptions.showDesiredStructureOverlay) {
        if (desiredStructureLayer.hasChildNodes()) {
            desiredStructureLayer.replaceChildren();
        }
        return;
    }
    if (!state.currentViewBounds || !points.length) {
        desiredStructureLayer.replaceChildren();
        return;
    }

    const basePoints = getDesiredStructurePoints();
    if (!basePoints.length) {
        desiredStructureLayer.replaceChildren();
        return;
    }

    const livePoints2d = points.map((point) => [Number(point[0]), Number(point[1])]);
    const pointCount = Math.min(basePoints.length, livePoints2d.length);
    if (pointCount === 0) {
        desiredStructureLayer.replaceChildren();
        return;
    }

    const selectedBase = basePoints.slice(0, pointCount);
    const desiredMean = computeMean(selectedBase);
    const centeredBase = selectedBase.map(([x, y]) => [x - desiredMean[0], y - desiredMean[1]]);
    const liveMean = computeMean(livePoints2d.slice(0, pointCount));
    const anchorIndex = resolveDesiredAnchorIndex(pointCount);
    const desiredAnchor = centeredBase[anchorIndex];
    const liveAnchor = [
        livePoints2d[anchorIndex][0] - liveMean[0],
        livePoints2d[anchorIndex][1] - liveMean[1],
    ];

    let rotation = 0;
    const desiredNorm = Math.hypot(desiredAnchor[0], desiredAnchor[1]);
    const liveNorm = Math.hypot(liveAnchor[0], liveAnchor[1]);
    if (desiredNorm > 1e-9 && liveNorm > 1e-9) {
        rotation = Math.atan2(liveAnchor[1], liveAnchor[0]) - Math.atan2(desiredAnchor[1], desiredAnchor[0]);
    }

    const geometryKey = JSON.stringify([
        state.structureDescriptor?.kind,
        state.structureDescriptor?.name,
        state.structureDescriptor?.n_points,
        pointCount,
        state.displayOptions.desiredStructureEdgeMode,
    ]);
    if (!desiredStructurePath || desiredStructureGeometryKey !== geometryKey) {
        const commands = [];
        desiredStructureEdges(pointCount).forEach(([startIndex, endIndex]) => {
            const [startX, startY] = centeredBase[startIndex];
            const [endX, endY] = centeredBase[endIndex];
            commands.push(`M ${startX} ${startY} L ${endX} ${endY}`);
        });
        desiredStructurePath = createSvgNode("path");
        desiredStructurePath.setAttribute("class", "desired-structure-path");
        desiredStructurePath.setAttribute("fill", "none");
        desiredStructurePath.setAttribute("vector-effect", "non-scaling-stroke");
        desiredStructurePath.setAttribute("d", commands.join(" "));
        desiredStructureGeometryKey = geometryKey;
    }

    if (desiredStructurePath.parentNode !== desiredStructureLayer) {
        desiredStructureLayer.replaceChildren(desiredStructurePath);
    }

    const scale = Number(state.currentStructureScale) || 1;
    const xSpan = Math.max(state.currentViewBounds.maxX - state.currentViewBounds.minX, 1e-9);
    const ySpan = Math.max(state.currentViewBounds.maxY - state.currentViewBounds.minY, 1e-9);
    const scaleToX = (plotInnerSpan / xSpan) * scale;
    const scaleToY = (plotInnerSpan / ySpan) * scale;
    const cosine = Math.cos(rotation);
    const sine = Math.sin(rotation);
    const translateX = plotPadding + ((liveMean[0] - state.currentViewBounds.minX) / xSpan) * plotInnerSpan;
    const translateY = 720 - plotPadding - ((liveMean[1] - state.currentViewBounds.minY) / ySpan) * plotInnerSpan;
    desiredStructurePath.setAttribute(
        "transform",
        `matrix(${scaleToX * cosine} ${-scaleToY * sine} ${-scaleToX * sine} ${-scaleToY * cosine} ${translateX} ${translateY})`,
    );
}

function renderPoints(points, communicationEnabled = null) {
    resizePool(pointCircles, pointsLayer, points.length, "circle");
    resizePool(pointLabels, pointsLayer, points.length, "text");

    const visible = communicationMask(points, communicationEnabled);
    points.forEach((point, index) => {
        const x = scaleX(point[0]);
        const y = scaleY(point[1]);

        const circle = pointCircles[index];
        circle.style.display = visible[index] ? "" : "none";
        circle.setAttribute("cx", String(x));
        circle.setAttribute("cy", String(y));
        circle.setAttribute("r", "5");
        circle.setAttribute("class", `point${roleClassSuffix(index)}`);

        const label = pointLabels[index];
        label.style.display = visible[index] ? "" : "none";
        label.setAttribute("x", String(x + 9));
        label.setAttribute("y", String(y - 8));
        label.setAttribute("class", "point-label");
        label.textContent = String(index);
    });
}

function mean3d(points) {
    if (!points.length) {
        return [0, 0, 0];
    }
    return [0, 1, 2].map((axis) => (
        points.reduce((sum, point) => sum + Number(point[axis] ?? 0), 0) / points.length
    ));
}

function rotateRpy(point, rpyDegrees) {
    const [roll, pitch, yaw] = (rpyDegrees ?? [0, 0, 0]).map((value) => Number(value) * Math.PI / 180);
    const [x, y, z] = point;
    const cr = Math.cos(roll); const sr = Math.sin(roll);
    const cp = Math.cos(pitch); const sp = Math.sin(pitch);
    const cy = Math.cos(yaw); const sy = Math.sin(yaw);
    return [
        cy * cp * x + (cy * sp * sr - sy * cr) * y + (cy * sp * cr + sy * sr) * z,
        sy * cp * x + (sy * sp * sr + cy * cr) * y + (sy * sp * cr - cy * sr) * z,
        -sp * x + cp * sr * y + cp * cr * z,
    ];
}

function desiredStructurePoints3d(center) {
    const descriptor = state.structureDescriptor;
    if (!descriptor) {
        return [];
    }
    let base = [];
    if (descriptor.kind === "predefined") {
        base = PREDEFINED_STRUCTURES_3D[descriptor.name]
            ?? (PREDEFINED_STRUCTURES_2D[descriptor.name] ?? []).map(([x, y]) => [x, y, 0]);
    } else if (descriptor.kind === "regular_polygon") {
        base = buildRegularPolygon(descriptor.n_points).map(([x, y]) => [x, y, 0]);
    } else if (descriptor.kind === "line") {
        base = buildLinePoints(descriptor.n_points).map(([x, y]) => [x, y, 0]);
    }
    const scale = Number(state.currentStructureScale) || 1;
    const rotation = state.runMetadata?.structure_rotation_rpy_deg ?? [0, 0, 0];
    const transformed = base.map((point) => rotateRpy(
        point.map((value) => Number(value) * scale),
        rotation,
    ));
    const transformedCenter = mean3d(transformed);
    return transformed.map((point) => point.map((value, axis) => (
        value - transformedCenter[axis] + center[axis]
    )));
}

function maxDistanceFromCenter(points, center) {
    return Math.max(
        ...points.map((point) => Math.hypot(
            Number(point[0]) - center[0],
            Number(point[1]) - center[1],
            Number(point[2] ?? 0) - center[2],
        )),
        0,
    );
}

function createProjection3d(points, minimumRadius = 0) {
    const center = mean3d(points);
    const radius = Math.max(
        maxDistanceFromCenter(points, center),
        minimumRadius,
        0.5,
    );
    const scale = (plotInnerSpan * 0.44 / radius) * state.camera3d.zoom;
    const cy = Math.cos(state.camera3d.yaw); const sy = Math.sin(state.camera3d.yaw);
    const cp = Math.cos(state.camera3d.pitch); const sp = Math.sin(state.camera3d.pitch);
    const project = (point) => {
        const x = Number(point[0]) - center[0];
        const y = Number(point[1]) - center[1];
        const z = Number(point[2] ?? 0) - center[2];
        const yawX = cy * x + sy * y;
        const yawY = -sy * x + cy * y;
        const screenY = cp * yawY + sp * z;
        const depth = -sp * yawY + cp * z;
        return {
            x: 360 + state.camera3d.panX + yawX * scale,
            y: 360 + state.camera3d.panY - screenY * scale,
            depth,
        };
    };
    project.center = center;
    project.scale = scale;
    return project;
}

function appendProjectedLine(layer, project, start, end, className) {
    const a = project(start);
    const b = project(end);
    const line = createSvgNode("line");
    line.setAttribute("x1", String(a.x));
    line.setAttribute("y1", String(a.y));
    line.setAttribute("x2", String(b.x));
    line.setAttribute("y2", String(b.y));
    line.setAttribute("class", className);
    layer.appendChild(line);
    return line;
}

function appendProjectedPolyline(layer, project, points, className) {
    const polyline = createSvgNode("polyline");
    polyline.setAttribute("points", points.map((point) => {
        const projected = project(point);
        return `${projected.x},${projected.y}`;
    }).join(" "));
    polyline.setAttribute("class", className);
    layer.appendChild(polyline);
}

function renderScaleSphere3d(layer, project, center) {
    if (!state.displayOptions.showScaleCircle) {
        return;
    }
    const radius = Math.max(Number(state.currentStructureScale) || 0, 0) / 2;
    if (radius <= 0) {
        return;
    }
    const projectedCenter = project(center);
    const sphere = createSvgNode("g");
    sphere.setAttribute("class", "scale-sphere");
    sphere.dataset.radiusWorld = String(radius);
    sphere.dataset.centerX = String(projectedCenter.x);
    sphere.dataset.centerY = String(projectedCenter.y);

    const outline = createSvgNode("circle");
    outline.setAttribute("class", "scale-sphere-outline");
    outline.setAttribute("cx", String(projectedCenter.x));
    outline.setAttribute("cy", String(projectedCenter.y));
    outline.setAttribute("r", String(radius * project.scale));
    sphere.appendChild(outline);

    const segmentCount = 48;
    const ringAxes = [[0, 1], [0, 2], [1, 2]];
    ringAxes.forEach(([firstAxis, secondAxis]) => {
        const ring = Array.from({ length: segmentCount + 1 }, (_, index) => {
            const angle = (index / segmentCount) * Math.PI * 2;
            const point = [...center];
            point[firstAxis] += Math.cos(angle) * radius;
            point[secondAxis] += Math.sin(angle) * radius;
            return point;
        });
        appendProjectedPolyline(sphere, project, ring, "scale-sphere-ring");
    });
    layer.appendChild(sphere);
}

function renderPlot3d(points, communicationEnabled = null) {
    plot.replaceChildren();
    discardLayers();
    plot.classList.add("is-3d");
    if (plotCameraControls) {
        plotCameraControls.hidden = false;
    }
    const visible = communicationMask(points, communicationEnabled);
    const visiblePoints = points.filter((_, index) => visible[index]);
    const framingPoints = visiblePoints.length ? visiblePoints : points;
    const center = mean3d(framingPoints);
    const desired = state.displayOptions.showDesiredStructureOverlay
        ? desiredStructurePoints3d(center)
        : [];
    const sphereRadius = state.displayOptions.showScaleCircle
        ? Math.max(Number(state.currentStructureScale) || 0, 0) / 2
        : 0;
    const extent = Math.max(
        maxDistanceFromCenter(framingPoints, center),
        sphereRadius,
        1,
    );
    const project = createProjection3d(framingPoints, extent);
    const gridLayer = createSvgNode("g");
    const guideLayer = createSvgNode("g");
    const scaleLayer = createSvgNode("g");
    const targetLayer = createSvgNode("g");
    const trailLayer = createSvgNode("g");
    const pointLayer = createSvgNode("g");
    plot.append(gridLayer, guideLayer, scaleLayer, targetLayer, trailLayer, pointLayer);

    const origin = center;
    const gridStep = niceGridStep(extent * 2);
    const gridHalfCount = Math.max(Math.ceil(extent / gridStep), 5);
    const gridHalfSpan = gridStep * gridHalfCount;
    for (let offsetIndex = -gridHalfCount; offsetIndex <= gridHalfCount; offsetIndex += 1) {
        const offset = offsetIndex * gridStep;
        const lineClass = `grid-3d-line${offsetIndex === 0 ? " grid-3d-major" : ""}`;
        appendProjectedLine(
            gridLayer,
            project,
            [origin[0] - gridHalfSpan, origin[1] + offset, origin[2]],
            [origin[0] + gridHalfSpan, origin[1] + offset, origin[2]],
            lineClass,
        );
        appendProjectedLine(
            gridLayer,
            project,
            [origin[0] + offset, origin[1] - gridHalfSpan, origin[2]],
            [origin[0] + offset, origin[1] + gridHalfSpan, origin[2]],
            lineClass,
        );
    }
    [[1, 0, 0, "X (m)", "axis-3d-x"], [0, 1, 0, "Y (m)", "axis-3d-y"], [0, 0, 1, "Z (m)", "axis-3d-z"]]
        .forEach(([dx, dy, dz, labelText, axisClass]) => {
            const end = [origin[0] + dx * extent, origin[1] + dy * extent, origin[2] + dz * extent];
            appendProjectedLine(guideLayer, project, origin, end, `axis-3d-line ${axisClass}`);
            const projectedEnd = project(end);
            const label = createSvgNode("text");
            label.setAttribute("x", String(projectedEnd.x + 7));
            label.setAttribute("y", String(projectedEnd.y - 7));
            label.setAttribute("class", "axis-3d-label");
            label.textContent = labelText;
            guideLayer.appendChild(label);
        });

    renderScaleSphere3d(scaleLayer, project, center);

    if (desired.length) {
        desiredStructureEdges(desired.length).forEach(([start, end]) => {
            const line = appendProjectedLine(targetLayer, project, desired[start], desired[end], "desired-structure-path");
            line.dataset.startIndex = String(start);
            line.dataset.endIndex = String(end);
        });
    }

    if (state.displayOptions.showTrails) {
        points.forEach((_, pointIndex) => {
            if (!visible[pointIndex]) {
                return;
            }
            let segment = [];
            const appendSegment = () => {
                if (segment.length < 2) {
                    segment = [];
                    return;
                }
                const trail = createSvgNode("polyline");
                trail.setAttribute(
                    "points",
                    segment.map((point) => {
                        const { x, y } = project(point);
                        return `${x},${y}`;
                    }).join(" "),
                );
                trail.setAttribute("class", `trail${roleClassSuffix(pointIndex)}`);
                trailLayer.appendChild(trail);
                segment = [];
            };
            state.trail.forEach((frame) => {
                const point = frame[pointIndex];
                if (point) {
                    segment.push(point);
                } else {
                    appendSegment();
                }
            });
            appendSegment();
        });
    }

    const projectedPoints = points
        .map((point, index) => ({ index, ...project(point) }))
        .filter(({ index }) => visible[index])
        .sort((a, b) => a.depth - b.depth);
    projectedPoints.forEach(({ index, x, y, depth }) => {
        const normalizedDepth = Math.max(-1, Math.min(1, depth / extent));
        const circle = createSvgNode("circle");
        circle.setAttribute("cx", String(x));
        circle.setAttribute("cy", String(y));
        circle.setAttribute("r", String(5 + (normalizedDepth + 1) * 1.5));
        circle.setAttribute("class", `point${roleClassSuffix(index)}`);
        circle.setAttribute("opacity", String(0.55 + (normalizedDepth + 1) * 0.2));
        const label = createSvgNode("text");
        label.setAttribute("x", String(x + 9));
        label.setAttribute("y", String(y - 8));
        label.setAttribute("class", "point-label");
        label.textContent = String(index);
        pointLayer.append(circle, label);
    });
    const first = projectedPoints[0] ?? { x: 0, y: 0 };
    const projectedCenter = project(center);
    plot.dataset.projection = JSON.stringify({
        ...state.camera3d,
        firstX: first.x,
        firstY: first.y,
        centerX: projectedCenter.x,
        centerY: projectedCenter.y,
        scale: project.scale,
    });
}

function renderPlot(points, communicationEnabled = null) {
    if (!points || points.length === 0) {
        renderEmptyPlot();
        return;
    }

    state.latestPoints = points;
    state.latestCommunicationEnabled = communicationEnabled;
    if (isThreeDimensional()) {
        renderPlot3d(points, communicationEnabled);
        return;
    }
    plot.classList.remove("is-3d", "is-dragging");
    delete plot.dataset.projection;
    if (plotCameraControls) {
        plotCameraControls.hidden = true;
    }
    ensureLayers();
    renderAxes();
    renderDesiredStructure(points);
    renderScaleCircle(points, communicationEnabled);
    renderTrails(points.length, communicationEnabled);
    renderPoints(points, communicationEnabled);
}

function renderFrame() {
    state.renderScheduled = false;
    if (!state.latestPoints || !state.currentViewBounds) {
        return;
    }

    const shouldContinue = animateBoundsStep();
    renderPlot(state.latestPoints, state.latestCommunicationEnabled);

    if (shouldContinue) {
        scheduleRender();
    }
}

export function scheduleRender() {
    if (state.renderScheduled) {
        return;
    }
    state.renderScheduled = true;
    window.requestAnimationFrame(renderFrame);
}

let activePointerId = null;
let previousPointerPosition = null;
let pointerMode = "rotate";

plot?.addEventListener("pointerdown", (event) => {
    if (!isThreeDimensional()) {
        return;
    }
    activePointerId = event.pointerId;
    previousPointerPosition = { x: event.clientX, y: event.clientY };
    pointerMode = event.shiftKey ? "pan" : "rotate";
    plot.setPointerCapture(event.pointerId);
    plot.classList.add("is-dragging");
    event.preventDefault();
});

plot?.addEventListener("pointermove", (event) => {
    if (event.pointerId !== activePointerId || !previousPointerPosition) {
        return;
    }
    const dx = event.clientX - previousPointerPosition.x;
    const dy = event.clientY - previousPointerPosition.y;
    previousPointerPosition = { x: event.clientX, y: event.clientY };
    if (pointerMode === "pan") {
        state.camera3d.panX += dx;
        state.camera3d.panY += dy;
    } else {
        state.camera3d.yaw += dx * 0.008;
        state.camera3d.pitch = Math.max(-1.45, Math.min(1.45, state.camera3d.pitch + dy * 0.008));
    }
    scheduleRender();
    event.preventDefault();
});

function finishPointerInteraction(event) {
    if (event.pointerId !== activePointerId) {
        return;
    }
    activePointerId = null;
    previousPointerPosition = null;
    plot.classList.remove("is-dragging");
}

plot?.addEventListener("pointerup", finishPointerInteraction);
plot?.addEventListener("pointercancel", finishPointerInteraction);

plot?.addEventListener("wheel", (event) => {
    if (!isThreeDimensional()) {
        return;
    }
    const zoomFactor = Math.exp(-event.deltaY * 0.0015);
    state.camera3d.zoom = Math.max(0.25, Math.min(8, state.camera3d.zoom * zoomFactor));
    scheduleRender();
    event.preventDefault();
}, { passive: false });

resetCameraButton?.addEventListener("click", resetCamera3d);
cameraPresetButtons.forEach((button) => {
    button.addEventListener("click", () => setCameraPreset3d(button.dataset.cameraPreset));
});

spatialDimensionSelect?.addEventListener("change", () => {
    if (!isThreeDimensional() && plotCameraControls) {
        plotCameraControls.hidden = true;
    }
    if (state.latestPoints?.length) {
        updateTargetBounds(state.latestPoints, state.latestCommunicationEnabled, { recordTrail: false });
        scheduleRender();
    }
});
