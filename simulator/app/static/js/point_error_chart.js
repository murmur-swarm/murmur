// Lightweight SVG histogram for per-point error with a live summary line.

import {
    pointErrorChart,
    pointErrorScaleDecreaseButton,
    pointErrorScaleIncreaseButton,
    pointErrorScaleAutoButton,
} from "./dom.js?v=20260911a";
import { state } from "./state.js?v=20260911a";
import { createSvgNode } from "./format.js?v=20260911a";

const WIDTH = 720;
const HEIGHT = 240;
const PADDING_LEFT = 74;
const PLOT_RIGHT = 640;
const PADDING_Y = 24;
const Y_TICK_TARGET = 5;
const DOMAIN_PADDING_RATIO = 0.12;
const DISABLED_MESSAGE = "Point error is disabled.";
const PLOT_CLIP_ID = "point-error-plot-clip";

let axesLayer = null;
let barsLayer = null;
let averageLayer = null;
let deviationLayer = null;
let valueLabelsLayer = null;
let scheduledRenderId = null;
let activeFrameIndex = -1;

function ensureLayers() {
    if (axesLayer?.isConnected && barsLayer?.isConnected && averageLayer?.isConnected && deviationLayer?.isConnected && valueLabelsLayer?.isConnected) {
        return;
    }
    axesLayer = createSvgNode("g");
    barsLayer = createSvgNode("g");
    averageLayer = createSvgNode("g");
    deviationLayer = createSvgNode("g");
    valueLabelsLayer = createSvgNode("g");
    const defs = createSvgNode("defs");
    const clipPath = createSvgNode("clipPath");
    clipPath.setAttribute("id", PLOT_CLIP_ID);
    const clipRect = createSvgNode("rect");
    clipRect.setAttribute("x", String(PADDING_LEFT));
    clipRect.setAttribute("y", String(PADDING_Y));
    clipRect.setAttribute("width", String(PLOT_RIGHT - PADDING_LEFT));
    clipRect.setAttribute("height", String(HEIGHT - PADDING_Y * 2));
    clipPath.appendChild(clipRect);
    defs.appendChild(clipPath);
    [barsLayer, deviationLayer, averageLayer].forEach((layer) => {
        layer.setAttribute("clip-path", `url(#${PLOT_CLIP_ID})`);
    });
    pointErrorChart.replaceChildren(defs, axesLayer, barsLayer, deviationLayer, valueLabelsLayer, averageLayer);
}

function clearChart(message = "Point error appears here once the run starts.") {
    ensureLayers();
    axesLayer.replaceChildren();
    barsLayer.replaceChildren();
    averageLayer.replaceChildren();
    deviationLayer.replaceChildren();
    valueLabelsLayer.replaceChildren();
    const label = createSvgNode("text");
    label.setAttribute("class", "point-error-empty");
    label.setAttribute("x", String(WIDTH / 2));
    label.setAttribute("y", String(HEIGHT / 2));
    label.setAttribute("text-anchor", "middle");
    label.textContent = message;
    barsLayer.appendChild(label);
}

function niceStep(span, targetTicks) {
    const safeSpan = Math.max(Math.abs(span), Number.EPSILON);
    const roughStep = safeSpan / Math.max(targetTicks - 1, 1);
    const magnitude = 10 ** Math.floor(Math.log10(roughStep));
    const normalized = roughStep / magnitude;
    if (normalized <= 1) {
        return magnitude;
    }
    if (normalized <= 2) {
        return 2 * magnitude;
    }
    if (normalized <= 5) {
        return 5 * magnitude;
    }
    return 10 * magnitude;
}

function buildYAxisScale(rawMax) {
    const boundedMax = Math.max(Number(rawMax) || 0, 0);
    if (boundedMax <= 1) {
        return buildYAxisScaleFromMax(1, 0.2);
    }
    const paddedMax = boundedMax * (1 + DOMAIN_PADDING_RATIO);
    const step = niceStep(paddedMax, Y_TICK_TARGET);
    const max = Math.max(step, Math.ceil(paddedMax / step) * step);
    return buildYAxisScaleFromMax(max, step);
}

function buildYAxisScaleFromMax(max, step) {
    const safeStep = Math.max(Number(step) || 0, 1e-9);
    const safeMax = Math.max(Number(max) || safeStep, safeStep);
    return {
        min: 0,
        max: safeMax,
        step: safeStep,
        ticks: Array.from({ length: Math.round(safeMax / safeStep) + 1 }, (_, index) => index * safeStep),
    };
}

function xForIndex(index, count) {
    const innerWidth = PLOT_RIGHT - PADDING_LEFT;
    const slotWidth = innerWidth / Math.max(count, 1);
    return PADDING_LEFT + slotWidth * index;
}

function yForValue(value, scale) {
    const span = Math.max(scale.max - scale.min, Number.EPSILON);
    const innerHeight = HEIGHT - PADDING_Y * 2;
    return HEIGHT - PADDING_Y - ((value - scale.min) / span) * innerHeight;
}

function drawAxes(yScale, count) {
    axesLayer.replaceChildren();

    const axisPath = createSvgNode("path");
    axisPath.setAttribute(
        "d",
        `M ${PADDING_LEFT} ${PADDING_Y} L ${PADDING_LEFT} ${HEIGHT - PADDING_Y} L ${PLOT_RIGHT} ${HEIGHT - PADDING_Y}`,
    );
    axisPath.setAttribute("class", "point-error-axis");
    axesLayer.appendChild(axisPath);

    yScale.ticks.forEach((tickValue) => {
        const y = yForValue(tickValue, yScale);
        const tick = createSvgNode("line");
        tick.setAttribute("class", "point-error-axis-tick");
        tick.setAttribute("x1", String(PADDING_LEFT - 8));
        tick.setAttribute("x2", String(PADDING_LEFT));
        tick.setAttribute("y1", String(y));
        tick.setAttribute("y2", String(y));
        axesLayer.appendChild(tick);

        const label = createSvgNode("text");
        label.setAttribute("class", "point-error-axis-label");
        label.setAttribute("x", String(PADDING_LEFT - 14));
        label.setAttribute("y", String(y + 4));
        label.setAttribute("text-anchor", "end");
        label.textContent = String(Number(Number(tickValue).toPrecision(4)));
        axesLayer.appendChild(label);
    });

    const axisTitle = createSvgNode("text");
    axisTitle.setAttribute("class", "point-error-axis-title");
    axisTitle.setAttribute("x", "20");
    axisTitle.setAttribute("y", String(HEIGHT / 2));
    axisTitle.setAttribute("text-anchor", "middle");
    axisTitle.setAttribute("transform", `rotate(-90 20 ${HEIGHT / 2})`);
    axisTitle.textContent = "Point Error (m)";
    axesLayer.appendChild(axisTitle);

    for (let index = 0; index < count; index += 1) {
        const slotLeft = xForIndex(index, count);
        const nextLeft = xForIndex(index + 1, count);
        const center = slotLeft + ((nextLeft - slotLeft) / 2);
        const label = createSvgNode("text");
        label.setAttribute("class", "point-error-axis-label");
        label.setAttribute("x", String(center));
        label.setAttribute("y", String(HEIGHT - 6));
        label.setAttribute("text-anchor", "middle");
        label.textContent = `P${index}`;
        axesLayer.appendChild(label);
    }
}

function renderPointErrorChart() {
    ensureLayers();
    if (!state.displayOptions.showPointError) {
        clearChart(DISABLED_MESSAGE);
        return;
    }
    const history = state.pointErrorHistory ?? [];
    if (!history.length) {
        clearChart();
        return;
    }

    const activeIndex = Math.max(0, Math.min(activeFrameIndex, history.length - 1));
    const pointErrors = history[activeIndex] ?? [];
    const pointStddevs = state.pointErrorStddevHistory?.[activeIndex] ?? [];
    if (!pointErrors.length) {
        clearChart();
        return;
    }

    const isRmse = state.runMetadata?.evaluation_metric === "rmse";
    const meanPointError = isRmse
        ? Math.sqrt(pointErrors.reduce((sum, value) => sum + (value ** 2), 0) / pointErrors.length)
        : pointErrors.reduce((sum, value) => sum + value, 0) / pointErrors.length;
    state.currentPointErrors = [...pointErrors];
    state.currentMeanPointError = meanPointError;

    const visibleStddev = (index) => {
        const rawValue = pointStddevs[index];
        const value = Number(rawValue);
        return !isRmse && rawValue != null && Number.isFinite(value) && value >= 0
            ? value
            : null;
    };
    const maxValue = Math.max(
        ...pointErrors.map((value, index) => value + (visibleStddev(index) ?? 0)),
        meanPointError,
    );
    const yScale = state.pointErrorChartScaleMode === "auto"
        ? buildYAxisScale(maxValue)
        : (state.pointErrorChartScale ?? buildYAxisScale(maxValue));
    state.pointErrorChartScale = yScale;

    drawAxes(yScale, pointErrors.length);
    barsLayer.replaceChildren();
    averageLayer.replaceChildren();
    deviationLayer.replaceChildren();
    valueLabelsLayer.replaceChildren();

    const innerWidth = PLOT_RIGHT - PADDING_LEFT;
    const slotWidth = innerWidth / Math.max(pointErrors.length, 1);
    const barWidth = Math.max(slotWidth * 0.62, 12);
    const plotBottom = HEIGHT - PADDING_Y;

    pointErrors.forEach((value, index) => {
        const slotLeft = xForIndex(index, pointErrors.length);
        const x = slotLeft + ((slotWidth - barWidth) / 2);
        const y = yForValue(value, yScale);
        const centerX = x + barWidth / 2;
        const rect = createSvgNode("rect");
        rect.setAttribute("class", "point-error-bar");
        rect.setAttribute("x", String(x));
        rect.setAttribute("y", String(y));
        rect.setAttribute("width", String(barWidth));
        rect.setAttribute("height", String(Math.max(plotBottom - y, 0)));
        rect.setAttribute("rx", "5");
        barsLayer.appendChild(rect);

        const stddev = visibleStddev(index);
        if (stddev != null) {
            const lowerY = yForValue(Math.max(value - stddev, 0), yScale);
            const upperY = yForValue(value + stddev, yScale);
            const whisker = createSvgNode("line");
            whisker.setAttribute("class", "point-error-whisker");
            whisker.setAttribute("x1", String(centerX));
            whisker.setAttribute("x2", String(centerX));
            whisker.setAttribute("y1", String(lowerY));
            whisker.setAttribute("y2", String(upperY));
            deviationLayer.appendChild(whisker);
            [lowerY, upperY].forEach((capY) => {
                const cap = createSvgNode("line");
                cap.setAttribute("class", "point-error-whisker-cap");
                cap.setAttribute("x1", String(centerX - 6));
                cap.setAttribute("x2", String(centerX + 6));
                cap.setAttribute("y1", String(capY));
                cap.setAttribute("y2", String(capY));
                deviationLayer.appendChild(cap);
            });
        }

        const label = createSvgNode("text");
        label.setAttribute("class", "point-error-bar-label");
        label.setAttribute("x", String(centerX));
        label.setAttribute("y", String(Math.max(y - 8, PADDING_Y + 12)));
        label.setAttribute("text-anchor", "middle");
        label.textContent = value.toFixed(2);
        valueLabelsLayer.appendChild(label);
    });

    const averageY = yForValue(meanPointError, yScale);
    const averageText = `${isRmse ? "RMS" : "Avg"} ${meanPointError.toFixed(2)}`;
    const averageLine = createSvgNode("line");
    averageLine.setAttribute("class", "point-error-average-line");
    averageLine.setAttribute("x1", String(PADDING_LEFT));
    averageLine.setAttribute("x2", String(PLOT_RIGHT));
    averageLine.setAttribute("y1", String(averageY));
    averageLine.setAttribute("y2", String(averageY));
    averageLayer.appendChild(averageLine);

    const averageLabel = createSvgNode("text");
    averageLabel.setAttribute("class", "point-error-average-label");
    averageLabel.setAttribute("x", String(PLOT_RIGHT + 8));
    averageLabel.setAttribute("y", String(Math.min(Math.max(averageY, PADDING_Y + 12), HEIGHT - PADDING_Y)));
    averageLabel.setAttribute("text-anchor", "start");
    averageLabel.setAttribute("dominant-baseline", "middle");
    averageLabel.textContent = averageText;
    valueLabelsLayer.appendChild(averageLabel);
}

function cancelScheduledRender() {
    if (scheduledRenderId != null) {
        window.cancelAnimationFrame(scheduledRenderId);
        scheduledRenderId = null;
    }
}

function schedulePointErrorChartRender() {
    if (scheduledRenderId != null) {
        return;
    }
    scheduledRenderId = window.requestAnimationFrame(() => {
        scheduledRenderId = null;
        renderPointErrorChart();
    });
}

export function resetPointErrorChart(message = "Point error appears here once the run starts.") {
    cancelScheduledRender();
    state.pointErrorHistory = [];
    state.pointErrorStddevHistory = [];
    state.currentPointErrors = [];
    state.currentMeanPointError = null;
    state.pointErrorChartScale = null;
    state.pointErrorChartScaleMode = "auto";
    state.activePointErrorJobId = null;
    activeFrameIndex = -1;
    clearChart(state.displayOptions.showPointError ? message : DISABLED_MESSAGE);
}

export function setPointErrorSeries(pointErrorHistory, pointErrorStddevHistory = [], activeIndex = null, { jobId = null } = {}) {
    cancelScheduledRender();
    state.pointErrorHistory = Array.isArray(pointErrorHistory)
        ? pointErrorHistory.map((frame) => (Array.isArray(frame) ? [...frame] : []))
        : [];
    state.pointErrorStddevHistory = Array.isArray(pointErrorStddevHistory)
        ? pointErrorStddevHistory.map((frame) => (Array.isArray(frame) ? [...frame] : []))
        : [];
    if (jobId != null && state.activePointErrorJobId !== jobId) {
        state.pointErrorChartScale = null;
        state.pointErrorChartScaleMode = "auto";
    }
    state.activePointErrorJobId = jobId;
    if (activeIndex != null) {
        activeFrameIndex = activeIndex;
    } else if (state.pointErrorHistory.length > 0) {
        activeFrameIndex = Math.min(
            state.pointErrorHistory.length - 1,
            Math.max(activeFrameIndex, 0),
        );
    }
    renderPointErrorChart();
}

export function appendPointErrorFrame(pointErrors, pointStddevs = [], { jobId = null, iterationCount = null } = {}) {
    const isNewRealtimeSeries =
        (jobId != null && state.activePointErrorJobId !== jobId)
        || Number(iterationCount) === 1;

    if (isNewRealtimeSeries) {
        state.pointErrorHistory = [];
        state.pointErrorStddevHistory = [];
        state.pointErrorChartScale = null;
        state.pointErrorChartScaleMode = "auto";
        state.currentPointErrors = [];
        state.currentMeanPointError = null;
        activeFrameIndex = -1;
    }

    if (jobId != null) {
        state.activePointErrorJobId = jobId;
    }
    state.pointErrorHistory ??= [];
    state.pointErrorStddevHistory ??= [];
    state.pointErrorHistory.push(Array.isArray(pointErrors) ? [...pointErrors] : []);
    state.pointErrorStddevHistory.push(Array.isArray(pointStddevs) ? [...pointStddevs] : []);
    activeFrameIndex = state.pointErrorHistory.length - 1;
    schedulePointErrorChartRender();
}

export function setActivePointErrorFrame(index) {
    cancelScheduledRender();
    if (!state.pointErrorHistory.length) {
        clearChart(state.displayOptions.showPointError ? "Point error appears here once the run starts." : DISABLED_MESSAGE);
        return;
    }
    activeFrameIndex = Math.max(0, Math.min(index, state.pointErrorHistory.length - 1));
    renderPointErrorChart();
}

export function syncPointErrorChart() {
    cancelScheduledRender();
    renderPointErrorChart();
}

function rebalanceYAxisScale(max) {
    const safeMax = Math.max(Number(max) || 0, 1e-9);
    const step = niceStep(safeMax, Y_TICK_TARGET);
    return buildYAxisScaleFromMax(Math.ceil(safeMax / step) * step, step);
}

export function adjustPointErrorScale(direction) {
    const currentScale = state.pointErrorChartScale;
    if (!currentScale || !Number.isFinite(Number(direction)) || direction === 0) {
        return;
    }
    state.pointErrorChartScaleMode = "manual";
    const zoomIn = Math.sign(direction) < 0;
    if (zoomIn && currentScale.max <= currentScale.step) {
        state.pointErrorChartScale = buildYAxisScaleFromMax(
            currentScale.step / 2,
            currentScale.step / 2,
        );
    } else {
        if (zoomIn) {
            state.pointErrorChartScale = buildYAxisScaleFromMax(
                Math.max(currentScale.step, currentScale.max - currentScale.step),
                currentScale.step,
            );
        } else {
            state.pointErrorChartScale = rebalanceYAxisScale(
                currentScale.max + currentScale.step,
            );
        }
    }
    renderPointErrorChart();
}

export function restoreAutomaticPointErrorScale() {
    state.pointErrorChartScaleMode = "auto";
    state.pointErrorChartScale = null;
    renderPointErrorChart();
}

pointErrorScaleDecreaseButton?.addEventListener("click", () => adjustPointErrorScale(1));
pointErrorScaleIncreaseButton?.addEventListener("click", () => adjustPointErrorScale(-1));
pointErrorScaleAutoButton?.addEventListener("click", restoreAutomaticPointErrorScale);

resetPointErrorChart();
