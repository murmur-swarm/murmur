// Lightweight SVG loss chart with an active-frame marker and sticky integer axes.

import { lossChart } from "./dom.js?v=20260911a";
import { state } from "./state.js?v=20260911a";
import { createSvgNode } from "./format.js?v=20260911a";

const WIDTH = 720;
const HEIGHT = 240;
const PADDING_LEFT = 74;
const PADDING_RIGHT = 34;
const PADDING_Y = 24;
const X_TICK_TARGET = 6;
const Y_TICK_TARGET = 6;
const DOMAIN_PADDING_RATIO = 0.12;
const STICKY_MARGIN_RATIO = 0.18;

let axesLayer = null;
let seriesLayer = null;
let markerLayer = null;
let scheduledRenderId = null;
let lossExtents = null;
let seriesVersion = 0;
let renderedSeriesKey = null;
let activeFrameIndex = -1;

export function resolveLossMarkerCrossingClass(values, activeIndex, threshold) {
    const lastIndex = Math.max(0, Math.min(Number(activeIndex), values.length - 1));
    const numericThreshold = Number(threshold);
    let crossingClass = "";

    for (let index = 1; index <= lastIndex; index += 1) {
        const previousValue = Number(values[index - 1]);
        const currentValue = Number(values[index]);
        if (!Number.isFinite(previousValue) || !Number.isFinite(currentValue)) {
            continue;
        }
        if (previousValue >= numericThreshold && currentValue < numericThreshold) {
            crossingClass = "loss-marker-crossing-down";
        } else if (previousValue <= numericThreshold && currentValue > numericThreshold) {
            crossingClass = "loss-marker-crossing-up";
        }
    }

    return crossingClass;
}

function ensureLayers() {
    if (axesLayer && seriesLayer && markerLayer) {
        return;
    }
    axesLayer = createSvgNode("g");
    seriesLayer = createSvgNode("g");
    markerLayer = createSvgNode("g");
    lossChart.replaceChildren(axesLayer, seriesLayer, markerLayer);
}

function clearChart(message = "Loss appears here once the run starts.") {
    ensureLayers();
    axesLayer.replaceChildren();
    seriesLayer.replaceChildren();
    markerLayer.replaceChildren();
    const label = createSvgNode("text");
    label.setAttribute("class", "loss-empty");
    label.setAttribute("x", String(WIDTH / 2));
    label.setAttribute("y", String(HEIGHT / 2));
    label.setAttribute("text-anchor", "middle");
    label.textContent = message;
    seriesLayer.appendChild(label);
}

function niceIntegerStep(span, targetTicks) {
    const safeSpan = Math.max(Math.abs(span), 1);
    const roughStep = Math.max(1, Math.ceil(safeSpan / Math.max(targetTicks - 1, 1)));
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

function buildAxisScale(rawMin, rawMax, targetTicks, previousScale = null, { clampMin = null } = {}) {
    const boundedMin = clampMin == null ? rawMin : Math.min(rawMin, clampMin);
    const boundedMax = clampMin == null ? rawMax : Math.max(rawMax, clampMin);

    if (previousScale != null && boundedMin >= previousScale.safeMin && boundedMax <= previousScale.safeMax) {
        return previousScale;
    }

    const rawSpan = Math.max(boundedMax - boundedMin, 1);
    const paddedMin = boundedMin - Math.ceil(rawSpan * DOMAIN_PADDING_RATIO);
    const paddedMax = boundedMax + Math.ceil(rawSpan * DOMAIN_PADDING_RATIO);
    const step = niceIntegerStep(paddedMax - paddedMin, targetTicks);

    let min = Math.floor(paddedMin / step) * step;
    let max = Math.ceil(paddedMax / step) * step;

    if (min === max) {
        max = min + step;
    }
    if (clampMin != null) {
        min = Math.min(min, clampMin);
        max = Math.max(max, clampMin + step);
    }

    const span = Math.max(max - min, step);
    const stickyPadding = Math.min(
        Math.max(step, Math.ceil(span * STICKY_MARGIN_RATIO)),
        Math.floor(span / 2),
    );

    return {
        min,
        max,
        step,
        safeMin: min + stickyPadding,
        safeMax: max - stickyPadding,
        ticks: Array.from(
            { length: Math.floor((max - min) / step) + 1 },
            (_, index) => min + index * step,
        ),
    };
}

function buildXAxisScale(rawMax, targetTicks, previousScale = null) {
    const boundedMax = Math.max(rawMax, 1);

    if (previousScale != null && boundedMax <= previousScale.safeMax) {
        return previousScale;
    }

    const paddedMax = boundedMax + Math.ceil(Math.max(boundedMax, 1) * DOMAIN_PADDING_RATIO);
    const step = niceIntegerStep(paddedMax, targetTicks);
    const max = Math.max(step, Math.ceil(paddedMax / step) * step);
    const stickyPadding = Math.min(
        Math.max(step, Math.ceil(max * STICKY_MARGIN_RATIO)),
        Math.floor(max / 2),
    );

    return {
        min: 0,
        max,
        step,
        safeMin: 0,
        safeMax: Math.max(max - stickyPadding, step),
        ticks: Array.from(
            { length: Math.floor(max / step) + 1 },
            (_, index) => index * step,
        ),
    };
}

function xForValue(value, scale) {
    const span = Math.max(scale.max - scale.min, 1);
    const innerWidth = WIDTH - PADDING_LEFT - PADDING_RIGHT;
    return PADDING_LEFT + ((value - scale.min) / span) * innerWidth;
}

function yForValue(value, scale) {
    const span = Math.max(scale.max - scale.min, 1);
    const innerHeight = HEIGHT - PADDING_Y * 2;
    return HEIGHT - PADDING_Y - ((value - scale.min) / span) * innerHeight;
}

function calculateLossExtents(values) {
    let min = Infinity;
    let max = -Infinity;
    values.forEach((value) => {
        min = Math.min(min, value);
        max = Math.max(max, value);
    });
    return values.length ? { min, max } : null;
}

function buildDownsampledPoints(values, xScale, yScale) {
    const maxPoints = Math.max(2, Math.floor(WIDTH - PADDING_LEFT - PADDING_RIGHT));
    if (values.length <= maxPoints) {
        return values.map((loss, index) => `${xForValue(index, xScale)},${yForValue(loss, yScale)}`);
    }

    const bucketCount = Math.max(1, Math.floor(maxPoints / 2));
    const points = [];
    for (let bucket = 0; bucket < bucketCount; bucket += 1) {
        const start = Math.floor((bucket * values.length) / bucketCount);
        const end = Math.max(start + 1, Math.floor(((bucket + 1) * values.length) / bucketCount));
        let minIndex = start;
        let maxIndex = start;
        for (let index = start + 1; index < Math.min(end, values.length); index += 1) {
            if (values[index] < values[minIndex]) minIndex = index;
            if (values[index] > values[maxIndex]) maxIndex = index;
        }
        const orderedIndices = minIndex <= maxIndex ? [minIndex, maxIndex] : [maxIndex, minIndex];
        orderedIndices.forEach((index) => {
            if (points.at(-1)?.index !== index) {
                points.push({ index, value: values[index] });
            }
        });
    }
    const lastIndex = values.length - 1;
    if (points.at(-1)?.index !== lastIndex) {
        points.push({ index: lastIndex, value: values[lastIndex] });
    }
    return points.map(({ index, value }) => `${xForValue(index, xScale)},${yForValue(value, yScale)}`);
}

function drawAxes(xScale, yScale, threshold) {
    axesLayer.replaceChildren();

    const axisPath = createSvgNode("path");
    axisPath.setAttribute(
        "d",
        `M ${PADDING_LEFT} ${PADDING_Y} L ${PADDING_LEFT} ${HEIGHT - PADDING_Y} L ${WIDTH - PADDING_RIGHT} ${HEIGHT - PADDING_Y}`,
    );
    axisPath.setAttribute("class", "loss-axis");
    axesLayer.appendChild(axisPath);

    yScale.ticks.forEach((tickValue) => {
        const y = yForValue(tickValue, yScale);
        const tick = createSvgNode("line");
        tick.setAttribute("class", "loss-axis-tick");
        tick.setAttribute("x1", String(PADDING_LEFT - 8));
        tick.setAttribute("x2", String(PADDING_LEFT));
        tick.setAttribute("y1", String(y));
        tick.setAttribute("y2", String(y));
        axesLayer.appendChild(tick);

        const label = createSvgNode("text");
        label.setAttribute("class", "loss-axis-label");
        label.setAttribute("x", String(PADDING_LEFT - 14));
        label.setAttribute("y", String(y + 4));
        label.setAttribute("text-anchor", "end");
        label.textContent = String(tickValue);
        axesLayer.appendChild(label);
    });

    const axisTitle = createSvgNode("text");
    axisTitle.setAttribute("class", "loss-axis-title");
    axisTitle.setAttribute("x", "20");
    axisTitle.setAttribute("y", String(HEIGHT / 2));
    axisTitle.setAttribute("text-anchor", "middle");
    axisTitle.setAttribute("transform", `rotate(-90 20 ${HEIGHT / 2})`);
    axisTitle.textContent = "Formation Error (m)";
    axesLayer.appendChild(axisTitle);

    xScale.ticks.forEach((tickValue, index) => {
        const x = xForValue(tickValue, xScale);
        const tick = createSvgNode("line");
        tick.setAttribute("class", "loss-axis-tick");
        tick.setAttribute("x1", String(x));
        tick.setAttribute("x2", String(x));
        tick.setAttribute("y1", String(HEIGHT - PADDING_Y));
        tick.setAttribute("y2", String(HEIGHT - PADDING_Y + 8));
        axesLayer.appendChild(tick);

        const label = createSvgNode("text");
        label.setAttribute("class", "loss-axis-label");
        label.setAttribute("x", String(x));
        label.setAttribute("y", String(HEIGHT - 6));
        label.setAttribute("text-anchor", index === 0 ? "middle" : index === xScale.ticks.length - 1 ? "end" : "middle");
        label.textContent = String(tickValue);
        axesLayer.appendChild(label);
    });

    const thresholdY = yForValue(threshold, yScale);
    const thresholdLine = createSvgNode("line");
    thresholdLine.setAttribute("class", "loss-threshold-line");
    thresholdLine.setAttribute("x1", String(PADDING_LEFT));
    thresholdLine.setAttribute("x2", String(WIDTH - PADDING_RIGHT));
    thresholdLine.setAttribute("y1", String(thresholdY));
    thresholdLine.setAttribute("y2", String(thresholdY));
    axesLayer.appendChild(thresholdLine);

    const thresholdLabel = createSvgNode("text");
    thresholdLabel.setAttribute("class", "loss-threshold-label");
    thresholdLabel.setAttribute("x", String(WIDTH - PADDING_RIGHT - 4));
    thresholdLabel.setAttribute("y", String(thresholdY - 6));
    thresholdLabel.setAttribute("text-anchor", "end");
    thresholdLabel.textContent = `Threshold ${Number(threshold).toFixed(Number.isInteger(threshold) ? 0 : 2)}`;
    axesLayer.appendChild(thresholdLabel);
}

function renderLossChart() {
    if (!state.displayOptions.showFormationLoss) {
        return;
    }
    ensureLayers();
    const values = state.lossHistory ?? [];
    if (!values.length) {
        clearChart();
        return;
    }

    const threshold = Number.isFinite(state.lossThreshold) ? state.lossThreshold : 0.25;
    const extents = lossExtents ?? calculateLossExtents(values);
    lossExtents = extents;
    const rawMin = Math.min(extents?.min ?? threshold, threshold);
    const rawMax = Math.max(extents?.max ?? threshold, threshold);

    const previousScale = state.lossChartScale ?? {};
    const xScale = buildXAxisScale(Math.max(values.length - 1, 1), X_TICK_TARGET, previousScale.x);
    const yScale = buildAxisScale(
        rawMin,
        rawMax,
        Y_TICK_TARGET,
        previousScale.y,
        { clampMin: 0 },
    );
    state.lossChartScale = { x: xScale, y: yScale };

    drawAxes(xScale, yScale, threshold);
    markerLayer.replaceChildren();

    const seriesKey = `${seriesVersion}:${xScale.min}:${xScale.max}:${yScale.min}:${yScale.max}`;
    if (renderedSeriesKey !== seriesKey) {
        const polyline = createSvgNode("polyline");
        polyline.setAttribute("class", "loss-line");
        polyline.setAttribute("points", buildDownsampledPoints(values, xScale, yScale).join(" "));
        seriesLayer.replaceChildren(polyline);
        renderedSeriesKey = seriesKey;
    }

    const activeIndex = Math.max(0, Math.min(activeFrameIndex, values.length - 1));
    const markerX = xForValue(activeIndex, xScale);
    const markerY = yForValue(values[activeIndex], yScale);

    const guide = createSvgNode("line");
    guide.setAttribute("class", "loss-guide");
    guide.setAttribute("x1", String(markerX));
    guide.setAttribute("x2", String(markerX));
    guide.setAttribute("y1", String(PADDING_Y));
    guide.setAttribute("y2", String(HEIGHT - PADDING_Y));
    markerLayer.appendChild(guide);

    const marker = createSvgNode("circle");
    const crossingClass = resolveLossMarkerCrossingClass(values, activeIndex, threshold);
    marker.setAttribute("class", `loss-marker${crossingClass ? ` ${crossingClass}` : ""}`);
    marker.setAttribute("cx", String(markerX));
    marker.setAttribute("cy", String(markerY));
    marker.setAttribute("r", "5");
    markerLayer.appendChild(marker);

    const currentValue = values[activeIndex];
    const markerLabel = createSvgNode("text");
    markerLabel.setAttribute("class", "loss-marker-label");
    const textWidthEstimate = `${currentValue.toFixed(2)}`.length * 7;
    const labelX = Math.min(Math.max(markerX + 10, PADDING_LEFT + 4), WIDTH - PADDING_RIGHT - textWidthEstimate);
    const labelY = markerY <= PADDING_Y + 18 ? markerY + 18 : markerY - 10;
    markerLabel.setAttribute("x", String(labelX));
    markerLabel.setAttribute("y", String(labelY));
    markerLabel.textContent = currentValue.toFixed(2);
    markerLayer.appendChild(markerLabel);
}

function cancelScheduledRender() {
    if (scheduledRenderId != null) {
        window.cancelAnimationFrame(scheduledRenderId);
        scheduledRenderId = null;
    }
}

function scheduleLossChartRender() {
    if (!state.displayOptions.showFormationLoss || scheduledRenderId != null) {
        return;
    }
    scheduledRenderId = window.requestAnimationFrame(() => {
        scheduledRenderId = null;
        renderLossChart();
    });
}

export function resetLossChart(message = "Loss appears here once the run starts.") {
    cancelScheduledRender();
    state.lossHistory = [];
    state.currentLoss = null;
    state.lossChartScale = null;
    state.activeLossJobId = null;
    lossExtents = null;
    seriesVersion += 1;
    renderedSeriesKey = null;
    activeFrameIndex = -1;
    if (state.displayOptions.showFormationLoss) {
        clearChart(message);
    }
}

export function setLossSeries(lossHistory, activeIndex = null, { jobId = null } = {}) {
    cancelScheduledRender();
    state.lossHistory = Array.isArray(lossHistory) ? [...lossHistory] : [];
    state.currentLoss = state.lossHistory.length > 0 ? state.lossHistory[state.lossHistory.length - 1] : null;
    // Replacing the full series means a new run/clip owns the axis domain.
    state.lossChartScale = null;
    state.activeLossJobId = jobId;
    lossExtents = calculateLossExtents(state.lossHistory);
    seriesVersion += 1;
    renderedSeriesKey = null;
    if (activeIndex != null) {
        activeFrameIndex = activeIndex;
    } else if (state.lossHistory.length > 0) {
        activeFrameIndex = Math.min(state.lossHistory.length - 1, Math.max(activeFrameIndex, 0));
    }
    renderLossChart();
}

export function appendLossPoint(lossValue, { jobId = null, iterationCount = null } = {}) {
    const isNewRealtimeSeries =
        (jobId != null && state.activeLossJobId !== jobId)
        || Number(iterationCount) === 1;

    if (isNewRealtimeSeries) {
        state.lossHistory = [];
        state.currentLoss = null;
        state.lossChartScale = null;
        lossExtents = null;
        renderedSeriesKey = null;
        activeFrameIndex = -1;
    }

    if (jobId != null) {
        state.activeLossJobId = jobId;
    }
    const numericLoss = Number(lossValue);
    if (lossValue == null || !Number.isFinite(numericLoss)) {
        if (state.displayOptions.showFormationLoss && !state.lossHistory.length) {
            clearChart();
        }
        return;
    }
    state.currentLoss = numericLoss;
    state.lossHistory ??= [];
    state.lossHistory.push(state.currentLoss);
    lossExtents = lossExtents
        ? { min: Math.min(lossExtents.min, numericLoss), max: Math.max(lossExtents.max, numericLoss) }
        : { min: numericLoss, max: numericLoss };
    seriesVersion += 1;
    activeFrameIndex = state.lossHistory.length - 1;
    scheduleLossChartRender();
}

export function setActiveLossFrame(index) {
    cancelScheduledRender();
    if (!state.lossHistory.length) {
        if (state.displayOptions.showFormationLoss) {
            clearChart();
        }
        return;
    }
    activeFrameIndex = Math.max(0, Math.min(index, state.lossHistory.length - 1));
    renderLossChart();
}

export function syncLossChart() {
    cancelScheduledRender();
    renderLossChart();
}

resetLossChart();
