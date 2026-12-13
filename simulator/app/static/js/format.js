// Pure formatting and small DOM/SVG helpers with no app-state dependencies.

export function parseMaybeNumber(value) {
    if (value === "") {
        return null;
    }
    const numeric = Number(value);
    return Number.isNaN(numeric) ? null : numeric;
}

export function formatSimTime(frameCount, dt) {
    const totalMilliseconds = Math.round(Number(frameCount) * Number(dt) * 1000);
    if (totalMilliseconds <= 60_000) {
        return `${(totalMilliseconds / 1000).toFixed(3)} s`;
    }

    const minutes = Math.floor(totalMilliseconds / 60_000);
    const remainingSeconds = (totalMilliseconds % 60_000) / 1000;
    return `${minutes}:${remainingSeconds.toFixed(3).padStart(6, "0")} min`;
}

export function formatCoordinate(value) {
    return Number(value).toFixed(3);
}

export function formatChunkSimulationSeconds(value) {
    return String(Number(value.toFixed(12)));
}

export function createSvgNode(tagName) {
    return document.createElementNS("http://www.w3.org/2000/svg", tagName);
}

// Turn a raw config value (e.g. "local_pair_relative_ekf", "mds") into a
// human-friendly dropdown label ("Local pair relative EKF", "MDS"). The
// underlying option value is kept unchanged for the backend.
const LABEL_ACRONYMS = {
    mds: "MDS",
    ekf: "EKF",
    mae: "MAE",
    rmse: "RMSE",
    aps011: "APS011",
    prf64: "PRF64",
};

export function prettifyLabel(value) {
    const words = String(value)
        .split("_")
        .map((word) => LABEL_ACRONYMS[word.toLowerCase()] ?? word);
    const label = words.join(" ");
    return label.charAt(0).toUpperCase() + label.slice(1);
}
