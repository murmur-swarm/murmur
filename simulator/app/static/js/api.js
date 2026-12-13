// Backend HTTP calls. Run-scoped calls read the active job id from shared state.

import { state } from "./state.js?v=20260911a";

export async function fetchOptions() {
    const response = await fetch("/api/options");
    return response.json();
}

export async function fetchScenarios() {
    const response = await fetch("/api/scenarios");
    if (!response.ok) {
        throw new Error("Unable to load scenarios");
    }
    return response.json();
}

export async function fetchScenario(name) {
    const response = await fetch(`/api/scenarios/${encodeURIComponent(name)}`);
    if (!response.ok) {
        const payload = await response.json();
        throw new Error(payload.detail ?? "Unable to load scenario");
    }
    return response.json();
}

export async function saveScenario(payload) {
    const response = await fetch("/api/scenarios", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(payload),
    });
    const body = await response.json();
    if (!response.ok) {
        const error = new Error(body.detail ?? "Unable to save scenario");
        error.status = response.status;
        error.payload = body;
        throw error;
    }
    return body;
}

export async function deleteScenario(name) {
    const response = await fetch(`/api/scenarios/${encodeURIComponent(name)}`, {
        method: "DELETE",
    });
    const body = await response.json();
    if (!response.ok) {
        const error = new Error(body.detail ?? "Unable to delete scenario");
        error.status = response.status;
        error.payload = body;
        throw error;
    }
    return body;
}

export async function createRun(payload) {
    return fetch("/api/runs", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(payload),
    });
}

export async function fetchRunHistory(jobId) {
    const response = await fetch(`/api/runs/${jobId}/history`);
    if (!response.ok) {
        return null;
    }
    return response.json();
}

export async function fetchRunResult(jobId) {
    const response = await fetch(`/api/runs/${jobId}/result`);
    if (!response.ok) {
        return null;
    }
    return response.json();
}

export async function cancelRun(jobId) {
    if (!jobId) {
        return null;
    }

    const response = await fetch(`/api/runs/${encodeURIComponent(jobId)}/cancel`, {
        method: "POST",
    });
    if (!response.ok) {
        const errorPayload = await response.json();
        throw new Error(errorPayload.detail ?? "Unable to stop run");
    }
    return response.json();
}

export async function pauseActiveRun() {
    if (!state.activeJobId) {
        return null;
    }
    const response = await fetch(`/api/runs/${state.activeJobId}/pause`, {
        method: "POST",
    });
    if (!response.ok) {
        const errorPayload = await response.json();
        throw new Error(errorPayload.detail ?? "Unable to pause run");
    }
    return response.json();
}

export async function resumeActiveRun() {
    if (!state.activeJobId) {
        return null;
    }
    const response = await fetch(`/api/runs/${state.activeJobId}/resume`, {
        method: "POST",
    });
    if (!response.ok) {
        const errorPayload = await response.json();
        throw new Error(errorPayload.detail ?? "Unable to resume run");
    }
    return response.json();
}

export async function acknowledgePlayback() {
    if (!state.activeJobId) {
        return null;
    }
    const response = await fetch(`/api/runs/${state.activeJobId}/playback-ack`, {
        method: "POST",
    });
    if (!response.ok) {
        const errorPayload = await response.json();
        throw new Error(errorPayload.detail ?? "Unable to acknowledge playback");
    }
    return response.json();
}
