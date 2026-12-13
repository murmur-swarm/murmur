// Config presets persisted in localStorage.

import {
    desiredStructureToggle,
    desiredStructureEdgeModeSelect,
    formationLossToggle,
    presetNameInput,
    presetSelect,
} from "./dom.js?v=20260911a";
import { presetStorageKey } from "./state.js?v=20260911a";
import { appendOption, buildRunPayload, applyPayloadToForm } from "./controls.js?v=20260911a";
import { renderError } from "./hud.js?v=20260911a";

function getSavedPresets() {
    try {
        const raw = window.localStorage.getItem(presetStorageKey);
        if (!raw) {
            return {};
        }
        const parsed = JSON.parse(raw);
        return parsed && typeof parsed === "object" ? parsed : {};
    } catch {
        return {};
    }
}

function setSavedPresets(presets) {
    window.localStorage.setItem(presetStorageKey, JSON.stringify(presets));
}

export function migrateLegacyPreset(preset) {
    if (!preset || typeof preset !== "object" || !("loss_type" in preset)) {
        return { preset, migrated: false };
    }

    const legacyMetric = String(preset.loss_type).toLowerCase();
    const evaluationMetric = {
        mae: "mae",
        mse: "rmse",
    }[legacyMetric];
    if (!evaluationMetric) {
        throw new Error(`Unsupported legacy loss_type '${preset.loss_type}'.`);
    }

    const migratedPreset = {
        ...preset,
        evaluation_metric: evaluationMetric,
    };
    delete migratedPreset.loss_type;
    return { preset: migratedPreset, migrated: true };
}

export function refreshPresetSelect() {
    const presets = getSavedPresets();
    presetSelect.replaceChildren();
    appendOption(presetSelect, "", "Select preset");
    Object.keys(presets)
        .sort((left, right) => left.localeCompare(right))
        .forEach((name) => appendOption(presetSelect, name));
}

export function saveCurrentPreset() {
    const name = presetNameInput.value.trim();
    if (!name) {
        renderError({ type: "PresetError", message: "Preset name is required before saving." });
        return;
    }

    const presets = getSavedPresets();
    presets[name] = {
        ...buildRunPayload(),
        show_desired_structure_overlay: Boolean(desiredStructureToggle.checked),
        desired_structure_edge_mode: desiredStructureEdgeModeSelect?.value === "complete"
            ? "complete"
            : "outline",
        show_formation_loss: Boolean(formationLossToggle.checked),
    };
    setSavedPresets(presets);
    refreshPresetSelect();
    presetSelect.value = name;
    renderError(null);
}

export function loadSelectedPreset() {
    const selectedName = presetSelect.value;
    if (!selectedName) {
        renderError({ type: "PresetError", message: "Choose a preset to load." });
        return;
    }

    const presets = getSavedPresets();
    const preset = presets[selectedName];
    if (!preset) {
        renderError({ type: "PresetError", message: "Selected preset was not found." });
        refreshPresetSelect();
        return;
    }

    let migrated;
    try {
        migrated = migrateLegacyPreset(preset);
    } catch (error) {
        renderError({ type: "PresetMigrationError", message: error.message });
        return;
    }

    if (migrated.migrated) {
        presets[selectedName] = migrated.preset;
        setSavedPresets(presets);
    }
    applyPayloadToForm(migrated.preset);
    presetNameInput.value = selectedName;
    renderError(
        migrated.migrated
            ? {
                type: "PresetMigration",
                message: "Legacy loss_type was migrated to evaluation_metric and the preset was saved.",
            }
            : null,
    );
}

export function deleteSelectedPreset() {
    const selectedName = presetSelect.value;
    if (!selectedName) {
        renderError({ type: "PresetError", message: "Choose a preset to delete." });
        return;
    }

    const presets = getSavedPresets();
    delete presets[selectedName];
    setSavedPresets(presets);
    refreshPresetSelect();
    if (presetNameInput.value.trim() === selectedName) {
        presetNameInput.value = "";
    }
    renderError(null);
}
