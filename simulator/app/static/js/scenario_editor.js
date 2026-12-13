// Interactive editor for the complete declarative scenario model.

import {
    deleteScenario,
    fetchScenario,
    fetchScenarios,
    saveScenario,
} from "./api.js?v=20260911a";
import {
    scenarioSelect,
} from "./dom.js?v=20260911a";
import { state } from "./state.js?v=20260911a";

const fieldsRoot = document.getElementById("scenario-editor-fields");
const editorForm = document.getElementById("scenario-editor-form");
const nameInput = document.getElementById("scenario-save-name");
const storageSelect = document.getElementById("scenario-storage-scope");
const cloneSelect = document.getElementById("clone-scenario-select");
const cloneButton = document.getElementById("clone-scenario-button");
const deleteButton = document.getElementById("delete-scenario-button");
const newButton = document.getElementById("new-scenario-button");
const messageBox = document.getElementById("scenario-editor-message");
const overwriteDialog = document.getElementById("overwrite-scenario-dialog");
const overwriteDescription = document.getElementById("overwrite-dialog-description");
const cancelOverwriteButton = document.getElementById("cancel-overwrite-button");
const confirmOverwriteButton = document.getElementById("confirm-overwrite-button");
const deleteDialog = document.getElementById("delete-scenario-dialog");
const deleteDescription = document.getElementById("delete-dialog-description");
const cancelDeleteButton = document.getElementById("cancel-delete-button");
const confirmDeleteButton = document.getElementById("confirm-delete-button");
const successToast = document.getElementById("scenario-success-toast");
const successToastText = document.getElementById("scenario-success-toast-text");
const saveErrorDialog = document.getElementById("scenario-save-error-dialog");
const saveErrorTitle = document.getElementById("save-error-dialog-title");
const operationErrorEyebrow = document.getElementById("operation-error-eyebrow");
const saveErrorDescription = document.getElementById("save-error-dialog-description");
const acknowledgeSaveErrorButton = document.getElementById("acknowledge-save-error-button");

let editorDocument = createEmptyScenario();
let editorOptions = {
    scenarios: [],
    predefined_structures: [],
    max_parameterized_points: 256,
};
let overwriteConfirmationResolver = null;
let deleteConfirmationResolver = null;
let successToastFadeTimer = null;
let successToastHideTimer = null;
let successToastDeadlineMs = null;
let successToastRemainingMs = 0;

const SUCCESS_TOAST_DURATION_MS = 3000;
const SUCCESS_TOAST_FADE_MS = 300;
const SCENARIO_NAME_PATTERN = /^[A-Za-z0-9][A-Za-z0-9_-]{0,63}$/;

function createEmptyMotion(type = "constant_velocity") {
    if (type === "linear_acceleration") {
        return { type, acceleration: [0, 0, 0] };
    }
    if (type === "radial_acceleration") {
        return {
            type,
            acceleration: 1,
            center: [0, 0, 0],
            axis: [0, 0, 1],
            speed_magnitude: null,
        };
    }
    return { type: "constant_velocity", velocity: [0, 0, 0] };
}

function createEmptyPlan() {
    return { initial_mode: "algorithm", manual_motion: null, transitions: [] };
}

function createEmptyScenario() {
    return {
        name: "",
        structure: { kind: "predefined", name: "hexagram" },
        initialization: { mode: "random_uniform_flat", half_range: 12, points: null },
        defaults: createEmptyPlan(),
        point_overrides: [],
    };
}

function createTransition() {
    return {
        when: { type: "iteration_at", iteration: 0 },
        then: {
            type: "set_mode",
            mode: "algorithm",
            manual_motion: null,
            duration: null,
            release: null,
        },
    };
}

function numberValue(value) {
    if (value === "" || value == null) {
        return null;
    }
    const parsed = Number(value);
    return Number.isFinite(parsed) ? parsed : null;
}

function element(tag, className, text) {
    const node = document.createElement(tag);
    if (className) node.className = className;
    if (text != null) node.textContent = text;
    return node;
}

function button(text, className, handler) {
    const node = element("button", className, text);
    node.type = "button";
    node.addEventListener("click", handler);
    return node;
}

function labelControl(labelText, control) {
    const label = element("label");
    label.append(element("span", null, labelText), control);
    return label;
}

function selectControl(options, value, onChange) {
    const select = document.createElement("select");
    options.forEach((optionValue) => {
        const option = document.createElement("option");
        const valuePart = typeof optionValue === "object" ? optionValue.value : optionValue;
        option.value = valuePart;
        option.textContent = typeof optionValue === "object" ? optionValue.label : valuePart;
        select.appendChild(option);
    });
    select.value = value ?? "";
    select.addEventListener("change", () => onChange(select.value));
    return select;
}

function numberControl(
    value,
    onInput,
    { min = null, max = null, step = "any", placeholder = "" } = {},
) {
    const input = document.createElement("input");
    input.type = "number";
    input.step = step;
    input.value = value == null ? "" : String(value);
    input.placeholder = placeholder;
    if (min != null) input.min = String(min);
    if (max != null) input.max = String(max);
    input.addEventListener("input", () => onInput(numberValue(input.value)));
    return input;
}

function textControl(value, onInput, placeholder = "") {
    const input = document.createElement("input");
    input.type = "text";
    input.value = value ?? "";
    input.placeholder = placeholder;
    input.addEventListener("input", () => onInput(input.value));
    return input;
}

function renderVector(title, vector, onChange) {
    const wrapper = element("div", "vector-editor");
    wrapper.appendChild(element("span", "vector-title", title));
    ["X", "Y", "Z"].forEach((axis, index) => {
        wrapper.appendChild(labelControl(
            axis,
            numberControl(vector?.[index] ?? 0, (value) => {
                const next = [...(vector ?? [0, 0, 0])];
                next[index] = value;
                onChange(next);
            }),
        ));
    });
    return wrapper;
}

function renderMotion(motion, onChange) {
    const root = element("div", "motion-editor");
    const resolved = motion ?? createEmptyMotion();
    root.appendChild(labelControl(
        "Motion type",
        selectControl(
            ["constant_velocity", "linear_acceleration", "radial_acceleration"],
            resolved.type,
            (type) => {
                onChange(createEmptyMotion(type));
                renderEditor();
            },
        ),
    ));

    if (resolved.type === "constant_velocity") {
        root.appendChild(renderVector("Velocity", resolved.velocity, (value) => {
            resolved.velocity = value;
            onChange(resolved);
        }));
    } else if (resolved.type === "linear_acceleration") {
        root.appendChild(renderVector("Acceleration", resolved.acceleration, (value) => {
            resolved.acceleration = value;
            onChange(resolved);
        }));
    } else {
        root.append(
            labelControl("Tangential acceleration", numberControl(
                resolved.acceleration,
                (value) => { resolved.acceleration = value; onChange(resolved); },
            )),
            renderVector("Center", resolved.center, (value) => {
                resolved.center = value; onChange(resolved);
            }),
            renderVector("Axis", resolved.axis, (value) => {
                resolved.axis = value; onChange(resolved);
            }),
            labelControl("Speed magnitude (optional)", numberControl(
                resolved.speed_magnitude,
                (value) => { resolved.speed_magnitude = value; onChange(resolved); },
                { min: 0 },
            )),
        );
    }
    return root;
}

function renderPointSelector(
    selector,
    onChange,
    { label = "Target points", allowCurrentPlan = false } = {},
) {
    const grid = element("div", "editor-grid");
    const selectorType = selector?.type ?? (allowCurrentPlan ? "current_plan" : "single");
    const options = allowCurrentPlan
        ? [
            { value: "current_plan", label: "Current plan points" },
            { value: "single", label: "Single point" },
            { value: "list", label: "Point list" },
            { value: "except", label: "All except" },
        ]
        : ["single", "list", "except"];
    grid.appendChild(labelControl(label, selectControl(
        options,
        selectorType,
        (type) => {
            if (type === "current_plan") {
                onChange(null);
            } else {
                onChange(type === "single"
                    ? { type, index: 0 }
                    : { type, indices: [] });
            }
            renderEditor();
        },
    )));

    if (selectorType === "single") {
        grid.appendChild(labelControl("Point index", numberControl(
            selector?.index ?? 0,
            (value) => {
                onChange({ type: "single", index: value });
            },
            { min: 0, step: 1 },
        )));
    } else if (selectorType === "list" || selectorType === "except") {
        grid.appendChild(labelControl(
            selectorType === "except" ? "Excluded indices" : "Point indices",
            textControl(
                (selector?.indices ?? []).join(", "),
                (value) => {
                    onChange({
                        type: selectorType,
                        indices: value
                            .split(",")
                            .map((item) => item.trim())
                            .filter(Boolean)
                            .map(Number),
                    });
                },
                "0, 1, 2",
            ),
        ));
    }
    return grid;
}

function renderTransition(plan, transition, index) {
    const card = element("article", "transition-card");
    const header = element("div", "card-heading");
    header.appendChild(element("strong", null, `Transition ${index + 1}`));
    const actions = element("div", "compact-actions");
    actions.append(
        button("↑", "icon-button secondary-button", () => {
            if (index > 0) {
                [plan.transitions[index - 1], plan.transitions[index]] =
                    [plan.transitions[index], plan.transitions[index - 1]];
                renderEditor();
            }
        }),
        button("↓", "icon-button secondary-button", () => {
            if (index < plan.transitions.length - 1) {
                [plan.transitions[index + 1], plan.transitions[index]] =
                    [plan.transitions[index], plan.transitions[index + 1]];
                renderEditor();
            }
        }),
        button("Remove", "secondary-button danger-button", () => {
            plan.transitions.splice(index, 1);
            renderEditor();
        }),
    );
    header.appendChild(actions);
    card.appendChild(header);

    const grid = element("div", "editor-grid");
    grid.append(
        labelControl("At iteration", numberControl(
            transition.when.iteration,
            (value) => { transition.when.iteration = value; },
            { min: 0, step: 1 },
        )),
        labelControl("Action", selectControl(
            ["set_mode", "update_manual_motion", "set_communication"],
            transition.then.type,
            (type) => {
                if (type === "set_mode") {
                    transition.then = createTransition().then;
                } else if (type === "update_manual_motion") {
                    transition.then = {
                        type: "update_manual_motion",
                        manual_motion: createEmptyMotion(),
                    };
                } else {
                    transition.then = {
                        type: "set_communication",
                        enabled: false,
                        point_selector: { type: "single", index: 0 },
                    };
                }
                renderEditor();
            },
        )),
    );
    card.appendChild(grid);

    if (transition.then.type === "set_mode") {
        const action = transition.then;
        grid.appendChild(labelControl("Mode", selectControl(
            ["algorithm", "manual", "frozen"],
            action.mode,
            (mode) => {
                action.mode = mode;
                action.manual_motion = mode === "manual" ? createEmptyMotion() : null;
                if (mode === "algorithm") {
                    action.duration = null;
                    action.release = null;
                }
                renderEditor();
            },
        )));
        if (action.mode === "manual") {
            card.appendChild(renderMotion(action.manual_motion, (motion) => {
                action.manual_motion = motion;
            }));
        }
        if (action.mode !== "algorithm") {
            grid.appendChild(labelControl("Duration (optional)", numberControl(
                action.duration,
                (value) => { action.duration = value; },
                { min: 1, step: 1 },
            )));
            grid.appendChild(labelControl("Release", selectControl(
                [
                    { value: "", label: "Default / none" },
                    { value: "stay", label: "Stay" },
                    { value: "back_to_algorithm", label: "Back to algorithm" },
                ],
                action.release ?? "",
                (value) => { action.release = value || null; },
            )));
        }
    } else if (transition.then.type === "update_manual_motion") {
        card.appendChild(renderMotion(transition.then.manual_motion, (motion) => {
            transition.then.manual_motion = motion;
        }));
    } else {
        card.appendChild(renderPointSelector(
            transition.then.point_selector,
            (selector) => {
                transition.then.point_selector = selector;
            },
            { label: "Affected points", allowCurrentPlan: true },
        ));
        grid.appendChild(labelControl("Communication", selectControl(
            [
                { value: "false", label: "Disabled / failed" },
                { value: "true", label: "Enabled / recovered" },
            ],
            String(transition.then.enabled),
            (value) => {
                transition.then.enabled = value === "true";
            },
        )));
    }
    return card;
}

function renderPlan(plan, { title, removable = false, onRemove = null, selector = false }) {
    const card = element("section", "panel plan-card");
    const heading = element("div", "card-heading");
    heading.appendChild(element("h2", null, title));
    if (removable) {
        heading.appendChild(button("Remove override", "secondary-button danger-button", onRemove));
    }
    card.appendChild(heading);

    if (selector) {
        plan.selector ??= { type: "single", index: 0 };
        card.appendChild(renderPointSelector(
            plan.selector,
            (nextSelector) => {
                plan.selector = nextSelector;
            },
            { label: "Point selector" },
        ));
    }

    const modeGrid = element("div", "editor-grid");
    modeGrid.appendChild(labelControl("Initial mode", selectControl(
        ["algorithm", "manual", "frozen"],
        plan.initial_mode,
        (mode) => {
            plan.initial_mode = mode;
            plan.manual_motion = mode === "manual" ? createEmptyMotion() : null;
            renderEditor();
        },
    )));
    card.appendChild(modeGrid);
    if (plan.initial_mode === "manual") {
        card.appendChild(renderMotion(plan.manual_motion, (motion) => {
            plan.manual_motion = motion;
        }));
    }

    const transitionHeading = element("div", "subsection-heading");
    transitionHeading.append(
        element("h3", null, "Transitions"),
        button("Add transition", "secondary-button", () => {
            plan.transitions.push(createTransition());
            renderEditor();
        }),
    );
    card.appendChild(transitionHeading);
    const list = element("div", "transition-list");
    if (!plan.transitions.length) {
        list.appendChild(element("p", "editor-empty", "No transitions. This plan keeps its initial behavior."));
    }
    plan.transitions.forEach((transition, index) => {
        list.appendChild(renderTransition(plan, transition, index));
    });
    card.appendChild(list);
    return card;
}

function structurePointCount() {
    if (editorDocument.structure.kind === "predefined") {
        return editorOptions.predefined_structures
            .find((item) => item.name === editorDocument.structure.name)?.n_points ?? 0;
    }
    return Number(editorDocument.structure.n_points ?? 0);
}

function syncExplicitPoints() {
    if (editorDocument.initialization.mode !== "explicit") return;
    const count = Math.max(structurePointCount(), 0);
    const current = editorDocument.initialization.points ?? [];
    editorDocument.initialization.points = Array.from(
        { length: count },
        (_, index) => current[index] ?? [0, 0, 0],
    );
}

function renderStructureAndInitialization() {
    const card = element("section", "panel editor-basics-card");
    const grid = element("div", "editor-grid");
    grid.appendChild(labelControl("Structure kind", selectControl(
        ["predefined", "regular_polygon", "line"],
        editorDocument.structure.kind,
        (kind) => {
            editorDocument.structure = kind === "predefined"
                ? { kind, name: editorOptions.predefined_structures[0]?.name ?? "line" }
                : { kind, n_points: kind === "line" ? 2 : 3 };
            syncExplicitPoints();
            renderEditor();
        },
    )));
    if (editorDocument.structure.kind === "predefined") {
        grid.appendChild(labelControl("Predefined structure", selectControl(
            editorOptions.predefined_structures.map((item) => item.name),
            editorDocument.structure.name,
            (name) => {
                editorDocument.structure.name = name;
                syncExplicitPoints();
                renderEditor();
            },
        )));
    } else {
        grid.appendChild(labelControl("Number of points", numberControl(
            editorDocument.structure.n_points,
            (value) => { editorDocument.structure.n_points = value; },
            {
                min: editorDocument.structure.kind === "line" ? 2 : 3,
                max: editorOptions.max_parameterized_points,
                step: 1,
            },
        )));
        grid.lastChild.querySelector("input").addEventListener("change", () => {
            syncExplicitPoints();
            renderEditor();
        });
    }
    grid.appendChild(labelControl("Initialization", selectControl(
        ["random_uniform", "random_uniform_flat", "explicit", "desired"],
        editorDocument.initialization.mode,
        (mode) => {
            editorDocument.initialization = {
                mode,
                half_range: mode.startsWith("random_uniform") ? 12 : null,
                points: mode === "explicit" ? [] : null,
            };
            syncExplicitPoints();
            renderEditor();
        },
    )));
    if (editorDocument.initialization.mode.startsWith("random_uniform")) {
        grid.appendChild(labelControl("Half range", numberControl(
            editorDocument.initialization.half_range,
            (value) => { editorDocument.initialization.half_range = value; },
            { min: 0, placeholder: "Use runtime default" },
        )));
    }
    card.append(
        element("p", "eyebrow", "Scenario Setup"),
        element("h2", null, "Structure and initialization"),
        grid,
    );

    if (editorDocument.initialization.mode === "explicit") {
        syncExplicitPoints();
        const tableWrap = element("div", "points-table-wrap");
        const table = element("table", "points-table");
        const head = document.createElement("thead");
        head.innerHTML = "<tr><th>Point</th><th>X</th><th>Y</th><th>Z</th></tr>";
        table.appendChild(head);
        const body = document.createElement("tbody");
        editorDocument.initialization.points.forEach((point, pointIndex) => {
            const row = document.createElement("tr");
            row.appendChild(element("th", null, String(pointIndex)));
            point.forEach((coordinate, axis) => {
                const cell = document.createElement("td");
                cell.appendChild(numberControl(coordinate, (value) => {
                    editorDocument.initialization.points[pointIndex][axis] = value;
                }));
                row.appendChild(cell);
            });
            body.appendChild(row);
        });
        table.appendChild(body);
        tableWrap.appendChild(table);
        card.appendChild(tableWrap);
    }
    return card;
}

function renderEditor() {
    fieldsRoot.replaceChildren();
    fieldsRoot.appendChild(renderStructureAndInitialization());
    fieldsRoot.appendChild(renderPlan(editorDocument.defaults, { title: "Default point plan" }));

    const overrideHeader = element("div", "overrides-heading");
    overrideHeader.append(
        element("div", null),
        button("Add point override", null, () => {
            editorDocument.point_overrides.push({
                ...createEmptyPlan(),
                selector: { type: "single", index: 0 },
            });
            renderEditor();
        }),
    );
    overrideHeader.firstChild.append(
        element("p", "eyebrow", "Exceptions"),
        element("h2", null, "Point overrides"),
    );
    fieldsRoot.appendChild(overrideHeader);

    if (!editorDocument.point_overrides.length) {
        fieldsRoot.appendChild(element("div", "panel editor-empty", "No point overrides. All points use the default plan."));
    }
    editorDocument.point_overrides.forEach((plan, index) => {
        fieldsRoot.appendChild(renderPlan(plan, {
            title: `Point override ${index + 1}`,
            selector: true,
            removable: true,
            onRemove: () => {
                editorDocument.point_overrides.splice(index, 1);
                renderEditor();
            },
        }));
    });
}

function showMessage(message, type = "success") {
    messageBox.hidden = false;
    messageBox.className = `editor-message is-${type}`;
    messageBox.textContent = message;
}

function clearSuccessToastTimers() {
    if (successToastFadeTimer != null) {
        window.clearTimeout(successToastFadeTimer);
        successToastFadeTimer = null;
    }
    if (successToastHideTimer != null) {
        window.clearTimeout(successToastHideTimer);
        successToastHideTimer = null;
    }
    successToastDeadlineMs = null;
}

function scheduleSuccessToastHide(durationMs) {
    clearSuccessToastTimers();
    successToastRemainingMs = Math.max(durationMs, 0);
    successToastDeadlineMs = window.performance.now() + successToastRemainingMs;
    successToastFadeTimer = window.setTimeout(() => {
        successToast.classList.add("is-leaving");
    }, Math.max(successToastRemainingMs - SUCCESS_TOAST_FADE_MS, 0));
    successToastHideTimer = window.setTimeout(() => {
        hideSuccessToast();
    }, successToastRemainingMs);
}

function hideSuccessToast() {
    clearSuccessToastTimers();
    successToast.classList.remove("is-visible", "is-leaving");
    successToast.hidden = true;
    successToastText.textContent = "";
    successToastRemainingMs = 0;
}

function showSuccessToast(message) {
    clearSuccessToastTimers();
    successToastText.textContent = message;
    successToast.hidden = false;
    successToast.classList.remove("is-visible", "is-leaving");
    // Restart the entrance transition when consecutive saves reuse the toast.
    void successToast.offsetWidth;
    successToast.classList.add("is-visible");

    scheduleSuccessToastHide(SUCCESS_TOAST_DURATION_MS);
}

function pauseSuccessToast() {
    if (successToast.hidden || successToastDeadlineMs == null) return;
    successToastRemainingMs = Math.max(
        successToastDeadlineMs - window.performance.now(),
        0,
    );
    clearSuccessToastTimers();
    successToast.classList.remove("is-leaving");
    successToast.classList.add("is-visible");
}

function resumeSuccessToast() {
    if (successToast.hidden || successToastRemainingMs <= 0) {
        hideSuccessToast();
        return;
    }
    scheduleSuccessToastHide(successToastRemainingMs);
}

function closeSaveError() {
    if (saveErrorDialog.open) {
        saveErrorDialog.close();
    }
}

function showOperationError(
    message,
    {
        title = "Unable to save scenario",
        eyebrow = "Save error",
    } = {},
) {
    hideSuccessToast();
    saveErrorTitle.textContent = title;
    operationErrorEyebrow.textContent = eyebrow;
    saveErrorDescription.textContent = message;
    if (!saveErrorDialog.open) {
        saveErrorDialog.showModal();
    }
    acknowledgeSaveErrorButton.focus();
}

function showSaveError(message) {
    showOperationError(message);
}

function validateScenarioName(name) {
    if (!name) {
        return "Save failed: Scenario name is required.";
    }
    if (!SCENARIO_NAME_PATTERN.test(name)) {
        return (
            "Save failed: Scenario name must be 1-64 characters and contain "
            + "only letters, numbers, '_' or '-'."
        );
    }
    return null;
}

function settleOverwriteConfirmation(confirmed) {
    if (!overwriteConfirmationResolver) return;
    const resolve = overwriteConfirmationResolver;
    overwriteConfirmationResolver = null;
    overwriteDialog.close();
    resolve(confirmed);
}

function confirmOverwrite(existing, requestedScope) {
    const currentLabel = existing.source === "local" ? "Local" : "Project";
    const requestedLabel = requestedScope === "local" ? "Local" : "Project";
    overwriteDescription.textContent = existing.source === requestedScope
        ? `Scenario '${existing.name}' will be replaced in ${currentLabel} storage.`
        : `Scenario '${existing.name}' will be overwritten and moved from ${currentLabel} to ${requestedLabel} storage.`;
    overwriteDialog.showModal();
    confirmOverwriteButton.focus();
    return new Promise((resolve) => {
        overwriteConfirmationResolver = resolve;
    });
}

function settleDeleteConfirmation(confirmed) {
    if (!deleteConfirmationResolver) return;
    const resolve = deleteConfirmationResolver;
    deleteConfirmationResolver = null;
    deleteDialog.close();
    resolve(confirmed);
}

function confirmDelete(entry) {
    const sourceLabel = entry.source === "local" ? "Local" : "Project";
    deleteDescription.textContent =
        `Scenario '${entry.name}' will be permanently deleted from ${sourceLabel} storage.`;
    deleteDialog.showModal();
    confirmDeleteButton.focus();
    return new Promise((resolve) => {
        deleteConfirmationResolver = resolve;
    });
}

function populateCloneSelect(selected = "") {
    cloneSelect.replaceChildren();
    const placeholder = document.createElement("option");
    placeholder.value = "";
    placeholder.textContent = "Select scenario";
    cloneSelect.appendChild(placeholder);
    editorOptions.scenarios.forEach((entry) => {
        const option = document.createElement("option");
        option.value = entry.name;
        option.textContent = `${entry.name} (${entry.source})`;
        cloneSelect.appendChild(option);
    });
    cloneSelect.value = selected;
    syncDeleteButton();
}

function selectedScenarioEntry() {
    return editorOptions.scenarios
        .find((entry) => entry.name === cloneSelect.value);
}

function syncDeleteButton() {
    const selected = selectedScenarioEntry();
    deleteButton.disabled = !selected || selected.source === "builtin";
}

function unregisterDeletedScenario(name) {
    editorOptions.scenarios = editorOptions.scenarios
        .filter((entry) => entry.name !== name);
    populateCloneSelect();

    const runOption = Array.from(scenarioSelect.options)
        .find((option) => option.value === name);
    const wasSelectedForRun = scenarioSelect.value === name;
    runOption?.remove();
    delete state.scenarioDefaults[name];

    if (wasSelectedForRun) {
        const preferred = Array.from(scenarioSelect.options)
            .find((option) => option.value === "algorithm_only_flat");
        scenarioSelect.value = preferred?.value ?? scenarioSelect.options[0]?.value ?? "";
        scenarioSelect.dispatchEvent(new Event("change", { bubbles: true }));
    }
}

function registerSavedScenario(saved) {
    const updatedEntry = {
        name: saved.name,
        source: saved.source,
        path: saved.path,
    };
    const existingIndex = editorOptions.scenarios
        .findIndex((entry) => entry.name === saved.name);
    if (existingIndex >= 0) {
        editorOptions.scenarios[existingIndex] = updatedEntry;
    } else {
        editorOptions.scenarios.push(updatedEntry);
    }
    populateCloneSelect(saved.name);
    if (!Array.from(scenarioSelect.options).some((option) => option.value === saved.name)) {
        const option = document.createElement("option");
        option.value = saved.name;
        option.textContent = saved.name.replaceAll("_", " ");
        scenarioSelect.appendChild(option);
    }
    scenarioSelect.value = saved.name;
    state.scenarioDefaults[saved.name] = {
        initialization_mode: saved.scenario.initialization.mode,
        uniform_half_range: saved.scenario.initialization.half_range,
    };
    scenarioSelect.dispatchEvent(new Event("change", { bubbles: true }));
}

export async function initScenarioEditor() {
    successToast.addEventListener("mouseenter", pauseSuccessToast);
    successToast.addEventListener("mouseleave", resumeSuccessToast);
    acknowledgeSaveErrorButton.addEventListener("click", closeSaveError);
    saveErrorDialog.addEventListener("cancel", (event) => {
        event.preventDefault();
        closeSaveError();
    });
    saveErrorDialog.addEventListener("keydown", (event) => {
        if (event.key === "Enter") {
            event.preventDefault();
            closeSaveError();
        }
    });
    cancelOverwriteButton.addEventListener("click", () => {
        settleOverwriteConfirmation(false);
    });
    confirmOverwriteButton.addEventListener("click", () => {
        settleOverwriteConfirmation(true);
    });
    overwriteDialog.addEventListener("cancel", (event) => {
        event.preventDefault();
        settleOverwriteConfirmation(false);
    });
    cancelDeleteButton.addEventListener("click", () => {
        settleDeleteConfirmation(false);
    });
    confirmDeleteButton.addEventListener("click", () => {
        settleDeleteConfirmation(true);
    });
    deleteDialog.addEventListener("cancel", (event) => {
        event.preventDefault();
        settleDeleteConfirmation(false);
    });
    newButton.addEventListener("click", () => {
        editorDocument = createEmptyScenario();
        nameInput.value = "";
        messageBox.hidden = true;
        hideSuccessToast();
        renderEditor();
    });
    cloneButton.addEventListener("click", async () => {
        if (!cloneSelect.value) {
            showMessage("Choose a scenario to clone.", "error");
            return;
        }
        try {
            editorDocument = await fetchScenario(cloneSelect.value);
            editorDocument.name = "";
            nameInput.value = "";
            renderEditor();
            showMessage(`Loaded ${cloneSelect.value}. Choose a new name before saving.`);
        } catch (error) {
            showMessage(error.message, "error");
        }
    });
    cloneSelect.addEventListener("change", syncDeleteButton);
    deleteButton.addEventListener("click", async () => {
        const selected = selectedScenarioEntry();
        if (!selected || selected.source === "builtin") return;
        const confirmed = await confirmDelete(selected);
        if (!confirmed) return;

        hideSuccessToast();
        try {
            const deleted = await deleteScenario(selected.name);
            unregisterDeletedScenario(deleted.name);
            showSuccessToast(
                `Scenario '${deleted.name}' was deleted successfully.`,
            );
        } catch (error) {
            showOperationError(
                `Delete failed: ${error.message}`,
                {
                    title: "Unable to delete scenario",
                    eyebrow: "Delete error",
                },
            );
        }
    });
    editorForm.addEventListener("submit", async (event) => {
        event.preventDefault();
        hideSuccessToast();
        const name = nameInput.value.trim();
        const nameError = validateScenarioName(name);
        if (nameError) {
            showSaveError(nameError);
            return;
        }
        const existing = editorOptions.scenarios
            .find((entry) => entry.name === name);
        const payload = structuredClone(editorDocument);
        payload.name = name;

        let saved;
        try {
            saved = await saveScenario({
                storage_scope: storageSelect.value,
                scenario: payload,
                overwrite: false,
            });
        } catch (error) {
            if (error.status !== 409) {
                showSaveError(`Save failed: ${error.message}`);
                return;
            }
            if (existing?.source === "builtin") {
                showSaveError(
                    `Save failed: Built-in scenario '${name}' cannot be overwritten.`,
                );
                return;
            }
            if (!existing) {
                showSaveError(`Save failed: ${error.message}`);
                return;
            }

            const overwrite = await confirmOverwrite(existing, storageSelect.value);
            if (!overwrite) return;
            try {
                saved = await saveScenario({
                    storage_scope: storageSelect.value,
                    scenario: payload,
                    overwrite: true,
                });
            } catch (overwriteError) {
                showSaveError(`Save failed: ${overwriteError.message}`);
                return;
            }
        }

        editorDocument = saved.scenario;
        renderEditor();
        storageSelect.value = saved.source;
        registerSavedScenario(saved);
        showSuccessToast(
            `Scenario '${saved.name}' was saved successfully to ${saved.path}.`,
        );
    });

    editorOptions = await fetchScenarios();
    populateCloneSelect();
    renderEditor();
}
