// Dashboard tab selection shared by the simulator, scenario editor, and Monte Carlo views.

const tabs = [
    ["simulator", "simulator-tab", "simulator-panel"],
    ["editor", "scenario-editor-tab", "scenario-editor-panel"],
    ["monte-carlo", "monte-carlo-tab", "monte-carlo-panel"],
];

export function activateTab(target) {
    tabs.forEach(([name, tabId, panelId]) => {
        const active = name === target;
        document.getElementById(tabId).classList.toggle("is-active", active);
        document.getElementById(tabId).setAttribute("aria-selected", String(active));
        document.getElementById(panelId).hidden = !active;
    });
}

export function initTabs() {
    tabs.forEach(([name, tabId]) => {
        document.getElementById(tabId).addEventListener("click", () => activateTab(name));
    });
}
