// Light/dark theme toggle, persisted in localStorage. The initial theme is set
// by a tiny inline script in <head> (to avoid a flash of the wrong theme); this
// module only wires the toggle button and keeps its label in sync.

const STORAGE_KEY = "dashboard-theme";

function currentTheme() {
    return document.documentElement.dataset.theme === "dark" ? "dark" : "light";
}

function applyTheme(theme) {
    document.documentElement.dataset.theme = theme;
    const button = document.getElementById("theme-toggle");
    if (button) {
        const isDark = theme === "dark";
        // Show the icon for the theme you would switch TO.
        button.textContent = isDark ? "☀️ Light" : "\u{1F319} Dark";
        button.setAttribute("aria-label", isDark ? "Switch to light theme" : "Switch to dark theme");
        button.setAttribute("aria-pressed", String(isDark));
    }
}

export function initTheme() {
    applyTheme(currentTheme());
    const button = document.getElementById("theme-toggle");
    if (!button) {
        return;
    }
    button.addEventListener("click", () => {
        const next = currentTheme() === "dark" ? "light" : "dark";
        applyTheme(next);
        try {
            window.localStorage.setItem(STORAGE_KEY, next);
        } catch {
            // Ignore storage failures (private mode etc.); the toggle still works.
        }
    });
}
