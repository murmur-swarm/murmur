"""End-to-end UI tests for the simulator dashboard, driven by Playwright.

These act as the regression/parity harness for the frontend refactor: they boot
the real FastAPI app in a background thread and drive a headless Chromium against
it, asserting the user-visible behavior (options load, realtime/chunked/postrun
runs render and complete, presets persist, pause/resume/reset work).

Skipped automatically if Playwright (and its Chromium) are not installed, so CI
without browsers stays green.
"""

from __future__ import annotations

import socket
import threading
import time

import pytest

import uvicorn

from simulator.app.main import create_app

sync_playwright = pytest.importorskip("playwright.sync_api").sync_playwright


def _free_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.bind(("127.0.0.1", 0))
        return int(sock.getsockname()[1])


@pytest.fixture(scope="module")
def live_server(tmp_path_factory):
    """Run the dashboard in a background uvicorn server for the test module."""
    port = _free_port()
    scenario_root = tmp_path_factory.mktemp("web-ui-scenarios")
    app = create_app(
        project_scenario_dir=scenario_root / "project",
        local_scenario_dir=scenario_root / "local",
    )
    config = uvicorn.Config(app, host="127.0.0.1", port=port, log_level="warning")
    server = uvicorn.Server(config)
    thread = threading.Thread(target=server.run, daemon=True)
    thread.start()

    deadline = time.time() + 15.0
    while not server.started and time.time() < deadline:
        time.sleep(0.05)
    if not server.started:
        raise RuntimeError("Live server did not start in time")

    yield f"http://127.0.0.1:{port}"

    server.should_exit = True
    thread.join(timeout=10.0)


@pytest.fixture(scope="module")
def browser():
    try:
        with sync_playwright() as playwright:
            browser = playwright.chromium.launch()
            yield browser
            browser.close()
    except Exception as exc:  # pragma: no cover - environment without Chromium
        pytest.skip(f"Chromium unavailable for Playwright: {exc}")


@pytest.fixture
def page(browser, live_server):
    page = browser.new_page(viewport={"width": 1440, "height": 900})
    page.goto(live_server)
    # Options load asynchronously; wait until the scenario select is populated.
    page.wait_for_function("document.querySelectorAll('#scenario_name option').length > 0")
    yield page
    page.close()


def _fill_fast_run(page, *, max_iterations: int = 25) -> None:
    """Configure a short, deterministic run for quick assertions."""
    page.fill("#max_iterations", str(max_iterations))
    page.fill("#seed", "7")
    # distance_noise_std lives in the collapsed "Advanced parameters" section;
    # expand it first (this also exercises the <details> control).
    if not page.locator("#distance_noise_std").is_visible():
        page.click(".advanced > summary")
    page.fill("#distance_noise_std", "0")


def _wait_for_completed(page, timeout_ms: int = 25000) -> None:
    page.wait_for_function(
        "document.getElementById('status-label').textContent.trim() === 'COMPLETED'",
        timeout=timeout_ms,
    )
    page.wait_for_function("!document.getElementById('timeline').hidden", timeout=timeout_ms)


def test_blank_seed_is_resolved_into_a_copyable_read_only_value(page) -> None:
    page.fill("#max_iterations", "5000")
    assert page.input_value("#seed") == ""
    assert page.get_attribute("#seed", "placeholder") == "Random"

    page.click("#start-button")
    page.wait_for_function("document.getElementById('seed').value !== ''")

    resolved_seed = page.input_value("#seed")
    assert resolved_seed.isdigit()
    assert page.get_attribute("#seed", "placeholder") == resolved_seed
    assert page.get_attribute("#seed", "title") == (
        "Leave blank for a new random seed on each run; "
        "edit an auto-generated value to reuse it."
    )
    assert page.locator("#seed").is_editable() is False
    assert page.locator("#seed").is_disabled() is False

    page.locator("#seed").click()
    page.keyboard.press("Control+A")
    page.keyboard.press("Control+C")

    next_payload_seed = page.evaluate(
        "import('/static/js/controls.js?v=20260911a')"
        ".then(module => module.buildRunPayload().seed)",
    )
    assert next_payload_seed is None
    page.click("#reset-button")


def test_initial_state_populates_controls(page) -> None:
    assert page.locator("#scenario_name option").count() > 0
    assert page.locator("#control_algorithm option").count() > 0
    assert page.locator("#playback_mode option").count() >= 3
    assert page.input_value("#scenario_name") == "algorithm_only_flat"
    metric_values = page.locator("#evaluation_metric option").evaluate_all(
        "options => options.map(option => option.value)",
    )
    assert metric_values == ["mae", "rmse"]
    assert page.input_value("#loss_threshold") == "0.25"
    loss_threshold_label = page.locator("label:has(input#loss_threshold) > span")
    assert "visualization only" in loss_threshold_label.text_content().lower()
    assert "does not stop" in page.locator("#loss_threshold").get_attribute("title").lower()
    assert page.input_value("#structure_scale") == "12"
    assert page.locator("#toggle-point-error").is_checked() is False
    assert page.locator("#toggle-formation-loss").is_checked() is False
    assert page.locator("#loss-stage").is_hidden()
    assert page.locator("#toggle-scale-circle").is_checked() is False
    assert page.locator("#toggle-trails").is_checked() is True
    assert page.locator("#toggle-desired-structure").is_checked() is False
    assert page.input_value("#desired-structure-edge-mode") == "outline"
    assert page.locator("#toggle-backend-performance").is_checked() is False
    assert page.locator("#compute-rate-stat").is_hidden()
    assert page.locator("#realtime-factor-stat").is_hidden()
    assert page.locator("#ekf-performance-stat").is_hidden()
    assert page.locator("#guidance-performance-stat").is_hidden()
    assert page.locator("#all-backends-toggle").is_enabled()
    assert page.locator("#all-backends-toggle").inner_text().strip() == "Set all to Python"
    page.select_option("#spatial_dimension", "3d")
    page.click("#reset-button")
    assert page.input_value("#spatial_dimension") == "3d"


def test_dashboard_loads_shared_modules_once_with_one_cache_token(page) -> None:
    resources = page.evaluate(
        """
        async () => {
            await Promise.all([
                import('/static/js/controls.js?v=20260911a'),
                import('/static/js/playback.js?v=20260911a'),
                import('/static/js/dom.js?v=20260911a'),
            ]);
            return performance.getEntriesByType('resource')
                .map(entry => entry.name)
                .filter(url => ['controls.js', 'playback.js', 'dom.js'].some(name => url.includes(`/static/js/${name}`)));
        }
        """
    )
    for module_name in ("controls.js", "playback.js", "dom.js"):
        matching = [url for url in resources if f"/static/js/{module_name}" in url]
        assert matching == [f"{page.url.rsplit('/', 1)[0]}/static/js/{module_name}?v=20260911a"]


def test_repeated_stop_preserves_configured_controls(page) -> None:
    page.select_option("#spatial_dimension", "3d")
    page.fill("#max_iterations", "73")
    page.check("#toggle-point-error")

    page.click("#reset-button")
    page.click("#reset-button")

    assert page.input_value("#spatial_dimension") == "3d"
    assert page.input_value("#max_iterations") == "73"
    assert page.locator("#toggle-point-error").is_checked()


def test_3d_plot_supports_rotate_pan_zoom_and_camera_reset(page) -> None:
    page.select_option("#spatial_dimension", "3d")
    page.dispatch_event("#spatial_dimension", "change")
    page.evaluate(
        """
        async () => {
            const plotModule = await import('/static/js/plot.js?v=20260911a');
            const { state } = await import('/static/js/state.js?v=20260911a');
            const points = [[0, 0, 0], [4, 0, 0], [0, 4, 0], [1.5, 1.5, 5]];
            plotModule.resetViewState();
            state.structureDescriptor = { kind: 'predefined', name: 'pyramid' };
            state.currentStructureScale = 4;
            state.runMetadata = {
                spatial_dimension: '3d',
                structure_translation_xyz: [0, 0, 0],
                structure_rotation_rpy_deg: [0, 0, 0],
            };
            state.displayOptions.showDesiredStructureOverlay = true;
            plotModule.updateTargetBounds(points, [true, true, true, true]);
            plotModule.scheduleRender();
            await new Promise(requestAnimationFrame);
        }
        """
    )

    plot = page.locator("#plot")
    controls = page.locator("#plot-camera-controls")
    assert controls.is_visible()
    plot_box = plot.bounding_box()
    controls_box = controls.bounding_box()
    assert plot_box is not None and controls_box is not None
    assert controls_box["y"] >= plot_box["y"] + plot_box["height"]
    assert plot.locator(".point").count() == 4
    assert 20 <= plot.locator(".grid-3d-line").count() <= 30
    assert plot.locator(".grid-3d-line").count() % 2 == 0
    assert plot.locator(".grid-3d-major").count() == 2
    grid_style = plot.locator(".grid-3d-line").first.evaluate(
        "element => ({ stroke: getComputedStyle(element).stroke, opacity: getComputedStyle(element).opacity })"
    )
    assert grid_style["stroke"] not in {"none", "rgba(0, 0, 0, 0)"}
    assert float(grid_style["opacity"]) >= 0.5
    assert plot.locator(".axis-3d-label").all_text_contents() == ["X (m)", "Y (m)", "Z (m)"]
    assert plot.locator(".desired-structure-path").count() > 0
    initial = plot.get_attribute("data-projection")
    for preset in ("xy", "xz", "yz", "iso"):
        camera = page.evaluate(
            """async preset => {
                document.querySelector(`[data-camera-preset="${preset}"]`).click();
                await new Promise(requestAnimationFrame);
                return JSON.parse(document.getElementById('plot').dataset.projection);
            }""",
            preset,
        )
        assert camera["zoom"] == 1
        assert camera["panX"] == 0
        assert camera["panY"] == 0
    iso_camera = camera
    assert iso_camera["yaw"] == pytest.approx(3.141592653589793 / 4)
    assert iso_camera["pitch"] == pytest.approx(0.9553166181245093)
    center_x = plot_box["x"] + plot_box["width"] / 2
    center_y = plot_box["y"] + plot_box["height"] / 2

    page.mouse.move(center_x, center_y)
    page.mouse.down()
    page.mouse.move(center_x + 70, center_y + 35)
    page.mouse.up()
    page.wait_for_function(
        "initial => document.getElementById('plot').dataset.projection !== initial",
        arg=initial,
    )

    rotated = plot.get_attribute("data-projection")

    page.keyboard.down("Shift")
    page.mouse.move(center_x, center_y)
    page.mouse.down()
    page.mouse.move(center_x + 45, center_y - 25)
    page.mouse.up()
    page.keyboard.up("Shift")
    page.wait_for_function(
        "rotated => document.getElementById('plot').dataset.projection !== rotated",
        arg=rotated,
    )
    panned = plot.get_attribute("data-projection")

    page.mouse.move(center_x, center_y)
    page.mouse.wheel(0, -240)
    page.wait_for_function(
        "panned => document.getElementById('plot').dataset.projection !== panned",
        arg=panned,
    )

    page.click("#reset-camera-button")
    page.wait_for_function(
        """() => {
            const camera = JSON.parse(document.getElementById('plot').dataset.projection);
            return camera.yaw === -0.65 && camera.pitch === 0.5 && camera.zoom === 1
                && camera.panX === 0 && camera.panY === 0;
        }"""
    )


def test_3d_scale_sphere_and_desired_structure_center_on_all_points(page) -> None:
    page.select_option("#spatial_dimension", "3d")
    page.dispatch_event("#spatial_dimension", "change")
    page.evaluate(
        """
        async () => {
            const plotModule = await import('/static/js/plot.js?v=20260911a');
            const { state } = await import('/static/js/state.js?v=20260911a');
            const points = [[0, 0, 0], [12, -6, 3], [4, 8, 5], [-2, 4, -1]];
            plotModule.resetViewState();
            state.structureDescriptor = { kind: 'predefined', name: 'pyramid' };
            state.currentStructureScale = 8;
            state.runMetadata = {
                spatial_dimension: '3d',
                structure_translation_xyz: [100, -200, 50],
                structure_rotation_rpy_deg: [15, 25, 35],
            };
            state.displayOptions.showScaleCircle = true;
            state.displayOptions.showDesiredStructureOverlay = true;
            state.displayOptions.desiredStructureEdgeMode = 'complete';
            plotModule.updateTargetBounds(points, [true, false, true, true]);
            plotModule.scheduleRender();
            await new Promise(requestAnimationFrame);
        }
        """
    )

    plot = page.locator("#plot")
    assert plot.locator(".scale-sphere").count() == 1
    assert plot.locator(".scale-sphere-outline").count() == 1
    assert plot.locator(".scale-sphere-ring").count() == 3
    measurements = page.evaluate(
        """
        () => {
            const projection = JSON.parse(document.getElementById('plot').dataset.projection);
            const sphere = document.querySelector('.scale-sphere');
            const outline = document.querySelector('.scale-sphere-outline');
            const lines = [...document.querySelectorAll('.desired-structure-path')];
            const endpoints = lines.flatMap(line => [
                [Number(line.getAttribute('x1')), Number(line.getAttribute('y1'))],
                [Number(line.getAttribute('x2')), Number(line.getAttribute('y2'))],
            ]);
            return {
                projection,
                sphereCenterX: Number(sphere.dataset.centerX),
                sphereCenterY: Number(sphere.dataset.centerY),
                sphereRadius: Number(outline.getAttribute('r')),
                desiredCenterX: endpoints.reduce((sum, [x]) => sum + x, 0) / endpoints.length,
                desiredCenterY: endpoints.reduce((sum, [, y]) => sum + y, 0) / endpoints.length,
            };
        }
        """
    )
    assert measurements["sphereCenterX"] == pytest.approx(measurements["projection"]["centerX"])
    assert measurements["sphereCenterY"] == pytest.approx(measurements["projection"]["centerY"])
    assert measurements["desiredCenterX"] == pytest.approx(measurements["projection"]["centerX"])
    assert measurements["desiredCenterY"] == pytest.approx(measurements["projection"]["centerY"])
    assert measurements["sphereRadius"] == pytest.approx(4 * measurements["projection"]["scale"])

    page.click('[data-camera-preset="iso"]')
    page.wait_for_function(
        "() => document.querySelectorAll('#plot .scale-sphere-ring').length === 3"
    )
    page.mouse.move(*(
        (lambda box: (box["x"] + box["width"] / 2, box["y"] + box["height"] / 2))(plot.bounding_box())
    ))
    radius_before_zoom = float(plot.locator(".scale-sphere-outline").get_attribute("r"))
    page.mouse.wheel(0, -240)
    page.wait_for_function(
        "previous => Number(document.querySelector('.scale-sphere-outline').getAttribute('r')) > previous",
        arg=radius_before_zoom,
    )


def test_3d_desired_structure_outline_uses_explicit_topology(page) -> None:
    page.select_option("#spatial_dimension", "3d")
    page.dispatch_event("#spatial_dimension", "change")
    page.evaluate(
        """
        async () => {
            const plotModule = await import('/static/js/plot.js?v=20260911a');
            const { state } = await import('/static/js/state.js?v=20260911a');
            const points = [[0, 0, 0], [4, 0, 0], [4, 4, 0], [0, 4, 0], [2, 2, 4]];
            plotModule.resetViewState();
            state.structureDescriptor = { kind: 'predefined', name: 'pyramid' };
            state.currentStructureScale = 4;
            state.runMetadata = { spatial_dimension: '3d', structure_rotation_rpy_deg: [0, 0, 0] };
            state.displayOptions.showDesiredStructureOverlay = true;
            state.displayOptions.desiredStructureEdgeMode = 'outline';
            plotModule.updateTargetBounds(points, [true, true, true, true, true]);
            plotModule.scheduleRender();
            await new Promise(requestAnimationFrame);
        }
        """
    )
    plot = page.locator("#plot")
    assert plot.locator(".desired-structure-path").count() == 8

    page.evaluate(
        """
        async () => {
            const plotModule = await import('/static/js/plot.js?v=20260911a');
            const { state } = await import('/static/js/state.js?v=20260911a');
            const points = Array.from({ length: 20 }, (_, index) => [index % 5, Math.floor(index / 5), index % 3]);
            state.structureDescriptor = { kind: 'predefined', name: 'dodecahedron' };
            state.displayOptions.desiredStructureEdgeMode = 'outline';
            plotModule.updateTargetBounds(points, Array(20).fill(true));
            plotModule.scheduleRender();
            await new Promise(requestAnimationFrame);
        }
        """
    )
    page.wait_for_function("document.querySelectorAll('#plot .desired-structure-path').length === 30")


@pytest.mark.parametrize(
    ("structure_name", "point_count", "leader_edge"),
    [("hexagram", 12, False), ("hexagram_with_leader", 13, True)],
)
def test_hexagram_outline_is_a_single_twelve_edge_cycle(page, structure_name, point_count, leader_edge) -> None:
    page.select_option("#spatial_dimension", "3d")
    page.dispatch_event("#spatial_dimension", "change")
    edges = page.evaluate(
        """
        async ({ structureName, pointCount }) => {
            const plotModule = await import('/static/js/plot.js?v=20260911a');
            const { state } = await import('/static/js/state.js?v=20260911a');
            const points = Array.from({ length: pointCount }, (_, index) => [index, index % 3, index % 2]);
            plotModule.resetViewState();
            state.structureDescriptor = { kind: 'predefined', name: structureName };
            state.currentStructureScale = 1;
            state.runMetadata = { spatial_dimension: '3d', structure_rotation_rpy_deg: [0, 0, 0] };
            state.displayOptions.showDesiredStructureOverlay = true;
            state.displayOptions.desiredStructureEdgeMode = 'outline';
            plotModule.updateTargetBounds(points, Array(pointCount).fill(true));
            plotModule.scheduleRender();
            await new Promise(requestAnimationFrame);
            return [...document.querySelectorAll('#plot .desired-structure-path')].map((line) => [
                Number(line.dataset.startIndex), Number(line.dataset.endIndex),
            ]);
        }
        """,
        {"structureName": structure_name, "pointCount": point_count},
    )
    assert len(edges) == 12 + int(leader_edge)
    degrees = {index: 0 for index in range(1 if leader_edge else 0, point_count)}
    for start, end in edges:
        if leader_edge and {start, end} == {0, 10}:
            continue
        degrees[start] += 1
        degrees[end] += 1
    assert set(degrees.values()) == {2}


def test_3d_framing_ignores_hidden_points(page) -> None:
    page.select_option("#spatial_dimension", "3d")
    page.dispatch_event("#spatial_dimension", "change")
    measurements = page.evaluate(
        """
        async () => {
            const plotModule = await import('/static/js/plot.js?v=20260911a');
            const { state } = await import('/static/js/state.js?v=20260911a');
            const visiblePoints = [[-1, 0, 0], [1, 0, 0]];
            const render = async (points, enabled) => {
                plotModule.resetViewState();
                state.runMetadata = { spatial_dimension: '3d' };
                state.displayOptions.showScaleCircle = true;
                state.displayOptions.showDesiredStructureOverlay = false;
                state.currentStructureScale = 2;
                plotModule.updateTargetBounds(points, enabled, { recordTrail: false });
                plotModule.scheduleRender();
                await new Promise(requestAnimationFrame);
                return JSON.parse(document.getElementById('plot').dataset.projection);
            };
            const withHiddenOutlier = await render([...visiblePoints, [1000000, -1000000, 1000000]], [true, true, false]);
            const visibleOnly = await render(visiblePoints, [true, true]);
            return { withHiddenOutlier, visibleOnly };
        }
        """
    )
    assert measurements["withHiddenOutlier"]["scale"] == pytest.approx(measurements["visibleOnly"]["scale"])
    assert measurements["withHiddenOutlier"]["centerX"] == pytest.approx(measurements["visibleOnly"]["centerX"])
    assert measurements["withHiddenOutlier"]["centerY"] == pytest.approx(measurements["visibleOnly"]["centerY"])


def test_2d_plot_uses_meter_axis_titles_and_dense_square_grid(page) -> None:
    page.evaluate(
        """
        async () => {
            const plotModule = await import('/static/js/plot.js?v=20260911a');
            const { state } = await import('/static/js/state.js?v=20260911a');
            plotModule.resetViewState();
            state.runMetadata = { spatial_dimension: '2d' };
            const points = [[-4, -3], [5, 4]];
            plotModule.updateTargetBounds(points, [true, true]);
            state.latestPoints = points;
            state.latestCommunicationEnabled = [true, true];
            plotModule.scheduleRender();
            await new Promise(requestAnimationFrame);
        }
        """
    )
    plot = page.locator("#plot")
    page.wait_for_function("document.querySelectorAll('#plot .axis-title').length === 2")
    assert plot.locator(".axis-title").all_text_contents() == ["X (m)", "Y (m)"]
    grid_lines = plot.locator(".axis-grid").count()
    assert 18 <= grid_lines <= 26
    assert float(plot.locator(".axis-grid").first.evaluate(
        "element => getComputedStyle(element).opacity"
    )) == pytest.approx(0.7)


def test_3d_playback_uses_run_metadata_and_breaks_trails_at_communication_gaps(page) -> None:
    result = page.evaluate(
        """
        async () => {
            const plotModule = await import('/static/js/plot.js?v=20260911a');
            const { state } = await import('/static/js/state.js?v=20260911a');
            const pointsA = [[0, 0, 0], [2, 0, 0]];
            const pointsB = [[1, 0, 2], [3, 0, 2]];
            const pointsC = [[2, 0, 4], [4, 0, 4]];
            plotModule.resetViewState();
            state.runMetadata = { spatial_dimension: '3d' };
            plotModule.updateTargetBounds(pointsA, [true, true]);
            plotModule.updateTargetBounds(pointsB, [true, false]);
            plotModule.updateTargetBounds(pointsC, [true, true]);
            state.latestPoints = pointsC;
            state.latestCommunicationEnabled = [true, true];
            document.getElementById('spatial_dimension').value = '2d';
            document.getElementById('spatial_dimension').dispatchEvent(new Event('change'));
            plotModule.scheduleRender();
            await new Promise(requestAnimationFrame);
            return {
                is3d: document.getElementById('plot').classList.contains('is-3d'),
                trailFrames: state.trail.length,
                trailSegments: Array.from(document.querySelectorAll('#plot .trail')).map(
                    (node) => node.getAttribute('points'),
                ),
            };
        }
        """
    )

    assert result["is3d"] is True
    assert result["trailFrames"] == 3
    assert len(result["trailSegments"]) == 1
    assert result["trailSegments"][0] != ""


def test_switching_to_3d_then_starting_simulation_completes(page) -> None:
    page_errors: list[str] = []
    page.on("pageerror", lambda error: page_errors.append(str(error)))
    _fill_fast_run(page, max_iterations=25)

    page.click("#start-button")
    _wait_for_completed(page)

    page.select_option("#spatial_dimension", "3d")

    with page.expect_response(
        lambda response: response.request.method == "POST" and response.url.endswith("/api/runs")
    ) as response_info:
        page.click("#start-button")

    assert response_info.value.ok, response_info.value.text()
    page.wait_for_function(
        "document.querySelectorAll('#plot .point').length > 0",
        timeout=5000,
    )
    _wait_for_completed(page)
    assert page_errors == []


def test_structure_transform_controls_build_xyz_and_rpy_payloads(page) -> None:
    if not page.locator("#structure_translation_x").is_visible():
        page.click(".advanced > summary")
    page.fill("#structure_translation_x", "1")
    page.fill("#structure_translation_y", "2")
    page.fill("#structure_translation_z", "3")
    page.fill("#structure_rotation_roll", "10")
    page.fill("#structure_rotation_pitch", "20")
    page.fill("#structure_rotation_yaw", "30")
    page.fill("#relative_altitude_weight", "1.75")
    page.fill("#distance_bias_std", "0.12")
    page.select_option("#range_bias_profile", "bp400_empirical")
    payload = page.evaluate(
        "import('/static/js/controls.js?v=20260911a').then(module => module.buildRunPayload())"
    )
    assert payload["structure_translation_xyz"] == [1, 2, 3]
    assert payload["structure_rotation_rpy_deg"] == [10, 20, 30]
    assert payload["relative_altitude_weight"] == 1.75
    assert payload["distance_bias_std"] == 0.12
    assert payload["range_bias_profile"] == "bp400_empirical"


def test_monte_carlo_tab_reports_headless_batch_progress_and_results(page) -> None:
    page.click("#monte-carlo-tab")
    page.wait_for_function(
        "document.querySelectorAll('#mc-scenario-name option').length > 0"
    )
    assert page.locator("#monte-carlo-panel").is_visible()
    assert page.locator("#monte-carlo-panel #plot").count() == 0
    assert page.input_value('[data-field="max_iterations"]') == "30000"
    assert page.input_value('[data-field="dt"]') == "0.01"
    assert page.input_value('[data-field="structure_scale"]') == "12"
    assert page.input_value('[data-field="uniform_half_range"]') == "12"
    assert page.input_value('[data-field="distance_noise_std"]') == "0.04"
    assert page.input_value('[data-field="distance_bias_std"]') == "0"
    assert page.input_value('[data-field="range_bias_profile"]') == "none"
    assert page.input_value('[data-field="relative_altitude_weight"]') == "1"
    assert page.input_value("#mc-evaluation-metric") == "mae"
    assert page.input_value("#mc-execution-mode") == "parallel"
    assert page.locator("#mc-worker-count").is_enabled()

    page.select_option("#mc-execution-mode", "sequential")
    assert page.locator("#mc-worker-count").is_disabled()

    page.fill("#mc-run-count", "2")
    page.fill("#mc-base-seed", "120")
    page.fill('[data-field="max_iterations"]', "2")
    page.locator("#monte-carlo-panel details.advanced summary").click()
    page.fill('[data-field="distance_bias_std"]', "0.12")
    page.select_option('[data-field="range_bias_profile"]', "aps011_ch2_prf64")
    page.click("#mc-start-button")

    page.wait_for_function(
        "document.getElementById('mc-status-label').textContent.trim() === 'completed'",
        timeout=25000,
    )
    assert page.get_attribute("#mc-progress-meter", "aria-valuenow") == "100"
    assert page.locator("#mc-results-body tr").count() == 2
    assert page.locator("#mc-worker-status").inner_text() == "0/1"
    assert page.locator("#mc-results-body tr").nth(0).locator("td").nth(1).inner_text() == "120"
    assert page.locator("#mc-results-body tr").nth(0).locator("td").nth(5).inner_text().endswith(" m")
    assert "Relative-altitude RMSE" in page.locator("#mc-summary").inner_text()
    assert page.locator("#mc-download-csv").is_visible()
    assert page.locator("#mc-download-json").is_visible()


    assert page.locator("#toggle-role-legend").count() == 0
    assert page.locator("#playback-speed-slider").input_value() == "2"
    assert page.locator("#playback-speed-value").inner_text().strip() == "x1"
    assert page.locator("#start-button").inner_text().strip() == "Start simulation"
    assert page.locator("#status-label").inner_text().strip() == "Idle"
    assert page.locator("#compute-rate-value").inner_text().strip() == "—"
    assert page.locator("#realtime-factor-value").inner_text().strip() == "—"


def test_monte_carlo_formats_acronyms_and_toggles_all_backends(page) -> None:
    page.click("#monte-carlo-tab")
    page.wait_for_function(
        "document.querySelectorAll('#mc-spatial-dimension option').length > 0"
    )

    assert page.locator('#mc-spatial-dimension option[value="2d"]').inner_text() == "2D"
    assert page.locator('#mc-spatial-dimension option[value="3d"]').inner_text() == "3D"
    assert page.locator('#mc-ekf-initialization option[value="mds"]').inner_text() == "MDS"

    toggle = page.locator("#mc-all-backends-toggle")
    backend_selectors = [
        "#mc-ekf-backend",
        "#mc-guidance-backend",
        "#mc-guidance-runtime-backend",
    ]
    assert [page.input_value(selector) for selector in backend_selectors] == ["c", "c", "c"]
    assert toggle.inner_text().strip() == "Set all to Python"

    toggle.click()
    assert [page.input_value(selector) for selector in backend_selectors] == [
        "python",
        "python",
        "python",
    ]
    assert toggle.inner_text().strip() == "Set all to C"

    page.select_option("#mc-ekf-backend", "c")
    assert toggle.inner_text().strip() == "Set all to C"
    toggle.click()
    assert [page.input_value(selector) for selector in backend_selectors] == ["c", "c", "c"]
    assert toggle.inner_text().strip() == "Set all to Python"


def test_monte_carlo_failed_snapshot_closes_event_source(browser, live_server) -> None:
    page = browser.new_page(viewport={"width": 1440, "height": 900})
    page.add_init_script(
        """
        window.__monteCarloEventSources = [];
        window.EventSource = class FakeEventSource {
            constructor(url) {
                this.url = url;
                this.readyState = 1;
                this.listeners = new Map();
                this.closeCount = 0;
                window.__monteCarloEventSources.push(this);
            }

            addEventListener(name, listener) {
                const listeners = this.listeners.get(name) || [];
                listeners.push(listener);
                this.listeners.set(name, listeners);
            }

            close() {
                this.closeCount += 1;
                this.readyState = 2;
            }

            emit(name, payload) {
                for (const listener of this.listeners.get(name) || []) {
                    listener({ data: JSON.stringify(payload) });
                }
            }
        };
        """
    )
    page.route(
        "**/api/monte-carlo/runs",
        lambda route: route.fulfill(
            status=200,
            content_type="application/json",
            body='{"batch_id":"failed-batch","status":"running","base_seed":123}',
        ),
    )
    page.goto(live_server)
    page.wait_for_function("document.querySelectorAll('#mc-scenario-name option').length > 0")
    page.click("#monte-carlo-tab")
    page.fill("#mc-run-count", "1")
    page.click("#mc-start-button")
    page.wait_for_function("window.__monteCarloEventSources.length === 1")
    assert page.locator("#mc-all-backends-toggle").is_disabled()
    page.evaluate(
        """
        window.__monteCarloEventSources[0].emit("snapshot", {
            batch_id: "failed-batch",
            status: "failed",
            progress: {},
            run_results: [],
            has_result: false,
            error: { type: "RuntimeError", message: "boom" },
        });
        """
    )
    page.wait_for_function("window.__monteCarloEventSources[0].closeCount === 1")
    assert page.locator("#mc-all-backends-toggle").is_enabled()
    page.close()


def test_live_backend_performance_metrics_are_displayed(page) -> None:
    page.check("#toggle-backend-performance")
    _fill_fast_run(page, max_iterations=500)
    page.click("#start-button")
    page.wait_for_function(
        """() => (
            document.getElementById('compute-rate-value').textContent.includes('iter/s')
            && document.getElementById('ekf-cost-value').textContent.includes('µs/event')
            && document.getElementById('guidance-cost-value').textContent.includes('µs/update')
        )""",
    )

    assert page.locator("#toggle-backend-performance").is_disabled() is False
    assert page.locator("#realtime-factor-value").inner_text().strip().endswith("×")
    assert page.locator("#backend-combination-value").inner_text().strip() == "C / C / C"
    assert page.locator("#ekf-share-value").inner_text().strip().endswith("% active")
    assert page.locator("#guidance-share-value").inner_text().strip().endswith("% active")

    page.uncheck("#toggle-backend-performance")
    assert page.locator("#compute-rate-stat").is_hidden()
    assert page.locator("#realtime-factor-stat").is_hidden()
    assert page.locator("#ekf-performance-stat").is_hidden()
    assert page.locator("#guidance-performance-stat").is_hidden()
    page.check("#toggle-backend-performance")
    assert page.locator("#compute-rate-value").inner_text().strip().endswith("iter/s")
    assert page.locator("#ekf-cost-value").inner_text().strip().endswith("µs/event")
    assert page.locator("#guidance-cost-value").inner_text().strip().endswith("µs/update")


def test_guidance_runtime_backend_controls_valid_combinations(page) -> None:
    assert page.input_value("#guidance_backend") == "c"
    assert page.input_value("#guidance_runtime_backend") == "c"

    page.select_option("#guidance_backend", "python")
    assert page.input_value("#guidance_backend") == "python"
    assert page.input_value("#guidance_runtime_backend") == "python"

    page.select_option("#guidance_runtime_backend", "c")
    assert page.input_value("#guidance_backend") == "c"
    assert page.input_value("#guidance_runtime_backend") == "c"


def test_all_backends_toggle_switches_valid_combinations_and_locks(page) -> None:
    toggle = page.locator("#all-backends-toggle")
    backend_selectors = ["#ekf_backend", "#guidance_backend", "#guidance_runtime_backend"]

    assert [page.input_value(selector) for selector in backend_selectors] == ["c", "c", "c"]
    assert toggle.inner_text().strip() == "Set all to Python"
    toggle.click()
    assert [page.input_value(selector) for selector in backend_selectors] == [
        "python",
        "python",
        "python",
    ]
    assert toggle.inner_text().strip() == "Set all to C"

    toggle.click()
    assert [page.input_value(selector) for selector in backend_selectors] == ["c", "c", "c"]
    assert toggle.inner_text().strip() == "Set all to Python"

    page.select_option("#ekf_backend", "python")
    assert toggle.inner_text().strip() == "Set all to C"
    toggle.click()
    assert [page.input_value(selector) for selector in backend_selectors] == ["c", "c", "c"]

    page.evaluate(
        "import('/static/js/controls.js?v=20260911a')"
        ".then(module => module.setInteractiveControlsDisabled(true))",
    )
    assert toggle.is_disabled()
    page.evaluate(
        "import('/static/js/controls.js?v=20260911a')"
        ".then(module => module.setInteractiveControlsDisabled(false))",
    )


def test_scenario_editor_save_success_and_error_dialogs(page) -> None:
    page.click("#scenario-editor-tab")
    assert page.locator("#scenario-editor-panel").is_visible()
    assert page.locator("#simulator-panel").is_hidden()

    scenario_posts = []
    page.on(
        "request",
        lambda request: scenario_posts.append(request)
        if request.method == "POST" and request.url.endswith("/api/scenarios")
        else None,
    )
    error_dialog = page.locator("#scenario-save-error-dialog")

    # Empty names are rejected immediately, before an API request is sent.
    page.click("#save-scenario-button")
    assert error_dialog.is_visible()
    assert "Scenario name is required" in error_dialog.inner_text()
    assert scenario_posts == []
    assert page.locator("#scenario-save-message").count() == 0
    assert page.evaluate("document.querySelector('#scenario-save-error-dialog').matches(':modal')")
    error_metrics = error_dialog.evaluate(
        """
        (element) => {
            const rect = element.getBoundingClientRect();
            const style = getComputedStyle(element);
            return {
                centerOffsetX: Math.abs((rect.left + rect.width / 2) - window.innerWidth / 2),
                centerOffsetY: Math.abs((rect.top + rect.height / 2) - window.innerHeight / 2),
                backgroundColor: style.backgroundColor,
                borderColor: style.borderColor,
                color: style.color,
            };
        }
        """
    )
    assert error_metrics["centerOffsetX"] <= 2
    assert error_metrics["centerOffsetY"] <= 2
    assert error_metrics["backgroundColor"] != "rgba(0, 0, 0, 0)"
    assert error_metrics["borderColor"] != "rgba(0, 0, 0, 0)"
    assert error_metrics["color"] != "rgba(0, 0, 0, 0)"
    page.keyboard.press("Enter")
    assert error_dialog.is_hidden()

    # Invalid names use the same dialog and Escape acknowledges the message.
    page.fill("#scenario-save-name", "bad name")
    page.click("#save-scenario-button")
    assert error_dialog.is_visible()
    assert "only letters, numbers" in error_dialog.inner_text()
    page.keyboard.press("Escape")
    assert error_dialog.is_hidden()

    page.select_option("#clone-scenario-select", "algorithm_only")
    page.click("#clone-scenario-button")
    page.wait_for_function(
        "document.querySelector('#scenario-editor-message').textContent.includes('Loaded algorithm_only')"
    )

    page.click("text=Add point override")
    override = page.locator(".plan-card").nth(1)
    assert override.is_visible()
    override.locator("text=Add transition").click()
    override.locator("text=Add transition").click()
    assert override.locator(".transition-card").count() == 2
    override.locator(".transition-card").nth(1).locator("button", has_text="↑").click()
    assert override.locator(".transition-card").count() == 2

    page.fill("#scenario-save-name", "ui_local_scenario")
    page.select_option("#scenario-storage-scope", "local")
    page.click("#save-scenario-button")
    page.wait_for_function(
        "document.querySelector('#scenario-success-toast').textContent.includes(\"Scenario 'ui_local_scenario' was saved successfully\")"
    )
    toast = page.locator("#scenario-success-toast")
    assert toast.is_visible()
    page.wait_for_timeout(350)
    toast_metrics = toast.evaluate(
        """
        (element) => {
            const rect = element.getBoundingClientRect();
            const style = getComputedStyle(element);
            return {
                centerOffsetX: Math.abs((rect.left + rect.width / 2) - window.innerWidth / 2),
                centerOffsetY: Math.abs((rect.top + rect.height / 2) - window.innerHeight / 2),
                backgroundColor: style.backgroundColor,
                borderColor: style.borderColor,
                color: style.color,
                width: rect.width,
                contentFits: element.scrollWidth <= element.clientWidth
                    && element.scrollHeight <= element.clientHeight,
            };
        }
        """
    )
    assert toast_metrics["centerOffsetX"] <= 2
    assert toast_metrics["centerOffsetY"] <= 2
    assert toast_metrics["backgroundColor"] != "rgba(0, 0, 0, 0)"
    assert toast_metrics["borderColor"] != "rgba(0, 0, 0, 0)"
    assert toast_metrics["color"] != "rgba(0, 0, 0, 0)"
    assert toast_metrics["width"] >= 600
    assert toast_metrics["contentFits"] is True
    assert page.locator("#scenario_name option[value='ui_local_scenario']").count() == 1

    # Existing scenarios are validated before overwrite confirmation is shown.
    override = page.locator(".plan-card").nth(1)
    override.get_by_label("Point index").fill("999")
    page.click("#save-scenario-button")
    page.wait_for_function(
        "document.querySelector('#save-error-dialog-description').textContent.includes('out-of-range index')"
    )
    assert error_dialog.is_visible()
    dialog = page.locator("#overwrite-scenario-dialog")
    assert dialog.is_hidden()
    page.click("#acknowledge-save-error-button")
    override.get_by_label("Point index").fill("0")

    # Cancel leaves the editor untouched and does not perform the overwrite.
    page.click("#save-scenario-button")
    dialog.wait_for(state="visible")
    assert "Are you sure you want to overwrite?" in dialog.inner_text()
    page.click("#cancel-overwrite-button")
    assert dialog.is_hidden()

    # Confirming can also move the scenario from Local to Project.
    page.select_option("#scenario-storage-scope", "project")
    page.click("#save-scenario-button")
    dialog.wait_for(state="visible")
    assert "moved from Local to Project" in dialog.inner_text()
    page.click("#confirm-overwrite-button")
    page.wait_for_function(
        "document.querySelector('#scenario-success-toast').textContent.includes(\"Scenario 'ui_local_scenario' was saved successfully\")"
    )
    assert page.locator("#clone-scenario-select option[value='ui_local_scenario']").count() == 1
    assert "project" in page.locator(
        "#clone-scenario-select option[value='ui_local_scenario']"
    ).inner_text()

    # A consecutive successful save restarts the three-second timer.
    page.wait_for_timeout(1800)
    page.click("#save-scenario-button")
    dialog.wait_for(state="visible")
    page.click("#confirm-overwrite-button")
    page.wait_for_function(
        "document.querySelector('#scenario-success-toast').classList.contains('is-visible')"
    )
    page.wait_for_timeout(1500)
    assert toast.is_visible()
    page.wait_for_timeout(1100)
    toast.hover()
    page.wait_for_timeout(700)
    assert toast.is_visible()
    page.mouse.move(0, 0)
    page.wait_for_function(
        "document.querySelector('#scenario-success-toast').hidden",
        timeout=1000,
    )

    # Only user-created scenarios can be deleted, and deletion is confirmed.
    delete_button = page.locator("#delete-scenario-button")
    assert delete_button.is_enabled()
    page.click("#delete-scenario-button")
    delete_dialog = page.locator("#delete-scenario-dialog")
    assert delete_dialog.is_visible()
    assert "permanently deleted from Project storage" in delete_dialog.inner_text()
    page.click("#cancel-delete-button")
    assert delete_dialog.is_hidden()
    assert page.locator(
        "#clone-scenario-select option[value='ui_local_scenario']"
    ).count() == 1

    page.click("#delete-scenario-button")
    page.click("#confirm-delete-button")
    page.wait_for_function(
        "document.querySelector('#scenario-success-toast').textContent.includes(\"Scenario 'ui_local_scenario' was deleted successfully\")"
    )
    assert page.locator(
        "#clone-scenario-select option[value='ui_local_scenario']"
    ).count() == 0
    assert page.locator("#scenario_name option[value='ui_local_scenario']").count() == 0
    assert delete_button.is_disabled()

    page.select_option("#clone-scenario-select", "algorithm_only")
    assert delete_button.is_disabled()

    # Built-ins remain protected and the error requires acknowledgement.
    page.click("#new-scenario-button")
    page.fill("#scenario-save-name", "algorithm_only")
    page.click("#save-scenario-button")
    error_dialog.wait_for(state="visible")
    assert dialog.is_hidden()
    assert error_dialog.is_visible()
    assert "Built-in scenario 'algorithm_only' cannot be overwritten" in error_dialog.inner_text()
    assert toast.is_hidden()
    page.click("#acknowledge-save-error-button")
    assert error_dialog.is_hidden()

    # Server-side validation failures use the same alert dialog.
    page.click("#new-scenario-button")
    page.click("text=Add point override")
    invalid_override = page.locator(".plan-card").nth(1)
    invalid_override.get_by_label("Point index").fill("999")
    page.fill("#scenario-save-name", "ui_invalid_scenario")
    page.click("#save-scenario-button")
    page.wait_for_function(
        "document.querySelector('#save-error-dialog-description').textContent.includes('out-of-range index')"
    )
    assert error_dialog.is_visible()


def test_sim_time_formats_minutes_after_sixty_seconds(page) -> None:
    assert page.evaluate(
        r"""
        async () => {
            const { formatSimTime } = await import('/static/js/format.js?v=20260911a');
            return [
                formatSimTime(59999, 0.001),
                formatSimTime(60000, 0.001),
                formatSimTime(60001, 0.001),
                formatSimTime(65000, 0.001),
                formatSimTime(125000, 0.001),
            ];
        }
        """
    ) == ["59.999 s", "60.000 s", "1:00.001 min", "1:05.000 min", "2:05.000 min"]


def test_control_rate_is_an_advanced_parameter_and_stays_in_payload(page) -> None:
    advanced = page.locator("details.advanced")
    control_rate = page.locator("#control_update_rate_hz")

    assert advanced.locator("#control_update_rate_hz").count() == 1
    assert control_rate.is_hidden()
    page.click("details.advanced > summary")
    assert control_rate.is_visible()
    assert control_rate.input_value() == "10"

    control_rate.fill("7.5")
    assert page.evaluate(
        """
        async () => {
            const { buildRunPayload } = await import('/static/js/controls.js?v=20260911a');
            return buildRunPayload().control_update_rate_hz;
        }
        """
    ) == 7.5


def test_loss_marker_color_tracks_latest_threshold_crossing(page) -> None:
    result = page.evaluate(
        """
        async () => {
            const { resolveLossMarkerCrossingClass } = await import('/static/js/loss_chart.js?v=20260911a');
            const values = [12, 11, 9, 8, 10, 11, 7];

            const svg = document.createElementNS('http://www.w3.org/2000/svg', 'svg');
            const downMarker = document.createElementNS('http://www.w3.org/2000/svg', 'circle');
            const upMarker = document.createElementNS('http://www.w3.org/2000/svg', 'circle');
            const downReference = document.createElementNS('http://www.w3.org/2000/svg', 'circle');
            const okReference = document.createElementNS('http://www.w3.org/2000/svg', 'circle');
            const errorReference = document.createElementNS('http://www.w3.org/2000/svg', 'circle');
            downMarker.setAttribute('class', 'loss-marker loss-marker-crossing-down');
            upMarker.setAttribute('class', 'loss-marker loss-marker-crossing-up');
            downReference.style.fill = 'var(--loss-marker-down)';
            okReference.style.fill = 'var(--ok)';
            errorReference.style.fill = 'var(--error)';
            svg.append(downMarker, upMarker, downReference, okReference, errorReference);
            document.body.appendChild(svg);

            const result = {
                beforeCrossing: resolveLossMarkerCrossingClass(values, 1, 10),
                afterDownCrossing: resolveLossMarkerCrossingClass(values, 2, 10),
                downPersists: resolveLossMarkerCrossingClass(values, 3, 10),
                afterUpCrossing: resolveLossMarkerCrossingClass(values, 5, 10),
                afterSecondDownCrossing: resolveLossMarkerCrossingClass(values, 6, 10),
                seekBackRestoresDown: resolveLossMarkerCrossingClass(values, 3, 10),
                downUsesDedicatedColor: getComputedStyle(downMarker).fill === getComputedStyle(downReference).fill,
                downDiffersFromOkColor: getComputedStyle(downMarker).fill !== getComputedStyle(okReference).fill,
                upUsesErrorColor: getComputedStyle(upMarker).fill === getComputedStyle(errorReference).fill,
            };
            svg.remove();
            return result;
        }
        """
    )

    assert result == {
        "beforeCrossing": "",
        "afterDownCrossing": "loss-marker-crossing-down",
        "downPersists": "loss-marker-crossing-down",
        "afterUpCrossing": "loss-marker-crossing-up",
        "afterSecondDownCrossing": "loss-marker-crossing-down",
        "seekBackRestoresDown": "loss-marker-crossing-down",
        "downUsesDedicatedColor": True,
        "downDiffersFromOkColor": True,
        "upUsesErrorColor": True,
    }


def test_progress_meter_has_accessible_value(page) -> None:
    meter = page.locator("#progress-meter")
    assert meter.get_attribute("role") == "progressbar"
    assert meter.get_attribute("aria-valuenow") == "0"

    _fill_fast_run(page)
    page.click("#start-button")
    _wait_for_completed(page)
    assert page.locator("#progress-meter").get_attribute("aria-valuenow") == "100"


def test_idle_plot_shows_empty_state(page) -> None:
    # The plot shows a placeholder before any run and again after reset.
    assert page.locator("#plot .plot-empty").count() == 1
    assert page.locator("#point-error-chart .point-error-empty").count() == 1
    assert "disabled" in page.locator("#point-error-chart .point-error-empty").text_content().lower()
    assert page.locator("#plot circle").count() == 0


def test_realtime_run_streams_points_and_completes(page) -> None:
    page.check("#toggle-formation-loss")
    _fill_fast_run(page)
    page.click("#start-button")

    # Live frame counter advances and points are drawn into the SVG.
    page.wait_for_function("Number(document.getElementById('frame-value').textContent) > 0")
    page.wait_for_function("document.querySelectorAll('#plot circle').length > 0")
    page.wait_for_function("document.querySelectorAll('#loss-chart .loss-line').length > 0")
    page.wait_for_function("document.querySelectorAll('#loss-chart .loss-axis-tick').length > 0")
    page.wait_for_function(
        "Array.from(document.querySelectorAll('#loss-chart .loss-axis-title')).some(el => el.textContent.includes('(m)'))"
    )
    page.wait_for_function("document.querySelectorAll('#loss-chart .loss-threshold-line').length > 0")
    page.wait_for_function("document.querySelectorAll('#loss-chart .loss-marker-label').length > 0")
    page.wait_for_function(
        "(() => { const labels = [...document.querySelectorAll('#loss-chart .loss-axis-label')];"
        " const zero = labels.find(el => el.textContent.trim() === '0');"
        " if (!zero) return false;"
        " return Number(zero.getAttribute('x')) <= 60; })()"
    )
    assert "disabled" in page.locator("#point-error-chart .point-error-empty").text_content().lower()
    assert page.locator("#point-error-chart .point-error-bar").count() == 0

    _wait_for_completed(page)
    assert page.locator("#start-button").inner_text().strip() == "Start simulation"
    assert page.locator("#plot circle").count() > 0


def test_formation_loss_toggle_can_change_during_run(page) -> None:
    _fill_fast_run(page, max_iterations=30000)
    page.click("#start-button")
    page.wait_for_function("Number(document.getElementById('frame-value').textContent) > 0")
    assert page.locator("#loss-stage").is_hidden()
    assert page.locator("#loss-chart .loss-line").count() == 0
    page.evaluate(
        """
        () => {
            window.__controlMutationCount = 0;
            window.__controlObserver = new MutationObserver(records => {
                window.__controlMutationCount += records.length;
            });
            window.__controlObserver.observe(document.getElementById('scenario_name'), {
                attributes: true,
                attributeFilter: ['disabled'],
            });
        }
        """
    )
    page.wait_for_timeout(200)
    assert page.evaluate("window.__controlMutationCount") == 0
    page.evaluate("window.__controlObserver.disconnect()")

    page.check("#toggle-formation-loss")
    page.wait_for_function("document.querySelectorAll('#loss-chart .loss-line').length === 1")
    first_points = page.locator("#loss-chart .loss-line").get_attribute("points")

    page.uncheck("#toggle-formation-loss")
    page.evaluate(
        """
        () => {
            window.__lossMutationCount = 0;
            window.__lossObserver = new MutationObserver(records => {
                window.__lossMutationCount += records.length;
            });
            window.__lossObserver.observe(document.getElementById('loss-chart'), {
                attributes: true,
                childList: true,
                subtree: true,
            });
        }
        """
    )
    page.wait_for_timeout(250)
    assert page.evaluate("window.__lossMutationCount") == 0
    page.evaluate("window.__lossObserver.disconnect()")

    page.check("#toggle-formation-loss")
    page.wait_for_function(
        "previous => document.querySelector('#loss-chart .loss-line')?.getAttribute('points') !== previous",
        arg=first_points,
    )
    if page.locator("#status-label").inner_text().strip() != "COMPLETED":
        page.click("#reset-button")
        page.wait_for_function("document.getElementById('status-label').textContent.trim() === 'STOPPED'")


def test_point_error_toggle_enables_chart_and_scale_circle(page) -> None:
    page.check("#toggle-point-error")
    page.check("#toggle-formation-loss")
    page.check("#toggle-scale-circle")
    _fill_fast_run(page)
    page.click("#start-button")

    page.wait_for_function("document.querySelectorAll('#point-error-chart .point-error-bar').length > 0")
    page.wait_for_function(
        "document.querySelectorAll('#point-error-chart .point-error-whisker').length "
        "=== document.querySelectorAll('#point-error-chart .point-error-bar').length"
    )
    page.wait_for_function("document.querySelectorAll('#point-error-chart .point-error-average-line').length > 0")
    page.wait_for_function(
        "Array.from(document.querySelectorAll('#point-error-chart .point-error-axis-title')).some(el => el.textContent.includes('(m)'))"
    )
    page.wait_for_function("document.querySelectorAll('#plot .scale-circle').length === 1")
    assert page.evaluate(
        """
        () => {
            const label = document.querySelector('#point-error-chart .point-error-average-label');
            const line = document.querySelector('#point-error-chart .point-error-average-line');
            const axisTitle = document.querySelector('#point-error-chart .point-error-axis-title');
            const bars = [...document.querySelectorAll('#point-error-chart .point-error-bar')];
            const whiskers = [...document.querySelectorAll('#point-error-chart .point-error-whisker')];
            if (!label || !line || !axisTitle) return false;
            const rightmostBar = Math.max(...bars.map(bar => Number(bar.getAttribute('x')) + Number(bar.getAttribute('width'))));
            const chartChildren = [...document.querySelector('#point-error-chart').children];
            const barLayer = bars[0]?.parentElement;
            const whiskerLayer = whiskers[0]?.parentElement;
            return Number(label.getAttribute('x')) > Number(line.getAttribute('x2'))
                && label.getBBox().x > rightmostBar
                && Math.abs(Number(label.getAttribute('y')) - Number(line.getAttribute('y1'))) <= 2
                && label.getAttribute('text-anchor') === 'start'
                && Number(axisTitle.getAttribute('x')) > 0
                && whiskers.length === bars.length
                && document.querySelector('.point-error-statistic')?.textContent.includes('±1σ of |e| over incident links')
                && barLayer?.getAttribute('clip-path')
                && whiskerLayer?.getAttribute('clip-path')
                && chartChildren.indexOf(barLayer) < chartChildren.indexOf(whiskerLayer)
                && whiskers.every(whisker => Number(whisker.getAttribute('y1')) >= Number(whisker.getAttribute('y2')))
                && bars.every((bar, index) => {
                    const label = document.querySelectorAll('#point-error-chart .point-error-bar-label')[index];
                    const whisker = whiskers[index];
                    const barY = Number(bar.getAttribute('y'));
                    const barBottom = barY + Number(bar.getAttribute('height'));
                    return label
                        && Number(bar.getAttribute('width')) > 18
                        && Math.abs(barBottom - 216) <= 0.01
                        && barY >= Number(whisker.getAttribute('y2'))
                        && barY <= Number(whisker.getAttribute('y1'))
                        && Number(label.getAttribute('y')) < barY;
                });
        }
        """
    )
    assert page.evaluate(
        """
        () => {
            const axisTitle = document.querySelector('#loss-chart .loss-axis-title');
            return !!axisTitle && Number(axisTitle.getAttribute('x')) > 0;
        }
        """
    )
    _wait_for_completed(page)
    final_error_labels = page.locator("#point-error-chart .point-error-bar-label").all_text_contents()
    page.eval_on_selector(
        "#frame-slider",
        "el => { el.value = '0'; el.dispatchEvent(new Event('input', { bubbles: true })); }",
    )
    page.wait_for_function(
        "finalLabels => JSON.stringify([...document.querySelectorAll('#point-error-chart .point-error-bar-label')].map(el => el.textContent)) !== JSON.stringify(finalLabels)",
        arg=final_error_labels,
    )
    assert page.locator("#point-error-chart .point-error-whisker").count() == page.locator(
        "#point-error-chart .point-error-bar"
    ).count()


def test_rmse_point_error_chart_uses_rms_summary(page) -> None:
    page.select_option("#evaluation_metric", "rmse")
    page.check("#toggle-point-error")
    _fill_fast_run(page)
    page.click("#start-button")

    page.wait_for_function(
        "document.querySelector('#point-error-chart .point-error-average-label')?.textContent.startsWith('RMS ')",
    )
    assert page.locator("#point-error-chart .point-error-whisker").count() == 0
    _wait_for_completed(page)


def test_point_error_chart_scale_is_dynamic_until_user_adjusts_it(page) -> None:
    page.evaluate(
        """
        async () => {
            const chart = await import('/static/js/point_error_chart.js?v=20260911a');
            const { state } = await import('/static/js/state.js?v=20260911a');
            state.displayOptions.showPointError = true;
            state.runMetadata = { evaluation_metric: 'mae' };
            chart.setPointErrorSeries([[100]], [[10]], 0, { jobId: 'scale-test' });
        }
        """
    )
    first_max = page.evaluate(
        "() => Math.max(...[...document.querySelectorAll('#point-error-chart .point-error-axis-label')].slice(0, -1).map(el => Number(el.textContent)))"
    )
    page.evaluate(
        """async () => {
            const chart = await import('/static/js/point_error_chart.js?v=20260911a');
            chart.setPointErrorSeries([[100], [0.1]], [[10], [0.02]], 1, { jobId: 'scale-test' });
        }"""
    )
    second_max = page.evaluate(
        "() => Math.max(...[...document.querySelectorAll('#point-error-chart .point-error-axis-label')].slice(0, -1).map(el => Number(el.textContent)))"
    )
    assert first_max > 100
    assert second_max == 1
    page.eval_on_selector("#point-error-scale-increase", "element => element.click()")
    zoomed_in_max = page.evaluate(
        "() => Math.max(...[...document.querySelectorAll('#point-error-chart .point-error-axis-label')].slice(0, -1).map(el => Number(el.textContent)))"
    )
    assert zoomed_in_max < second_max
    page.evaluate(
        """async () => {
            const chart = await import('/static/js/point_error_chart.js?v=20260911a');
            chart.setPointErrorSeries([[100], [0.1]], [[10], [0.02]], 0, { jobId: 'scale-test' });
        }"""
    )
    manual_max = page.evaluate(
        "() => Math.max(...[...document.querySelectorAll('#point-error-chart .point-error-axis-label')].slice(0, -1).map(el => Number(el.textContent)))"
    )
    assert manual_max == zoomed_in_max
    page.eval_on_selector(
        "#point-error-scale-auto",
        "element => element.click()",
    )
    automatic_max = page.evaluate(
        "() => Math.max(...[...document.querySelectorAll('#point-error-chart .point-error-axis-label')].slice(0, -1).map(el => Number(el.textContent)))"
    )
    assert automatic_max == first_max
    page.eval_on_selector(
        "#point-error-scale-increase",
        "element => Array.from({ length: 6 }, () => element.click())",
    )
    deep_zoom_max = page.evaluate(
        "() => Math.max(...[...document.querySelectorAll('#point-error-chart .point-error-axis-label')].slice(0, -1).map(el => Number(el.textContent)))"
    )
    assert deep_zoom_max < first_max / 10
    page.eval_on_selector(
        "#point-error-scale-increase",
        "element => Array.from({ length: 10 }, () => element.click())",
    )
    ultra_zoom = page.evaluate(
        """() => ({
            max: Math.max(...[...document.querySelectorAll('#point-error-chart .point-error-axis-label')]
                .slice(0, -1).map(el => Number(el.textContent))),
            barY: Number(document.querySelector('#point-error-chart .point-error-bar').getAttribute('y')),
        })"""
    )
    assert ultra_zoom["max"] < 1
    assert ultra_zoom["barY"] < 100
    assert page.locator("#point-error-chart clipPath#point-error-plot-clip").count() == 1
    assert page.locator("#point-error-chart .point-error-bar").evaluate(
        "element => element.parentElement.getAttribute('clip-path') === 'url(#point-error-plot-clip)'"
    )
    page.eval_on_selector(
        "#point-error-scale-decrease",
        "element => Array.from({ length: 12 }, () => element.click())",
    )
    y_tick_count = page.locator("#point-error-chart .point-error-axis-label").count() - 1
    assert y_tick_count <= 6


def test_point_error_chart_keeps_large_tick_labels_intact(page) -> None:
    page.evaluate(
        """
        async () => {
            const chart = await import('/static/js/point_error_chart.js?v=20260911a');
            const { state } = await import('/static/js/state.js?v=20260911a');
            state.displayOptions.showPointError = true;
            state.runMetadata = { evaluation_metric: 'mae' };
            chart.setPointErrorSeries([[1000]], [[0]], 0, { jobId: 'large-ticks' });
        }
        """
    )
    labels = page.locator("#point-error-chart .point-error-axis-label").all_text_contents()
    assert "1000" in labels
    assert "1" not in labels


def test_desired_structure_overlay_toggle_renders_overlay(page) -> None:
    page.check("#toggle-desired-structure")
    _fill_fast_run(page)
    page.click("#start-button")

    page.wait_for_function("document.querySelectorAll('#plot path.desired-structure-path').length === 1")
    page.wait_for_function(
        """
        () => {
            const pointCount = document.querySelectorAll('#plot circle.point').length;
            const path = document.querySelector('#plot path.desired-structure-path');
            const segmentCount = (path?.getAttribute('d').match(/\\bM\\s/g) || []).length;
            return segmentCount === 12;
        }
        """
    )
    page.select_option("#desired-structure-edge-mode", "complete")
    page.wait_for_function(
        """
        () => {
            const pointCount = document.querySelectorAll('#plot circle.point').length;
            const path = document.querySelector('#plot path.desired-structure-path');
            const segmentCount = (path?.getAttribute('d').match(/\\bM\\s/g) || []).length;
            return pointCount >= 2 && segmentCount === pointCount * (pointCount - 1) / 2;
        }
        """
    )
    page.uncheck("#toggle-desired-structure")
    page.wait_for_function("document.querySelectorAll('#plot path.desired-structure-path').length === 0")
    _wait_for_completed(page)


def test_custom_scenario_regular_polygon_matches_scale_circle(page) -> None:
    page.select_option("#scenario_name", "custom_scenario1")
    page.check("#toggle-scale-circle")
    page.check("#toggle-desired-structure")
    _fill_fast_run(page)
    page.click("#start-button")

    page.wait_for_function("document.querySelector('#plot .scale-circle') !== null")
    page.wait_for_function("document.querySelector('#plot path.desired-structure-path') !== null")
    measurements = page.evaluate(
        r"""
        () => {
            const circle = document.querySelector('#plot .scale-circle');
            const path = document.querySelector('#plot path.desired-structure-path');
            const matrix = path?.transform.baseVal.consolidate()?.matrix;
            const values = (path?.getAttribute('d').match(/-?\d+(?:\.\d+)?(?:e[+-]?\d+)?/gi) || []).map(Number);
            if (!circle || !path || !matrix || values.length === 0 || values.length % 2 !== 0) return null;

            const centerX = Number(circle.getAttribute('cx'));
            const centerY = Number(circle.getAttribute('cy'));
            const circleRadius = Number(circle.getAttribute('r'));
            let maxVertexRadius = 0;
            for (let index = 0; index < values.length; index += 2) {
                const x = values[index];
                const y = values[index + 1];
                const transformedX = matrix.a * x + matrix.c * y + matrix.e;
                const transformedY = matrix.b * x + matrix.d * y + matrix.f;
                maxVertexRadius = Math.max(
                    maxVertexRadius,
                    Math.hypot(transformedX - centerX, transformedY - centerY),
                );
            }
            return {
                circleRadius,
                maxVertexRadius,
                centerOffset: Math.hypot(matrix.e - centerX, matrix.f - centerY),
            };
        }
        """
    )
    assert measurements is not None
    assert measurements["centerOffset"] == pytest.approx(0.0, abs=1e-4)
    assert measurements["maxVertexRadius"] == pytest.approx(measurements["circleRadius"], abs=1e-4)
    _wait_for_completed(page)


def test_chunked_mode_shows_controls_and_completes(page) -> None:
    page.check("#toggle-formation-loss")
    page.select_option("#playback_mode", "chunked")
    # Chunk controls become visible only in chunked mode.
    assert page.locator("#chunk-iterations-label").is_visible()
    page.fill("#chunk_iterations", "10")
    _fill_fast_run(page, max_iterations=25)
    page.click("#start-button")
    page.wait_for_function("document.querySelectorAll('#loss-chart .loss-line').length > 0")
    _wait_for_completed(page)
    assert page.locator("#plot circle").count() > 0


def test_postrun_waits_for_play_then_plays(page) -> None:
    page.check("#toggle-formation-loss")
    page.select_option("#playback_mode", "postrun")
    _fill_fast_run(page, max_iterations=40)
    page.click("#start-button")
    _wait_for_completed(page)

    # Compute finished: the timeline appears but playback has NOT auto-started.
    assert page.locator("#timeline").is_visible()
    assert "Play" in page.locator("#play-button").inner_text()
    assert page.locator("#plot circle").count() > 0  # first frame is rendered
    assert page.locator("#loss-chart .loss-line").count() == 1
    assert page.locator("#frame-readout").inner_text().strip().startswith("1 /")

    # Pressing Play runs the buffered history through to the final frame.
    page.click("#play-button")
    page.wait_for_function(
        "document.getElementById('frame-readout').textContent.trim().startsWith('40')",
        timeout=15000,
    )


def test_timeline_replay_and_seek(page) -> None:
    # A completed realtime run leaves a buffered, seekable timeline.
    page.check("#toggle-formation-loss")
    _fill_fast_run(page, max_iterations=40)
    page.click("#start-button")
    _wait_for_completed(page)

    assert page.locator("#timeline").is_visible()
    assert page.locator("#frame-slider").get_attribute("max") == "39"

    # Seek to a specific frame via the scrubber.
    page.eval_on_selector(
        "#frame-slider",
        "el => { el.value = '10'; el.dispatchEvent(new Event('input', { bubbles: true })); }",
    )
    assert page.locator("#frame-readout").inner_text().strip().startswith("11 /")
    assert page.locator("#loss-chart .loss-marker").count() == 1
    assert page.locator("#loss-chart .loss-marker-label").count() == 1
    assert page.locator("#point-error-chart .point-error-average-line").count() == 0

    # Replay restarts from the beginning (no recompute) and runs to the end.
    page.click("#replay-button")
    page.wait_for_function(
        "document.getElementById('frame-readout').textContent.trim().startsWith('40')",
        timeout=15000,
    )
    page.check("#toggle-desired-structure")
    page.eval_on_selector(
        "#frame-slider",
        "el => { el.value = '7'; el.dispatchEvent(new Event('input', { bubbles: true })); }",
    )
    page.wait_for_function("document.querySelectorAll('#plot path.desired-structure-path').length === 1")


def test_timeline_speed_control_changes_playback_rate(page) -> None:
    _fill_fast_run(page, max_iterations=200)
    page.click("#start-button")
    _wait_for_completed(page)

    page.eval_on_selector(
        "#frame-slider",
        "el => { el.value = '59'; el.dispatchEvent(new Event('input', { bubbles: true })); }",
    )
    page.eval_on_selector(
        "#playback-speed-slider",
        "el => { el.value = '1'; el.dispatchEvent(new Event('input', { bubbles: true })); }",
    )
    assert page.locator("#playback-speed-value").inner_text().strip() == "x0.5"
    page.click("#play-button")
    page.wait_for_function(
        "Number(document.getElementById('frame-readout').textContent.split('/')[0].trim()) >= 65"
    )
    frame_before_speed_change = int(page.locator("#frame-readout").inner_text().split("/")[0].strip())

    page.eval_on_selector(
        "#playback-speed-slider",
        "el => { el.value = '2'; el.dispatchEvent(new Event('input', { bubbles: true })); }",
    )
    assert page.locator("#playback-speed-value").inner_text().strip() == "x1"
    page.wait_for_timeout(100)
    frame_after_speed_change = int(page.locator("#frame-readout").inner_text().split("/")[0].strip())
    assert frame_before_speed_change <= frame_after_speed_change <= frame_before_speed_change + 20


def test_playback_does_not_jump_to_end_after_short_ui_stall(page) -> None:
    page.select_option("#playback_mode", "postrun")
    _fill_fast_run(page, max_iterations=200)
    page.click("#start-button")
    _wait_for_completed(page)

    frame_after_stall = page.evaluate(
        """
        async () => {
            const frameSlider = document.getElementById('frame-slider');
            frameSlider.value = '192';
            frameSlider.dispatchEvent(new Event('input', { bubbles: true }));
            document.getElementById('play-button').click();

            await new Promise(resolve => requestAnimationFrame(resolve));
            const stallStartedAt = performance.now();
            while (performance.now() - stallStartedAt < 80) {
                // Simulate a short busy render on the browser's main thread.
            }
            await new Promise(resolve => requestAnimationFrame(resolve));
            return Number(document.getElementById('frame-slider').value);
        }
        """
    )

    assert 192 <= frame_after_stall <= 196


def test_play_from_final_frame_restarts_at_beginning(page) -> None:
    _fill_fast_run(page, max_iterations=80)
    page.click("#start-button")
    _wait_for_completed(page)

    assert page.locator("#frame-readout").inner_text().strip().startswith("80 /")
    page.click("#play-button")
    page.wait_for_function(
        "Number(document.getElementById('frame-slider').value) < 10",
        timeout=3000,
    )


def test_pause_resume_while_last_frame_is_rendering_does_not_restart(page) -> None:
    page.evaluate(
        """
        async () => {
            const { showTimeline } = await import('/static/js/timeline.js?v=20260911a');
            showTimeline([[[0, 0], [1, 0], [2, 0]]], 0.3, {
                autoplay: true,
                jobId: 'last-frame-resume-test',
            });
        }
        """
    )
    page.wait_for_function(
        """
        document.getElementById('frame-slider').value === '2'
            && document.getElementById('play-button').textContent.includes('Pause')
        """
    )

    page.click("#play-button")
    page.click("#play-button")
    page.wait_for_timeout(50)

    assert page.locator("#frame-slider").input_value() == "2"


def test_refreshing_same_timeline_preserves_scrub_position(page) -> None:
    _fill_fast_run(page, max_iterations=40)
    page.click("#start-button")
    _wait_for_completed(page)
    page.eval_on_selector(
        "#frame-slider",
        "el => { el.value = '10'; el.dispatchEvent(new Event('input', { bubbles: true })); }",
    )

    page.evaluate(
        """
        async () => {
            const { state } = await import('/static/js/state.js?v=20260911a');
            const { showTimeline } = await import('/static/js/timeline.js?v=20260911a');
            const clip = state.bufferedClip;
            const pointCount = clip.frames[0].length;
            const positionHistory = Array.from(
                { length: pointCount },
                (_, pointIndex) => clip.frames.map(frame => frame[pointIndex]),
            );
            showTimeline(positionHistory, clip.dt, {
                autoplay: false,
                lossHistory: clip.lossHistory,
                pointErrorHistory: clip.pointErrorHistory,
                communicationHistory: clip.communicationHistory,
                jobId: clip.jobId,
            });
        }
        """
    )

    assert page.locator("#frame-slider").input_value() == "10"
    assert page.locator("#frame-readout").inner_text().strip().startswith("11 /")


def test_presets_save_and_load_roundtrip(page) -> None:
    page.click("details.advanced > summary")
    page.fill("#max_iterations", "1234")
    page.fill("#relative_altitude_weight", "1.75")
    page.select_option("#range_bias_profile", "bp400_empirical")
    page.check("#toggle-formation-loss")
    page.check("#toggle-backend-performance")
    page.select_option("#desired-structure-edge-mode", "complete")
    page.fill("#config-preset-name", "harness-preset")
    page.click("#save-preset-button")
    # The saved preset appears in the select.
    page.wait_for_function(
        "Array.from(document.querySelectorAll('#config-preset-select option'))"
        ".some(o => o.value === 'harness-preset')"
    )

    # Mutate the field, then load the preset and confirm it is restored.
    page.fill("#max_iterations", "5")
    page.fill("#relative_altitude_weight", "0")
    page.select_option("#range_bias_profile", "none")
    page.uncheck("#toggle-formation-loss")
    page.uncheck("#toggle-backend-performance")
    page.select_option("#desired-structure-edge-mode", "outline")
    page.select_option("#config-preset-select", "harness-preset")
    page.click("#load-preset-button")
    assert page.input_value("#max_iterations") == "1234"
    assert page.input_value("#relative_altitude_weight") == "1.75"
    assert page.input_value("#range_bias_profile") == "bp400_empirical"
    assert page.locator("#toggle-formation-loss").is_checked()
    assert page.locator("#toggle-backend-performance").is_checked()
    assert page.input_value("#desired-structure-edge-mode") == "complete"
    assert page.locator("#compute-rate-stat").is_visible()

    page.select_option("#config-preset-select", "harness-preset")
    page.click("#delete-preset-button")
    page.wait_for_function(
        "Array.from(document.querySelectorAll('#config-preset-select option'))"
        ".every(o => o.value !== 'harness-preset')"
    )


def test_legacy_presets_migrate_loss_type_and_reject_unknown_values(page) -> None:
    mae_mapping = page.evaluate(
        "import('/static/js/presets.js?v=20260911a')"
        ".then(module => module.migrateLegacyPreset({ loss_type: 'mae' }).preset.evaluation_metric)",
    )
    assert mae_mapping == "mae"

    page.evaluate(
        """
        window.localStorage.setItem(
            'simulator-web-config-presets',
            JSON.stringify({
                legacyMse: { scenario_name: 'algorithm_only_flat', loss_type: 'mse' },
                legacyUnknown: { scenario_name: 'algorithm_only_flat', loss_type: 'median' },
            }),
        )
        """
    )
    page.reload()
    page.wait_for_function("document.querySelectorAll('#scenario_name option').length > 0")

    page.select_option("#config-preset-select", "legacyMse")
    page.click("#load-preset-button")
    assert page.input_value("#evaluation_metric") == "rmse"
    assert page.input_value("#desired-structure-edge-mode") == "outline"
    assert "PresetMigration" in page.locator("#error-box").inner_text()
    migrated = page.evaluate(
        "JSON.parse(window.localStorage.getItem('simulator-web-config-presets')).legacyMse",
    )
    assert migrated["evaluation_metric"] == "rmse"
    assert "loss_type" not in migrated

    page.select_option("#evaluation_metric", "mae")
    page.select_option("#config-preset-select", "legacyUnknown")
    page.click("#load-preset-button")
    assert page.input_value("#evaluation_metric") == "mae"
    assert "Unsupported legacy loss_type 'median'" in page.locator("#error-box").inner_text()
    rejected = page.evaluate(
        "JSON.parse(window.localStorage.getItem('simulator-web-config-presets')).legacyUnknown",
    )
    assert rejected["loss_type"] == "median"


def test_role_colors_trails_and_summary(page) -> None:
    # defaults_with_overrides mixes algorithm- and manual-controlled points, so
    # the role colours, legend, trails and end-of-run summary all activate.
    page.select_option("#scenario_name", "defaults_with_overrides")
    page.fill("#max_iterations", "60")
    page.fill("#seed", "7")
    page.click("#start-button")
    page.wait_for_function("document.querySelectorAll('#plot circle').length > 0")

    role_classes = page.eval_on_selector_all(
        "#plot circle",
        "els => [...new Set(els.map(e => e.getAttribute('class')))]",
    )
    assert any("role-algorithm" in cls for cls in role_classes)
    assert any("role-manual" in cls for cls in role_classes)

    page.wait_for_function("document.querySelectorAll('#plot polyline.trail').length > 0")

    page.uncheck("#toggle-trails")
    page.wait_for_function("document.querySelectorAll('#plot polyline.trail').length === 0")
    page.check("#toggle-trails")
    page.wait_for_function("document.querySelectorAll('#plot polyline.trail').length > 0")

    _wait_for_completed(page)
    assert page.locator("#run-summary").get_attribute("hidden") is None
    assert page.locator("#run-summary .summary-row").count() >= 2
    assert "Relative-altitude RMSE" in page.locator("#run-summary").inner_text()


def test_timeline_is_part_of_sticky_controls(page) -> None:
    page.select_option("#playback_mode", "postrun")
    _fill_fast_run(page, max_iterations=20)
    page.click("#start-button")
    _wait_for_completed(page)
    assert page.evaluate(
        """
        () => {
                const timeline = document.getElementById('timeline');
                const stickyControls = timeline.closest('.viewer-sticky-controls');
                return stickyControls !== null
                    && getComputedStyle(stickyControls).position === 'sticky';
        }
        """
    )


def test_theme_toggle_switches_and_persists(page) -> None:
    # Default theme is light (no stored preference); toggling flips to dark,
    # recolors via the data-theme attribute, and persists across reloads.
    assert page.evaluate("document.documentElement.dataset.theme") == "light"
    page.click("#theme-toggle")
    assert page.evaluate("document.documentElement.dataset.theme") == "dark"
    assert page.evaluate("window.localStorage.getItem('dashboard-theme')") == "dark"

    page.reload()
    page.wait_for_function("document.querySelectorAll('#scenario_name option').length > 0")
    assert page.evaluate("document.documentElement.dataset.theme") == "dark"


def test_stop_midrun_shows_partial_timeline_then_clears(page) -> None:
    _fill_fast_run(page, max_iterations=5000)
    page.click("#start-button")
    page.wait_for_function("Number(document.getElementById('frame-value').textContent) > 10")

    # First Stop: cancel the run and surface the partial history for scrubbing.
    page.click("#reset-button")
    page.wait_for_function(
        "document.getElementById('status-label').textContent.trim() === 'STOPPED'"
    )
    page.wait_for_function("!document.getElementById('timeline').hidden")
    slider_max = int(page.locator("#frame-slider").get_attribute("max"))
    assert 0 < slider_max < 4999  # partial, not the full run

    # Scrub backward through the partial history.
    page.eval_on_selector(
        "#frame-slider",
        "el => { el.value = '3'; el.dispatchEvent(new Event('input', { bubbles: true })); }",
    )
    assert page.locator("#frame-readout").inner_text().strip().startswith("4 /")

    # Second Stop (no active run): full reset back to idle.
    page.click("#reset-button")
    page.wait_for_function(
        "document.getElementById('status-label').textContent.trim() === 'Idle'"
    )
    assert page.locator("#timeline").is_hidden()
    assert page.locator("#start-button").inner_text().strip() == "Start simulation"


def test_cached_reload_renders_points_and_stop_uses_shared_run_state(page) -> None:
    page.reload()
    page.wait_for_function("document.querySelectorAll('#scenario_name option').length > 0")
    module_urls = page.evaluate(
        "performance.getEntriesByType('resource')"
        ".map(entry => entry.name)"
        ".filter(url => url.includes('/static/js/'))",
    )
    assert module_urls
    assert all("v=" in url for url in module_urls)
    assert any(
        "/static/js/main.js" in url and "v=20260910b" in url
        for url in module_urls
    )
    assert any(
        "/static/js/monte_carlo.js" in url and "v=20260909k" in url
        for url in module_urls
    )

    _fill_fast_run(page, max_iterations=5000)
    page.click("#start-button")
    page.wait_for_function("document.querySelectorAll('#plot circle.point').length > 0")
    page.wait_for_function("Number(document.getElementById('frame-value').textContent) > 10")

    page.click("#reset-button")

    page.wait_for_function(
        "document.getElementById('status-label').textContent.trim() === 'STOPPED'",
    )


def test_stop_waits_for_job_id_then_cancels_run_before_headers_arrive(page) -> None:
    page.evaluate(
        """
        () => {
            const originalFetch = window.fetch.bind(window);
            window.__cancelledJobIds = [];
            window.fetch = async (input, init = {}) => {
                const url = typeof input === 'string' ? input : input.url;
                if (url === '/api/runs' && init.method === 'POST') {
                    const response = await originalFetch(input, init);
                    return new Promise((resolve) => {
                        window.__releaseCreateResponse = () => resolve(response);
                    });
                }
                if (url.includes('/api/runs/') && url.endsWith('/cancel')) {
                    window.__cancelledJobIds.push(url.split('/')[3]);
                }
                return originalFetch(input, init);
            };
        }
        """
    )
    _fill_fast_run(page)
    page.click("#start-button")
    page.wait_for_function(
        "document.getElementById('status-label').textContent.trim() === 'SUBMITTING'",
    )

    page.click("#reset-button")
    page.wait_for_function(
        "document.getElementById('status-label').textContent.trim() === 'STOPPED'",
    )
    assert "Stop queued" in page.locator("#status-text").inner_text()

    page.wait_for_function("typeof window.__releaseCreateResponse === 'function'")
    page.evaluate("window.__releaseCreateResponse()")
    page.wait_for_function("window.__cancelledJobIds.length === 1")
    cancelled_job_id = page.evaluate("window.__cancelledJobIds[0]")
    page.wait_for_function(
        "async jobId => (await (await fetch(`/api/runs/${jobId}`)).json()).status === 'cancelled'",
        arg=cancelled_job_id,
    )
    page.wait_for_function(
        "document.getElementById('status-label').textContent.trim() === 'STOPPED'",
    )


def test_stop_during_create_response_json_cancels_created_job(page) -> None:
    page.evaluate(
        """
        () => {
            const originalFetch = window.fetch.bind(window);
            window.__cancelledJobIds = [];
            window.fetch = async (input, init = {}) => {
                const url = typeof input === 'string' ? input : input.url;
                if (url === '/api/runs' && init.method === 'POST') {
                    const response = await originalFetch(input, init);
                    const body = await response.json();
                    return {
                        ok: response.ok,
                        json: () => new Promise((resolve) => {
                            window.__releaseCreateJson = () => resolve(body);
                        }),
                    };
                }
                if (url.includes('/api/runs/') && url.endsWith('/cancel')) {
                    window.__cancelledJobIds.push(url.split('/')[3]);
                }
                return originalFetch(input, init);
            };
        }
        """
    )
    _fill_fast_run(page, max_iterations=5000)
    page.click("#start-button")
    page.wait_for_function("typeof window.__releaseCreateJson === 'function'")

    page.click("#reset-button")
    page.evaluate("window.__releaseCreateJson()")

    page.wait_for_function("window.__cancelledJobIds.length === 1")
    cancelled_job_id = page.evaluate("window.__cancelledJobIds[0]")
    page.wait_for_function(
        "async jobId => (await (await fetch(`/api/runs/${jobId}`)).json()).status === 'cancelled'",
        arg=cancelled_job_id,
    )


def test_create_failure_after_stop_keeps_stopped_state(page) -> None:
    page.evaluate(
        """
        () => {
            const originalFetch = window.fetch.bind(window);
            window.fetch = (input, init = {}) => {
                const url = typeof input === 'string' ? input : input.url;
                if (url === '/api/runs' && init.method === 'POST') {
                    return new Promise((resolve, reject) => {
                        window.__rejectCreateRequest = () => reject(new Error('simulated create failure'));
                    });
                }
                return originalFetch(input, init);
            };
        }
        """
    )
    _fill_fast_run(page)
    page.click("#start-button")
    page.wait_for_function("typeof window.__rejectCreateRequest === 'function'")
    page.click("#reset-button")
    page.evaluate("window.__rejectCreateRequest()")

    page.wait_for_function(
        "document.getElementById('status-text').textContent.includes('no job was created')",
    )
    assert page.locator("#status-label").inner_text().strip() == "STOPPED"
    assert "simulated create failure" in page.locator("#error-box").inner_text()


def test_completed_before_queued_cancel_remains_completed(page) -> None:
    page.evaluate(
        """
        () => {
            const originalFetch = window.fetch.bind(window);
            window.__cancelledJobIds = [];
            window.fetch = async (input, init = {}) => {
                const url = typeof input === 'string' ? input : input.url;
                if (url === '/api/runs' && init.method === 'POST') {
                    const response = await originalFetch(input, init);
                    const body = await response.json();
                    window.__completedBeforeCancelJobId = body.job_id;
                    return new Promise((resolve) => {
                        window.__releaseCompletedCreate = () => resolve({
                            ok: response.ok,
                            json: async () => body,
                        });
                    });
                }
                if (url.includes('/api/runs/') && url.endsWith('/cancel')) {
                    window.__cancelledJobIds.push(url.split('/')[3]);
                }
                return originalFetch(input, init);
            };
        }
        """
    )
    _fill_fast_run(page, max_iterations=1)
    page.click("#start-button")
    page.wait_for_function("Boolean(window.__completedBeforeCancelJobId)")
    job_id = page.evaluate("window.__completedBeforeCancelJobId")
    page.wait_for_function(
        "async jobId => (await (await fetch(`/api/runs/${jobId}`)).json()).status === 'completed'",
        arg=job_id,
    )

    page.click("#reset-button")
    page.evaluate("window.__releaseCompletedCreate()")

    page.wait_for_function("window.__cancelledJobIds.length === 1")
    _wait_for_completed(page)
    assert page.evaluate("window.__cancelledJobIds[0]") == job_id


def test_late_create_response_is_cancelled_without_replacing_new_run(page) -> None:
    page.evaluate(
        """
        () => {
            const originalFetch = window.fetch.bind(window);
            window.__createCount = 0;
            window.__cancelledJobIds = [];
            window.fetch = async (input, init = {}) => {
                const url = typeof input === 'string' ? input : input.url;
                if (url === '/api/runs' && init.method === 'POST') {
                    window.__createCount += 1;
                    const requestNumber = window.__createCount;
                    const response = await originalFetch(input, init);
                    const body = await response.json();
                    if (requestNumber === 1) {
                        window.__firstCreatedJobId = body.job_id;
                        return {
                            ok: response.ok,
                            json: () => new Promise((resolve) => {
                                window.__releaseFirstCreateJson = () => resolve(body);
                            }),
                        };
                    }
                    window.__secondCreatedJobId = body.job_id;
                    return { ok: response.ok, json: async () => body };
                }
                if (url.includes('/api/runs/') && url.endsWith('/cancel')) {
                    window.__cancelledJobIds.push(url.split('/')[3]);
                }
                return originalFetch(input, init);
            };
        }
        """
    )
    _fill_fast_run(page, max_iterations=5000)
    page.click("#start-button")
    page.wait_for_function("typeof window.__releaseFirstCreateJson === 'function'")
    page.click("#reset-button")

    page.fill("#max_iterations", "50")
    page.click("#start-button")
    page.wait_for_function("Boolean(window.__secondCreatedJobId)")
    second_job_id = page.evaluate("window.__secondCreatedJobId")

    page.evaluate("window.__releaseFirstCreateJson()")
    page.wait_for_function("window.__cancelledJobIds.includes(window.__firstCreatedJobId)")
    assert second_job_id not in page.evaluate("window.__cancelledJobIds")
    _wait_for_completed(page)


def test_pause_midrun_scrub_then_resume_completes(page) -> None:
    _fill_fast_run(page, max_iterations=200)
    page.click("#start-button")
    page.wait_for_function("Number(document.getElementById('frame-value').textContent) > 10")

    # Pause via the primary button, then the scrub timeline appears.
    page.click("#start-button")
    page.wait_for_function("!document.getElementById('timeline').hidden")
    assert page.locator("#start-button").inner_text().strip() == "Resume"
    assert page.evaluate(
        "import('/static/js/state.js?v=20260911a').then(({ state }) => state.eventSource === null)"
    )
    slider_max = int(page.locator("#frame-slider").get_attribute("max"))
    assert slider_max > 0

    page.eval_on_selector(
        "#frame-slider",
        "el => { el.value = '1'; el.dispatchEvent(new Event('input', { bubbles: true })); }",
    )
    assert page.locator("#frame-readout").inner_text().strip().startswith("2 /")

    # Resume: timeline hides and the run continues to completion.
    page.click("#start-button")
    page.wait_for_function("document.getElementById('timeline').hidden")
    page.wait_for_function(
        """
        import('/static/js/state.js?v=20260911a')
            .then(({ state }) => state.eventSource !== null)
        """
    )
    _wait_for_completed(page)


def test_pause_resume_preserves_full_realtime_loss_series(page) -> None:
    page.check("#toggle-formation-loss")
    _fill_fast_run(page, max_iterations=5000)
    page.click("#start-button")
    page.wait_for_function("Number(document.getElementById('frame-value').textContent) > 50")

    page.click("#start-button")
    page.wait_for_function("!document.getElementById('timeline').hidden")
    paused_frame_count = int(page.locator("#frame-slider").get_attribute("max")) + 1
    paused_loss_count = page.locator("#loss-chart .loss-line").get_attribute("points").count(" ") + 1
    assert paused_loss_count == paused_frame_count

    page.click("#start-button")
    page.wait_for_function("document.getElementById('timeline').hidden")
    page.wait_for_function(
        f"Number(document.getElementById('frame-value').textContent) > {paused_frame_count + 5}"
    )
    live_loss_count = page.locator("#loss-chart .loss-line").get_attribute("points").count(" ") + 1
    assert live_loss_count > paused_loss_count

    page.click("#start-button")
    page.wait_for_function("!document.getElementById('timeline').hidden")
    second_pause_frame_count = int(page.locator("#frame-slider").get_attribute("max")) + 1
    second_pause_loss_count = page.locator("#loss-chart .loss-line").get_attribute("points").count(" ") + 1
    assert second_pause_loss_count == second_pause_frame_count
    assert second_pause_loss_count > paused_loss_count

    page.click("#reset-button")
    page.wait_for_function("document.getElementById('status-label').textContent.trim() === 'STOPPED'")


def test_postrun_stop_midcompute_shows_partial_timeline(page) -> None:
    page.select_option("#playback_mode", "postrun")
    _fill_fast_run(page, max_iterations=5000)
    page.click("#start-button")
    # In postrun mode frames are not streamed; wait for compute progress instead.
    page.wait_for_function(
        "document.getElementById('status-text').textContent.includes('Computing')"
    )
    page.wait_for_timeout(400)

    page.click("#reset-button")
    page.wait_for_function(
        "document.getElementById('status-label').textContent.trim() === 'STOPPED'"
    )
    page.wait_for_function("!document.getElementById('timeline').hidden")
    assert int(page.locator("#frame-slider").get_attribute("max")) < 4999


def test_half_range_field_follows_scenario(page) -> None:
    assert page.input_value("#uniform_half_range") == "12"
    page.select_option("#scenario_name", "defaults_with_overrides")
    assert page.input_value("#uniform_half_range") == "8"
    # Explicit-initialization scenario: the knob is disabled as not applicable.
    page.select_option("#scenario_name", "mixed_control_demo")
    assert page.locator("#uniform_half_range").is_disabled()
    page.select_option("#scenario_name", "algorithm_only")
    assert page.input_value("#uniform_half_range") == "12"
    assert not page.locator("#uniform_half_range").is_disabled()

    page.click("#scenario-editor-tab")
    page.click("#new-scenario-button")
    half_range_control = page.get_by_text("Half range", exact=True).locator("..").locator("input")
    assert half_range_control.input_value() == "12"


def test_scenario_editor_supports_communication_transitions(page) -> None:
    page.click("#scenario-editor-tab")
    page.click("#new-scenario-button")
    defaults_plan = page.locator(".plan-card").first
    defaults_plan.locator("text=Add transition").click()
    transition = defaults_plan.locator(".transition-card")
    transition.locator("select").first.select_option("set_communication")

    communication_select = defaults_plan.locator(".transition-card").locator("select").nth(1)
    assert communication_select.is_visible()
    assert communication_select.input_value() == "false"
    target_select = defaults_plan.locator(".transition-card").locator("select").nth(2)
    assert target_select.input_value() == "single"
    defaults_plan.locator(".transition-card input[type=number]").last.fill("2")
    assert defaults_plan.locator(".transition-card input[type=number]").last.input_value() == "2"
    communication_select.select_option("true")
    assert communication_select.input_value() == "true"


def test_failed_point_is_hidden_and_recovery_starts_a_new_trail(page) -> None:
    result = page.evaluate(
        """
        async () => {
            const plotModule = await import('/static/js/plot.js?v=20260911a');
            const stateModule = await import('/static/js/state.js?v=20260911a');
            const { state } = stateModule;
            const pointsA = [[0, 0, 0], [2, 0, 0]];
            const pointsB = [[0.5, 0, 0], [3, 0, 0]];
            const pointsC = [[1, 0, 0], [4, 0, 0]];

            plotModule.resetViewState();
            plotModule.updateTargetBounds(pointsA, [true, true]);
            state.latestPoints = pointsA;
            state.latestCommunicationEnabled = [true, true];
            plotModule.scheduleRender();
            await new Promise(requestAnimationFrame);

            plotModule.updateTargetBounds(pointsB, [true, false]);
            state.latestPoints = pointsB;
            state.latestCommunicationEnabled = [true, false];
            plotModule.scheduleRender();
            await new Promise(requestAnimationFrame);
            const failedHidden = Array.from(document.querySelectorAll('#plot .point'))
                .filter((node) => node.style.display !== 'none').length === 1;
            const failedLabelHidden = Array.from(document.querySelectorAll('#plot .point-label'))
                .filter((node) => node.style.display !== 'none').length === 1;

            plotModule.updateTargetBounds(pointsC, [true, true]);
            state.latestPoints = pointsC;
            state.latestCommunicationEnabled = [true, true];
            plotModule.scheduleRender();
            await new Promise(requestAnimationFrame);
            const trails = Array.from(document.querySelectorAll('#plot .trail'))
                .map((node) => node.getAttribute('points'));
            return {
                failedHidden,
                failedLabelHidden,
                healthyTrailContinues: Boolean(trails[0]),
                recoveredTrailStartsFresh: trails[1] === '',
            };
        }
        """
    )

    assert result == {
        "failedHidden": True,
        "failedLabelHidden": True,
        "healthyTrailContinues": True,
        "recoveredTrailStartsFresh": True,
    }
