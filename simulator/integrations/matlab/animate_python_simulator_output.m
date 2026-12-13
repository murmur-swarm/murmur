% MATLAB animation script for Python simulation output.
% Uses the Python-side MATLAB bridge at simulator.integrations.matlab
% to fetch headless position history and animate it in MATLAB.

clear; close all; clc;

%% User parameters
% Full path to the Python executable that MATLAB should use.
pythonExe = "python";
% pythonExe = "C:\path\to\python.exe";

% Root folder of the Python project to add into py.sys.path.
pythonRoot = "C:\path\to\murmur";
% pythonRoot = "C:\WORKSPACE\Murmur";

% Visualization controls
showLines = true;            % Draw all pairwise edges during animation
lineStartIteration = 5000;     % Show and update pairwise edges starting from this iteration
highlightPointLabel = 9;     % Highlight this displayed point label from lineStartIteration
defaultMarkerSize = 36;      % Default point marker size
highlightMarkerSize = 90;    % Highlighted point marker size
defaultMarkerColor = [0 0.4470 0.7410]; % Default point color
highlightMarkerColor = [1 0 0];         % Highlighted point color
showTopView = true;          % Set camera to top view
showIndices = true;          % Display point indices next to each point
showOnSecondScreen = true;   % Open figure on second monitor if available
frameStrideFactor = 2;     % Target visualization stride factor used to reduce animation density

%% Setup Python
% Initialize MATLAB's Python environment and add the project path.
setupPythonEnvironment(pythonExe, pythonRoot);

%% Import Python modules
% Refresh Python import caches to ensure latest code is loaded.
py.importlib.invalidate_caches();

% Import required modules from the Python project.
matlabApi = py.importlib.import_module('simulator.integrations.matlab');
mainMod   = py.importlib.import_module('simulator.main');

%% Build simulation configuration
% Create the simulation run configuration object in Python using simulator.main.
try
    runConfig = mainMod.build_simulation_run_configuration();
    cfg = runConfig.cfg;
catch ME
    error("Failed to build Python simulation configuration: %s", ME.message);
end

%% Run simulation
% Frame stride for visualization so animation is not too dense.
frameStride = ceil(frameStrideFactor / (cfg.runtime.dt * 100));

% Offset for the text labels from each point
indexOffset = 0.005 * cfg.structure.scale;

try
    % Run the Python simulation and convert the result into MATLAB double.
    % Expected output shape: [nPoints, nSteps, 3]
    positionsPy = matlabApi.run_simulation_headless();
    positions = double(positionsPy);
catch ME
    error("Failed to run Python simulation: %s", ME.message);
end

[nPoints, nSteps, ~] = size(positions);
highlightPointIndex = highlightPointLabel + 1;
if highlightPointIndex < 1 || highlightPointIndex > nPoints
    error("highlightPointLabel=%d is out of range for %d points.", ...
        highlightPointLabel, nPoints);
end

%% Create figure
% Create the figure, optionally on the second screen.
figPos = getFigurePosition(showOnSecondScreen);
fig = figure('Position', figPos, 'WindowState', 'maximized');

% Plot initial point positions.
xyz0 = squeeze(positions(:,1,:));
initialSizeData = defaultMarkerSize * ones(nPoints, 1);
initialColorData = repmat(defaultMarkerColor, nPoints, 1);
hScatter = scatter3( ...
    xyz0(:,1), ...
    xyz0(:,2), ...
    xyz0(:,3), ...
    initialSizeData, ...
    initialColorData, ...
    'filled');

% Create a single line object for all pairwise edges and keep it hidden
% until the requested iteration is reached.
lineHandle = gobjects(0, 1);
if showLines
    hold on;
    [lineX, lineY, lineZ] = buildLineCoordinateVectors(xyz0);
    lineHandle = plot3( ...
        lineX, ...
        lineY, ...
        lineZ, ...
        'Color', [0.7 0.7 0.7], ...
        'LineWidth', 1.0, ...
        'Visible', 'off');
    hold off;
end

% Create text labels for point indices if requested.
labels = gobjects(nPoints, 1);
if showIndices
    for i = 1:nPoints
        labels(i) = text( ...
            xyz0(i,1) + indexOffset, ...
            xyz0(i,2) + indexOffset, ...
            xyz0(i,3) + indexOffset, ...
            sprintf('%d', i-1), ...
            'FontSize', 10, ...
            'Color', 'k', ...
            'HorizontalAlignment', 'left', ...
            'VerticalAlignment', 'bottom');
    end
end

% Axes formatting
grid on;
axis equal;
xlabel('X');
ylabel('Y');
zlabel('Z');

% Optional top-down camera view.
if showTopView
    view(0, 90);
end

% Precompute full bounds over all frames for stable axes during animation.
xAll = positions(:,:,1);
yAll = positions(:,:,2);
zAll = positions(:,:,3);

xlim([min(xAll,[],'all'), max(xAll,[],'all')]);
ylim([min(yAll,[],'all'), max(yAll,[],'all')]);
% ylim([min(xAll,[],'all'), max(xAll,[],'all')]);

zMin = min(zAll,[],'all');
zMax = max(zAll,[],'all');

if zMin == zMax
    zlim([zMin-1, zMax+1]);
else
    zlim([zMin, zMax]);
end

%% Create Start/Stop animation button
% Store animation state in the figure.
% isRunning:
%   true  - animation is currently running
%   false - animation is paused or not started yet
%
% stopAnimation:
%   true  - animation loop should pause
%   false - animation loop may continue

setappdata(fig, 'isRunning', false);
setappdata(fig, 'stopAnimation', true);
setappdata(fig, 'currentStepIndex', 1);

startButton = uicontrol( ...
    'Style', 'pushbutton', ...
    'String', 'Start animation', ...
    'Units', 'normalized', ...
    'Position', [0.35 0.02 0.14 0.06], ...
    'FontSize', 12, ...
    'Callback', @toggleAnimation);

uicontrol( ...
    'Style', 'pushbutton', ...
    'String', 'Reset animation', ...
    'Units', 'normalized', ...
    'Position', [0.51 0.02 0.14 0.06], ...
    'FontSize', 12, ...
    'Callback', @resetAnimation);

setappdata(fig, 'startButton', startButton);
setappdata(fig, 'positions', positions);
setappdata(fig, 'hScatter', hScatter);
setappdata(fig, 'lineHandle', lineHandle);
setappdata(fig, 'labels', labels);
setappdata(fig, 'showLines', showLines);
setappdata(fig, 'showIndices', showIndices);
setappdata(fig, 'lineStartIteration', lineStartIteration);
setappdata(fig, 'linesAreVisible', false);
setappdata(fig, 'highlightPointIndex', highlightPointIndex);
setappdata(fig, 'defaultMarkerSize', defaultMarkerSize);
setappdata(fig, 'highlightMarkerSize', highlightMarkerSize);
setappdata(fig, 'defaultMarkerColor', defaultMarkerColor);
setappdata(fig, 'highlightMarkerColor', highlightMarkerColor);
setappdata(fig, 'indexOffset', indexOffset);
setappdata(fig, 'dt', double(cfg.runtime.dt));
setappdata(fig, 'nPoints', nPoints);
setappdata(fig, 'nSteps', nSteps);

renderFrame(fig, 1);

%% Animate
% The loop starts immediately, but it pauses at the beginning because
% stopAnimation is initially true. Pressing the buttons changes the state.
while isvalid(fig)
    if getappdata(fig, 'stopAnimation')
        drawnow;
        pause(0.02);
        continue;
    end

    currentStepIndex = getappdata(fig, 'currentStepIndex');
    renderFrame(fig, currentStepIndex);

    if currentStepIndex >= nSteps
        setappdata(fig, 'currentStepIndex', nSteps);
        setappdata(fig, 'isRunning', false);
        setappdata(fig, 'stopAnimation', true);

        startButton = getappdata(fig, 'startButton');
        if isgraphics(startButton)
            startButton.String = 'Start animation';
        end
    else
        nextStepIndex = min(currentStepIndex + frameStride, nSteps);
        setappdata(fig, 'currentStepIndex', nextStepIndex);
    end

    drawnow limitrate;
    % pause(cfg.runtime.dt * frameStride);
end

%% Local functions

function toggleAnimation(src, ~)
%TOGGLEANIMATION Toggle the animation between running and paused states.
%
% This callback is executed whenever the Start/Stop button is pressed.
% It updates two values stored in the figure:
%   - isRunning
%   - stopAnimation
%
% It also updates the button text according to the current state.

fig = ancestor(src, 'figure');

isRunning = getappdata(fig, 'isRunning');
nSteps = getappdata(fig, 'nSteps');
currentStepIndex = getappdata(fig, 'currentStepIndex');

if isRunning
    % Pause the animation.
    setappdata(fig, 'isRunning', false);
    setappdata(fig, 'stopAnimation', true);
    src.String = 'Start animation';
else
    if currentStepIndex >= nSteps
        setappdata(fig, 'currentStepIndex', 1);
        renderFrame(fig, 1);
    end

    % Start or resume the animation.
    setappdata(fig, 'isRunning', true);
    setappdata(fig, 'stopAnimation', false);
    src.String = 'Stop animation';
end

end

function resetAnimation(src, ~)
%RESETANIMATION Return the animation to its first frame and pause it.

fig = ancestor(src, 'figure');

setappdata(fig, 'currentStepIndex', 1);
setappdata(fig, 'isRunning', false);
setappdata(fig, 'stopAnimation', true);

renderFrame(fig, 1);

startButton = getappdata(fig, 'startButton');
if isgraphics(startButton)
    startButton.String = 'Start animation';
end

end

function renderFrame(fig, stepIndex)
%RENDERFRAME Draw a single animation frame at the requested iteration.

positions = getappdata(fig, 'positions');
hScatter = getappdata(fig, 'hScatter');
lineHandle = getappdata(fig, 'lineHandle');
labels = getappdata(fig, 'labels');
showLines = getappdata(fig, 'showLines');
showIndices = getappdata(fig, 'showIndices');
lineStartIteration = getappdata(fig, 'lineStartIteration');
linesAreVisible = getappdata(fig, 'linesAreVisible');
highlightPointIndex = getappdata(fig, 'highlightPointIndex');
defaultMarkerSize = getappdata(fig, 'defaultMarkerSize');
highlightMarkerSize = getappdata(fig, 'highlightMarkerSize');
defaultMarkerColor = getappdata(fig, 'defaultMarkerColor');
highlightMarkerColor = getappdata(fig, 'highlightMarkerColor');
indexOffset = getappdata(fig, 'indexOffset');
dt = getappdata(fig, 'dt');
nPoints = getappdata(fig, 'nPoints');

xyz = squeeze(positions(:,stepIndex,:));
sizeData = defaultMarkerSize * ones(nPoints, 1);
colorData = repmat(defaultMarkerColor, nPoints, 1);

if stepIndex >= lineStartIteration
    sizeData(highlightPointIndex) = highlightMarkerSize;
    colorData(highlightPointIndex, :) = highlightMarkerColor;
end

hScatter.XData = xyz(:,1);
hScatter.YData = xyz(:,2);
hScatter.ZData = xyz(:,3);
hScatter.SizeData = sizeData;
hScatter.CData = colorData;

if showLines
    if stepIndex >= lineStartIteration
        [lineX, lineY, lineZ] = buildLineCoordinateVectors(xyz);
        lineHandle.XData = lineX;
        lineHandle.YData = lineY;
        lineHandle.ZData = lineZ;

        if ~linesAreVisible
            lineHandle.Visible = 'on';
            setappdata(fig, 'linesAreVisible', true);
        end
    elseif linesAreVisible
        lineHandle.Visible = 'off';
        setappdata(fig, 'linesAreVisible', false);
    end
end

if showIndices
    for i = 1:nPoints
        labels(i).Position = [ ...
            xyz(i,1) + indexOffset, ...
            xyz(i,2) + indexOffset, ...
            xyz(i,3) + indexOffset];
    end
end

title(sprintf('Time step: %s (Iteration: %d)', ...
    formatTime(stepIndex * dt), stepIndex));

end

function [lineX, lineY, lineZ] = buildLineCoordinateVectors(xyz)
%BUILDLINECOORDINATEVECTORS Pack all pairwise segments into one line object.

nPoints = size(xyz, 1);
nEdges = nPoints * (nPoints - 1) / 2;
lineX = nan(3 * nEdges, 1);
lineY = nan(3 * nEdges, 1);
lineZ = nan(3 * nEdges, 1);

edgeIdx = 1;
for i = 1:nPoints
    for j = i+1:nPoints
        baseIdx = (edgeIdx - 1) * 3 + 1;
        lineX(baseIdx:baseIdx+1) = [xyz(i,1); xyz(j,1)];
        lineY(baseIdx:baseIdx+1) = [xyz(i,2); xyz(j,2)];
        lineZ(baseIdx:baseIdx+1) = [xyz(i,3); xyz(j,3)];
        edgeIdx = edgeIdx + 1;
    end
end

end

function setupPythonEnvironment(pythonExe, pythonRoot)
%SETUPPYTHONENVIRONMENT Configure MATLAB to use the required Python setup.
%
% This function connects MATLAB to the requested Python interpreter and adds
% the Python project root folder to py.sys.path if it is not already there.

pe = pyenv;

needReset = pe.Status == "Loaded" && pe.Version ~= pythonExe;
if needReset
    terminate(pe);
end

pe = pyenv;
if pe.Status == "NotLoaded" || pe.Version ~= pythonExe
    pyenv("Version", pythonExe, "ExecutionMode", "OutOfProcess");
end

if count(py.sys.path, pythonRoot) == 0
    insert(py.sys.path, int32(0), pythonRoot);
end

end

function pos = getFigurePosition(showOnSecondScreen)
%GETFIGUREPOSITION Return the preferred figure position.
%
% If showOnSecondScreen is true and a second monitor exists, the figure is
% placed on the second monitor. Otherwise, the default figure position is
% used.

if showOnSecondScreen
    monitors = get(0, 'MonitorPositions');
    if size(monitors, 1) >= 2
        pos = monitors(2, :);
    else
        pos = monitors(1, :);
    end
else
    pos = get(groot, 'DefaultFigurePosition');
end

end

function str = formatTime(seconds)
%FORMATTIME Format elapsed seconds into a readable string.
%
% Input:
%   seconds - elapsed time in seconds
%
% Output:
%   str - formatted string using h, m, and s units

seconds = floor(seconds);

h = floor(seconds / 3600);
m = floor(mod(seconds, 3600) / 60);
s = mod(seconds, 60);

if h > 0
    str = sprintf('%dh %dm %ds', h, m, s);
elseif m > 0
    str = sprintf('%dm %ds', m, s);
else
    str = sprintf('%ds', s);
end

end
