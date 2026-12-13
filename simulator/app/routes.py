"""HTTP routes for the simulator web application."""

from __future__ import annotations

from pathlib import Path
import json

from fastapi import APIRouter, HTTPException, Request
from fastapi.responses import HTMLResponse, Response, StreamingResponse
from fastapi.templating import Jinja2Templates

from simulator.scenarios.repository import ScenarioNameConflictError

from .services.monte_carlo_runner import MonteCarloBatchConflictError

from .schemas import (
    RunCancelResponse,
    RunControlResponse,
    RunCreatedResponse,
    RunRequest,
    RunResultResponse,
    RunStatusResponse,
    MonteCarloCancelResponse,
    MonteCarloCreatedResponse,
    MonteCarloResultResponse,
    MonteCarloRunRequest,
    MonteCarloStatusResponse,
    ScenarioDeleteResponse,
    ScenarioSaveRequest,
    ScenarioSaveResponse,
)


router = APIRouter()
templates = Jinja2Templates(directory=str(Path(__file__).resolve().parent / "templates"))


def _encode_sse(event: str, data: dict) -> str:
    """Encode one server-sent event payload."""
    return f"event: {event}\ndata: {json.dumps(data)}\n\n"


@router.get("/", response_class=HTMLResponse)
def index(request: Request) -> HTMLResponse:
    """Render the browser UI."""
    return templates.TemplateResponse(
        request=request,
        name="index.html",
        context={"page_title": "Simulator Control Room"},
    )


@router.get("/api/options")
def get_options(request: Request) -> dict:
    """Return selectable web-app options."""
    return request.app.state.run_manager.get_options()


@router.get("/api/scenarios")
def list_scenarios(request: Request) -> dict:
    """Return scenarios and structure choices for the interactive editor."""
    return request.app.state.run_manager.list_scenarios()


@router.get("/api/scenarios/{scenario_name}")
def get_scenario(scenario_name: str, request: Request) -> dict:
    """Return one scenario as canonical JSON."""
    try:
        return request.app.state.run_manager.get_scenario_document(scenario_name)
    except KeyError:
        raise HTTPException(
            status_code=404,
            detail=f"Scenario '{scenario_name}' was not found",
        ) from None


@router.delete(
    "/api/scenarios/{scenario_name}",
    response_model=ScenarioDeleteResponse,
)
def delete_scenario(
    scenario_name: str,
    request: Request,
) -> ScenarioDeleteResponse:
    """Delete one user-created scenario; built-ins are always protected."""
    try:
        entry = request.app.state.run_manager.delete_scenario(scenario_name)
    except KeyError:
        raise HTTPException(
            status_code=404,
            detail=f"Scenario '{scenario_name}' was not found",
        ) from None
    except PermissionError:
        raise HTTPException(
            status_code=403,
            detail=f"Built-in scenario '{scenario_name}' cannot be deleted",
        ) from None
    except OSError as exc:
        raise HTTPException(
            status_code=500,
            detail=f"Could not delete scenario '{scenario_name}': {exc}",
        ) from None
    return ScenarioDeleteResponse(
        name=entry.name,
        source=entry.source,
        path=entry.path or "",
    )


@router.post("/api/scenarios", response_model=ScenarioSaveResponse, status_code=201)
def save_scenario(
    payload: ScenarioSaveRequest,
    request: Request,
) -> ScenarioSaveResponse:
    """Validate and persist a new or explicitly overwritten user scenario."""
    try:
        entry, overwritten = request.app.state.run_manager.save_scenario(
            payload.scenario,
            storage_scope=payload.storage_scope,
            overwrite=payload.overwrite,
        )
    except PermissionError as exc:
        raise HTTPException(
            status_code=409,
            detail=f"Built-in scenario '{exc.args[0]}' cannot be overwritten",
        ) from None
    except ScenarioNameConflictError as exc:
        raise HTTPException(
            status_code=409,
            detail=(
                f"Scenario name '{exc.requested_name}' conflicts "
                f"case-insensitively with existing scenario "
                f"'{exc.existing_name}'"
            ),
        ) from None
    except FileExistsError as exc:
        raise HTTPException(
            status_code=409,
            detail=(
                f"Scenario '{exc.args[0]}' already exists; "
                "confirm overwrite to replace it"
            ),
        ) from None
    except (TypeError, ValueError) as exc:
        raise HTTPException(status_code=422, detail=str(exc)) from None
    return ScenarioSaveResponse(
        name=entry.name,
        source=entry.source,
        path=entry.path or "",
        scenario=request.app.state.run_manager.get_scenario_document(entry.name),
        overwritten=overwritten,
    )


@router.post("/api/runs", response_model=RunCreatedResponse)
def create_run(payload: RunRequest, request: Request) -> RunCreatedResponse:
    """Create and start a background simulator run."""
    try:
        job = request.app.state.run_manager.start_run(payload)
    except (TypeError, ValueError) as exc:
        raise HTTPException(status_code=422, detail=str(exc)) from None
    return RunCreatedResponse(job_id=job.job_id, status=job.status)


# These handlers intentionally stay on the event loop so active synchronous SSE
# generators cannot exhaust Starlette's shared worker pool and starve run
# controls. Their run-manager calls must remain bounded, non-blocking state
# transitions; use measured evidence and an isolated executor if that changes.
@router.post("/api/runs/{job_id}/cancel", response_model=RunCancelResponse)
async def cancel_run(job_id: str, request: Request) -> RunCancelResponse:
    """Request cancellation without waiting for a thread-pool worker.

    Active SSE responses use Starlette's worker pool to advance their sync
    generators. Keeping run-control endpoints on the event loop prevents a
    small or exhausted pool from making Pause/Stop appear disconnected.
    """
    job = request.app.state.run_manager.cancel_job(job_id)
    if job is None:
        raise HTTPException(status_code=404, detail=f"Run '{job_id}' was not found")
    return RunCancelResponse(
        job_id=job.job_id,
        status=job.status,
        playback_phase=job.playback_phase,
        cancellation_requested=job.cancellation_requested,
    )


@router.post("/api/runs/{job_id}/pause", response_model=RunControlResponse)
async def pause_run(job_id: str, request: Request) -> RunControlResponse:
    """Request pause without competing with the active SSE worker."""
    result = request.app.state.run_manager.pause_job(job_id)
    if result is None:
        raise HTTPException(status_code=404, detail=f"Run '{job_id}' was not found")
    job, action_applied = result
    return RunControlResponse(
        job_id=job.job_id,
        status=job.status,
        playback_phase=job.playback_phase,
        action_applied=action_applied,
    )


@router.post("/api/runs/{job_id}/resume", response_model=RunControlResponse)
async def resume_run(job_id: str, request: Request) -> RunControlResponse:
    """Resume one paused run without competing with the active SSE worker."""
    result = request.app.state.run_manager.resume_job(job_id)
    if result is None:
        raise HTTPException(status_code=404, detail=f"Run '{job_id}' was not found")
    job, action_applied = result
    return RunControlResponse(
        job_id=job.job_id,
        status=job.status,
        playback_phase=job.playback_phase,
        action_applied=action_applied,
    )


@router.post("/api/runs/{job_id}/playback-ack", response_model=RunControlResponse)
async def acknowledge_playback(job_id: str, request: Request) -> RunControlResponse:
    """Acknowledge playback without competing with the active SSE worker."""
    result = request.app.state.run_manager.acknowledge_playback(job_id)
    if result is None:
        raise HTTPException(status_code=404, detail=f"Run '{job_id}' was not found")
    job, action_applied = result
    return RunControlResponse(
        job_id=job.job_id,
        status=job.status,
        playback_phase=job.playback_phase,
        action_applied=action_applied,
    )


@router.get("/api/runs/{job_id}/events")
def stream_run_events(job_id: str, request: Request) -> StreamingResponse:
    """Stream realtime simulator updates via server-sent events."""
    manager = request.app.state.run_manager
    if manager.get_job(job_id) is None:
        raise HTTPException(status_code=404, detail=f"Run '{job_id}' was not found")

    def event_stream():
        for message in manager.stream_events(job_id):
            yield _encode_sse(message["event"], message["data"])

    return StreamingResponse(
        event_stream(),
        media_type="text/event-stream",
        headers={
            "Cache-Control": "no-cache",
            "Connection": "keep-alive",
            "X-Accel-Buffering": "no",
        },
    )


@router.get("/api/runs/{job_id}/history")
def get_run_history(job_id: str, request: Request) -> dict:
    """Return the frames computed so far for one run (point-major history)."""
    history = request.app.state.run_manager.get_run_history(job_id)
    if history is None:
        raise HTTPException(status_code=404, detail=f"Run '{job_id}' was not found")
    return history


@router.get("/api/runs/{job_id}", response_model=RunStatusResponse)
def get_run(job_id: str, request: Request) -> RunStatusResponse:
    """Return status for a submitted simulator run."""
    job = request.app.state.run_manager.get_job(job_id)
    if job is None:
        raise HTTPException(status_code=404, detail=f"Run '{job_id}' was not found")
    return RunStatusResponse(**job.to_status_payload())


@router.get("/api/runs/{job_id}/result", response_model=RunResultResponse)
def get_run_result(job_id: str, request: Request) -> RunResultResponse:
    """Return completed results for a simulator run."""
    job = request.app.state.run_manager.get_job(job_id)
    if job is None:
        raise HTTPException(status_code=404, detail=f"Run '{job_id}' was not found")
    if job.status != "completed":
        raise HTTPException(status_code=409, detail=f"Run '{job_id}' is not completed")
    if job.result is None:
        raise HTTPException(status_code=500, detail=f"Run '{job_id}' completed without a result payload")
    return RunResultResponse(**job.result)


@router.post(
    "/api/monte-carlo/runs",
    response_model=MonteCarloCreatedResponse,
)
def create_monte_carlo_run(
    payload: MonteCarloRunRequest,
    request: Request,
) -> MonteCarloCreatedResponse:
    """Create and start one headless Monte Carlo batch."""
    try:
        batch = request.app.state.monte_carlo_manager.start_batch(payload)
    except MonteCarloBatchConflictError as exc:
        raise HTTPException(status_code=409, detail=str(exc)) from None
    except (TypeError, ValueError) as exc:
        raise HTTPException(status_code=422, detail=str(exc)) from None
    return MonteCarloCreatedResponse(
        batch_id=batch.batch_id,
        status=batch.status,
        base_seed=batch.base_seed,
        execution_mode=batch.execution_mode,
        worker_count=batch.worker_count,
    )


@router.get(
    "/api/monte-carlo/runs/{batch_id}",
    response_model=MonteCarloStatusResponse,
)
def get_monte_carlo_run(
    batch_id: str,
    request: Request,
) -> MonteCarloStatusResponse:
    batch = request.app.state.monte_carlo_manager.get_batch(batch_id)
    if batch is None:
        raise HTTPException(status_code=404, detail=f"Batch '{batch_id}' was not found")
    return MonteCarloStatusResponse(**batch.to_status_payload())


@router.get("/api/monte-carlo/runs/{batch_id}/events")
def stream_monte_carlo_events(
    batch_id: str,
    request: Request,
) -> StreamingResponse:
    manager = request.app.state.monte_carlo_manager
    if manager.get_batch(batch_id) is None:
        raise HTTPException(status_code=404, detail=f"Batch '{batch_id}' was not found")

    def event_stream():
        for message in manager.stream_events(batch_id):
            yield _encode_sse(message["event"], message["data"])

    return StreamingResponse(
        event_stream(),
        media_type="text/event-stream",
        headers={
            "Cache-Control": "no-cache",
            "Connection": "keep-alive",
            "X-Accel-Buffering": "no",
        },
    )


@router.post(
    "/api/monte-carlo/runs/{batch_id}/cancel",
    response_model=MonteCarloCancelResponse,
)
async def cancel_monte_carlo_run(
    batch_id: str,
    request: Request,
) -> MonteCarloCancelResponse:
    batch = request.app.state.monte_carlo_manager.cancel_batch(batch_id)
    if batch is None:
        raise HTTPException(status_code=404, detail=f"Batch '{batch_id}' was not found")
    return MonteCarloCancelResponse(
        batch_id=batch.batch_id,
        status=batch.status,
        cancellation_requested=batch.cancellation_requested,
    )


@router.get(
    "/api/monte-carlo/runs/{batch_id}/result",
    response_model=MonteCarloResultResponse,
)
def get_monte_carlo_result(
    batch_id: str,
    request: Request,
) -> MonteCarloResultResponse:
    batch = request.app.state.monte_carlo_manager.get_batch(batch_id)
    if batch is None:
        raise HTTPException(status_code=404, detail=f"Batch '{batch_id}' was not found")
    if batch.result is None:
        raise HTTPException(status_code=409, detail=f"Batch '{batch_id}' has no result")
    return MonteCarloResultResponse(
        batch_id=batch.batch_id,
        status=batch.status,
        result=batch.result,
    )


@router.get("/api/monte-carlo/runs/{batch_id}/csv")
def get_monte_carlo_csv(batch_id: str, request: Request) -> Response:
    manager = request.app.state.monte_carlo_manager
    if manager.get_batch(batch_id) is None:
        raise HTTPException(status_code=404, detail=f"Batch '{batch_id}' was not found")
    csv_text = manager.csv_text(batch_id)
    if csv_text is None:
        raise HTTPException(status_code=409, detail=f"Batch '{batch_id}' has no result")
    return Response(
        content=csv_text,
        media_type="text/csv",
        headers={
            "Content-Disposition": (
                f'attachment; filename="monte_carlo_{batch_id}.csv"'
            )
        },
    )
