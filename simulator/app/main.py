"""ASGI entrypoint for the simulator web application."""

from __future__ import annotations

from contextlib import asynccontextmanager
from pathlib import Path

from anyio import to_thread
from fastapi import FastAPI
from fastapi.staticfiles import StaticFiles

from .routes import router
from .services.monte_carlo_runner import MonteCarloRunManager
from .services.simulator_runner import SimulatorRunManager


@asynccontextmanager
async def _lifespan(application: FastAPI):
    try:
        yield
    finally:
        await to_thread.run_sync(application.state.monte_carlo_manager.shutdown)


def create_app(
    *,
    project_scenario_dir: Path | None = None,
    local_scenario_dir: Path | None = None,
) -> FastAPI:
    """Create and configure the FastAPI application."""
    base_dir = Path(__file__).resolve().parent

    application = FastAPI(
        title="Simulator Web App",
        version="1.0.0",
        description="Browser-based runner for the existing simulator package.",
        lifespan=_lifespan,
    )
    application.state.run_manager = SimulatorRunManager(
        project_scenario_dir=project_scenario_dir,
        local_scenario_dir=local_scenario_dir,
    )
    application.state.monte_carlo_manager = MonteCarloRunManager(
        application.state.run_manager
    )
    application.include_router(router)
    application.mount("/static", StaticFiles(directory=base_dir / "static"), name="static")
    return application


app = create_app()
