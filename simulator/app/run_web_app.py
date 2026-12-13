"""Launch the simulator web app and open it in the default browser."""

from __future__ import annotations

import argparse
import sys
import threading
import time
import urllib.error
import urllib.request
import webbrowser
from pathlib import Path

import uvicorn


def _browser_host_for(host: str) -> str:
    """Return the host that should be used for the browser URL."""
    if host in {"0.0.0.0", "::"}:
        return "127.0.0.1"
    return host


def _wait_for_server_and_open_browser(url: str, timeout_s: float = 15.0) -> None:
    """Poll the local web app until it responds, then open the browser once."""
    deadline = time.time() + timeout_s
    while time.time() < deadline:
        try:
            with urllib.request.urlopen(url, timeout=1.0) as response:
                if 200 <= int(response.status) < 500:
                    webbrowser.open(url)
                    return
        except (urllib.error.URLError, TimeoutError, OSError):
            time.sleep(0.2)


def main() -> None:
    """Run the web app and open the browser automatically."""
    project_root = Path(__file__).resolve().parents[2]
    project_root_str = str(project_root)
    if project_root_str not in sys.path:
        sys.path.insert(0, project_root_str)

    parser = argparse.ArgumentParser(description="Run the simulator web app.")
    parser.add_argument("--host", default="127.0.0.1", help="Host to bind the web server to.")
    parser.add_argument("--port", type=int, default=8000, help="Port to bind the web server to.")
    parser.add_argument(
        "--no-browser",
        action="store_true",
        help="Start the server without opening a browser tab.",
    )
    args = parser.parse_args()

    browser_url = f"http://{_browser_host_for(args.host)}:{args.port}/"
    if not args.no_browser:
        browser_thread = threading.Thread(
            target=_wait_for_server_and_open_browser,
            args=(browser_url,),
            daemon=True,
        )
        browser_thread.start()

    uvicorn.run("simulator.app.main:app", host=args.host, port=args.port, reload=False)


if __name__ == "__main__":
    main()
