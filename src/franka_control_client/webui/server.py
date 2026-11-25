"""The control page: Starlette + htmx (SSE extension), served by uvicorn in a daemon thread.

    GET  /               page
    GET  /events         SSE: "state" (badge, hint, buttons), "stats" (value grid), "episodes" (table) and "notes"
                         (the note fields, when the app changes them) as HTML fragments
    POST /cmd/<id>       press a button shown on the page (409 if it is not shown right now)
    POST /hold/<id>      heartbeat while a hold button is pressed; POST /release/<id> ends it
    POST /note/<name>    the "run" or "episode" note (form field "text"); 409 before enable_notes()
"""
from __future__ import annotations

import asyncio
import threading
import time
from pathlib import Path
from urllib.parse import parse_qs

import jinja2
import uvicorn
from starlette.applications import Starlette
from starlette.requests import Request
from starlette.responses import HTMLResponse, Response, StreamingResponse
from starlette.routing import Mount, Route
from starlette.staticfiles import StaticFiles

from franka_control_client.webui.hub import ControlHub

HERE = Path(__file__).parent
SSE_POLL_S = 0.05
SSE_KEEPALIVE_S = 15.0
_env = jinja2.Environment(loader=jinja2.FileSystemLoader(HERE / "templates"), autoescape=True)


def _fmt(value) -> str:
    if value is None:
        return ""
    if isinstance(value, float):
        return f"{value:g}"
    return str(value)


_env.filters["fmt"] = _fmt


def render_state(hub: ControlHub) -> str:
    _, state, hint, buttons = hub.state()
    return _env.get_template("_state.html").render(state=state, hint=hint, buttons=buttons)


def render_stats(hub: ControlHub) -> str:
    _, title, items = hub.stats()
    return _env.get_template("_stats.html").render(title=title, items=items)


def render_episodes(hub: ControlHub) -> str:
    _, columns, rows = hub.episodes()
    return _env.get_template("_episodes.html").render(columns=columns, rows=rows)


def render_notes(hub: ControlHub) -> str:
    _, notes = hub.notes()
    return _env.get_template("_notes.html").render(notes=notes)


def _sse(event: str, html: str) -> str:
    data = "\n".join(f"data: {line}" for line in html.splitlines() or [""])
    return f"event: {event}\n{data}\n\n"


def make_app(hub: ControlHub) -> Starlette:
    async def index(request: Request) -> HTMLResponse:
        return HTMLResponse(_env.get_template("index.html").render(
            title=hub.title, state=render_state(hub), stats=render_stats(hub), episodes=render_episodes(hub),
            notes=render_notes(hub)))

    async def cmd(request: Request) -> Response:
        return Response(status_code=204 if hub.press(request.path_params["id"]) else 409)

    async def hold(request: Request) -> Response:
        return Response(status_code=204 if hub.hold(request.path_params["id"]) else 409)

    async def release(request: Request) -> Response:
        hub.release(request.path_params["id"])
        return Response(status_code=204)

    async def note(request: Request) -> Response:
        text = parse_qs((await request.body()).decode(), keep_blank_values=True).get("text", [""])[0]
        return Response(status_code=204 if hub.set_note(request.path_params["name"], text) else 409)

    async def events(request: Request) -> StreamingResponse:
        async def stream():
            sv = ev = tv = nv = None
            last = time.monotonic()
            while True:
                if hub.state_version != sv:
                    sv = hub.state_version
                    yield _sse("state", render_state(hub))
                    last = time.monotonic()
                if hub.stats_version != tv:
                    tv = hub.stats_version
                    yield _sse("stats", render_stats(hub))
                    last = time.monotonic()
                if hub.notes_version != nv:
                    nv = hub.notes_version
                    yield _sse("notes", render_notes(hub))
                    last = time.monotonic()
                if hub.episodes_version != ev:
                    ev = hub.episodes_version
                    yield _sse("episodes", render_episodes(hub))
                    last = time.monotonic()
                if time.monotonic() - last > SSE_KEEPALIVE_S:
                    yield ": keepalive\n\n"
                    last = time.monotonic()
                await asyncio.sleep(SSE_POLL_S)

        return StreamingResponse(stream(), media_type="text/event-stream",
                                 headers={"Cache-Control": "no-cache", "X-Accel-Buffering": "no"})

    return Starlette(routes=[
        Route("/", index),
        Route("/events", events),
        Route("/cmd/{id}", cmd, methods=["POST"]),
        Route("/hold/{id}", hold, methods=["POST"]),
        Route("/release/{id}", release, methods=["POST"]),
        Route("/note/{name}", note, methods=["POST"]),
        Mount("/static", StaticFiles(directory=HERE / "static"), name="static"),
    ])


def start_server(hub: ControlHub, host: str = "127.0.0.1", port: int = 8100) -> uvicorn.Server:
    """Serve the page in a daemon thread; raises if it does not come up (e.g. the port is in use)."""
    server = uvicorn.Server(uvicorn.Config(make_app(hub), host=host, port=port, log_level="warning",
                                           access_log=False, timeout_graceful_shutdown=1))
    thread = threading.Thread(target=server.run, name="webui", daemon=True)
    thread.start()
    deadline = time.monotonic() + 5.0
    while not server.started:
        if not thread.is_alive() or time.monotonic() > deadline:
            raise RuntimeError(f"control page failed to start on {host}:{port}")
        time.sleep(0.02)
    print(f"control page at http://{host}:{port}", flush=True)
    return server
