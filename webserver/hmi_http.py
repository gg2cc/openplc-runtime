# SPDX-License-Identifier: GPL-3.0-only
# Copyright (c) 2026 Autonomy®

"""Plain HTTP entry point for the HMI on a trusted network."""

import os
import threading

from werkzeug.serving import make_server
from werkzeug.wrappers import Response

HTTP_HMI_REQUEST = "openplc.hmi_http"
HMI_HTTP_PORT = 8088
HMI_API_PATHS = frozenset(("/api/login", "/api/logout", "/api/renew", "/api/whoami"))


def configured_hmi_http_port():
    """Read the HMI port, rejecting invalid configuration rather than using a fallback."""
    value = os.environ.get("OPENPLC_HMI_HTTP_PORT")
    if value is None:
        return HMI_HTTP_PORT
    value = value.strip()
    if not value.isascii() or not value.isdecimal():
        raise ValueError("OPENPLC_HMI_HTTP_PORT must be an integer between 1 and 65535")
    try:
        port = int(value)
    except ValueError as exc:
        raise ValueError("OPENPLC_HMI_HTTP_PORT must be an integer between 1 and 65535") from exc
    if not 1 <= port <= 65535:
        raise ValueError("OPENPLC_HMI_HTTP_PORT must be an integer between 1 and 65535")
    if port == 8443:
        raise ValueError("OPENPLC_HMI_HTTP_PORT cannot use HTTPS port 8443")
    return port


def hmi_http_app(app):
    """Expose the HMI and its authentication and Socket.IO endpoints."""
    def handle(environ, start_response):
        environ[HTTP_HMI_REQUEST] = True
        path = environ.get("PATH_INFO", "")
        if path == "/":
            return Response(status=302, headers={"Location": "/hmi/"})(environ, start_response)
        if (
            path == "/hmi"
            or path.startswith("/hmi/")
            or path in HMI_API_PATHS
            or path == "/socket.io"
            or path.startswith("/socket.io/")
        ):
            return app(environ, start_response)
        return Response("Not found", status=404, content_type="text/plain")(environ, start_response)

    return handle


def start_hmi_http(app, host="0.0.0.0", port=HMI_HTTP_PORT):
    """Bind before starting the background server so startup errors are visible."""
    server = make_server(host, port, hmi_http_app(app), threaded=True)
    thread = threading.Thread(target=server.serve_forever, name="hmi-http", daemon=True)
    thread.start()
    return server, thread
