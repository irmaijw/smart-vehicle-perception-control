# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Connect to CARLA and enforce matching client and server builds."""

import carla

from .config import SimulationConfig


def connect(config: SimulationConfig) -> tuple[carla.Client, str, str]:
    """Return a verified client and the version strings reported by both ends."""
    client = carla.Client(config.host, config.port)
    client.set_timeout(config.timeout)
    try:
        client_version = client.get_client_version()
        server_version = client.get_server_version()
    except RuntimeError as exc:
        raise ConnectionError(f'CARLA RPC failed at {config.host}:{config.port}: {exc}') from exc
    if not client_version or client_version != server_version:
        raise ConnectionError(f'CARLA version mismatch: client {client_version!r}, server {server_version!r}')
    return client, client_version, server_version
