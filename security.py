"""
Prototype authorization layer.

This is deliberately simple: the frontend's Security page already models
Observer / Operator / Commander / Administrator roles, and the physical
prototype has no user database yet. The caller identifies themselves via
request headers (or, equivalently, fields in the request body for POST
endpoints — see app/models.Actor). A production deployment should replace
this with real session/token authentication; the role-gating *logic* below
would stay the same.
"""
from fastapi import Header, HTTPException, status
from typing import Optional

from app.models import Role, FLIGHT_ROLES, EMERGENCY_ROLES, ADMIN_ROLES
from app.config import settings


def parse_role(role_str: Optional[str]) -> Role:
    try:
        return Role(role_str) if role_str else Role.OBSERVER
    except ValueError:
        raise HTTPException(status_code=400, detail=f"Unknown role '{role_str}'")


async def current_actor(
    x_user: Optional[str] = Header(default="Operator", alias="X-User"),
    x_role: Optional[str] = Header(default="Observer", alias="X-Role"),
):
    """Lightweight identity dependency for GET endpoints / websocket handshakes."""
    return {"user": x_user or "Operator", "role": parse_role(x_role)}


def require_flight_role(role: Role):
    if settings.REQUIRE_AUTH_HEADERS and role not in FLIGHT_ROLES:
        raise HTTPException(
            status_code=status.HTTP_403_FORBIDDEN,
            detail=f"Role '{role.value}' is not authorized to issue flight commands "
                   f"(requires Operator, Commander, or Administrator).",
        )


def require_emergency_role(role: Role):
    if settings.REQUIRE_AUTH_HEADERS and role not in EMERGENCY_ROLES:
        raise HTTPException(
            status_code=status.HTTP_403_FORBIDDEN,
            detail=f"Role '{role.value}' is not authorized to trigger emergency stop.",
        )


def require_admin_role(role: Role):
    if settings.REQUIRE_AUTH_HEADERS and role not in ADMIN_ROLES:
        raise HTTPException(
            status_code=status.HTTP_403_FORBIDDEN,
            detail=f"Role '{role.value}' is not authorized for system configuration "
                   f"(requires Administrator).",
        )
