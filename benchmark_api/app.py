"""Receive metadata for individual MAPF algorithm executions."""

import hashlib
import hmac
import json
import os
import threading
from datetime import datetime, timezone
from typing import Literal
from uuid import UUID

import pymysql
from fastapi import FastAPI, Header, HTTPException, Request
from pydantic import BaseModel, ConfigDict, Field, field_validator

MAX_BODY_BYTES = 1_000_000
DB_SLOTS = threading.BoundedSemaphore(4)
app = FastAPI(title="MAPF run metadata API", docs_url=None, redoc_url=None)


class Run(BaseModel):
    model_config = ConfigDict(extra="forbid", allow_inf_nan=False)

    id: UUID
    algorithm: str = Field(min_length=1, max_length=128)
    map_name: str = Field(min_length=1, max_length=512)
    scenario_name: str = Field(min_length=1, max_length=512)
    agent_count: int = Field(ge=1, le=4294967295, strict=True)
    status: Literal["completed", "timeout", "failed", "invalid"]
    git_commit: str | None = Field(default=None, min_length=1, max_length=64, pattern=r"^[0-9a-fA-F]+$")
    elapsed_ms: float | None = Field(default=None, ge=0)
    started_at: datetime | None = None
    parameters: dict | None = None
    # The client records environment, seed, limits and metrics.
    metadata: dict = Field(default_factory=dict)

    @field_validator("parameters", "metadata")
    @classmethod
    def require_json_metadata(cls, value):
        try:
            json.dumps(value, allow_nan=False)
        except (TypeError, ValueError):
            raise ValueError("field must contain valid JSON") from None
        return value

    @field_validator("started_at")
    @classmethod
    def require_timezone(cls, value):
        if value is not None:
            if value.utcoffset() is None:
                raise ValueError("started_at must include a timezone")
            return value.astimezone(timezone.utc)
        return value


class Batch(BaseModel):
    model_config = ConfigDict(extra="forbid")
    runs: list[Run] = Field(min_length=1, max_length=100)


def canonical_payload(run: Run) -> str:
    return json.dumps(
        run.model_dump(mode="json"), sort_keys=True, separators=(",", ":"),
        ensure_ascii=False, allow_nan=False,
    )


def connect():
    return pymysql.connect(
        host=os.environ["DB_HOST"], port=int(os.environ.get("DB_PORT", "3306")),
        user=os.environ["DB_USER"], password=os.environ["DB_PASSWORD"],
        database=os.environ["DB_NAME"], charset="utf8mb4", autocommit=False,
        connect_timeout=5, read_timeout=10, write_timeout=10,
    )


def save_batch(batch: Batch) -> dict:
    ids = [str(run.id) for run in batch.runs]
    if len(set(ids)) != len(ids):
        raise HTTPException(422, "Duplicate run IDs in batch")

    if not DB_SLOTS.acquire(timeout=5):
        raise HTTPException(503, "Database is busy")
    connection = None
    try:
        connection = connect()
        inserted = 0
        with connection.cursor() as cursor:
            # Consistent lock order reduces deadlocks across overlapping batches.
            for run in sorted(batch.runs, key=lambda item: str(item.id)):
                payload = canonical_payload(run)
                digest = hashlib.sha256(payload.encode("utf-8")).hexdigest()
                started_at = run.started_at.replace(tzinfo=None) if run.started_at else None
                cursor.execute(
                    """INSERT INTO algorithm_runs
                       (id, payload_sha256, algorithm, map_name, scenario_name,
                        agent_count, status, git_commit, elapsed_ms, started_at, parameters, metadata)
                       VALUES (%s, %s, %s, %s, %s, %s, %s, %s, %s, %s, %s, %s)
                       ON DUPLICATE KEY UPDATE id = id""",
                    (str(run.id), digest, run.algorithm, run.map_name, run.scenario_name,
                     run.agent_count, run.status, run.git_commit, run.elapsed_ms, started_at,
                     json.dumps(run.parameters, ensure_ascii=False, allow_nan=False) if run.parameters is not None else None,
                     json.dumps(run.metadata, ensure_ascii=False, allow_nan=False)),
                )
                inserted += int(cursor.rowcount == 1)
                cursor.execute("SELECT payload_sha256 FROM algorithm_runs WHERE id = %s", (str(run.id),))
                if cursor.fetchone()[0] != digest:
                    raise HTTPException(409, f"Run ID {run.id} already has different data")
        connection.commit()
        return {"inserted": inserted, "already_present": len(batch.runs) - inserted}
    except HTTPException:
        if connection:
            connection.rollback()
        raise
    except (pymysql.MySQLError, KeyError, ValueError):
        if connection:
            connection.rollback()
        raise HTTPException(503, "Database unavailable") from None
    finally:
        if connection:
            connection.close()
        DB_SLOTS.release()


@app.get("/health")
def health():
    return {"status": "ok"}


@app.post("/v1/runs/batch")
async def submit(request: Request, x_api_key: str = Header(default="")):
    key = os.environ.get("API_KEY", "")
    if not key or not hmac.compare_digest(x_api_key.encode(), key.encode()):
        raise HTTPException(401, "Invalid API key")

    body = bytearray()
    async for chunk in request.stream():
        body.extend(chunk)
        if len(body) > MAX_BODY_BYTES:
            raise HTTPException(413, "Request body too large")
    try:
        batch = Batch.model_validate_json(body)
    except ValueError:
        raise HTTPException(422, "Invalid batch") from None

    # PyMySQL is synchronous; keep database work off the event loop.
    from starlette.concurrency import run_in_threadpool
    return await run_in_threadpool(save_batch, batch)
