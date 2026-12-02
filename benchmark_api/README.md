# Algorithm run metadata API

Stores metadata for MAPF algorithm runs, including failures and timeouts. It does
not run algorithms, validate paths, calculate metrics, or expose a read API.

## Setup

1. Create a dedicated database on a private MySQL instance and apply
   `migrations/001_initial.sql` once. Grant the runtime account `SELECT`,
   `INSERT`, and `UPDATE` on `algorithm_runs`.
2. Copy `.env.example` to `.env` and set the database credentials and a long
   random API key. Keep the file and credentials private.
3. Run `docker compose up -d --build` in this directory. The API listens on
   `127.0.0.1:8000`; use an HTTPS reverse proxy for remote access.

`/health` checks the process, not the database. MySQL deployment and Docker
architectures have not been verified; arrange backups and test restores.

## Submit runs

```sh
curl --fail-with-body http://127.0.0.1:8000/v1/runs/batch \
  -H "X-API-Key: $API_KEY" -H 'Content-Type: application/json' \
  -d '{"runs":[{"id":"b6d485e6-bef2-4d15-bbb8-11729d72de04", "algorithm":"CSP", "map_name":"empty-8-8.map", "scenario_name":"empty-8-8-even-1.scen", "agent_count":10, "status":"completed", "elapsed_ms":123.4, "parameters":{"distance":"lazy-bfs"}, "metadata":{"validated":true}}]}'
```

Generate and persist a new UUID and request for each execution; reuse both for
retries. Changing data under an existing UUID returns HTTP 409 and rolls back
the entire batch. Batches are limited to 100 records and 1 MB; responses report
`inserted` and `already_present`.

`elapsed_ms` is client-measured wall-clock time. `completed` does not mean the
paths were validated; record validation separately in `metadata`. Include known
execution details there, omit unknown values, and keep logs and secrets out.
Use an explicit timezone for `started_at`.

## Tests

Install `requirements.txt` and `httpx`, then run
`python -m unittest discover -s benchmark_api/tests` from the repository root.
Tests use a fake database, not MySQL.
