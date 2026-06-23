#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
cd "${REPO_ROOT}"

if [[ ! -f .env ]]; then
  echo "[dev_shell] .env not found; using docker-compose defaults."
  echo "[dev_shell] For the industrial PC, run: cp .env.example .env"
fi

exec docker compose run --rm dev "$@"
