#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
cd "${REPO_ROOT}"

required_files=(
  docker/ubuntu-focal/Dockerfile
  docker-compose.yml
  .dockerignore
  .env.example
  .gitmodules
  README.md
)

for path in "${required_files[@]}"; do
  if [[ ! -f "${path}" ]]; then
    echo "[check_repo_ready] missing required file: ${path}"
    exit 1
  fi
done

if [[ ! -f libfranka/common/CMakeLists.txt ]]; then
  echo "[check_repo_ready] libfranka submodule is not initialized. Run: git submodule update --init --recursive"
  exit 1
fi

if ! git -C libfranka rev-parse --verify 0.9.2^{commit} >/dev/null 2>&1; then
  echo "[check_repo_ready] libfranka tag 0.9.2 is unavailable in the submodule. Run: git -C libfranka fetch --tags"
  exit 1
fi

head_commit="$(git -C libfranka rev-parse HEAD)"
tag_commit="$(git -C libfranka rev-parse 0.9.2^{commit})"
if [[ "${head_commit}" != "${tag_commit}" ]]; then
  echo "[check_repo_ready] libfranka is not checked out at 0.9.2."
  echo "[check_repo_ready] HEAD: ${head_commit}"
  echo "[check_repo_ready] 0.9.2: ${tag_commit}"
  exit 1
fi

if ! docker compose config --quiet; then
  echo "[check_repo_ready] docker compose config validation failed."
  exit 1
fi

echo "[check_repo_ready] repository is ready for Docker-based libfranka checks."
