#!/usr/bin/env bash
# Run the full Python 3.9 research regression suite inside Docker as the current user.
# Uses the CI-matched f1tenth-research:py39 image if built locally; otherwise falls back
# to f1tenth-sim:full with a read-only workspace mount and ephemeral venv.
set -euo pipefail

repo_root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
image="${F1TENTH_TEST_IMAGE:-}"

if [[ -z "${image}" ]]; then
  if docker image inspect f1tenth-research:py39 >/dev/null 2>&1; then
    image="f1tenth-research:py39"
  else
    image="f1tenth-sim:full"
  fi
fi

if [[ "${image}" == "f1tenth-research:py39" ]]; then
  exec docker run --rm \
    --user "$(id -u):$(id -g)" \
    -e PYTHONDONTWRITEBYTECODE=1 \
    -e NUMBA_CACHE_DIR=/tmp/research_numba \
    -e MPLCONFIGDIR=/tmp/research_matplotlib \
    -e MPLBACKEND=Agg \
    -v "${repo_root}:/workspace:ro" \
    -w /workspace \
    "${image}" \
    pytest -p no:cacheprovider "$@"
fi

exec docker run --rm \
  --user "$(id -u):$(id -g)" \
  -e PYTHONDONTWRITEBYTECODE=1 \
  -e NUMBA_CACHE_DIR=/tmp/research_numba \
  -e MPLCONFIGDIR=/tmp/research_matplotlib \
  -e MPLBACKEND=Agg \
  -e PIP_CACHE_DIR=/tmp/research_pip \
  -v "${repo_root}:/workspace:ro" \
  -w /workspace \
  "${image}" \
  bash -euc '
    python -m venv --system-site-packages /tmp/research-test-env
    test_python=/tmp/research-test-env/bin/python
    "$test_python" -m pip install --disable-pip-version-check -r requirements-ci.txt
    mkdir /tmp/research-helper
    cp trajectory_planning_helpers/setup.py trajectory_planning_helpers/README.md /tmp/research-helper/
    cp -R trajectory_planning_helpers/trajectory_planning_helpers /tmp/research-helper/
    "$test_python" -m pip install --disable-pip-version-check --use-pep517 --no-deps /tmp/research-helper
    "$test_python" -m pip check
    "$test_python" -B -m pytest -p no:cacheprovider "$@"
  ' research-tests "$@"
