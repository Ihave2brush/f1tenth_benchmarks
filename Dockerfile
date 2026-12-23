# Reproducible Python 3.9 research and regression environment matching .github/workflows/ci.yml.
FROM python:3.9-slim-bookworm

ENV PYTHONDONTWRITEBYTECODE=1 \
    PYTHONUNBUFFERED=1 \
    MPLBACKEND=Agg \
    PIP_NO_CACHE_DIR=1

WORKDIR /workspace

RUN apt-get update && apt-get install -y --no-install-recommends \
    gcc \
    g++ \
    && rm -rf /var/lib/apt/lists/*

COPY requirements-ci.txt ./
RUN python -m pip install --upgrade pip \
    && python -m pip install -r requirements-ci.txt

COPY trajectory_planning_helpers ./trajectory_planning_helpers
RUN python -m pip install --no-deps ./trajectory_planning_helpers

COPY . .
RUN python -m pip install --no-deps -e . \
    && python -m pip check

CMD ["python", "-c", "import f1tenth_benchmarks; print('f1tenth_benchmarks research image ready')"]
