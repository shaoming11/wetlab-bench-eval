# Wet-lab bench verifier image. Build from the repo root:
#   docker build -f docker/verifier/Dockerfile -t wetlab-verify .
# Grade a submission:
#   docker run --rm -v "$PWD/submission:/sub:ro" -v "$PWD/out:/out" wetlab-verify /sub --library task/library --out /out
FROM python:3.11-slim-bookworm
# gmsh and calculix-ccx are the Debian bookworm packages (Gmsh 4.8.4, CalculiX 2.20): the same ones the solver's image has
RUN apt-get update && apt-get install -y --no-install-recommends libgl1 libgomp1 libglib2.0-0 gmsh calculix-ccx && rm -rf /var/lib/apt/lists/*
COPY requirements.txt /app/requirements.txt
RUN pip install --no-cache-dir -r /app/requirements.txt
COPY wetlab_verify /app/wetlab_verify
COPY tests /app/tests
COPY task/library /app/task/library
ENV PYTHONPATH=/app OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=2
WORKDIR /app
# The FEA recipe of check 4.3 is tied to these tool versions.
RUN python -c "from wetlab_verify import fea; print('FEA tools', fea.check_versions())"
# Build-time validation: the known-good / known-bad fixtures must grade exactly as recorded.
# (tests.selftest also needs the converted reference, work/reference_submission from run_reference.sh; run it locally.)
RUN python -m tests.fixtures
RUN chmod -R a+rX /app
ENTRYPOINT ["python", "-m", "wetlab_verify"]
