# Engineering runtime only. Prompt/world overlays and private grading assets are separate.
FROM debian:bookworm-20251117-slim@sha256:b4aa902587c2e61ce789849cb54c332b0400fe27b1ee33af4669e1f7e7c3e22f

ARG DEBIAN_SNAPSHOT=20251201T000000Z
ENV DEBIAN_FRONTEND=noninteractive
RUN rm -f /etc/apt/sources.list.d/debian.sources && \
    printf 'deb [check-valid-until=no] http://snapshot.debian.org/archive/debian/%s bookworm main\ndeb [check-valid-until=no] http://snapshot.debian.org/archive/debian-security/%s bookworm-security main\n' "$DEBIAN_SNAPSHOT" "$DEBIAN_SNAPSHOT" > /etc/apt/sources.list && \
    apt-get -o Acquire::Check-Valid-Until=false update && \
    apt-get install -y --no-install-recommends \
      ca-certificates curl git build-essential pkg-config \
      python3 python3-venv python3-pip nodejs \
      freecad calculix-ccx gmsh getdp poppler-utils \
      libgl1 libegl1 libopengl0 libglu1-mesa libgomp1 \
      procps tini && \
    mkdir -p /opt/wetlab-runtime && \
    dpkg-query -W -f='${Package}\t${Version}\n' | sort > /opt/wetlab-runtime/apt-versions.tsv && \
    rm -rf /var/lib/apt/lists/*

COPY requirements.txt /opt/wetlab-runtime/requirements.txt
RUN python3 -m venv --system-site-packages /opt/wetlab-venv && \
    /opt/wetlab-venv/bin/python -m pip install --no-cache-dir pip==24.3.1 setuptools==75.6.0 wheel==0.45.1 && \
    /opt/wetlab-venv/bin/python -m pip install --no-cache-dir -r /opt/wetlab-runtime/requirements.txt && \
    /opt/wetlab-venv/bin/python -m pip check && \
    /opt/wetlab-venv/bin/python -m pip freeze --all > /opt/wetlab-runtime/python-versions.txt

COPY tools/ /opt/wetlab-runtime/tools/
RUN chmod -R a+rX /opt/wetlab-runtime && \
    install -m 0755 /opt/wetlab-runtime/tools/freecad-python /usr/local/bin/freecad-python && \
    install -m 0755 /opt/wetlab-runtime/tools/wetlab-env-check /usr/local/bin/wetlab-env-check && \
    ln -s /usr/lib/freecad/bin/freecadcmd-python3 /usr/local/bin/freecadcmd && \
    ln -s /usr/local/bin/freecadcmd /usr/local/bin/FreeCADCmd && \
    for n in python python3 pip; do \
      printf '#!/bin/sh\nexec /opt/wetlab-venv/bin/%s "$@"\n' "$n" > /usr/local/bin/$n && chmod 0755 /usr/local/bin/$n; \
    done && \
    printf '%s\n' \
      'export PATH=/usr/local/bin:/opt/wetlab-venv/bin:/usr/bin:/bin:$PATH' \
      'export OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=2 MKL_NUM_THREADS=2 NUMEXPR_NUM_THREADS=2' \
      'export QT_QPA_PLATFORM=offscreen MPLBACKEND=Agg MUJOCO_GL=egl' \
      > /etc/profile.d/wetlab-runtime.sh && \
    command -v useradd && \
    useradd --create-home --uid 1000 --shell /bin/bash engineer && \
    mkdir -p /work /tmp/wetlab-scratch && \
    chmod 1777 /work /tmp/wetlab-scratch

ENV OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=2 MKL_NUM_THREADS=2 NUMEXPR_NUM_THREADS=2 \
    QT_QPA_PLATFORM=offscreen MPLBACKEND=Agg MUJOCO_GL=egl \
    TMPDIR=/tmp/wetlab-scratch

# Exercise the exact login-shell and non-root paths used by solver commands.
RUN runuser -u engineer -- /bin/bash -lc 'wetlab-env-check --smoke --output /tmp/runtime-smoke.json' && \
    cat /tmp/runtime-smoke.json
# `python` on the login-shell PATH must be the venv interpreter (a symlink into the venv is not: it loses the venv).
RUN runuser -u engineer -- /bin/bash -lc 'python -c "import sys, OCP, fcl, manifold3d, mujoco, trimesh, numpy, scipy; assert sys.prefix == \"/opt/wetlab-venv\", sys.prefix" && python3 -c "import OCP" && pip --version && node --version' 
RUN cp /tmp/runtime-smoke.json /opt/wetlab-runtime/build-smoke.json && \
    chmod -R a+rX /opt/wetlab-runtime && \
    rm -rf /tmp/wetlab-scratch/* /tmp/runtime-smoke.json

WORKDIR /work
CMD ["/bin/bash"]
