# Headless replication image for Pybullet_f1tenth_adaptive_controller
# (Neural L1 Adaptive Control of Vehicle Lateral Dynamics, ICRA 2025). CPU only.
#
# Build:  docker build -t f1tenth-l1:demo .
# Run:    docker run --rm f1tenth-l1:demo
# Keep the recordings and figures of the runs:
#         mkdir -p out && chmod 777 out
#         docker run --rm -v "$PWD/out:/out" -e OUT_DIR=/out f1tenth-l1:demo
#
# The controller package torchDeepAdap, imported by f1tenth_bullet_sim.py, is not
# in the repository. The demo checks everything that does not need it; PyTorch is
# installed so that the controllers can run as soon as the package is added (see
# docker/README.md).
FROM python:3.10-slim-bookworm

RUN apt-get -o Acquire::Retries=5 update \
 && apt-get install -y --no-install-recommends xvfb xauth libgl1 libgl1-mesa-dri libglx-mesa0 libegl1 \
 && rm -rf /var/lib/apt/lists/*

RUN pip install --no-cache-dir --retries 10 --timeout 60 \
      numpy==1.26.4 scipy==1.11.4 matplotlib==3.8.4 seaborn==0.13.2 tqdm==4.66.4 fire==0.6.0
RUN pip install --no-cache-dir --retries 10 --timeout 60 pybullet==3.2.6
RUN pip install --no-cache-dir --retries 10 --timeout 120 \
      --extra-index-url https://download.pytorch.org/whl/cpu torch==2.3.1+cpu

RUN useradd --create-home demo
WORKDIR /repo
COPY --chown=demo:demo . /repo
ENV PYTHONDONTWRITEBYTECODE=1 MPLBACKEND=Agg OMP_NUM_THREADS=2
USER demo
CMD ["python", "docker/run_demo.py"]
