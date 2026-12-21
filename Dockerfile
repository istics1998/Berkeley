FROM python:3.10.12-slim-bookworm
RUN apt-get update && apt-get install -y --no-install-recommends libgl1 libegl1 libglfw3 libglib2.0-0 && rm -rf /var/lib/apt/lists/*
WORKDIR /app
COPY requirements.txt ./
RUN python -m pip install --no-cache-dir pip==25.3 && python -m pip install --no-cache-dir torch==2.13.0+cpu --index-url https://download.pytorch.org/whl/cpu && python -m pip install --no-cache-dir -r requirements.txt && python -m pip check
COPY . .
RUN python scripts/verify_release.py
ENV OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
ENTRYPOINT ["python", "scripts/sim2sim/play_mujoco.py", "--config", "configs/policy_humanoid.yaml", "--headless"]
CMD ["--duration", "10", "--velocity", "0.5", "0", "0"]
