# ComputerVision6 - wrist brick alignment (O3R222 3D + 2D fusion). Proposals only: never moves the robot.
FROM python:3.11-slim-bookworm

WORKDIR /app
ENV PYTHONUNBUFFERED=1 PYTHONDONTWRITEBYTECODE=1

COPY requirements.txt requirements-camera.txt ./
RUN python -m pip install --no-cache-dir -r requirements.txt -r requirements-camera.txt \
    numpy==2.2.6 opencv-python-headless==4.12.0.88 ifm3dpy==1.6.16

COPY wba/ ./wba/
COPY web/ ./web/
COPY tests/ ./tests/
COPY tools/ ./tools/
COPY config/ ./config/
COPY data/samples/ ./data/samples/

# fail the build early if the camera SDK or the app cannot be imported
RUN python -c "from ifm3dpy.device import O3R; from ifm3dpy.framegrabber import FrameGrabber, buffer_id; \
from ifm3dpy.deserialize import RGBInfoV1; import wba.server, wba.fusion; print('ifm3dpy + app OK')"

EXPOSE 8090
ENTRYPOINT ["python", "-m", "wba.server", "--bind", "0.0.0.0", "--http-port", "8090"]
CMD ["--mode", "sim"]
