FROM python:3.11.18-slim-bookworm

WORKDIR /app
ENV PYTHONUNBUFFERED=1 PYTHONDONTWRITEBYTECODE=1

COPY requirements.txt requirements-camera.txt ./
# Use the same camera SDK and numerical libraries as the Brick Vision image.
RUN python -m pip install --no-cache-dir -r requirements.txt -r requirements-camera.txt \
    numpy==2.2.6 opencv-python-headless==4.12.0.88 ifm3dpy==1.6.16

COPY wba/ ./wba/
COPY web/ ./web/
COPY config/settings.json config/calib_wrist.example.json config/tcp.example.json ./config/
COPY data/samples/ ./data/samples/

RUN python -c "from ifm3dpy.device import O3R; from ifm3dpy.framegrabber import FrameGrabber; \
    from ifm3dpy.deserialize import RGBInfoV1; import wba.server"

EXPOSE 8090
ENTRYPOINT ["python", "-m", "wba.server", "--bind", "0.0.0.0", "--http-port", "8090"]
CMD ["--mode", "sim"]
