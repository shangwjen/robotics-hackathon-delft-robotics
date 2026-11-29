FROM python:3.11.18-slim-bookworm

WORKDIR /repo/Camera2DigitalTwin
ENV PYTHONUNBUFFERED=1 PYTHONDONTWRITEBYTECODE=1
COPY Camera2DigitalTwin/requirements.txt ./
RUN python -m pip install --no-cache-dir -r requirements.txt
COPY Camera2DigitalTwin/camera2digitaltwin ./camera2digitaltwin
COPY Camera2DigitalTwin/web ./web
COPY work/team-branding/delft-robotics-full.png work/team-branding/delft-robotics-bricks.svg /repo/work/team-branding/
COPY Camera2DigitalTwin/config.json ./
COPY Camera2DigitalTwin/tests ./tests
COPY husky-gofa/config/brick_layout.yaml /repo/husky-gofa/config/
COPY husky-gofa/pick_and_place/layout.py /repo/husky-gofa/pick_and_place/
COPY brick-vision/brick_vision/ifm3d_camera.py /repo/brick-vision/brick_vision/
RUN python -m unittest discover -s tests
ENTRYPOINT ["python", "-m", "camera2digitaltwin", "--host", "0.0.0.0"]
