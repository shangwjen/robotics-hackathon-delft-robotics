FROM python:3.11.18-slim-bookworm
WORKDIR /app
COPY brick-vision/requirements.txt .
RUN pip install --no-cache-dir -r requirements.txt
COPY brick-vision/brick_vision ./brick_vision
COPY brick-vision/tests ./tests
COPY husky-gofa/pick_and_place/layout.py ./husky-gofa/pick_and_place/
COPY husky-gofa/config/brick_layout.yaml ./husky-gofa/config/
RUN python -c "import ifm3dpy; import brick_vision.ifm3d_camera; import brick_vision.web_ui"
ENTRYPOINT ["python", "-m", "brick_vision"]
