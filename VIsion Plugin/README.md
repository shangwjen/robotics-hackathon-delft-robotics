# Vision plugin: camera pose to M1013 moves

Finds a brick with an ifm O3R camera (wrist or fixed), then moves the Doosan M1013 to it, picks it with the suction cups and drops it, with safety checks before anything moves.

- Full guide: [CAMERA-API.md](CAMERA-API.md)
- Camera-only checks and bench tests: [../brick-vision/Cameratests](../brick-vision/Cameratests)
- Offline tests, no robot and no camera: `python3 test_cam2robot.py`
- Simulator demo: `python3 sim_demo.py --wrist --calibrate`. Needs the M1013 control panel connected to the simulator.

Needs numpy. Talking to the camera also needs ifm3dpy (`pip install -r ../brick-vision/requirements.txt`), and moving the robot needs `m1013_api.py` (see "Where it looks for things" in the guide).
