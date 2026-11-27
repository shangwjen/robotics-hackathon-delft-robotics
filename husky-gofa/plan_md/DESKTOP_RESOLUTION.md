# Husky virtual desktop resolution

Gazebo and RViz can be cut off on a 1600x900 virtual desktop. The following settings allow a
larger desktop, but 1920x1080 previously produced black application windows; the cause has not
been confirmed. These edits are already present in this working tree.

## 1. Configure Xvfb

In [`bin/desktop`](bin/desktop), set the default screen size:

```bash
SIM_SCREEN="${SIM_SCREEN:-1920x1080x24}"
```

Pass it to Xvfb:

```bash
Xvfb "$DISPLAY" -screen 0 "$SIM_SCREEN" >/tmp/xvfb.log 2>&1 &
```

The format is `WIDTHxHEIGHTxDEPTH`.

## 2. Pass the setting through Compose

In [`compose.yaml`](compose.yaml), add this under the `husky` service's `environment`:

```yaml
- SIM_SCREEN=${SIM_SCREEN:-1920x1080x24}
```

## 3. Rebuild and test

From the `husky-gofa` directory, rebuild and start on display `:100`:

```bash
SIM_DISPLAY=:100 docker compose up --build -d
```

Open <http://localhost:6080/vnc.html>, click **Connect**, and wait for Gazebo and RViz to load.
If the desktop itself is too large for the browser, choose **Settings > Scaling Mode > Local
Scaling** in noVNC.

## 4. Return to the tested working size if windows are black

```bash
SIM_DISPLAY=:100 SIM_SCREEN=1600x900x24 docker compose up -d
```

This restores the tested rendering configuration, but the application windows may still be cut off.
