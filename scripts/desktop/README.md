# Desktop launchers

Desktop entries that launch the repo's own scripts (self-contained: they use the
`ros2_ws` and `reset_p4.sh` inside this repo, not any external copy). They assume
the repo lives at `~/robotic_arm`; edit the `Exec` paths if it lives elsewhere.

## Install (GNOME / Ubuntu)

```bash
cp scripts/desktop/*.desktop ~/Desktop/
chmod +x ~/Desktop/nema-digital-twin.desktop ~/Desktop/micro-ros-agent.desktop
# Mark them trusted so the icon is clickable instead of showing "Untrusted":
gio set ~/Desktop/nema-digital-twin.desktop metadata::trusted true
gio set ~/Desktop/micro-ros-agent.desktop  metadata::trusted true
```

The workspace must be built first: `(cd projects/test_bench/ros2_ws && colcon build)`.
