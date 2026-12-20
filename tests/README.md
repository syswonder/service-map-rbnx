# Tests

Run commands from the repository root, using the deployment's Python environment.
Python tests require pytest and the service's Python dependencies (including
NumPy, Pillow and PyYAML). Source ROS 2 Humble and any generated-interface overlay
for tests importing ROS messages or launch modules.

```bash
source /opt/ros/humble/setup.bash
python3 -m pytest -q
python3 -m pytest -q tests/test_slam_checkpoints.py
node tests/test_webui_local_rebuild.js
node tests/test_webui_localization.js
```

`pytest.ini` selects this directory; `conftest.py` adds `src` to the import path. Test
modules remain together because some reuse fixtures/classes from sibling tests.
Commands that previously named a root-level test must now use `tests/<filename>`.
Tests starting temporary HTTP servers require permission to bind localhost ports.

Native C++ tests remain beside their components in `native/` and run through
CMake/CTest after building against the matching ROS/slam_toolbox environment:

```bash
ctest --test-dir rbnx-build/slam-graph-tool --output-on-failure
```

Experiment and ROS replay scripts remain under `experiments/`; pytest does not
collect them by default. Native tests and some integration fixtures need a
separate build/setup and are not covered merely by passing Python tests.
