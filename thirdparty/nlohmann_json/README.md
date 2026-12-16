# JSON for Modern C++ (vendored)

[nlohmann/json](https://github.com/nlohmann/json) is a header-only JSON library by Niels Lohmann, used by PlaCo to
read the collision pairs of a robot (`collisions.json`, see `src/placo/model/robot_wrapper.cpp`).

- Version: 3.12.0 (release asset `json.hpp`, identical to `single_include/nlohmann/json.hpp` at tag `v3.12.0`)
- License: MIT, see `LICENSE.MIT` in this directory
- Content: the single header `include/nlohmann/json.hpp`, unmodified

It is only included by PlaCo's sources, not by its public headers, so it is not installed.

To update, copy the `json.hpp` of a newer release to `include/nlohmann/` and update this file.
