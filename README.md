# unistackbot_common

[实时组件](unistackbot_common/README.md)提供线程间交换、轨迹、日志和飞行记录等基础能力。[控制契约](unistackbot_contract/include/unistackbot_algorithm/control/algorithm.hpp)提供 ABI v5 和冗余偏好类型。两包均使用纯 CMake，无需 ROS。下列命令在本仓根目录执行，需要 C++17、CMake 和 Eigen3 开发头文件。

```bash
out=$(mktemp -d)
for pkg in unistackbot_common unistackbot_contract; do
  env -i PATH=/usr/bin:/bin HOME="$HOME" cmake -S "$pkg" -B "$out/$pkg" -DCMAKE_INSTALL_PREFIX="$out/install" -DCMAKE_BUILD_TYPE=Release
  env -i PATH=/usr/bin:/bin HOME="$HOME" cmake --build "$out/$pkg" -j4
  env -i PATH=/usr/bin:/bin HOME="$HOME" cmake --install "$out/$pkg"
done
ctest --test-dir "$out/unistackbot_contract" --output-on-failure
for src in unistackbot_common/*/test_*.cpp; do
  exe="$out/$(basename "$src" .cpp)"
  g++ -std=c++17 -O2 -pthread -I/usr/include/eigen3 -I"$out/install/include" -Iunistackbot_common "$src" "$out/install/lib/libunistackbot_ruckig.a" -o "$exe" && "$exe" || break
done
```

交换缓冲区测试包含多段 1 kHz 实时速率长测，请预留数分钟。外部工程将安装路径加入 CMAKE_PREFIX_PATH，使用 `find_package(unistackbot_contract 5 REQUIRED)` 并链接 `unistackbot_contract::unistackbot_contract`。原有 `unistackbot_algorithm::contract` 目标仍可从兼容包加载。
