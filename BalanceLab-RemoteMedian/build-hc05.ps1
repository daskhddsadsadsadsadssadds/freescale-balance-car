cmake -S . -B build/HC05 -G Ninja "-DCMAKE_MAKE_PROGRAM=C:/Users/陈佳耀/AppData/Local/ninja/ninja.exe" "-DCMAKE_TOOLCHAIN_FILE=cmake/balance-arm.cmake" -DCMAKE_BUILD_TYPE=Debug "-DCMAKE_C_FLAGS=-DGROUND_KP25 -DGROUND_DZ -DGROUND_KD1 -DGROUND_FEEDBACK"
if ($LASTEXITCODE) {exit $LASTEXITCODE}
cmake --build build/HC05
exit $LASTEXITCODE











