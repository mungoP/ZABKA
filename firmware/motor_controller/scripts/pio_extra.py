# PlatformIO pre-script for the motor controller.
#
# The ststm32 platform with no framework only adds -mthumb/-mcpu, so this adds
# the rest of what the old CubeMX CMake toolchain file set: hard-float FPU flags
# (on compile, assemble AND link, or the ABI attributes don't match), C11, newlib
# nano, and the map file. It also turns on -Werror for our own board/ and app/
# code only, not the CubeMX/HAL sources.

Import("env")

FPU = ["-mfpu=fpv4-sp-d16", "-mfloat-abi=hard"]

env.Append(
    ASFLAGS=FPU,
    CCFLAGS=FPU + ["-fstack-usage"],
    CFLAGS=["-std=gnu11"],
    LINKFLAGS=FPU
    + [
        "--specs=nano.specs",
        "-Wl,-Map=${BUILD_DIR}/${PROGNAME}.map",
        "-Wl,--print-memory-usage",
        "-z",
        "noexecstack",
    ],
)

STRICT = ["-Wall", "-Wextra", "-Werror", "-Wdouble-promotion", "-Wfloat-conversion", "-Wshadow"]


def strict_warnings(env, node):
    return env.Object(node, CCFLAGS=env["CCFLAGS"] + STRICT)


for folder in ("board/src", "board/foc_test", "app/src", "app/blinky"):
    env.AddBuildMiddleware(strict_warnings, "*%s/*" % folder)
