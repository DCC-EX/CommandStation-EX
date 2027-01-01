#
# This updates the w5500 speed to 4 MHz
#
import os
Import("env")

w5100_h = os.path.join(env.subst("$PROJECT_LIBDEPS_DIR"), env.subst("$PIOENV"), "Ethernet", "src", "utility", "w5100.h")
if os.path.isfile(w5100_h):
    with open(w5100_h, "r", encoding="utf-8") as f:
        content = f.read()
    if "SPISettings(14000000" in content:
        with open(w5100_h, "w", encoding="utf-8") as f:
            f.write(content.replace("SPISettings(14000000", "SPISettings(4000000"))
