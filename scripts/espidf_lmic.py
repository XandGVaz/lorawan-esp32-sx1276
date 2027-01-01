"""Builds MCCI LMIC together with this library when the project uses only ESP-IDF.

LMIC declares itself as an Arduino library, so PlatformIO downloads it but leaves it out of ESP-IDF projects.
Its src/hal folder needs Arduino: src/hal_espidf.cpp replaces it.
"""

import os
import sys

Import("env")

LMIC_NAME = "MCCI LoRaWAN LMIC library"

frameworks = env.get("PIOFRAMEWORK", [])

if "espidf" in frameworks and "arduino" not in frameworks:
    lmic_src = os.path.join(env.subst("$PROJECT_LIBDEPS_DIR"), env.subst("$PIOENV"), LMIC_NAME, "src")

    if not os.path.isdir(lmic_src):
        sys.exit("lorawan-esp32-sx1276: %s not found in %s" % (LMIC_NAME, lmic_src))

    # LoRaWAN.h includes the headers of LMIC, so the project needs the path too
    project_env = DefaultEnvironment()
    env.AppendUnique(CPPPATH=[lmic_src])
    project_env.AppendUnique(CPPPATH=[lmic_src])

    # PlatformIO may run this script more than once in a build: a second copy of the sources would not link
    if not project_env.get("LORAWAN_LMIC_ADDED"):
        project_env["LORAWAN_LMIC_ADDED"] = True
        env.BuildSources(os.path.join("$BUILD_DIR", "lmic"), lmic_src, ["+<lmic/>", "+<aes/>"])
