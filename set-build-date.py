#!/usr/bin/env python3
from datetime import datetime

Import("env")

env.AppendUnique(
    CPPDEFINES=[("FIRMWARE_BUILD_DATE", '\\"%s\\"' % datetime.now().strftime("%Y-%m-%d"))]
)
