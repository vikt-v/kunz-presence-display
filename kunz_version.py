# PlatformIO pre-script: puts the git version (e.g. "dcaed4d" or "dcaed4d-dirty") into the firmware as KUNZ_FW.
Import("env")
import subprocess
try:
    v = subprocess.check_output(["git", "describe", "--always", "--dirty"],
                                cwd=env.subst("$PROJECT_DIR")).decode().strip()
except Exception:
    v = "unknown"
env.Append(CPPDEFINES=[("KUNZ_FW", env.StringifyMacro("kunz-live " + v))])
