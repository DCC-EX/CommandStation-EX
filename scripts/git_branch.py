#
# This provides the branch used in the compile
#
import subprocess
Import("env")

try:
    branch = subprocess.check_output(
        ["git", "rev-parse", "--abbrev-ref", "HEAD"],
        stderr=subprocess.DEVNULL
    ).decode().strip().replace("/", "_")
except Exception:
    branch = "unknown"

env.Append(CPPDEFINES=[("GIT_BRANCH", env.StringifyMacro(branch))])
