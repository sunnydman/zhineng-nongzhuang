"""PlatformIO pre-build script: inject Git revision & build timestamp into firmware."""
import datetime
import subprocess

Import("env")  # noqa: F821


def get_git_rev():
    try:
        out = subprocess.check_output(
            ["git", "describe", "--tags", "--always", "--dirty"],
            stderr=subprocess.DEVNULL,
            universal_newlines=True,
        ).strip()
        return out if out else "nogit"
    except Exception:
        return "nogit"


git_rev = get_git_rev()
build_time = datetime.datetime.now().strftime("%m-%d %H:%M")

env.Append(  # noqa: F821
    CPPDEFINES=[
        ("FW_GIT_REV", '\\"%s\\"' % git_rev),
        ("FW_BUILD_TIME", '\\"%s\\"' % build_time),
    ]
)
