Import("env")

import subprocess


project_dir = env.subst("$PROJECT_DIR")
try:
    commit_id = subprocess.check_output(
        ["git", "rev-parse", "HEAD"],
        cwd=project_dir,
        universal_newlines=True,
    ).strip()
    working_tree = subprocess.check_output(
        ["git", "status", "--porcelain", "--untracked-files=all"],
        cwd=project_dir,
        universal_newlines=True,
    ).strip()
except (OSError, subprocess.CalledProcessError) as exc:
    raise RuntimeError("Unable to determine firmware Git commit ID") from exc

if not commit_id:
    raise RuntimeError("Git returned an empty firmware commit ID")

if working_tree:
    commit_id += "-dirty"

env.Append(
    CPPDEFINES=[
        ("SW_COMMIT_HASH", f'\\"{commit_id}\\"'),
        ("SW_COMMIT_HASH_BYTE_0", int(commit_id[0:2], 16)),
        ("SW_COMMIT_HASH_BYTE_1", int(commit_id[2:4], 16)),
        ("SW_COMMIT_HASH_BYTE_2", int(commit_id[4:6], 16)),
    ]
)
print(f"Firmware commit ID: {commit_id}")
