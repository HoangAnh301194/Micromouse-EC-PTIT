"""Compare working files to HEAD by normalized Git content, without updating the index."""

import subprocess

from analyze_logs import OUT, ROOT, write_csv


def run_git(args, data=None):
    return subprocess.run(["git", "-C", str(ROOT), *args], input=data,
                          capture_output=True, check=True).stdout


def main():
    scope = ["src", "include", "tests/regression", "tools", ".github", "docs",
             "platformio.ini", "platformio_legacy.ini", "PROJECT_STATUS.md"]
    entries = []
    tree = run_git(["ls-tree", "-r", "-z", "HEAD", "--", *scope])
    for raw in tree.split(b"\0"):
        if not raw:
            continue
        head, path = raw.split(b"\t", 1)
        _, kind, sha = head.decode("ascii").split()
        if kind == "blob":
            entries.append((path.decode("utf-8"), sha))
    found = [name for name, _ in entries if (ROOT / name).is_file()]
    checksums = run_git(["hash-object", "--stdin-paths"],
                        ("\n".join(found) + "\n").encode("utf-8")).decode().splitlines()
    assert len(found) == len(checksums)
    working = dict(zip(found, checksums))
    rows = [{"path": name, "head_blob": sha, "working_blob": working.get(name),
             "match": int(sha == working.get(name))} for name, sha in entries]
    write_csv("SOURCE_INTEGRITY.csv", rows)
    print(f"{len(rows)} tracked files checked at {run_git(['rev-parse', '--short', 'HEAD']).decode().strip()}.")
    for row in rows:
        if not row["match"]:
            print(row["path"], row["head_blob"], row["working_blob"])


if __name__ == "__main__":
    main()
