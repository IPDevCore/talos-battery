"""Checks that a vendordep json, its build.gradle and repo/ agree: python3 check_published.py <json> <build.gradle>."""

import json
import re
import sys
from pathlib import Path

vendordep = json.loads(Path(sys.argv[1]).read_text(encoding="utf-8"))
gradle = Path(sys.argv[2]).read_text(encoding="utf-8")

dep = vendordep["javaDependencies"][0]
gradle_version = re.search(r"^version = '(.+)'$", gradle, re.M).group(1)
print(f"json={vendordep['version']} dependency={dep['version']} gradle={gradle_version}")
assert vendordep["version"] == dep["version"] == gradle_version, "versions differ"

base = Path("repo") / dep["groupId"].replace(".", "/") / dep["artifactId"] / dep["version"]
for suffix in (".jar", ".pom"):
    path = base / f"{dep['artifactId']}-{dep['version']}{suffix}"
    assert path.is_file(), f"not published: {path}"
    print(f"published: {path}")
