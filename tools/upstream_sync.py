#!/usr/bin/env python3
"""Keep this fork up to date with official PathPlanner.

Run by .github/workflows/upstream-sync.yml. upstream.json says which official version this fork
has. When official PathPlanner has a newer release:

    python3 tools/upstream_sync.py check            # is there a newer official release?
    python3 tools/upstream_sync.py apply --tag vX   # bring it in as one commit

"apply" takes official PathPlanner's changes between our version and the new one and applies them
to this fork as one commit, with a 3-way merge where both sides changed a file. It skips what this
fork removed or replaces on purpose (keepOurs in upstream.json, and any file we deleted). Then it
updates the versions that follow official PathPlanner: PathplannerLib, Flutter, and in a new year
WPILib and the FRC year. Results go to $GITHUB_OUTPUT: result = applied / conflicts / waiting.
"""

import argparse
import json
import os
import re
import subprocess
import sys
import urllib.error
import urllib.request

ROOT = subprocess.run(
    ["git", "rev-parse", "--show-toplevel"], capture_output=True, text=True, check=True
).stdout.strip()
CONFIG_FILE = os.path.join(ROOT, "upstream.json")
STABLE_TAG = re.compile(r"^v(\d{4})\.(0|[1-9]\d*)\.(0|[1-9]\d*)$")
WPILIB_METADATA = (
    "https://frcmaven.wpi.edu/artifactory/release/edu/wpi/first/wpilibj/wpilibj-java/maven-metadata.xml"
)
PATHPLANNERLIB_POM = (
    "https://3015rangerrobotics.github.io/pathplannerlib/repo/com/pathplanner/lib/PathplannerLib-java/"
    "{v}/PathplannerLib-java-{v}.pom"
)
PHOTON_METADATA = "https://maven.photonvision.org/releases/org/photonvision/photonlib-java/maven-metadata.xml"
# GradleRIO (the robot project's build plugin) has its own version numbers
GRADLERIO_METADATA = (
    "https://plugins.gradle.org/m2/edu/wpi/first/GradleRIO/edu.wpi.first.GradleRIO.gradle.plugin/maven-metadata.xml"
)
ROBOT_DETECTION_JSON = "https://aarya470.github.io/FRC-Robot-Vision/RobotDetection.json"
EXAMPLE_VENDORDEPS = "examples/backup-paths-java/vendordeps"
# The example robot project's libraries this script keeps up to date
HANDLED_VENDORDEPS = (
    "PathplannerLib.json", "ReactiveAutonomousPathing.json", "WPILibNewCommands.json",
    "RobotDetection.json", "photonlib.json",
)
BOT_NAME = "github-actions[bot]"
BOT_EMAIL = "41898282+github-actions[bot]@users.noreply.github.com"


def git(*args, check=True, input=None):
    result = subprocess.run(
        ["git", *args], cwd=ROOT, capture_output=True, text=True, input=input
    )
    if check and result.returncode != 0:
        sys.exit(f"git {' '.join(args)} failed:\n{result.stderr}")
    return result


def output(name, value):
    """Give a value to the next workflow steps (and print it)."""
    print(f"{name}={value}")
    path = os.environ.get("GITHUB_OUTPUT")
    if path:
        with open(path, "a", encoding="utf-8") as f:
            if "\n" in value:
                f.write(f"{name}<<EOF_{name}\n{value}\nEOF_{name}\n")
            else:
                f.write(f"{name}={value}\n")


def read(path):
    with open(os.path.join(ROOT, path), encoding="utf-8") as f:
        return f.read()


def write(path, text):
    with open(os.path.join(ROOT, path), "w", encoding="utf-8", newline="") as f:
        f.write(text)


def load_config():
    with open(CONFIG_FILE, encoding="utf-8") as f:
        return json.load(f)


def version_key(tag):
    return tuple(int(x) for x in STABLE_TAG.match(tag).groups())


def official_ref(tag):
    return f"refs/upstream/tags/{tag}"


def fetch_official(config):
    """Fetch official PathPlanner's release tags. @return the stable tags, oldest first."""
    git("fetch", "--no-tags", "--force", config["repository"], "+refs/tags/v*:refs/upstream/tags/v*")
    refs = git("for-each-ref", "--format=%(refname:strip=3)", "refs/upstream/tags").stdout.split()
    return sorted((t for t in refs if STABLE_TAG.match(t)), key=version_key)


# ---------------------------------------------------------------- check


def check(args):
    config = load_config()
    tags = fetch_official(config)
    current = config["version"]
    if args.tag:
        if args.tag not in tags:
            sys.exit(f"Official PathPlanner has no release tag {args.tag}")
        target = args.tag
    else:
        target = tags[-1] if tags else current
    needed = version_key(target) > version_key(current)
    print(f"This fork has {current}. Newest official release: {tags[-1] if tags else 'none'}.")
    output("current", current)
    output("tag", target)
    output("needed", "true" if needed else "false")


# ---------------------------------------------------------------- apply


def files_at(ref):
    return set(git("ls-tree", "-r", "--name-only", ref).stdout.split("\n")) - {""}


def keep_ours(path, config):
    for prefix in config["keepOurs"]:
        if path == prefix or (prefix.endswith("/") and path.startswith(prefix)):
            return True
    return False


def changed_paths(old, new):
    """@return (path in old or None, path in new or None) for each file official PathPlanner changed"""
    out = git("diff", "--name-status", "-z", "-M", old, new).stdout.split("\0")
    changes, i = [], 0
    while i < len(out) and out[i]:
        status = out[i]
        if status[0] in "RC":
            changes.append((out[i + 1], out[i + 2]))
            i += 3
        else:
            path = out[i + 1]
            changes.append((None if status == "A" else path, None if status == "D" else path))
            i += 2
    return changes


def apply_official_changes(old, new, config):
    """Apply official PathPlanner's changes from old to new, one file at a time, so a file that
    can't be merged doesn't stop the others. @return (applied, skipped, conflicts)"""
    old_files = files_at(old)
    our_files = files_at("HEAD")
    applied, skipped, conflicts = [], [], []
    for before, after in changed_paths(old, new):
        paths = [p for p in (before, after) if p]
        deleted_by_us = before is not None and before in old_files and before not in our_files
        if after and before and keep_ours(before, config) and not keep_ours(after, config):
            # Moved out of a folder we skip: bring it in as a new file
            git("checkout", new, "--", after)
            applied.append(after)
            continue
        if any(keep_ours(p, config) for p in paths) or deleted_by_us:
            skipped.extend(paths)
            continue
        applied.extend(paths)
        specs = [f":(literal){p}" for p in paths]
        patch = git("diff", "--binary", "--full-index", "-M", old, new, "--", *specs).stdout
        result = git("apply", "--3way", "--index", "--whitespace=nowarn", check=False, input=patch)
        unmerged = git("diff", "--name-only", "--diff-filter=U", "--", *specs).stdout.split()
        if result.returncode != 0:
            print(result.stderr.strip())
        if "pubspec.lock" in unmerged:
            # Take official's: `flutter pub get` fixes it up for our pubspec.yaml
            write("pubspec.lock", git("show", f"{new}:pubspec.lock").stdout)
            git("add", "pubspec.lock")
            unmerged.remove("pubspec.lock")
        elif result.returncode != 0 and not unmerged:
            # Couldn't even be merged (for example official deleted or renamed a file we changed)
            unmerged = [after or before]
        conflicts.extend(unmerged)
    return applied, skipped, sorted(set(conflicts))


class NotReady(RuntimeError):
    """Something the update needs isn't released yet: try again another day."""


def download(url):
    with urllib.request.urlopen(url, timeout=60) as response:
        return response.read().decode()


def stable_versions(metadata_url):
    """Stable versions (like 2027.1.1 or v2027.1.1) in a maven-metadata.xml"""
    found = re.findall(r"<version>(v?\d{4}\.\d+\.\d+)</version>", download(metadata_url))
    return sorted(set(found), key=lambda v: tuple(int(x) for x in v.lstrip("v").split(".")))


def newest_of_year(metadata_url, year, what):
    versions = [v for v in stable_versions(metadata_url) if v.lstrip("v").startswith(f"{year}.")]
    if not versions:
        raise NotReady(f"{what} has no stable {year} release yet")
    return versions[-1]


def latest_wpilib(year):
    """The newest stable WPILib release of a year, such as 2027.1.1."""
    return newest_of_year(WPILIB_METADATA, year, "WPILib")


def check_ready(new_tag, new_year):
    """Everything the update needs must be released. @return what a new year moves to"""
    lib = new_tag[1:]
    try:
        download(PATHPLANNERLIB_POM.format(v=lib))
    except urllib.error.HTTPError as e:
        if e.code == 404:
            raise NotReady(f"PathplannerLib {lib} isn't published yet") from e
        raise
    if not new_year:
        return None
    year = lib[:4]
    ready = {
        "wpilib": latest_wpilib(year),
        "gradlerio": newest_of_year(GRADLERIO_METADATA, year, "GradleRIO"),
        "photon": newest_of_year(PHOTON_METADATA, year, "PhotonLib"),
    }
    detection = download(ROBOT_DETECTION_JSON)
    if json.loads(detection).get("frcYear") != year:
        raise NotReady(f"Robot Detection has no {year} release yet")
    ready["detection_json"] = detection
    ready["detection"] = json.loads(detection)["version"]
    return ready


def replace(path, pattern, replacement, required=True):
    text = read(path)
    new_text, count = re.subn(pattern, replacement, text)
    if required and count == 0:
        raise RuntimeError(f"{path}: didn't find {pattern}")
    write(path, new_text)


def update_versions(old_tag, new_tag, ready, version):
    """Move the versions that follow official PathPlanner. @return notes for the changelog"""
    notes = []
    old_lib, new_lib = old_tag[1:], new_tag[1:]
    old_year, new_year = old_lib[:4], new_lib[:4]

    # PathplannerLib: the robot library builds against it, the example robot uses it
    replace("reactive-pathing/build.gradle", r"def pathplannerVersion = '[^']*'",
            f"def pathplannerVersion = '{new_lib}'")
    replace("examples/backup-paths-java/vendordeps/PathplannerLib.json",
            r'"version": "' + re.escape(old_lib) + '"', f'"version": "{new_lib}"')
    notes.append(f"Uses PathplannerLib {new_lib}.")

    # The example robot project uses the version we're about to release
    replace(f"{EXAMPLE_VENDORDEPS}/ReactiveAutonomousPathing.json",
            r'"version": "[^"]*"', f'"version": "{version}"')

    # A new FRC year: WPILib, PhotonLib, Robot Detection and every frcYear move too
    if new_year != old_year:
        wpilib = ready["wpilib"]
        replace("reactive-pathing/build.gradle", r"def wpilibVersion = '[^']*'", f"def wpilibVersion = '{wpilib}'")
        replace("examples/backup-paths-java/build.gradle",
                r'(id "edu\.wpi\.first\.GradleRIO" version ")[^"]*"', rf'\g<1>{ready["gradlerio"]}"')
        for name in ("PathplannerLib.json", "ReactiveAutonomousPathing.json", "WPILibNewCommands.json"):
            replace(f"{EXAMPLE_VENDORDEPS}/{name}", r'"frcYear": "\d{4}"', f'"frcYear": "{new_year}"', required=False)

        # Robot Detection: its own new-year release, as published
        write(f"{EXAMPLE_VENDORDEPS}/RobotDetection.json", ready["detection_json"])
        replace("reactive-pathing/build.gradle", r"def robotDetectionVersion = '[^']*'",
                f"def robotDetectionVersion = '{ready['detection']}'")

        # PhotonLib: the same file with the new year's version (building the example checks it)
        photon_file = f"{EXAMPLE_VENDORDEPS}/photonlib.json"
        old_photon = json.loads(read(photon_file))["version"]
        replace(photon_file, re.escape(f'"{old_photon}"'), f'"{ready["photon"]}"')
        replace(photon_file, r'"frcYear": "\d{4}"', f'"frcYear": "{new_year}"')

        notes.append(
            f"For the {new_year} season: WPILib {wpilib}, PhotonLib {ready['photon']}, "
            f"Robot Detection {ready['detection']}."
        )
        others = sorted(
            n for n in os.listdir(os.path.join(ROOT, EXAMPLE_VENDORDEPS))
            if n.endswith(".json") and n not in HANDLED_VENDORDEPS
        )
        if others:
            notes.append(
                f"The example robot project still has {old_year} versions of "
                + ", ".join(others) + f": update them to their {new_year} versions."
            )

    # Flutter: the version official PathPlanner builds its app with
    ci = git("show", f"{official_ref(new_tag)}:.github/workflows/pathplanner-ci.yaml", check=False).stdout
    match = re.search(r"FLUTTER_VERSION:\s*['\"]?([\w.\-]+)", ci)
    if match:
        old_flutter = read(".flutter-version").strip()
        if match.group(1) != old_flutter:
            write(".flutter-version", match.group(1) + "\n")
            notes.append(f"The app is built with Flutter {match.group(1)} (was {old_flutter}).")
    return notes


def top_changelog_version():
    """The newest version in CHANGELOG.md, such as 2.3.0."""
    match = re.search(r"^## (\d+\.\d+\.\d+)\s*$", read("CHANGELOG.md"), re.MULTILINE)
    return match.group(1)


def next_version():
    """Our next version: the newest one in CHANGELOG.md, one patch up."""
    major, minor, patch = (int(x) for x in top_changelog_version().split("."))
    return f"{major}.{minor}.{patch + 1}"


def add_changelog(version, old_tag, new_tag, notes):
    repo = load_config()["repository"].removesuffix(".git")
    section = [f"## {version}", "",
               f"- Updated to official PathPlanner {new_tag} (was {old_tag}). What changed: {repo}/compare/{old_tag}...{new_tag}"]
    section += [f"- {note}" for note in notes]
    text = read("CHANGELOG.md")
    first = re.search(r"^## ", text, re.MULTILINE)
    write("CHANGELOG.md", text[: first.start()] + "\n".join(section) + "\n\n" + text[first.start():])


def apply(args):
    config = load_config()
    fetch_official(config)
    old_tag, new_tag = config["version"], args.tag
    if not STABLE_TAG.match(new_tag) or version_key(new_tag) <= version_key(old_tag):
        sys.exit(f"{new_tag} isn't a newer official release than {old_tag}")
    if git("status", "--porcelain").stdout.strip():
        sys.exit("The working tree has changes: start from a clean checkout")

    # Our newest changelog version must be released already, or the next one would skip it
    top = top_changelog_version()
    if git("rev-parse", "-q", "--verify", f"refs/tags/v{top}", check=False).returncode != 0:
        sys.exit(f"CHANGELOG.md starts with {top}, which has no v{top} tag yet: release it first")

    # Everything it needs must be released first (PathplannerLib itself, and for a new year
    # WPILib, PhotonLib and Robot Detection): until then, try again another day
    new_year = new_tag[1:5] != old_tag[1:5]
    try:
        ready = check_ready(new_tag, new_year)
    except (NotReady, OSError, ValueError) as e:
        print(f"{e}. Waiting before updating to {new_tag}.")
        output("result", "waiting")
        return

    applied, skipped, conflicts = apply_official_changes(official_ref(old_tag), official_ref(new_tag), config)
    print(
        f"Official files changed: {len(set(applied))} brought in, "
        f"{len(set(skipped))} skipped (this fork removed or replaces them)."
    )

    version = next_version()
    notes = update_versions(old_tag, new_tag, ready, version)
    add_changelog(version, old_tag, new_tag, notes)
    config["version"] = new_tag
    write("upstream.json", json.dumps(config, indent=2) + "\n")

    git("add", "-A")
    message = f"{version}: update to official PathPlanner {new_tag}"
    if conflicts:
        message += f" (conflicts to fix: {', '.join(conflicts)})"
    git("-c", f"user.name={BOT_NAME}", "-c", f"user.email={BOT_EMAIL}", "commit", "-q", "-m", message)

    output("version", version)
    output("conflicts", "\n".join(conflicts))
    output("result", "conflicts" if conflicts else "applied")
    if conflicts:
        print("Conflicts:\n  " + "\n  ".join(conflicts))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    commands = parser.add_subparsers(dest="command", required=True)
    check_parser = commands.add_parser("check", help="Is there a newer official release?")
    check_parser.add_argument("--tag", default="", help="Check for this official tag instead of the newest")
    apply_parser = commands.add_parser("apply", help="Bring an official release into this fork")
    apply_parser.add_argument("--tag", required=True, help="The official tag, such as v2027.1.0")
    args = parser.parse_args()
    {"check": check, "apply": apply}[args.command](args)


if __name__ == "__main__":
    main()
