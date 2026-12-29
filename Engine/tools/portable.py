"""Create and test the Windows x64 editor bundle from an existing Release build.

Run with Python 3.12. All test files and logs stay under Flux3D/.flux/QA.
Use --check-only to exercise the exact release process without updating Releases.
"""
import argparse
import hashlib
import os
from pathlib import Path
import shutil
import struct
import subprocess
import tempfile
import zipfile


ENGINE = Path(__file__).resolve().parents[1]
ROOT = ENGINE.parent
BIN = ROOT / ".flux/Build/Engine/Release"
NAME = "Flux3D-1.1.0-Windows-x64.zip"
FOUNDRY = ROOT / "Samples/Foundry"
SAMPLE_FILES = (
    "project.fluxproj", "Settings/Hall.views", "README.md", "assets.sha256",
    "Tools/rig.py", "Tools/restore.py", "Assets/Foundry/CREDITS.md",
    "Assets/Models/Stand.obj", "Assets/Models/Disc.obj", "Assets/Models/Target.mtl",
    "Assets/Prefabs/Steel target.fluxprefab", "Assets/Prefabs/Range controller.fluxprefab",
    "Assets/Scenes/Hall.fluxscene", "Assets/Scripts/Range.lua",
)
GAME_ZIP = "Foundry-07-Windows-x64.zip"
DLLS = ("assimp-vc143-mt.dll", "msvcp140.dll", "vcruntime140.dll", "vcruntime140_1.dll")
FONTS = ("Inter-Regular.ttf", "Inter-SemiBold.ttf", "Inter-OFL.txt",
         "JetBrainsMono-Regular.ttf", "JetBrainsMono-OFL.txt")
SOUNDS = ("click", "explosion", "hit", "jump", "pickup", "step")


def require(ok, message):
    if not ok:
        raise RuntimeError(message)


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def run(exe, log, *args):
    process = subprocess.run(
        [exe, *args], cwd=exe.parent, creationflags=subprocess.CREATE_NO_WINDOW,
        timeout=300, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT, check=False,
    )
    log.write_bytes(process.stdout)
    out = process.stdout.decode("utf-8", errors="replace")
    errors = ("[FAIL]", "imgui-error", "GL error 0x", "Capture failed", "Engine test failed",
              "[Script Error]", "[Script onStart Error]", "[Script onUpdate Error]", "[Script Init Error]")
    require(process.returncode == 0 and not any(err in out for err in errors),
            f"{log.stem} failed ({process.returncode:#x})\n{out[-2000:]}")
    print(f"OK  {log.stem}", flush=True)
    return out


def copy(source, dest):
    require(source.resolve().is_relative_to(ROOT), f"Source outside Flux3D: {source}")
    require(source.is_file() and source.stat().st_size, f"Missing or empty: {source}")
    dest.parent.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(source, dest)


def foundry_assets():
    assets = {}
    for line in (FOUNDRY / "assets.sha256").read_text(encoding="utf-8").splitlines():
        sha, file = line.split("  ", 1)
        source = FOUNDRY / file
        require(source.resolve().is_relative_to((FOUNDRY / "Assets").resolve()), f"Unexpected path: {file}")
        assets[file] = sha
    return assets


def stage(work, with_foundry=False):
    folder = work / "staging" / "Flux3D"
    copy(BIN / "Flux3D.exe", folder / "Flux3D.exe")
    for filename in ("FluxStudio.exe", "FluxPlayer.exe", *DLLS):
        copy(BIN / filename, folder / "Engine/Bin" / filename)
    for shader in (ENGINE / "shaders").rglob("*"):
        if shader.is_file() and shader.suffix in {".vert", ".frag", ".glsl"}:
            copy(shader, folder / "Engine" / shader.relative_to(ENGINE))
    for filename in FONTS:
        copy(ENGINE / "fonts" / filename, folder / "Engine/fonts" / filename)
    for name in SOUNDS:
        copy(ENGINE / "sounds" / f"{name}.wav", folder / "Engine/sounds" / f"{name}.wav")
    copy(ENGINE / "textures/icon.ico", folder / "Engine/textures/icon.ico")
    copy(ENGINE / "templates/Game.lua", folder / "Engine/templates/Game.lua")
    copy(ROOT / "LICENSE.txt", folder / "LICENSE.txt")
    copy(ENGINE / "THIRD_PARTY.txt", folder / "Engine/THIRD_PARTY.txt")
    copy(ENGINE / "docs/START.txt", folder / "START.txt")
    # Generate the example from engine defaults, never copy a developer's Projects.
    run(folder / "Flux3D.exe", work / "create.log", "--new-project", "Studio", "studio")
    studio = folder / "Projects/Studio"
    require((studio / "project.fluxproj").is_file(), "Missing project manifest")
    require((studio / "Assets/Scenes/Main.fluxscene").is_file(), "Missing demo scene")
    require(len(list((studio / "Assets/Materials").glob("*.fluxmat"))) == 5,
            "Incomplete material presets")
    if with_foundry:
        assets = foundry_assets()
        for file in (*SAMPLE_FILES, *assets):
            src = FOUNDRY / file
            require(src.is_file() and not src.is_symlink(), f"Missing {file}. See Samples/Foundry/README.md")
            copy(src, folder / "Projects/Foundry" / file)
    return folder


def package(folder, archive):
    hashes = {}
    assets = foundry_assets() if (folder / "Projects/Foundry").is_dir() else {}
    # Stable timestamps avoid leaking local dates or changing identical rebuilds.
    with zipfile.ZipFile(archive, "x", compression=zipfile.ZIP_DEFLATED) as z:
        for path in sorted(folder.rglob("*")):
            rel = path.relative_to(folder)
            require(not path.is_symlink() and not path.is_junction(), f"Unexpected link: {rel}")
            if path.is_dir():
                if rel.parts[0] == "Projects" and not any(path.iterdir()):
                    entry = zipfile.ZipInfo("Flux3D/" + rel.as_posix() + "/")
                    entry.CRC = 0
                    entry.external_attr = (0o40755 << 16) | 0x10
                    z.mkdir(entry)
                continue
            sample = rel.parts[:2] == ("Projects", "Foundry")
            file = Path(*rel.parts[2:]).as_posix()
            if sample:
                require(file in assets or file in SAMPLE_FILES, f"Unexpected Foundry file: {rel}")
            elif rel.parts[0] == "Projects":
                require(rel.parts[1] == "Studio" and path.suffix in {".fluxscene", ".fluxmat", ".fluxproj"},
                        f"Unexpected project file: {rel}")
            require(("Settings" not in rel.parts or (sample and file == "Settings/Hall.views"))
                    and path.suffix not in {".log", ".pdb", ".ini", ".bak"}, f"Unexpected private file: {rel}")
            name = "Flux3D/" + rel.as_posix()
            if sample and file in assets:
                hashes[rel] = digest(path)
                require(hashes[rel] == assets[file], f"Foundry asset differs from manifest: {rel}")
                info = zipfile.ZipInfo(name)
                info.compress_type = zipfile.ZIP_DEFLATED
                with path.open("rb") as src, z.open(info, "w") as dst:
                    shutil.copyfileobj(src, dst, 1024 * 1024)
                continue
            data = path.read_bytes()
            if path.suffix.lower() not in {".dll", ".ttf", ".wav", ".ico"}:
                lower = data.lower()
                for needle in (str(ROOT), "C:\\Users\\"):
                    for encoding in ("utf-8", "utf-16le"):
                        for variant in (needle, needle.replace("\\", "/")):
                            require(variant.lower().encode(encoding) not in lower, f"Local path in {rel}")
            hashes[rel] = hashlib.sha256(data).hexdigest()
            z.writestr(zipfile.ZipInfo(name), data, zipfile.ZIP_DEFLATED, compresslevel=9)
    return hashes


def extract_and_test(archive, expected, work):
    target = work / "Тест сборки"
    with zipfile.ZipFile(archive) as z:
        require(z.testzip() is None, "ZIP CRC check failed")
        z.extractall(target)
    root = target / "Flux3D"
    actual = {p.relative_to(root): digest(p) for p in root.rglob("*") if p.is_file()}
    require(actual == expected, "Extracted files differ from staging")
    print(f"OK  {len(actual)} files verified by SHA-256", flush=True)
    launcher = root / "Flux3D.exe"

    def capture(exe, tag, *args, frames=24, w=1440, h=864):
        png = work / (tag + ".png")
        out = run(exe, work / (tag + ".log"), *args, "--capture", png, "--frames", str(frames),
                  "--width", str(w), "--height", str(h))
        with png.open("rb") as image:
            header = image.read(24)
        require(header[:8] == b"\x89PNG\r\n\x1a\n" and header[16:] == struct.pack(">II", w, h)
                and png.stat().st_size > 8192, f"Invalid frame: {tag}")
        return out

    capture(launcher, "hub", "--hub", frames=14, w=1000, h=624)
    capture(launcher, "first-project", "--hub", "--panel", "TestHub", "--verify")
    # Also run the host directly to collect its logs when the GUI launcher has no console.
    studio = root / "Engine/Bin/FluxStudio.exe"
    controls = capture(studio, "controls", "--project", root / "Projects/Studio",
                       "--panel", "TestControls", "--verify", frames=88)
    require("[OK] HUD layout round trip" in controls, "Control checks did not finish")
    play = capture(studio, "play", "--project", root / "Projects/Studio",
                   "--panel", "TestPlay", "--verify", frames=85)
    for check in ("Play button advances simulation", "Pause button", "W moves preview controller",
                  "step advances one physics tick", "resume simulation", "Stop restores scene contents"):
        require(play.count("[OK] " + check) == 2, f"Playback regression: {check}")
    capture(launcher, "graph", "--project", "Projects/Studio", "--panel", "Shader Graph", "--select", "3")
    foundry = root / "Projects/Foundry"
    if foundry.is_dir():
        demo = capture(studio, "foundry", "--project", foundry, "--panel", "TestPlay", "--verify", frames=85)
        for check in ("Foundry 07 / Range ready", "Stop restores scene contents", "export library geometry to OBJ",
                      "assemble library parts at original positions"):
            require(check in demo, f"Foundry regression: {check}")
        capture(studio, "parts", "--project", foundry, "--panel", "Parts", "--select", "15")
        run(launcher, work / "foundry-build.log", "--build-project", "Projects/Foundry", "Foundry 07", "--zip")
        game = foundry / "Builds/Foundry 07.zip"
        with zipfile.ZipFile(game) as z:
            require(z.testzip() is None, "Foundry standalone ZIP failed CRC check")
            z.extractall(work / "standalone")
        exe = work / "standalone/Foundry 07/Foundry 07.exe"
        result = capture(exe, "foundry-player", frames=64, w=1920, h=1080)
        require("Foundry 07 / Range ready" in result, "The standalone player did not load Range.lua")
        shutil.move(game, work / GAME_ZIP)
    for rel, sha in expected.items():
        if rel.parts[0] == "Projects":
            require(digest(root / rel) == sha, f"Demo modified by smoke test: {rel}")

    run(launcher, work / "project.log", "--new-project", "Тест сцены", "game")
    starter = root / "Projects/Тест сцены"
    capture(launcher, "unicode", "--project", "Projects/Тест сцены", "--verify")
    script = starter / "Assets/Scripts/Game.lua"
    original = script.read_bytes()
    script.write_bytes(b"function onStart(self)\n    local value =\nend\n")
    broken = subprocess.run([studio, "--build-project", starter, "Bad"], cwd=root,
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=30,
                            creationflags=subprocess.CREATE_NO_WINDOW, check=False)
    require(broken.returncode != 0 and b"Game.lua:" in broken.stdout and not (starter / "Builds/Bad").exists(),
            "Invalid Lua was packaged or the error omitted the source location")
    script.write_bytes(original + b'\nprint("Edited Game.lua loaded")\n')
    run(launcher, work / "publish.log", "--build-project", "Projects/Тест сцены", "Просмотр сцены", "--zip")
    with zipfile.ZipFile(starter / "Builds/Просмотр сцены.zip") as game:
        require(game.testzip() is None, "Player CRC check failed")
        game.extractall(work / "Отдельная игра")
    player = work / "Отдельная игра/Просмотр сцены"
    require(not (player / "FluxStudio.exe").exists(), "Editor shipped inside player")
    for dll in DLLS:
        require((player / dll).is_file(), f"Missing player DLL: {dll}")
    played = capture(player / "Просмотр сцены.exe", "player", "--verify", frames=18, w=1280, h=720)
    require("Edited Game.lua loaded" in played, "Player did not run the edited project script")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check-only", action="store_true")
    parser.add_argument("--with-foundry", action="store_true", help="include the full sample and export its player")
    args = parser.parse_args()
    require(os.name == "nt", "Windows x64 is required to exercise the packaged applications")
    qa = ROOT / ".flux/QA"
    qa.mkdir(exist_ok=True, parents=True)
    work = Path(tempfile.mkdtemp(prefix="portable-", dir=qa))
    print("QA:", work, flush=True)
    candidate = work / NAME
    expected = package(stage(work, args.with_foundry), candidate)
    extract_and_test(candidate, expected, work)
    output = candidate
    if not args.check_only:
        release = ROOT / "Releases"
        release.mkdir(exist_ok=True)
        require(release.resolve().is_relative_to(ROOT), "Releases points outside Flux3D")
        output = release / NAME
        os.replace(candidate, output)
    if args.with_foundry:
        standalone = output.parent / GAME_ZIP
        if not args.check_only:
            os.replace(work / GAME_ZIP, standalone)
        print("Game:", standalone, digest(standalone))
    print("ZIP:", output)
    print("Bytes:", output.stat().st_size)
    print("SHA256:", digest(output))


if __name__ == "__main__":
    main()
