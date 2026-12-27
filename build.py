"""Builds the firmware. Run it inside an ESP-IDF shell (export.ps1 / export.sh already loaded).

python build.py [--s2] [--aetr]     result: release/elrs-gamepad-[s2-]<order>.bin, flash it to address 0x0
"""
import hashlib, io, os, pathlib, subprocess, sys, urllib.request, zipfile

ROOT = pathlib.Path(__file__).resolve().parent
SDR = ROOT / "esp-sdr"
SDR_REV = "3ab3b65bb62f2d9427ee33c2c3b627427e729294"
IDF_REV = "25fe69f946311abdaf9ad56591f25fedbc20ac98"
TUSB = ROOT / "fw" / "components" / "esp_tinyusb"
TUSB_URL = "https://components-file.espressif.com/components/espressif/esp_tinyusb/3.0.1/espressif__esp_tinyusb-v3.0.1.zip"
TUSB_SHA = "769b273d6d3ff10615681a909600e50e6dc35238284471971cfcc7533bfcedfb"


def run(*cmd, cwd=ROOT):
    subprocess.run([str(c) for c in cmd], cwd=cwd, check=True)


idf = os.environ.get("IDF_PATH") or sys.exit("IDF_PATH is not set. Load the ESP-IDF export script first.")
rev = subprocess.run(["git", "rev-parse", "HEAD"], cwd=idf, capture_output=True, text=True).stdout.strip()
if rev != IDF_REV:
    print(f"Warning: ESP-IDF is at {rev or 'an unknown revision'}, tested with {IDF_REV}")

if not (SDR / "CMakeLists.txt").exists():
    run("git", "clone", "-c", "core.autocrlf=false", "https://github.com/ESPARGOS/esp-sdr.git", SDR)
    run("git", "checkout", "-q", SDR_REV, cwd=SDR)
    run("git", "submodule", "update", "--init", cwd=SDR)
    run("git", "apply", ROOT / "fw" / "esp-sdr.patch", cwd=SDR)
if not TUSB.exists():
    data = urllib.request.urlopen(TUSB_URL).read()
    if hashlib.sha256(data).hexdigest() != TUSB_SHA:
        sys.exit("esp_tinyusb download has the wrong checksum")
    zipfile.ZipFile(io.BytesIO(data)).extractall(TUSB)

order = "aetr" if "--aetr" in sys.argv else "ater"
chip = "esp32s2" if "--s2" in sys.argv else "esp32s3"
name = f"s2-{order}" if chip == "esp32s2" else order
defaults = "sdkconfig.defaults.esp32s3;../fw/sdkconfig.gamepad"
if chip == "esp32s2":
    defaults = "sdkconfig.defaults;sdkconfig.defaults.esp32s2;../fw/sdkconfig.gamepad;../fw/sdkconfig.gamepad_s2"
build = SDR / f"build-{name}"
if not (build / "build.ninja").exists():
    run("cmake", "-G", "Ninja", "-B", build, "-D", f"IDF_TARGET={chip}", "-D", f"SDKCONFIG={(build / 'sdkconfig').as_posix()}",
        "-D", "ELRS_GAMEPAD=ON", "-D", f"ELRS_AETR={'ON' if order == 'aetr' else 'OFF'}",
        "-D", f"SDKCONFIG_DEFAULTS={defaults}", ".", cwd=SDR)
run("cmake", "--build", build, cwd=SDR)
out = ROOT / "release" / f"elrs-gamepad-{name}.bin"
out.parent.mkdir(exist_ok=True)
python = sys.executable
if env := os.environ.get("IDF_PYTHON_ENV_PATH"):  # esptool lives in the ESP-IDF Python environment
    python = next(p for p in (pathlib.Path(env) / "Scripts/python.exe", pathlib.Path(env) / "bin/python") if p.exists())
run(python, "-m", "esptool", "--chip", chip, "merge-bin", "-o", out, "@flash_args", cwd=build)
print("Done:", out)
