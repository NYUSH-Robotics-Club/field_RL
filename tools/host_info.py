"""Local, read-only hardware inventory for the simulator benchmark (Python 3.10+).

The disk figure covers the volume containing this script. NVIDIA power limits
are reported by the driver and may change with the laptop's power profile.
Missing values are None. An empty GPU list means no usable nvidia-smi result.
"""

import csv
import json
import math
import os
import platform
import shutil
import subprocess
import sys
from pathlib import Path


def _query(*args: str) -> str:
    try:
        result = subprocess.run(
            args, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL, encoding="utf-8", errors="replace",
            timeout=5, check=True,
        )
    except (OSError, subprocess.SubprocessError):
        return ""
    return result.stdout.strip()


def _positive_int(value: object) -> int | None:
    try:
        number = int(value)
    except (TypeError, ValueError, OverflowError):
        return None
    return number if number > 0 else None


def _windows() -> tuple:
    # A single local CIM query per class, with only the needed fields selected.
    raw = _query(
        "powershell.exe", "-NoProfile", "-NonInteractive", "-Command",
        "[Console]::OutputEncoding=[System.Text.Encoding]::UTF8; "
        "$cpu=@(Get-CimInstance Win32_Processor -Property Name,NumberOfCores); "
        "$os=Get-CimInstance Win32_OperatingSystem -Property Caption,TotalVisibleMemorySize; "
        "[PSCustomObject]@{model=$cpu[0].Name; "
        "cores=($cpu | Measure-Object -Property NumberOfCores -Sum).Sum; "
        "caption=$os.Caption; ramKiB=$os.TotalVisibleMemorySize} | ConvertTo-Json -Compress",
    )
    try:
        data = json.loads(raw.lstrip("\ufeff"))
    except ValueError:
        data = {}
    if not isinstance(data, dict):
        data = {}
    version = f"{data.get('caption') or 'Windows'} {platform.version()}"
    ram = _positive_int(data.get("ramKiB"))
    return version, data.get("model"), _positive_int(data.get("cores")), ram * 1024 if ram else None


def _linux() -> tuple:
    try:
        version = platform.freedesktop_os_release().get("PRETTY_NAME")
    except OSError:
        version = platform.release()
    model = None
    pairs = set()
    package = None
    try:
        with open("/proc/cpuinfo", encoding="utf-8", errors="replace") as cpuinfo:
            for line in cpuinfo:
                field, _, value = line.partition(":")
                field, value = field.strip(), value.strip()
                if field == "processor":
                    package = None
                elif field == "model name" and not model:
                    model = value
                elif field == "physical id":
                    package = value
                elif field == "core id" and package is not None:
                    pairs.add((package, value))
    except OSError:
        pass
    try:
        ram = os.sysconf("SC_PHYS_PAGES") * os.sysconf("SC_PAGE_SIZE")
    except (OSError, ValueError):
        ram = None
    return version, model, len(pairs) or None, _positive_int(ram)


def _mac() -> tuple:
    def read(key: str) -> str:
        return _query("/usr/sbin/sysctl", "-n", key)

    return (
        platform.mac_ver()[0], read("machdep.cpu.brand_string") or None,
        _positive_int(read("hw.physicalcpu")), _positive_int(read("hw.memsize")),
    )


def _nvidia() -> list[dict]:
    executable = shutil.which("nvidia-smi")
    if not executable and sys.platform == "win32":
        fallback = Path(os.environ.get("ProgramFiles", r"C:\Program Files")) / "NVIDIA Corporation/NVSMI/nvidia-smi.exe"
        if fallback.is_file():
            executable = str(fallback)
    if not executable:
        return []
    fields = "name,memory.total,driver_version"
    fmt = "--format=csv,noheader,nounits"
    raw = _query(executable, f"--query-gpu={fields},power.limit", fmt)
    if not raw:
        raw = _query(executable, f"--query-gpu={fields}", fmt)
    gpus = []
    for row in csv.reader(raw.splitlines(), skipinitialspace=True):
        if len(row) not in (3, 4):
            continue
        name, vram, driver, *limit = (field.strip() for field in row)
        try:
            watts = float(limit[0]) if limit else None
        except ValueError:
            watts = None
        gpus.append({
            "name": name, "vram_mib": _positive_int(vram), "driver": driver,
            "power_limit_w": watts if watts and math.isfinite(watts) and watts > 0 else None,
        })
    return gpus


def collect_host() -> dict:
    """Return JSON-ready specifications without host or user identifiers."""
    if sys.platform == "win32":
        version, model, cores, ram = _windows()
    elif sys.platform == "darwin":
        version, model, cores, ram = _mac()
    elif sys.platform.startswith("linux"):
        version, model, cores, ram = _linux()
    else:
        version, model, cores, ram = platform.release(), None, None, None
    try:
        free = round(shutil.disk_usage(Path(__file__).resolve().parent).free / 2**30, 2)
    except OSError:
        free = None
    return {
        "os": "macOS" if sys.platform == "darwin" else platform.system(),
        "os_version": version, "arch": platform.machine(), "python": platform.python_version(),
        "cpu_model": model, "physical_cores": cores, "logical_cores": os.cpu_count(),
        "memory_gib": round(ram / 2**30, 2) if ram else None,
        "disk_free_gib": free, "nvidia_gpus": _nvidia(),
    }


if __name__ == "__main__":
    print(json.dumps(collect_host(), indent=2, ensure_ascii=False, allow_nan=False))
