#!/usr/bin/env bash
set -euo pipefail

repo=$(git -C "$(dirname "$0")" rev-parse --show-toplevel)
runtime="$repo/target/aigp/.runtime/monorace"
checkpoint="$runtime/controller"
stock="$runtime/vq2-stock"
shipping=FlightSim/Binaries/Win64/DCGame-Win64-Shipping.exe
python="$runtime/venv/bin/python"
revision=5faeaebf090d5723e26e9870bbab9a994c761a53
export MPLCONFIGDIR="${MPLCONFIGDIR:-$runtime/matplotlib}"

case "${1:-}" in
    setup)
        mkdir -p "$runtime"
        mkdir "$runtime/setup.lock"
        stage=
        trap 'if [[ -n "$stage" ]]; then rm -rf -- "$stage"; fi; rmdir "$runtime/setup.lock"' EXIT
        stage=$(mktemp -d "$runtime/setup.XXXXXX")

        if [[ ! -e "$checkpoint" ]]; then
            mkdir "$stage/controller"
            git -C "$repo" show "$revision:examples/aigp/vq2-monorace/controller.tar.gz" |
                tar -xzf - -C "$stage/controller"
            mv "$stage/controller" "$checkpoint"
        fi

        if [[ ! -e "$stock" ]]; then
            archives="$repo/target/aigp/archives"
            (cd "$archives" && awk '$2 == "vq2.tar.xz"' SHA256SUMS | shasum -a 256 -c -)
            mkdir "$stage/vq2-stock"
            tar -xJf "$archives/vq2.tar.xz" -C "$stage/vq2-stock" --strip-components 2 \
                --exclude '*/dwmapi.dll' --exclude '*/UE4SS.dll' \
                --exclude '*/Mods' --exclude '*/Mods/*'
            test -f "$stage/vq2-stock/$shipping"
            test -f "$stage/vq2-stock/FlightSim/Content/Paks/FlightSim-WindowsNoEditor.pak"
            mv "$stage/vq2-stock" "$stock"
        fi

        python3.11 -m venv "$runtime/venv"
        "$python" -m pip install -r "$checkpoint/requirements.txt"
        cd "$checkpoint"
        "$python" -B run.py
        ;;
    sim)
        cd "$stock"
        wine=${WINE:-/Applications/Game Porting Toolkit.app/Contents/Resources/wine/bin/wine64}
        export WINEPREFIX="$runtime/stock-wine"
        export WINEDLLOVERRIDES='dwmapi=b;winegstreamer='
        export WINE_DO_NOT_CREATE_DXGI_DEVICE_MANAGER=1
        exec "$wine" "$shipping" -windowed -ResX=1280 -ResY=720 -nosound -NoSplash
        ;;
    pilot)
        cd "$checkpoint"
        mkdir -p "$runtime/runs"
        run_dir=$(mktemp -d "$runtime/runs/stock.XXXXXX")
        printf 'Run directory %s\n' "$run_dir/pitwall"
        exec "$python" -B - "$run_dir/pitwall" "${2:-0}" <<'PY'
from pathlib import Path
import subprocess
import sys

import run as checkpoint

starts = int(sys.argv[2])
if starts < 0:
    raise SystemExit('Starts must be zero or positive')
checkpoint.verify()
subprocess.run(checkpoint.command(Path(sys.argv[1]), starts), cwd=checkpoint.ROOT, check=True)
PY
        ;;
    *)
        printf 'Usage: %s setup | sim | pilot [starts, 0 for continuous]\n' "$0" >&2
        exit 2
        ;;
esac
