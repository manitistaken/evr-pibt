#!/bin/bash
# Downloads the MovingAI MAPF maps (Stern et al. 2019) into data/maps and checks them against data/results/law_benchmark.csv.
# An archive that is already there can be given: scripts/fetch_maps.sh mapf-map.zip
set -euo pipefail
cd "$(dirname "$0")/.."
zip="${1:-}"
if [ -z "$zip" ]; then
    zip="$(mktemp -d)/mapf-map.zip"
    curl -fL --max-time 300 -o "$zip" https://movingai.com/benchmarks/mapf/mapf-map.zip
fi
mkdir -p data/maps
python3 - "$zip" <<'PY'
import csv, hashlib, os, sys, zipfile
want = {r["map"]: r["map_sha256"] for r in csv.DictReader(open("data/results/law_benchmark.csv"))}
got = 0
with zipfile.ZipFile(sys.argv[1]) as z:
    for name in z.namelist():
        m = os.path.basename(name)[:-4]
        if name.endswith(".map") and m in want:
            data = z.read(name)
            if hashlib.sha256(data).hexdigest() != want[m]:
                sys.exit(f"{m}: not the version used in the paper")
            open(f"data/maps/{m}.map", "wb").write(data)
            got += 1
print(got, "maps, all with the expected checksum" if got == len(want) else f"of {len(want)} maps found")
sys.exit(got != len(want))
PY
