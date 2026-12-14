#!/usr/bin/env bash
# Run on the native Linux build host with an already configured ARM64 kernel tree.
set -euo pipefail
kernel=$(realpath "${1:?configured kernel tree}")
output=${2:?new empty output directory}
here=$(cd "$(dirname "$0")" && pwd)
test "$(uname -s)" = Linux
test ! -e "$output"
test -s "$kernel/Module.symvers"
test -s "$kernel/.config"
mkdir -p "$output/driver/drivers/net/wireless/mediatek/mt76/mt7925"
output=$(realpath "$output")
stock="$kernel/drivers/net/wireless/mediatek/mt76"
dest="$output/driver/drivers/net/wireless/mediatek/mt76"
cp "$stock"/*.h "$dest/"
for file in "$stock"/mt7925/*; do
  case "$file" in *.mod.c) continue;; *.c|*.h|*/Makefile) cp "$file" "$dest/mt7925/";; esac
done
python3 - "$kernel" "$output" "$here" <<'PY'
import hashlib, json, pathlib, sys
k, out, here = map(pathlib.Path, sys.argv[1:])
def sha(p): return hashlib.sha256(p.read_bytes()).hexdigest()
names = ['.config', 'Module.symvers', 'include/generated/utsrelease.h', 'arch/arm64/boot/Image']
names += [str(p.relative_to(k)) for p in (out/'driver').rglob('*') if p.is_file() for p in [k/p.relative_to(out/'driver')]]
record = {'schema': 1, 'kernel_inputs': {n: sha(k/n) for n in sorted(names)},
          'patch_sha256': sha(here/'driver-experimental.patch')}
(out/'driver-build.json').write_text(json.dumps(record, indent=2)+'\n')
PY
patch -d "$output/driver" -p1 < "$here/driver-experimental.patch"
make -C "$kernel" M="$dest/mt7925" ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- \
  CONFIG_MT7925_COMMON=m CONFIG_MT7925E=m CONFIG_MT7925U=n -j"${BUILD_JOBS:-4}" modules
for name in mt7925-common.ko mt7925e.ko; do
  cp "$dest/mt7925/$name" "$output/$name"
done
python3 - "$output" <<'PY'
import hashlib, json, pathlib, subprocess, sys
out = pathlib.Path(sys.argv[1]); p = out/'driver-build.json'; r = json.loads(p.read_text())
r['compiler'] = subprocess.check_output(['aarch64-linux-gnu-gcc','--version'], text=True).splitlines()[0]
r['modules'] = {n: {'sha256': hashlib.sha256((out/n).read_bytes()).hexdigest(),
                    'bytes': (out/n).stat().st_size,
                    'vermagic': subprocess.check_output(['modinfo','-F','vermagic',str(out/n)], text=True).strip()}
                for n in ('mt7925-common.ko','mt7925e.ko')}
p.write_text(json.dumps(r, indent=2)+'\n')
PY
