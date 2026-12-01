#!/usr/bin/env bash
# SPDX-License-Identifier: MPL-2.0
#
# Provenance gate for p4-psx-hal (modelled on hl-psx scripts/check-source-only.sh).
#
# Fails when any HAL source:
#   1. includes a console-SDK header or anything from psyz/include or decomp/,
#   2. uses an identifier that only exists in console-SDK APIs,
#   3. lacks an MPL-2.0 SPDX header (C, headers, assembly, CMake, shell),
#   4. carries the MPL "Incompatible With Secondary Licenses" notice, which
#      would block combining the HAL with GPL code under MPL-2.0 section 3.3.
#
# Usage: tools/check-provenance.sh [repo-root]
set -euo pipefail

root=${1:-$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)}
cd "$root"

failed=0
checked=0

# Directories that make up the distributable HAL.
scan_dirs=(include gpu gte spu io tools tests)

mapfile -d '' files < <(find "${scan_dirs[@]}" -type f \
    \( -name '*.c' -o -name '*.h' -o -name '*.S' -o -name '*.s' -o -name '*.inc' \
       -o -name '*.cmake' -o -name 'CMakeLists.txt' -o -name '*.sh' \) -print0 2>/dev/null)
files+=(CMakeLists.txt)

# 1. Forbidden include paths / headers.
include_re='#[[:space:]]*include[[:space:]]*[<"]([^">]*/)?(psyz/include|decomp/|libgpu\.h|libgte\.h|libspu\.h|libsnd\.h|libetc\.h|libcd\.h|libapi\.h|libgs\.h|libpress\.h|libcard\.h|libmcrd\.h|libds\.h|kernel\.h|psyz\.h|psyz/|libspu_private\.h|common\.h)'

# 2. Identifiers that only exist in console-SDK APIs / decompiled libraries.
api_re='\b(POLY_F3|POLY_F4|POLY_FT3|POLY_FT4|POLY_G3|POLY_G4|POLY_GT3|POLY_GT4|LINE_F2|LINE_G2|SPRT|SPRT_8|SPRT_16|TILE_1|TILE_8|TILE_16|DR_MODE|DR_TPAGE|DISPENV|DRAWENV|SVECTOR|CVECTOR|MATRIX|VECTOR|RotTransPers|RotTransPers3|RotAverage3|SetGeomScreen|SetGeomOffset|SetRotMatrix|SetTransMatrix|PutDispEnv|PutDrawEnv|DrawOTag|ClearOTagR|LoadImage|StoreImage|MoveImage|SpuInit|SpuSetVoiceAttr|SpuSetKey|SsInit|SsVabOpen|CdInit|CdRead|CdControl|InitGeom|ResetGraph|SetDispMask|VSync|PadInit|_spu_RXX|SPU_RXX|SpuUnion|INCLUDE_ASM|Draw_PushPrim|Psyz_[A-Za-z]+)\b'

for f in "${files[@]}"; do
    [[ -f "$f" ]] || continue
    case "$f" in
        tools/check-provenance.sh) continue ;;   # this file names the patterns
    esac
    checked=$((checked + 1))

    if grep -nE "$include_re" "$f" >/dev/null; then
        grep -nE "$include_re" "$f" | sed "s|^|$f: forbidden include: |" >&2
        failed=1
    fi
    if grep -nE "$api_re" "$f" >/dev/null; then
        grep -nE "$api_re" "$f" | sed "s|^|$f: console-SDK identifier: |" >&2
        failed=1
    fi
    if ! head -n 3 "$f" | grep -q 'SPDX-License-Identifier: MPL-2.0'; then
        printf '%s: missing "SPDX-License-Identifier: MPL-2.0" in the first 3 lines\n' "$f" >&2
        failed=1
    fi
    if grep -qi 'Incompatible With Secondary Licenses' "$f"; then
        printf '%s: carries the MPL "Incompatible With Secondary Licenses" notice\n' "$f" >&2
        failed=1
    fi
done

# Repository-level: no vendored PSY-Z / decomp trees or SDK headers anywhere.
while IFS= read -r -d '' p; do
    printf 'forbidden path in HAL tree: %s\n' "$p" >&2
    failed=1
done < <(find . -path ./.git -prune -o \( -type d \( -name decomp -o -name psyq -o -path '*/psyz/include' \) \
           -o -type f \( -name 'libgpu.h' -o -name 'libgte.h' -o -name 'libspu.h' -o -name 'libspu_private.h' \) \) -print0)

if ((failed)); then
    printf 'p4-psx-hal provenance check FAILED\n' >&2
    exit 1
fi
printf 'p4-psx-hal provenance OK: %d files checked\n' "$checked"
